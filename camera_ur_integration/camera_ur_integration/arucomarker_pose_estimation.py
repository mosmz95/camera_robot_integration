#!/usr/bin/env python3
"""
we are going to do the pose estimation using cv2 aruco marker:
the pixel coordinate converted to the metric system using the rgbd camera with aligned depth

the depth of d435i does not return any value if it is close to object roughly 190 mm
here the intrinsic parameters of camera have been used. 
the metric value is in the camera_optical_frame coordinate. 


"""


import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from realsense2_camera_msgs.msg import RGBD
from sensor_msgs.msg import CameraInfo, Image
from cv_bridge import CvBridge
import numpy as np
import cv2

from tf2_ros import TransformBroadcaster

import tf_transformations
from geometry_msgs.msg import TransformStamped


class ArucoPoseEstimation(Node):
    
  def __init__(self):
    super().__init__("aruco_pose_estimation")


    self.declare_parameter("actual_aruco_marker_size", 0.027) #0.0463
    

    self.actual_aruco_marker_size = self.get_parameter("actual_aruco_marker_size").value
    self.camera_matrix = None
    self.camera_distortion = None


    self.bridge = CvBridge()
    self.rgbd_msg = None
    self.depth_img = None
    
    self.tf_broadcaster = TransformBroadcaster(self)
    self.annotated_frame_pub = self.create_publisher(Image,"aruco/posetrack/frame",1)
    self.create_subscription(RGBD, "/camera/camera/rgbd", self.rgbd_callback,1 )
    self.create_subscription(CameraInfo, '/camera/camera/aligned_depth_to_color/camera_info',self.camera_info_callback,1)
    self.aruco_center_pose = self.create_publisher(PointStamped, "/aruco/point_color_optical", 1)

    self.aruc_dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_50) #DICT_4X4_50
    if hasattr(cv2.aruco, "DetectorParameters_create"):
        self.aruco_params = cv2.aruco.DetectorParameters_create()
    else:
        self.aruco_params = cv2.aruco.DetectorParameters()




    self.get_logger().info("aruco pose estimation node has been started")

  def camera_info_callback(self,msg:CameraInfo):

    if self.camera_matrix is  None or self.camera_distortion is None:
    
      self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape((3, 3))
      self.camera_distortion = np.array(msg.d, dtype=np.float64)



  def rgbd_callback(self, msg:RGBD):


    depth_img = self.bridge.imgmsg_to_cv2(msg.depth, desired_encoding="passthrough")
    try:
          bgr = self.bridge.imgmsg_to_cv2(msg.rgb, desired_encoding="bgr8")
    except Exception as e:
        self.get_logger().error(f"cv_bridge conversion failed: {e}")
        return

    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)



    aruco_corners, aruco_ids, rejected = cv2.aruco.detectMarkers(
      gray,
      self.aruc_dictionary,
      parameters=self.aruco_params,
    )

    if self.camera_matrix is None or self.camera_distortion is None:
      self.get_logger().warn("No camera info, The AruCo pose can not be computed.")
      return

    if aruco_ids is not None:
      

      #returns the rotation and translate vectors of all  detected  arucos
      rotationvecs, translationvecs, obj_points = cv2.aruco.estimatePoseSingleMarkers(
        aruco_corners,
        self.actual_aruco_marker_size,
        self.camera_matrix,
        self.camera_distortion
      )



      fx = self.camera_matrix[0, 0]
      fy = self.camera_matrix[1, 1]
      cx = self.camera_matrix[0, 2]
      cy = self.camera_matrix[1, 2]

      stamp = self.get_clock().now().to_msg()



      for i, marker_id in enumerate(aruco_ids.flatten()):

        rvec = rotationvecs[i][0]
        aruco_tvec = translationvecs[i][0].copy()

        marker_corners = aruco_corners[i].reshape((4, 2))
        center_px = marker_corners.mean(axis=0)

        u = int(round(center_px[0]))
        v = int(round(center_px[1]))

        # find the z value for the center from depth of camera
        depth_m = self.get_valid_depth_in_meter(
            depth_img,
            u,
            v,
            patch_size=5
        )

        # z from 2d pixel coordinate 
        aruco_z = float(aruco_tvec[2])

        use_depth = False
        final_tvec = aruco_tvec.copy()

        if depth_m is not None:
            diff_mm = (aruco_z - depth_m) * 1000.0

            

            # Optional sanity check.
            # Reject depth if it is very different from ArUco estimate.
            # You can tune this threshold.
            max_allowed_diff_m = 0.01  # 10 mm

            if abs(aruco_z - depth_m) < max_allowed_diff_m:
                use_depth = True
            else:
                self.get_logger().warn(
                    f"Marker {int(marker_id)} depth rejected. "
                    f"Difference too large: {diff_mm:.2f} mm"
                )
                self.get_logger().info(
                f"Marker {int(marker_id)} depth rejected. "
                f"Depth center Z: {depth_m:.4f} m | "
                f"ArUco center Z from camera intrinsic paramter : {aruco_z:.4f} m | "
                f"Difference is too large: {diff_mm:.2f} mm"
            )

        else:
            self.get_logger().warn(
                f"Marker {int(marker_id)} has no valid depth. "
                f"Using ArUco translation estimate."
            )

        # use depth and calculate the x,y [m] based on the depth and intrinisic paramter 
        if use_depth:
          z = depth_m

          # Recompute x, y from the marker center pixel and depth.
          x = (u - cx) * z / fx
          y = (v - cy) * z / fy

          depth_tvec = np.array([x, y, z], dtype=np.float64)

          diff_tvec_m = aruco_tvec - depth_tvec
          diff_tvec_mm = diff_tvec_m * 1000.0
          self.get_logger().info(
            f"Marker {int(marker_id)} translation comparison:\n"
            f"  ArUco tvec  [m]: "
            f"x={aruco_tvec[0]:.4f}, "
            f"y={aruco_tvec[1]:.4f}, "
            f"z={aruco_tvec[2]:.4f}\n"
            f"  Depth tvec  [m]: "
            f"x={depth_tvec[0]:.4f}, "
            f"y={depth_tvec[1]:.4f}, "
            f"z={depth_tvec[2]:.4f}\n"
            f"  Difference [mm], ArUco - Depth: "
            f"dx={diff_tvec_mm[0]:.2f}, "
            f"dy={diff_tvec_mm[1]:.2f}, "
            f"dz={diff_tvec_mm[2]:.2f}"
              )
          final_tvec = depth_tvec
        else:
            self.get_logger().info(
                f"Marker {int(marker_id)} using ARUCO translation: "
                f"x={final_tvec[0]:.4f}, "
                f"y={final_tvec[1]:.4f}, "
                f"z={final_tvec[2]:.4f}"
            )

       # Keep ArUco rotation.
        R, _ = cv2.Rodrigues(rvec)

        T_camera_marker = np.eye(4)
        T_camera_marker[:3, :3] = R
        T_camera_marker[:3, 3] = final_tvec

        qx, qy, qz, qw = tf_transformations.quaternion_from_matrix(
            T_camera_marker
        )

        tf_msg = TransformStamped()

        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = "camera_color_optical_frame"
        tf_msg.child_frame_id = f"aruco_marker_{int(marker_id)}"

        tf_msg.transform.translation.x = float(final_tvec[0])
        tf_msg.transform.translation.y = float(final_tvec[1])
        tf_msg.transform.translation.z = float(final_tvec[2])

        tf_msg.transform.rotation.x = float(qx)
        tf_msg.transform.rotation.y = float(qy)
        tf_msg.transform.rotation.z = float(qz)
        tf_msg.transform.rotation.w = float(qw)

        self.tf_broadcaster.sendTransform(tf_msg)

        cv2.aruco.drawDetectedMarkers(
              bgr,
              [aruco_corners[i]],
              np.array([[marker_id]], dtype=np.int32)
          )

        # Draw pose axes
        cv2.drawFrameAxes(
            bgr,
            self.camera_matrix,
            self.camera_distortion,
            rvec,
            final_tvec.reshape(3, 1),
            0.03
        )

        source_text = "DEPTH" if use_depth else "ARUCO"

        text_x = u + 10
        text_y = v - 10

        cv2.circle(bgr, (u, v), 4, (0, 0, 255), -1)

        cv2.putText(
            bgr,
            f"ID:{int(marker_id)} {source_text}",
            (text_x, text_y - 45),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 255, 255),
            2,
            cv2.LINE_AA
        )

    annotated_msg = self.bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
    annotated_msg.header = msg.rgb.header

    self.annotated_frame_pub.publish(annotated_msg)


  def get_valid_depth_in_meter(self, depth_img, u, v, patch_size=5):
    """
    Returns median valid depth around pixel (u, v) in meters.
    Supports uint16 depth in millimeters and float depth in meters.
    Returns None if no valid depth is available.
    """

    h, w = depth_img.shape[:2]

    if u < 0 or u >= w or v < 0 or v >= h:
        return None

    half = patch_size // 2

    u_min = max(0, u - half)
    u_max = min(w, u + half + 1)
    v_min = max(0, v - half)
    v_max = min(h, v + half + 1)

    patch = depth_img[v_min:v_max, u_min:u_max]

    if patch.size == 0:
        return None

    patch = patch.astype(np.float32)

    # Remove invalid depth values: 0, NaN, Inf
    valid = patch[np.isfinite(patch)]
    valid = valid[valid > 0.0]

    if valid.size == 0:
        return None

    depth_value = float(np.median(valid))

    # ROS RealSense depth is often uint16 in millimeters.
    # If uint16, convert mm to meters.
    if depth_img.dtype == np.uint16:
        depth_m = depth_value * 0.001
    else:
        # If depth image is float32, it is often already in meters.
        depth_m = depth_value

    return depth_m
    






def main():
    rclpy.init()
    node = ArucoPoseEstimation()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()