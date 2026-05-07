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
def main():
    rclpy.init()
    node = ArucoPoseEstimation()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()