#!/usr/bin/env python3

"""
the pixel coordinate converted to the metric system using the rgbd camera with aligned depth

the depth of d435i does not return any value if it is close to object roughly 190 mm
here the intrinsic parameters of camera have been used. 
the metric value is in the camera_optical_frame coordinate. 
"""





import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from realsense2_camera_msgs.msg import RGBD
from cv_bridge import CvBridge
import numpy as np


class PixelTo3D(Node):
    def __init__(self):
        super().__init__("pixel_to_metric_coordinate")

        self.bridge = CvBridge()
        self.rgbd_msg = None
        self.depth_img = None

        self.create_subscription(RGBD, "/camera/camera/rgbd", self.rgbd_callback,1 )
        self.create_subscription(PointStamped, "/aruco/pixels", self.pixel_callback, 1)

        self.pub = self.create_publisher(PointStamped, "/aruco/point_color_optical", 1)

        self.get_logger().info("Simple pixel-to-3D node started")

    def rgbd_callback(self, msg:RGBD):
        # self.get_logger().warn("RGBD CALLBACK")
        self.rgbd_msg = msg
        self.depth_img = self.bridge.imgmsg_to_cv2(msg.depth, desired_encoding="passthrough")

    def pixel_callback(self, msg):
        if self.rgbd_msg is None or self.depth_img is None:
            self.get_logger().warn("No RGBD data yet")
            return

        u = int(msg.point.x)
        v = int(msg.point.y)

        h, w = self.depth_img.shape[:2]
        if u < 0 or u >= w or v < 0 or v >= h:
            self.get_logger().warn("Pixel out of bounds")
            return

        z_raw = self.depth_img[v, u]
        if z_raw == 0:
            self.get_logger().warn("No depth at this pixel")
            return

        z = float(z_raw) * 0.001  # mm -> meters

        K = np.array(self.rgbd_msg.rgb_camera_info.k).reshape(3, 3)
        fx = K[0, 0]
        fy = K[1, 1]
        cx = K[0, 2]
        cy = K[1, 2]

        x = (u - cx) / fx * z
        y = (v - cy) / fy * z

        out = PointStamped()
        out.header.stamp = self.rgbd_msg.header.stamp
        out.header.frame_id = self.rgbd_msg.rgb.header.frame_id
        out.point.x = float(x)
        out.point.y = float(y)
        out.point.z = float(z)

        self.pub.publish(out)


def main():
    rclpy.init()
    node = PixelTo3D()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()