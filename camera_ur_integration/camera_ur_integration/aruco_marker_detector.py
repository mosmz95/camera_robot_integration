#!/usr/bin/env python3
"""
Node 1: ArUco pixel detector + annotated image publisher (ROS 2 Humble)

Subscribes:
  /camera/camera/color/image_raw

Publishes:
  /aruco/pixels           (geometry_msgs/PointStamped)  x=u(px), y=v(px), z=marker_id
  /aruco/annotatedframe   (sensor_msgs/Image)           annotated BGR image for RViz2

Aruco dictionary:
  cv2.aruco.DICT_4X4_100

RViz2:
  Add -> Image -> topic: /aruco/annotatedframe
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge

import numpy as np
import cv2


class ArucoPixelDetector(Node):
    def __init__(self) -> None:
        super().__init__("aruco_pixel_detector")

        self.declare_parameter("image_topic", "/camera/camera/color/image_raw")
        self.declare_parameter("pixels_topic", "/aruco/pixels")
        self.declare_parameter("annotated_topic", "/aruco/annotatedframe")
        self.declare_parameter("publish_annotated", True)
        self.declare_parameter("draw_ids", True)

        self.image_topic = self.get_parameter("image_topic").value
        self.pixels_topic = self.get_parameter("pixels_topic").value
        self.annotated_topic = self.get_parameter("annotated_topic").value
        self.publish_annotated = bool(self.get_parameter("publish_annotated").value)
        self.draw_ids = bool(self.get_parameter("draw_ids").value)

        self.bridge = CvBridge()

        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, "DetectorParameters_create"):
            self.params = cv2.aruco.DetectorParameters_create()
        else:
            self.params = cv2.aruco.DetectorParameters()

        self.pub_pixels = self.create_publisher(PointStamped, self.pixels_topic, 10)
        self.pub_img = self.create_publisher(Image, self.annotated_topic, 10) if self.publish_annotated else None

        self.sub = self.create_subscription(Image, self.image_topic, self.on_image, 10)

        self.get_logger().info(
            "ArucoPixelDetector started.\n"
            f"  image: {self.image_topic}\n"
            f"  pixels: {self.pixels_topic}\n"
            f"  annotated: {self.annotated_topic} (enabled={self.publish_annotated})\n"
            "Publishing PointStamped: x=u(px), y=v(px), z=marker_id."
        )

    def on_image(self, msg: Image) -> None:
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().error(f"cv_bridge conversion failed: {e}")
            return

        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        # detector = cv2.aruco.ArucoDetector(self.dictionary, self.params)
        # corners, ids, _rej = detector.detectMarkers(gray)

        corners, ids, rejected = cv2.aruco.detectMarkers(
            gray,
            self.dictionary,
            parameters=self.params
        )

        annotated = bgr.copy() if self.publish_annotated else None

        now = self.get_clock().now().to_msg()

        if ids is not None and len(ids) > 0:
            ids_flat = ids.flatten()

            if self.publish_annotated:
                cv2.aruco.drawDetectedMarkers(annotated, corners, ids)

            for i, mid in enumerate(ids_flat):
                pts = corners[i][0]  # (4,2)
                u = float(np.mean(pts[:, 0]))
                v = float(np.mean(pts[:, 1]))

                out = PointStamped()
                out.header.stamp = msg.header.stamp
                out.header.frame_id = msg.header.frame_id
                out.point.x = u
                out.point.y = v
                out.point.z = float(int(mid))
                self.pub_pixels.publish(out)

                if self.publish_annotated and self.draw_ids:
                    # Draw center dot + text
                    ui, vi = int(round(u)), int(round(v))
                    cv2.circle(annotated, (ui, vi), 4, (0, 255, 0), -1)
                    cv2.putText(
                        annotated,
                        f"id:{int(mid)} ({ui},{vi})",
                        (ui + 6, vi - 6),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 255, 0),
                        1,
                        cv2.LINE_AA,
                    )
        else:
            # No markers; still publish the original image if desired (useful for RViz)
            pass

        if self.publish_annotated and self.pub_img is not None:
            try:
                out_img = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
                out_img.header = msg.header  # preserve timestamp + frame_id
                self.pub_img.publish(out_img)
            except Exception as e:
                self.get_logger().error(f"cv_bridge annotated publish failed: {e}")


def main() -> None:
    rclpy.init()
    node = ArucoPixelDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
