#!/usr/bin/env python3

"""
_summary_
the metric pose of an object in optical frame of camera is converted
 to the planning frame of robot 'world' frame to be used in the moveit.
 implicitly, the extrinsic paramter of camera (calibration result) has been used. 
"""
from __future__ import annotations

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PointStamped
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs  
from rclpy.time import Time


class PointToBase(Node):
    
    def __init__(self) -> None:
        super().__init__("aruco_point_to_base")

        self.declare_parameter("in_topic", "/aruco/point_color_optical")
        self.declare_parameter("out_topic", "/aruco/point_robot_base")
        self.declare_parameter("target_frame", "world")

        self.in_topic = self.get_parameter("in_topic").value
        self.out_topic = self.get_parameter("out_topic").value
        self.target_frame = self.get_parameter("target_frame").value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pub = self.create_publisher(PointStamped, self.out_topic, 10)
        self.sub = self.create_subscription(PointStamped, self.in_topic, self.cb, 10)

        self.get_logger().info(
            f"Transforming {self.in_topic} -> {self.target_frame}, publishing {self.out_topic}"
        )

    def cb(self, msg: PointStamped) -> None:
        try:
            # getting the homogeneous transfromation from optical frame to the robot base_link frame
            tf = self.tf_buffer.lookup_transform(
                target_frame=self.target_frame,
                source_frame=msg.header.frame_id,
                time=rclpy.time.Time() #Time.from_msg(msg.header.stamp)#rclpy.time.Time()
            )
            print(msg.header.frame_id)
            out = tf2_geometry_msgs.do_transform_point(msg, tf) # getting the pose in the base_link coordinate
        except Exception as e:
            self.get_logger().warn(f"TF transform failed: {e}", throttle_duration_sec=2.0)
            return

        out.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(out)

        self.get_logger().info(
            f"Point in {self.target_frame}: "
            f"[{out.point.x:.4f}, {out.point.y:.4f}, {out.point.z:.4f}]"
        )


def main() -> None:
    rclpy.init()
    node = PointToBase()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
