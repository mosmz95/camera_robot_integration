"""
this node recieves the calibration result of camera from optical frame
 to the tool0 of robot, then computes the TF from camera_link to the tool0,
 by having the TF from optical frame to the camera_link from the data sheet of
 camera, it is necessary to have a valid frame tree connectec to the tool0
"""




#!/usr/bin/env python3
from __future__ import annotations

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster
from rclpy.duration import Duration
from rclpy.time import Time

from tf_transformations import quaternion_matrix, quaternion_from_matrix
import numpy as np


def tf_to_mat(t_xyz: np.ndarray, q_xyzw: np.ndarray) -> np.ndarray:
    """(t,q) -> 4x4 homogeneous matrix. q is xyzw."""
    M = quaternion_matrix(q_xyzw)  # rotation
    M[0:3, 3] = t_xyz[0:3]
    return M


def mat_to_tf(M: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """4x4 homogeneous matrix -> (t,q) with q xyzw."""
    t = M[0:3, 3].copy()
    q = quaternion_from_matrix(M)  # xyzw
    return t, q


def transformstamped_to_tq(ts: TransformStamped) -> tuple[np.ndarray, np.ndarray]:
    t = np.array(
        [ts.transform.translation.x, ts.transform.translation.y, ts.transform.translation.z],
        dtype=float,
    )
    q = np.array(
        [ts.transform.rotation.x, ts.transform.rotation.y, ts.transform.rotation.z, ts.transform.rotation.w],
        dtype=float,
    )
    return t, q


def normalize_quat(q: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(q)
    if n == 0.0:
        raise ValueError("Zero quaternion.")
    return q / n


class HandEyeTfNode(Node):
    """
    Computes:
      T_tool0_camera_link = T_tool0_optical * T_optical_link

    Where:
      - T_tool0_optical comes from calibration params (tool0 -> camera_color_optical_frame)
      - T_optical_link is obtained from TF2 lookup (camera_link as target, optical as source),
        i.e. lookup_transform(target=camera_link, source=camera_color_optical_frame).
    """

    def __init__(self) -> None:
        super().__init__("handeye_tf_node")

        # ---- Declare parameters (required in ROS 2) ----
        self.declare_parameter("calibration.frame_id", "tool0")
        self.declare_parameter("calibration.child_frame_id", "camera_color_optical_frame")
        self.declare_parameter("calibration.translation", [0.0, 0.0, 0.0])
        self.declare_parameter("calibration.quaternion", [0.0, 0.0, 0.0, 1.0])

        self.declare_parameter("camera.link_frame", "camera_link")
        self.declare_parameter("camera.optical_frame", "camera_color_optical_frame")

        self.declare_parameter("publish.enabled", False)
        self.declare_parameter("publish.parent_frame", "tool0")
        self.declare_parameter("publish.child_frame", "camera_link")

        # ---- Read parameters ----
        self.calib_parent = self.get_parameter("calibration.frame_id").value.strip()
        self.calib_child = self.get_parameter("calibration.child_frame_id").value.strip()

        calib_t = np.array(self.get_parameter("calibration.translation").value, dtype=float)
        calib_q = normalize_quat(np.array(self.get_parameter("calibration.quaternion").value, dtype=float))

        self.camera_link = self.get_parameter("camera.link_frame").value.strip()
        self.camera_optical = self.get_parameter("camera.optical_frame").value.strip()

        self.publish_enabled = bool(self.get_parameter("publish.enabled").value)
        self.publish_parent = self.get_parameter("publish.parent_frame").value.strip()
        self.publish_child = self.get_parameter("publish.child_frame").value.strip()

        if calib_t.shape != (3,) or calib_q.shape != (4,):
            raise RuntimeError("calibration.translation must be [x,y,z] and calibration.quaternion must be [x,y,z,w].")

        # Sanity: this node assumes calibration is tool0 -> optical
        if self.calib_parent != self.publish_parent:
            self.get_logger().warn(
                f"Calibration parent '{self.calib_parent}' differs from publish.parent_frame '{self.publish_parent}'. "
                "That’s OK if you know what you're doing, but check frame naming."
            )

        self.T_tool_opt = tf_to_mat(calib_t, calib_q)  # transformtion of optical frame with respect to the tool0 frame

        self.get_logger().info(
            "Loaded calibration (assumed tool0 -> camera_color_optical_frame):\n"
            f"  {self.calib_parent} -> {self.calib_child}\n"
            f"  t={calib_t.tolist()}\n"
            f"  q(xyzw)={calib_q.tolist()}\n"
            f"Will lookup TF2 static chain for: target={self.camera_link}, source={self.camera_optical}\n"
            f"Publish enabled: {self.publish_enabled}"
        )

        # ---- TF2 listener ----
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

        self.static_broadcaster = StaticTransformBroadcaster(self) if self.publish_enabled else None

        self.timer = self.create_timer(0.5, self._compute_once)
        self._done = False

    def _compute_once(self) -> None:
        if self._done:
            return

        try:
            # This returns T_target_source = T_link_optical (optical frame with respect to camera_link frame -> link)
            ts = self.buffer.lookup_transform(
                target_frame=self.camera_link,
                source_frame=self.camera_optical,
                time=Time(),  # latest available
                timeout=Duration(seconds=1.0),
            )
        except Exception as e:
            self.get_logger().info(f"Waiting for TF2 transform {self.camera_link} -> {self.camera_optical} ... ({e})")
            return

        t_cameralink_optimalframe, q_cameralink_optimalframe = transformstamped_to_tq(ts)
        q_cameralink_optimalframe = normalize_quat(q_cameralink_optimalframe)
        T_cameralink_opticalframe = tf_to_mat(t_cameralink_optimalframe, q_cameralink_optimalframe)

        T_tool_link = self.T_tool_opt @  np.linalg.inv(T_cameralink_opticalframe)
        t_tool_link, q_tool_link = mat_to_tf(T_tool_link)
        q_tool_link = normalize_quat(q_tool_link)

      

        self.get_logger().info(
            "RESULT:\n"
            f"  tool0 -> camera_link\n"
            f"    t = {[float(x) for x in t_tool_link]}\n"
            f"    q(xyzw) = {[float(x) for x in q_tool_link]}\n"
           
        )

        self.get_logger().info(
            "static_transform_publisher command (tool0 -> camera_link):\n"
            "  ros2 run tf2_ros static_transform_publisher "
            f"--frame-id {self.publish_parent} --child-frame-id {self.publish_child} "
            f"--x {t_tool_link[0]:.10f} --y {t_tool_link[1]:.10f} --z {t_tool_link[2]:.10f} "
            f"--qx {q_tool_link[0]:.10f} --qy {q_tool_link[1]:.10f} --qz {q_tool_link[2]:.10f} --qw {q_tool_link[3]:.10f}"
        )

        # Optional publish
        if self.publish_enabled and self.static_broadcaster is not None:
            out = TransformStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = self.publish_parent
            out.child_frame_id = self.publish_child
            out.transform.translation.x = float(t_tool_link[0])
            out.transform.translation.y = float(t_tool_link[1])
            out.transform.translation.z = float(t_tool_link[2])
            out.transform.rotation.x = float(q_tool_link[0])
            out.transform.rotation.y = float(q_tool_link[1])
            out.transform.rotation.z = float(q_tool_link[2])
            out.transform.rotation.w = float(q_tool_link[3])

            self.static_broadcaster.sendTransform(out)
            self.get_logger().info(f"Published static TF: {self.publish_parent} -> {self.publish_child}")

        self._done = True
        self.timer.cancel()


def main() -> None:
    rclpy.init()
    node = HandEyeTfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
