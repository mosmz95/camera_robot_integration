from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration

from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node

import yaml
import os
from ament_index_python.packages import get_package_share_directory



def arguments_declaration():
    return LaunchDescription([
        DeclareLaunchArgument("calibration_result_file_name", default_value="handeye_calibration_result.yaml", description="name of calibration file")
    ])      


def generate_launch_description():

    cal_result_name = LaunchConfiguration("calibration_result_file_name")

    launch_desc_return = LaunchDescription()
    launch_desc_return.add_entity(arguments_declaration())


    yaml_file = os.path.join(

        get_package_share_directory("camera_ur_integration"),
          "configs", 
          "handeye_calibration_result.yaml"
    )


    with open(yaml_file, "r") as f:
        cfg = yaml.safe_load(f)["handeye_tf_extractor"]["ros__parameters"]

    calibration_broadcast_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        output='screen',
        arguments=[
            "--frame-id", cfg["calibration"]["frame_id"],
            "--child-frame-id", cfg["calibration"]["child_frame_id"],
            "--x", str(cfg["calibration"]["translation"][0]),
            "--y", str(cfg["calibration"]["translation"][1]),
            "--z", str(cfg["calibration"]["translation"][2]),
            "--qx", str(cfg["calibration"]["quaternion"][0]),
            "--qy", str(cfg["calibration"]["quaternion"][1]),
            "--qz", str(cfg["calibration"]["quaternion"][2]),
            "--qw", str(cfg["calibration"]["quaternion"][3]),
        ],
        parameters=[
            {"use_sim_time": False}
        ],
    )


    aruco_detector_node = Node(

        package='camera_ur_integration',
        executable='aruco_detector',
        name='aruco_detector',
        output='screen',
    )

    pixel_coordinate_to_metric_coordinate_node = Node(

        package='camera_ur_integration',
        executable='pixel_coordinate_to_metric_coordinate',
        name='pixel_coordinate_to_metric_coordinate',
        output='screen',
    )

    optical_frame_pose_obj_to_robot_origin_frame_pose_node = Node(

        package='camera_ur_integration',
        executable='optical_frame_pose_obj_to_robot_origin_frame_pose',
        name='optical_frame_pose_obj_to_robot_origin_frame_pose',
        output='screen',
    )

    nodes_to_be_launched = [
        calibration_broadcast_tf_node,
        aruco_detector_node,
        pixel_coordinate_to_metric_coordinate_node,
        optical_frame_pose_obj_to_robot_origin_frame_pose_node
    ]


    for action in nodes_to_be_launched:
        launch_desc_return.add_action(action)

    return  launch_desc_return
    