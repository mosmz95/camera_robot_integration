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


    calibration_result_file = os.path.join(

        get_package_share_directory("camera_ur_integration"),
          "configs", 
          "handeye_calibration_result.yaml"
    )


    calibration_tf_publisher_node =  Node(

            package='camera_ur_integration',
            executable='calibration_tf_publisher',
            name='calibration_tf_publisher',
            output='screen',
            parameters=[calibration_result_file],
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
        calibration_tf_publisher_node,
        aruco_detector_node,
        pixel_coordinate_to_metric_coordinate_node,
        optical_frame_pose_obj_to_robot_origin_frame_pose_node
    ]


    for action in nodes_to_be_launched:
        launch_desc_return.add_action(action)

    return  launch_desc_return
    