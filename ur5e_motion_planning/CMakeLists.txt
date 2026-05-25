cmake_minimum_required(VERSION 3.8)
project(ur5e_motion_planning)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_visual_tools REQUIRED)
find_package(control_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(object_pose_interfaces REQUIRED)

set(MOVEIT_INCLUDE_DEPENDS
  moveit_ros_planning_interface
  moveit_visual_tools
  moveit_core
  moveit_msgs
)
include_directories(include)


add_executable(ur5e_aruco_tracker
  src/ur5e_aruco_pose_tracker_node.cpp
  src/ur5e_aruco_pose_tracker.cpp
  src/moverobotclass.cpp
)


ament_target_dependencies(ur5e_aruco_tracker
  rclcpp
  Boost
  geometry_msgs
  ${MOVEIT_INCLUDE_DEPENDS}
)


add_executable(ur5e_arise_pick_tool_node
  src/ur5e_arise_pick_tool_node.cpp
  src/ur5e_arise_pick_tool.cpp
  src/moverobotclass.cpp
)

target_include_directories(ur5e_arise_pick_tool_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_features(ur5e_arise_pick_tool_node PUBLIC cxx_std_17)

ament_target_dependencies(ur5e_arise_pick_tool_node
  rclcpp
  rclcpp_action
  control_msgs
  object_pose_interfaces
  geometry_msgs
  tf2
  tf2_geometry_msgs
  moveit_ros_planning_interface
  moveit_visual_tools
  moveit_core
  trajectory_msgs
)

add_executable(table_dae_marker_node src/table_dae_marker_node.cpp)

ament_target_dependencies(
  table_dae_marker_node
  rclcpp
  visualization_msgs
)

install(TARGETS
  ur5e_aruco_tracker
  ur5e_arise_pick_tool_node
  table_dae_marker_node
  DESTINATION   lib/${PROJECT_NAME}
)

install(DIRECTORY launch configs meshes
  DESTINATION share/${PROJECT_NAME}
)


ament_package()
