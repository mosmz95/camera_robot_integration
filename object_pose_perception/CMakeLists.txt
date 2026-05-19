cmake_minimum_required(VERSION 3.8)
project(object_pose_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(object_pose_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)


add_executable(object_pose_resolver_node
  src/object_pose_resolver_node.cpp
  src/object_pose_resolver_action_server.cpp
)

target_include_directories(object_pose_resolver_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_features(object_pose_resolver_node PUBLIC cxx_std_17)

ament_target_dependencies(object_pose_resolver_node
  rclcpp
  rclcpp_action
  tf2
  tf2_ros
  tf2_geometry_msgs
  geometry_msgs
  object_pose_interfaces
)


install(
  TARGETS object_pose_resolver_node
  DESTINATION lib/${PROJECT_NAME}
)


install(
  DIRECTORY  configs
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
