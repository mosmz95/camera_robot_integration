cmake_minimum_required(VERSION 3.8)
project(ur_robotiq_compatibility)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ur_moveit_config REQUIRED)
find_package(robotiq_description REQUIRED)
find_package(ur_description REQUIRED)





install(
  DIRECTORY
    launch
    srdf
    urdf
    configs
  DESTINATION
    share/${PROJECT_NAME}
)


ament_package()
