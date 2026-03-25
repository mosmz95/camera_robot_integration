cmake_minimum_required(VERSION 3.8)
project(robotiq_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Boost REQUIRED COMPONENTS system thread)




add_executable(grip_test src/robotiq_gripper_test.cpp src/robotiq_gripper.cpp)
target_include_directories(grip_test PRIVATE include)
target_link_libraries(grip_test  PRIVATE Boost::system Boost::thread)

install(TARGETS
  grip_test
  DESTINATION   lib/${PROJECT_NAME}
)

ament_package()
