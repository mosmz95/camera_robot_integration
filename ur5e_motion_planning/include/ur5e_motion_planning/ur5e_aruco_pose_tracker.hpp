#ifndef UR5EARUCOPOSETRACKER_HPP
#define UR5EARUCOPOSETRACKER_HPP


#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <chrono>
#include <thread>
#include "ur5e_motion_planning/moverobotclass.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"




class RobotArucoPoseTracker : public rclcpp::Node{

  public:
    RobotArucoPoseTracker(std::shared_ptr<moveit_interface_cpp::MoveRobotClass>  robot);

    void callback_timer();
  private:

    std::shared_ptr<moveit_interface_cpp::MoveRobotClass> robot;

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

    rclcpp::TimerBase::SharedPtr timer_{nullptr};

};

#endif