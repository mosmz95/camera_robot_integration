#ifndef OBJECT_POSE_RESOLVER_ACTION_SERVER_HPP_
#define OBJECT_POSE_RESOLVER_ACTION_SERVER_HPP_

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/transform_broadcaster.h"

#include "object_pose_interfaces/action/resolve_object_pose.hpp"


class ObjectPoseResolverActionServer : public rclcpp::Node
{
public:
  using ResolveObjectPose = object_pose_interfaces::action::ResolveObjectPose;
  using GoalHandleResolveObjectPose = rclcpp_action::ServerGoalHandle<ResolveObjectPose>;

  explicit ObjectPoseResolverActionServer(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  struct ObjectConfig
  {
    std::string object_name;
    std::string configured_marker_frame;

    tf2::Transform marker_to_object;
    tf2::Transform marker_to_grasp;
  };

  struct PoseStatistics
  {
    tf2::Vector3 mean_translation;
    tf2::Quaternion mean_rotation;
    double position_std_m{0.0};
    double orientation_std_rad{0.0};
  };

private:
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const ResolveObjectPose::Goal> goal);

  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<GoalHandleResolveObjectPose> goal_handle);

  void handle_accepted(
    const std::shared_ptr<GoalHandleResolveObjectPose> goal_handle);

  void execute(
    const std::shared_ptr<GoalHandleResolveObjectPose> goal_handle);

  bool load_object_config(
    const std::string & object_name,
    ObjectConfig & config,
    std::string & error_msg);

  std::string resolve_marker_frame_name(
    const ResolveObjectPose::Goal & goal,
    const ObjectConfig & config) const;

  bool lookup_marker_transform(
    const std::string & target_frame,
    const std::string & marker_frame,
    tf2::Transform & target_to_marker,
    std::string & error_msg);

  bool collect_marker_samples(
    const std::shared_ptr<GoalHandleResolveObjectPose> goal_handle,
    const std::string & target_frame,
    const std::string & marker_frame,
    int required_samples,
    const rclcpp::Duration & timeout,
    std::vector<tf2::Transform> & samples,
    PoseStatistics & statistics,
    std::string & error_msg);

  PoseStatistics compute_statistics(
    const std::vector<tf2::Transform> & samples) const;

  geometry_msgs::msg::PoseStamped transform_to_pose_stamped(
    const tf2::Transform & transform,
    const std::string & frame_id,
    const rclcpp::Time & stamp) const;

  geometry_msgs::msg::TransformStamped transform_to_stamped_tf(
    const tf2::Transform & transform,
    const std::string & parent_frame,
    const std::string & child_frame,
    const rclcpp::Time & stamp) const;

  tf2::Transform transform_from_xyz_rpy(
    const std::vector<double> & xyz,
    const std::vector<double> & rpy) const;

  bool get_double_array_parameter(
    const std::string & name,
    std::vector<double> & values,
    std::string & error_msg) const;

  double duration_to_seconds(
    const builtin_interfaces::msg::Duration & duration_msg) const;

private:
  rclcpp_action::Server<ResolveObjectPose>::SharedPtr action_server_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr object_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr grasp_pose_pub_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  std::atomic_bool busy_{false};

  std::string marker_frame_prefix_;
  std::string default_target_frame_;

  double default_timeout_sec_{2.0};
  int default_required_samples_{10};
  double default_max_position_std_m_{0.004};
  double default_max_orientation_std_rad_{0.05};
};

#endif  // OBJECT_POSE_RESOLVER_ACTION_SERVER_HPP_