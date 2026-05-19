#include "object_pose_perception/object_pose_resolver_action_server.hpp"

#include <algorithm>
#include <cmath>
#include <thread>


ObjectPoseResolverActionServer::ObjectPoseResolverActionServer(
  const rclcpp::NodeOptions & options)
: Node("object_pose_resolver", options)
{
  if (!this->has_parameter("marker_frame_prefix")) {
    this->declare_parameter<std::string>("marker_frame_prefix", "marker_");
  }

  if (!this->has_parameter("default_target_frame")) {
    this->declare_parameter<std::string>("default_target_frame", "base_link");
  }

  if (!this->has_parameter("default_timeout_sec")) {
    this->declare_parameter<double>("default_timeout_sec", 2.0);
  }

  if (!this->has_parameter("default_required_samples")) {
    this->declare_parameter<int>("default_required_samples", 10);
  }

  if (!this->has_parameter("default_max_position_std_m")) {
    this->declare_parameter<double>("default_max_position_std_m", 0.004);
  }

  if (!this->has_parameter("default_max_orientation_std_rad")) {
    this->declare_parameter<double>("default_max_orientation_std_rad", 0.05);
  }

  marker_frame_prefix_ =
    this->get_parameter("marker_frame_prefix").as_string();

  default_target_frame_ =
    this->get_parameter("default_target_frame").as_string();

  default_timeout_sec_ =
    this->get_parameter("default_timeout_sec").as_double();

  default_required_samples_ =
    this->get_parameter("default_required_samples").as_int();

  default_max_position_std_m_ =
    this->get_parameter("default_max_position_std_m").as_double();

  default_max_orientation_std_rad_ =
    this->get_parameter("default_max_orientation_std_rad").as_double();

  object_pose_pub_ =
    this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "~/object_pose", rclcpp::QoS(1).reliable());

  grasp_pose_pub_ =
    this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "~/grasp_pose", rclcpp::QoS(1).reliable());

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

  action_server_ = rclcpp_action::create_server<ResolveObjectPose>(
    this,
    "resolve_object_pose",
    std::bind(
      &ObjectPoseResolverActionServer::handle_goal,
      this,
      std::placeholders::_1,
      std::placeholders::_2),

    std::bind(
      &ObjectPoseResolverActionServer::handle_cancel,
      this,
      std::placeholders::_1),

    std::bind(
      &ObjectPoseResolverActionServer::handle_accepted,
      this,
      std::placeholders::_1)
    );

  RCLCPP_INFO(this->get_logger(), "Object pose resolver action server started.");
}

rclcpp_action::GoalResponse ObjectPoseResolverActionServer::handle_goal(
  const rclcpp_action::GoalUUID & uuid,
  std::shared_ptr<const ResolveObjectPose::Goal> goal)
{
  (void)uuid;

  if (busy_.load()) {
    RCLCPP_WARN(
      this->get_logger(),
      "Rejecting goal for object '%s': resolver is already processing another request.",
      goal->object_name.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (goal->object_name.empty()) {
    RCLCPP_WARN(this->get_logger(), "Rejecting goal: object_name is empty.");
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (goal->marker_frame.empty() && goal->marker_id < 0) {
    RCLCPP_WARN(
      this->get_logger(),
      "Goal has no marker_frame and marker_id < 0. Will try YAML marker_frame for object '%s'.",
      goal->object_name.c_str());
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Accepted localization request for object '%s'.",
    goal->object_name.c_str());

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse ObjectPoseResolverActionServer::handle_cancel(
  const std::shared_ptr<GoalHandleResolveObjectPose> goal_handle)
{
  (void)goal_handle;
  RCLCPP_WARN(this->get_logger(), "Cancel request received.");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void ObjectPoseResolverActionServer::handle_accepted(
  const std::shared_ptr<GoalHandleResolveObjectPose> goal_handle)
{
  busy_.store(true);

  std::thread{
    std::bind(
      &ObjectPoseResolverActionServer::execute,
      this,
      std::placeholders::_1),
    goal_handle}.detach();
}

void ObjectPoseResolverActionServer::execute(
  const std::shared_ptr<GoalHandleResolveObjectPose> goal_handle)
{
  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<ResolveObjectPose::Result>();

  auto finish_with_failure =
    [&](const std::string & message)
    {
      result->success = false;
      result->message = message;

      if (goal_handle->is_canceling()) {
        goal_handle->canceled(result);
      } else {
        goal_handle->abort(result);
      }

      busy_.store(false);
      RCLCPP_ERROR(this->get_logger(), "%s", message.c_str());
    };

  ObjectConfig config;
  std::string error_msg;

  if (!load_object_config(goal->object_name, config, error_msg)) {
    finish_with_failure(error_msg);
    return;
  }

  const std::string marker_frame = resolve_marker_frame_name(*goal, config);

  if (marker_frame.empty()) {
    finish_with_failure(
      "Could not resolve marker frame name for object '" + goal->object_name + "'.");
    return;
  }

  std::string target_frame = goal->target_frame;
  if (target_frame.empty()) {
    target_frame = default_target_frame_;
  }

  int required_samples = goal->required_samples;
  if (required_samples <= 0) {
    required_samples = default_required_samples_;
  }

  double max_position_std_m = goal->max_position_std_m;
  if (max_position_std_m <= 0.0) {
    max_position_std_m = default_max_position_std_m_;
  }

  double max_orientation_std_rad = goal->max_orientation_std_rad;
  if (max_orientation_std_rad <= 0.0) {
    max_orientation_std_rad = default_max_orientation_std_rad_;
  }

  double timeout_sec = duration_to_seconds(goal->timeout);
  if (timeout_sec <= 0.0) {
    timeout_sec = default_timeout_sec_;
  }

  auto feedback = std::make_shared<ResolveObjectPose::Feedback>();
  feedback->state = "collecting_marker_samples";
  feedback->samples_collected = 0;
  feedback->marker_visible = false;
  feedback->position_std_m = 0.0;
  feedback->orientation_std_rad = 0.0;
  goal_handle->publish_feedback(feedback);

  std::vector<tf2::Transform> samples;
  PoseStatistics statistics;

  const rclcpp::Duration timeout =
    rclcpp::Duration::from_seconds(timeout_sec);

  if (!collect_marker_samples(
      goal_handle,
      target_frame,
      marker_frame,
      required_samples,
      timeout,
      samples,
      statistics,
      error_msg))
  {
    finish_with_failure(error_msg);
    return;
  }

  if (goal_handle->is_canceling()) {
    result->success = false;
    result->message = "Localization canceled.";
    goal_handle->canceled(result);
    busy_.store(false);
    return;
  }

  if (statistics.position_std_m > max_position_std_m) {
    finish_with_failure(
      "Marker pose is not stable enough. Position std = " +
      std::to_string(statistics.position_std_m) +
      " m, allowed = " +
      std::to_string(max_position_std_m) +
      " m.");
    return;
  }

  if (statistics.orientation_std_rad > max_orientation_std_rad) {
    finish_with_failure(
      "Marker pose is not stable enough. Orientation std = " +
      std::to_string(statistics.orientation_std_rad) +
      " rad, allowed = " +
      std::to_string(max_orientation_std_rad) +
      " rad.");
    return;
  }

  const tf2::Transform target_to_marker(
    statistics.mean_rotation,
    statistics.mean_translation);

  const tf2::Transform target_to_object =
    target_to_marker * config.marker_to_object;

  const tf2::Transform target_to_grasp =
    target_to_marker * config.marker_to_grasp;

  const rclcpp::Time stamp = this->now();

  auto object_pose =
    transform_to_pose_stamped(target_to_object, target_frame, stamp);

  auto grasp_pose =
    transform_to_pose_stamped(target_to_grasp, target_frame, stamp);

  object_pose_pub_->publish(object_pose);
  grasp_pose_pub_->publish(grasp_pose);

  if (goal->publish_debug_tf) {
    const auto object_tf =
      transform_to_stamped_tf(
        target_to_object,
        target_frame,
        goal->object_name + "_object",
        stamp);

    const auto grasp_tf =
      transform_to_stamped_tf(
        target_to_grasp,
        target_frame,
        goal->object_name + "_grasp",
        stamp);

    tf_broadcaster_->sendTransform(object_tf);
    tf_broadcaster_->sendTransform(grasp_tf);
  }

  result->success = true;
  result->message =
    "Successfully resolved pose for object '" + goal->object_name +
    "' using marker frame '" + marker_frame + "'.";

  result->object_pose = object_pose;
  result->grasp_pose = grasp_pose;

  goal_handle->succeed(result);

  busy_.store(false);

  RCLCPP_INFO(
    this->get_logger(),
    "Resolved object '%s'. Position std: %.6f m, orientation std: %.6f rad.",
    goal->object_name.c_str(),
    statistics.position_std_m,
    statistics.orientation_std_rad);
}

bool ObjectPoseResolverActionServer::load_object_config(
  const std::string & object_name,
  ObjectConfig & config,
  std::string & error_msg)
{
  config.object_name = object_name;

  const std::string base_key = "objects." + object_name;

  const std::string marker_frame_key =
    base_key + ".marker_frame";

  if (!this->has_parameter(marker_frame_key)) {
    this->declare_parameter<std::string>(marker_frame_key, "");
  }

  config.configured_marker_frame =
    this->get_parameter(marker_frame_key).as_string();

  std::vector<double> marker_to_object_xyz;
  std::vector<double> marker_to_object_rpy;
  std::vector<double> marker_to_grasp_xyz;
  std::vector<double> marker_to_grasp_rpy;

  if (!get_double_array_parameter(
      base_key + ".marker_to_object.translation",
      marker_to_object_xyz,
      error_msg))
  {
    return false;
  }

  if (!get_double_array_parameter(
      base_key + ".marker_to_object.rotation_rpy",
      marker_to_object_rpy,
      error_msg))
  {
    return false;
  }

  if (!get_double_array_parameter(
      base_key + ".marker_to_grasp.translation",
      marker_to_grasp_xyz,
      error_msg))
  {
    return false;
  }

  if (!get_double_array_parameter(
      base_key + ".marker_to_grasp.rotation_rpy",
      marker_to_grasp_rpy,
      error_msg))
  {
    return false;
  }

  config.marker_to_object =
    transform_from_xyz_rpy(marker_to_object_xyz, marker_to_object_rpy);

  config.marker_to_grasp =
    transform_from_xyz_rpy(marker_to_grasp_xyz, marker_to_grasp_rpy);

  return true;
}

std::string ObjectPoseResolverActionServer::resolve_marker_frame_name(
  const ResolveObjectPose::Goal & goal,
  const ObjectConfig & config) const
{
  if (!goal.marker_frame.empty()) {
    return goal.marker_frame;
  }

  if (goal.marker_id >= 0) {
    return marker_frame_prefix_ + std::to_string(goal.marker_id);
  }

  return config.configured_marker_frame;
}

bool ObjectPoseResolverActionServer::lookup_marker_transform(
  const std::string & target_frame,
  const std::string & marker_frame,
  tf2::Transform & target_to_marker,
  std::string & error_msg)
{
  try {
    const auto tf_msg =
      tf_buffer_->lookupTransform(
        target_frame,
        marker_frame,
        tf2::TimePointZero,
        tf2::durationFromSec(0.05));

    tf2::fromMsg(tf_msg.transform, target_to_marker);
    return true;
  } catch (const tf2::TransformException & ex) {
    error_msg =
      "TF lookup failed from '" + target_frame +
      "' to '" + marker_frame + "': " + ex.what();
    return false;
  }
}

bool ObjectPoseResolverActionServer::collect_marker_samples(
  const std::shared_ptr<GoalHandleResolveObjectPose> goal_handle,
  const std::string & target_frame,
  const std::string & marker_frame,
  int required_samples,
  const rclcpp::Duration & timeout,
  std::vector<tf2::Transform> & samples,
  PoseStatistics & statistics,
  std::string & error_msg)
{
  const auto start_time = this->now();
  rclcpp::Rate rate(30.0);

  samples.clear();
  samples.reserve(static_cast<std::size_t>(required_samples));

  while (rclcpp::ok()) {
    if (goal_handle->is_canceling()) {
      error_msg = "Localization canceled.";
      return false;
    }

    const auto elapsed = this->now() - start_time;
    if (elapsed > timeout) {
      error_msg =
        "Timeout while waiting for stable marker TF. Collected " +
        std::to_string(samples.size()) +
        " / " +
        std::to_string(required_samples) +
        " samples.";
      return false;
    }

    tf2::Transform target_to_marker;
    std::string lookup_error;

    const bool ok =
      lookup_marker_transform(
        target_frame,
        marker_frame,
        target_to_marker,
        lookup_error);

    auto feedback = std::make_shared<ResolveObjectPose::Feedback>();
    feedback->state = "collecting_marker_samples";
    feedback->marker_visible = ok;
    feedback->samples_collected = static_cast<int>(samples.size());
    feedback->position_std_m = 0.0;
    feedback->orientation_std_rad = 0.0;

    if (ok) {
      samples.push_back(target_to_marker);

      const auto current_stats = compute_statistics(samples);

      feedback->samples_collected = static_cast<int>(samples.size());
      feedback->position_std_m = current_stats.position_std_m;
      feedback->orientation_std_rad = current_stats.orientation_std_rad;

      goal_handle->publish_feedback(feedback);

      if (static_cast<int>(samples.size()) >= required_samples) {
        statistics = compute_statistics(samples);
        return true;
      }
    } else {
      goal_handle->publish_feedback(feedback);
    }

    rate.sleep();
  }

  error_msg = "ROS shutdown while collecting marker samples.";
  return false;
}

ObjectPoseResolverActionServer::PoseStatistics
ObjectPoseResolverActionServer::compute_statistics(
  const std::vector<tf2::Transform> & samples) const
{
  PoseStatistics stats;

  if (samples.empty()) {
    return stats;
  }

  tf2::Vector3 translation_sum(0.0, 0.0, 0.0);

  for (const auto & sample : samples) {
    translation_sum += sample.getOrigin();
  }

  stats.mean_translation =
    translation_sum / static_cast<double>(samples.size());

  /*
   * Quaternion averaging, simplified:
   * Use the first quaternion as reference, flip signs if needed,
   * sum components, then normalize.
   */
  tf2::Quaternion q_sum(0.0, 0.0, 0.0, 0.0);
  const tf2::Quaternion q_ref = samples.front().getRotation();

  for (const auto & sample : samples) {
    tf2::Quaternion q = sample.getRotation();

    if (q_ref.dot(q) < 0.0) {
      q = tf2::Quaternion(-q.x(), -q.y(), -q.z(), -q.w());
    }

    q_sum = tf2::Quaternion(
      q_sum.x() + q.x(),
      q_sum.y() + q.y(),
      q_sum.z() + q.z(),
      q_sum.w() + q.w());
  }

  q_sum = tf2::Quaternion(
    q_sum.x() / static_cast<double>(samples.size()),
    q_sum.y() / static_cast<double>(samples.size()),
    q_sum.z() / static_cast<double>(samples.size()),
    q_sum.w() / static_cast<double>(samples.size()));

  q_sum.normalize();
  stats.mean_rotation = q_sum;

  double position_variance = 0.0;
  double orientation_variance = 0.0;

  for (const auto & sample : samples) {
    const auto dp = sample.getOrigin() - stats.mean_translation;
    position_variance += dp.length2();

    tf2::Quaternion q = sample.getRotation();

    if (stats.mean_rotation.dot(q) < 0.0) {
      q = tf2::Quaternion(-q.x(), -q.y(), -q.z(), -q.w());
    }

    const double dot =
      std::clamp(std::abs(stats.mean_rotation.dot(q)), 0.0, 1.0);

    const double angle_error = 2.0 * std::acos(dot);
    orientation_variance += angle_error * angle_error;
  }

  position_variance /= static_cast<double>(samples.size());
  orientation_variance /= static_cast<double>(samples.size());

  stats.position_std_m = std::sqrt(position_variance);
  stats.orientation_std_rad = std::sqrt(orientation_variance);

  return stats;
}

geometry_msgs::msg::PoseStamped
ObjectPoseResolverActionServer::transform_to_pose_stamped(
  const tf2::Transform & transform,
  const std::string & frame_id,
  const rclcpp::Time & stamp) const
{
  geometry_msgs::msg::PoseStamped pose_msg;
  pose_msg.header.stamp = stamp;
  pose_msg.header.frame_id = frame_id;

  pose_msg.pose.position.x = transform.getOrigin().x();
  pose_msg.pose.position.y = transform.getOrigin().y();
  pose_msg.pose.position.z = transform.getOrigin().z();

  pose_msg.pose.orientation = tf2::toMsg(transform.getRotation());

  return pose_msg;
}

geometry_msgs::msg::TransformStamped
ObjectPoseResolverActionServer::transform_to_stamped_tf(
  const tf2::Transform & transform,
  const std::string & parent_frame,
  const std::string & child_frame,
  const rclcpp::Time & stamp) const
{
  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp = stamp;
  tf_msg.header.frame_id = parent_frame;
  tf_msg.child_frame_id = child_frame;

  tf_msg.transform.translation.x = transform.getOrigin().x();
  tf_msg.transform.translation.y = transform.getOrigin().y();
  tf_msg.transform.translation.z = transform.getOrigin().z();

  tf_msg.transform.rotation = tf2::toMsg(transform.getRotation());

  return tf_msg;
}

tf2::Transform ObjectPoseResolverActionServer::transform_from_xyz_rpy(
  const std::vector<double> & xyz,
  const std::vector<double> & rpy) const
{
  tf2::Quaternion q;
  q.setRPY(rpy.at(0), rpy.at(1), rpy.at(2));
  q.normalize();

  tf2::Vector3 t(xyz.at(0), xyz.at(1), xyz.at(2));

  return tf2::Transform(q, t);
}

bool ObjectPoseResolverActionServer::get_double_array_parameter(
  const std::string & name,
  std::vector<double> & values,
  std::string & error_msg) const
{
  if (!this->has_parameter(name)) {
    error_msg = "Missing parameter: '" + name + "'.";
    return false;
  }

  try {
    values = this->get_parameter(name).as_double_array();
  } catch (const rclcpp::ParameterTypeException & ex) {
    error_msg =
      "Parameter '" + name + "' is not a double array: " + std::string(ex.what());
    return false;
  }

  if (values.size() != 3) {
    error_msg =
      "Parameter '" + name + "' must contain exactly 3 values.";
    return false;
  }

  return true;
}

double ObjectPoseResolverActionServer::duration_to_seconds(
  const builtin_interfaces::msg::Duration & duration_msg) const
{
  return static_cast<double>(duration_msg.sec) +
         static_cast<double>(duration_msg.nanosec) * 1e-9;
}

