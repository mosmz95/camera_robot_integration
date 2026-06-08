#include "ur5e_motion_planning/ur5e_arise_pick_tool.hpp"

#include <algorithm>
#include <cmath>
#include <future>
#include <sstream>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

#include <geometric_shapes/mesh_operations.h>
#include <geometric_shapes/shape_operations.h>
namespace ur5e_motion_planning
{

Ur5eArisePickTool::Ur5eArisePickTool(
  std::shared_ptr<moveit_interface_cpp::MoveRobotClass> robot)
: Node("ur5e_arise_pick_tool"),
  robot_(std::move(robot))
{
  resolve_pose_client_ =
    rclcpp_action::create_client<ResolveObjectPose>(
      this,
      resolve_pose_action_name_);

  gripper_client_ =
    rclcpp_action::create_client<ParallelGripperCommand>(
      this,
      gripper_action_name_);

  // custom_joint_limits_ = {
  //   {"shoulder_pan_joint",   0.28 * M_PI,  0.6 * M_PI},
  //   {"shoulder_lift_joint", -2.0 * M_PI,   2.0 * M_PI},
  //   {"elbow_joint",         -2.0 * M_PI,   2.0 * M_PI},
  //   {"wrist_1_joint",        1.0 * M_PI,   1.72 * M_PI},
  //   {"wrist_2_joint",       -0.76 * M_PI, -0.22 * M_PI},
  //   {"wrist_3_joint",       -2.0 * M_PI,   2.0 * M_PI},
  // };
  custom_joint_limits_ = {
    {"shoulder_pan_joint",   -0.155 * M_PI,  0.67 * M_PI},
    {"shoulder_lift_joint", -0.66 * M_PI,   0.07 * M_PI},
    {"elbow_joint",         -2.0 * M_PI,   2.0 * M_PI},
    {"wrist_1_joint",        1.0 * M_PI,   1.72 * M_PI},
    {"wrist_2_joint",       -0.76 * M_PI, 0.77 * M_PI},
    {"wrist_3_joint",       -2.0 * M_PI,   2.0 * M_PI},
  };

  RCLCPP_INFO(this->get_logger(), "UR5e ARISE pick tool node initialized.");

  moveit_msgs::msg::CollisionObject table_collision;
  table_collision.header.frame_id = "world";
  table_collision.id = "table_collision_box";

  shape_msgs::msg::SolidPrimitive table_box;
  table_box.type = shape_msgs::msg::SolidPrimitive::BOX;
  table_box.dimensions.resize(3);

  // length, width, height
  table_box.dimensions[shape_msgs::msg::SolidPrimitive::BOX_X] = 1.6;
  table_box.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Y] = 0.84;
  table_box.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Z] = 0.92;

  geometry_msgs::msg::Pose table_box_pose;
  table_box_pose.orientation.x = 0.0;
  table_box_pose.orientation.y = 0.0;
  table_box_pose.orientation.z = 0.7071067811865476;
  table_box_pose.orientation.w = 0.7071067811865476;

  // If table bottom is on world z=0 and height is 0.75:
  table_box_pose.position.x = -0.15;
  table_box_pose.position.y = 0.44;
  table_box_pose.position.z = -0.46-0.03;

  table_collision.primitives.push_back(table_box);
  table_collision.primitive_poses.push_back(table_box_pose);
  table_collision.operation = moveit_msgs::msg::CollisionObject::ADD;

  registerCollisionObjectTemplate(table_collision);


  activateCollisionObject("table_collision_box", table_box_pose,"world");
  // robot_->planning_scene_interface.applyCollisionObject(table_collision);

  moveit_msgs::msg::CollisionObject pcb_container_collision;
  pcb_container_collision.header.frame_id = "world";
  pcb_container_collision.id = "pcb_container_collision_box";
  shape_msgs::msg::SolidPrimitive pcb_container_box;
  pcb_container_box.type = shape_msgs::msg::SolidPrimitive::BOX;
  pcb_container_box.dimensions.resize(3);

  // length, width, height
  pcb_container_box.dimensions[shape_msgs::msg::SolidPrimitive::BOX_X] = 0.2;
  pcb_container_box.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Y] = 0.01;
  pcb_container_box.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Z] = 0.1;

  geometry_msgs::msg::Pose pcb_container_box_pose;
  pcb_container_box_pose.orientation.x = 0.0;
  pcb_container_box_pose.orientation.y = 0.0;
  pcb_container_box_pose.orientation.z = 0.0;
  pcb_container_box_pose.orientation.w = 1.0;

  // If table bottom is on world z=0 and height is 0.75: 0.6267 0.3753 -0.2829
  pcb_container_box_pose.position.x = 0.6267;
  pcb_container_box_pose.position.y = 0.3753;
  pcb_container_box_pose.position.z = -0.2829+0.05; // the center of the box is 5cm above the bottom of the box, which is the height of the plate below the robot

  pcb_container_collision.primitives.push_back(pcb_container_box);
  pcb_container_collision.primitive_poses.push_back(pcb_container_box_pose);
  pcb_container_collision.operation = moveit_msgs::msg::CollisionObject::ADD;

  geometry_msgs::msg::PoseStamped aruco_pose;
  aruco_pose.header.frame_id = "world";

  aruco_pose.pose.position.x = 0.6267;
  aruco_pose.pose.position.y = 0.3753;
  aruco_pose.pose.position.z = -0.2829;

  aruco_pose.pose.orientation.x = 0.0;
  aruco_pose.pose.orientation.y = 0.0;
  aruco_pose.pose.orientation.z = 0.0;
  aruco_pose.pose.orientation.w = 1.0;
  // registerArucoHollowBoxCollisionObjects(
  //           aruco_pose, // use the last resolved pose for the box
  //           0.21, // outer_length
  //           0.14, // outer_width
  //           0.007, // wall_thickness
  //           0.08, // wall_height_z
  //           0.09/2.0); // bottom_to_center_z_offset
  // registerArucoHollowBoxCollisionObjects(
  //     aruco_pose,
  //     0.14, // outer_length_x
  //     0.21,
  //     0.007, // wall_thickness
  //     0.08, // wall_height_z
  //     0.09); // bottom_to_center_z_offset

  // registerCollisionObjectTemplate(pcb_container_collision);

  // activateCollisionObject("pcb_container_collision_box", pcb_container_box_pose,"world");
}

bool Ur5eArisePickTool::pickObject(
  const std::string & object_name,
  int32_t marker_id,
  const std::string & marker_frame,
  const std::string & target_frame)
{
  /*
   * Important:
   * This class assumes the robot has already been moved to a scan/observation
   * configuration where the marker is visible.
   *
   * The scan motion should be done by the higher-level task executive before
   * calling pickObject(), or you can add a moveToScanPose(...) step here later.
   */

  const auto resolved_grasp_pose =
    resolveObjectPose(object_name, marker_id, marker_frame, target_frame);

  if (!resolved_grasp_pose.has_value()) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Failed to resolve pose for object '%s'.",
      object_name.c_str());
    return false;
  }

  geometry_msgs::msg::Pose target_pose =
    makeToolTargetPoseFromGraspPose(resolved_grasp_pose.value());

  RCLCPP_INFO(
    this->get_logger(),
    "Resolved grasp pose. Target tool pose: pos=[%.4f %.4f %.4f], quat=[%.6f %.6f %.6f %.6f]",
    target_pose.position.x,
    target_pose.position.y,
    target_pose.position.z,
    target_pose.orientation.x,
    target_pose.orientation.y,
    target_pose.orientation.z,
    target_pose.orientation.w);
  


    //here we consider the length of the gripper+bracket thickness - the thickness of plate below the robot 18.5 - 2.5=16
  RCLCPP_INFO(this->get_logger(),
    "Resolved target pose z=%.4f is for the length of gripper",
    target_pose.position.z);
  target_pose.position.z +=0.14;
  
  std::vector<double> ik_joints;
  if (!solveIkToJointTarget(target_pose, target_ee_link_, ik_joints)) {
    RCLCPP_ERROR(this->get_logger(), "IK failed for object '%s'.", object_name.c_str());
    return false;
  }

  auto state = robot_->move_group.getCurrentState(1.0);
  if (!state) {
    RCLCPP_ERROR(this->get_logger(), "Failed to get current RobotState from MoveGroup.");
    return false;
  }

  const moveit::core::JointModelGroup * jmg =
    state->getJointModelGroup(robot_->PLANNING_GROUP);

  if (!jmg) {
    RCLCPP_ERROR(
      this->get_logger(),
      "JointModelGroup '%s' not found.",
      robot_->PLANNING_GROUP.c_str());
    return false;
  }

  if (!checkCustomJointLimits(jmg, ik_joints)) {
    RCLCPP_ERROR(this->get_logger(), "IK solution violates custom joint limits.");
    return false;
  }

  if (!openGripper()) {
    RCLCPP_WARN(this->get_logger(), "Failed to open gripper before approach.");
    return false;
  }

  if (!planAndExecuteJointTarget(jmg, ik_joints)) {
    RCLCPP_ERROR(this->get_logger(), "Planning/execution failed.");
    return false;
  }

  if (!closeGripper()) {
    RCLCPP_ERROR(this->get_logger(), "Failed to close gripper.");
    return false;
  }

  RCLCPP_INFO(this->get_logger(), "Pick motion for object '%s' finished.", object_name.c_str());
  return true;
}
bool Ur5eArisePickTool::approachObject(
  const std::string & object_name,
  int32_t marker_id,
  const std::string & marker_frame,
  const std::string & target_frame)
{
  /*
   * Important:
   * This class assumes the robot has already been moved to a scan/observation
   * configuration where the marker is visible.
   *
   * The scan motion should be done by the higher-level task, it tries to go above the object which is suppose to pick
   */

  const auto resolved_grasp_pose =
    resolveObjectPose(object_name, marker_id, marker_frame, target_frame);

  if (!resolved_grasp_pose.has_value()) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Failed to resolve pose for object '%s'.",
      object_name.c_str());
    return false;
  }

  geometry_msgs::msg::Pose target_pose =
    makeToolTargetPoseFromGraspPose(resolved_grasp_pose.value());

  RCLCPP_INFO(
    this->get_logger(),
    "Resolved grasp pose. Target tool pose: pos=[%.4f %.4f %.4f], quat=[%.6f %.6f %.6f %.6f]",
    target_pose.position.x,
    target_pose.position.y,
    target_pose.position.z,
    target_pose.orientation.x,
    target_pose.orientation.y,
    target_pose.orientation.z,
    target_pose.orientation.w);
  


    //here we consider the length of the gripper+bracket thickness - the thickness of plate below the robot 18.5 - 2.5=16
  RCLCPP_INFO(this->get_logger(),
    "Resolved target pose z=%.4f is for the length of gripper",
    target_pose.position.z);
  target_pose.position.z +=0.14+0.10; // first we approach to the grasp pose with an offset of 10cm above the grasp pose, then we will move down to the grasp pose in the pickObject() function
  
  std::vector<double> ik_joints;
  if (!solveIkToJointTarget(target_pose, target_ee_link_, ik_joints)) {
    RCLCPP_ERROR(this->get_logger(), "IK failed for object '%s'.", object_name.c_str());
    return false;
  }

  auto state = robot_->move_group.getCurrentState(1.0);
  if (!state) {
    RCLCPP_ERROR(this->get_logger(), "Failed to get current RobotState from MoveGroup.");
    return false;
  }

  const moveit::core::JointModelGroup * jmg =
    state->getJointModelGroup(robot_->PLANNING_GROUP);

  if (!jmg) {
    RCLCPP_ERROR(
      this->get_logger(),
      "JointModelGroup '%s' not found.",
      robot_->PLANNING_GROUP.c_str());
    return false;
  }

  if (!checkCustomJointLimits(jmg, ik_joints)) {
    RCLCPP_ERROR(this->get_logger(), "IK solution violates custom joint limits.");
    return false;
  }
  
  if (!openGripper()) {
    RCLCPP_WARN(this->get_logger(), "Failed to open gripper before approach.");
    return false;
  }

  if (!planAndExecuteJointTarget(jmg, ik_joints)) {
    RCLCPP_ERROR(this->get_logger(), "Planning/execution failed.");
    return false;
  }

  

  RCLCPP_INFO(this->get_logger(), "Approaching for object '%s' finished.", object_name.c_str());
  return true;
}


std::optional<geometry_msgs::msg::PoseStamped>
Ur5eArisePickTool::resolveObjectPose(
  const std::string & object_name,
  int32_t marker_id,
  const std::string & marker_frame,
  const std::string & target_frame)
{
  if (!resolve_pose_client_->wait_for_action_server(std::chrono::seconds(3))) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Resolve object pose action server '%s' is not available.",
      resolve_pose_action_name_.c_str());
    return std::nullopt;
  }

  ResolveObjectPose::Goal goal;
  goal.object_name = object_name;
  goal.marker_id = marker_id;
  goal.marker_frame = marker_frame;
  goal.target_frame = target_frame;
  goal.publish_debug_tf = true;
  goal.timeout.sec = static_cast<int32_t>(default_resolver_timeout_sec_);
  goal.timeout.nanosec =
    static_cast<uint32_t>(
      (default_resolver_timeout_sec_ - std::floor(default_resolver_timeout_sec_)) * 1e9);
  goal.required_samples = default_required_samples_;
  goal.max_position_std_m = default_max_position_std_m_;
  goal.max_orientation_std_rad = default_max_orientation_std_rad_;

  auto send_goal_options =
    rclcpp_action::Client<ResolveObjectPose>::SendGoalOptions();

  send_goal_options.feedback_callback =
    [this](
      ResolveObjectPoseGoalHandle::SharedPtr,
      const std::shared_ptr<const ResolveObjectPose::Feedback> feedback)
    {
      RCLCPP_INFO(
        this->get_logger(),
        "Resolver feedback: state='%s', samples=%d, visible=%s, pos_std=%.6f, ori_std=%.6f",
        feedback->state.c_str(),
        feedback->samples_collected,
        feedback->marker_visible ? "true" : "false",
        feedback->position_std_m,
        feedback->orientation_std_rad);
    };

  auto goal_handle_future =
    resolve_pose_client_->async_send_goal(goal, send_goal_options);

  if (goal_handle_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
    RCLCPP_ERROR(this->get_logger(), "Timeout while sending resolve-object-pose goal.");
    return std::nullopt;
  }


  auto goal_handle = goal_handle_future.get();
  if (!goal_handle) {
    RCLCPP_ERROR(this->get_logger(), "Resolve-object-pose goal was rejected.");
    return std::nullopt;
  }

  auto result_future = resolve_pose_client_->async_get_result(goal_handle);

  if (result_future.wait_for(std::chrono::seconds(10)) != std::future_status::ready) {
    RCLCPP_ERROR(this->get_logger(), "Timeout while waiting for resolve-object-pose result.");
    return std::nullopt;
  }
  const auto wrapped_result = result_future.get();

  if (wrapped_result.code != rclcpp_action::ResultCode::SUCCEEDED) {
    RCLCPP_ERROR(this->get_logger(), "Resolve-object-pose action did not succeed.");
    return std::nullopt;
  }

  const auto result = wrapped_result.result;

  if (!result->success) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Resolve-object-pose failed: %s",
      result->message.c_str());
    return std::nullopt;
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Resolve-object-pose succeeded: %s",
    result->message.c_str());
  
  last_resolved_object_pose_ = result->object_pose;
  return result->grasp_pose;
}

geometry_msgs::msg::Pose
Ur5eArisePickTool::makeToolTargetPoseFromGraspPose(
  const geometry_msgs::msg::PoseStamped & grasp_pose) const
{
  /*
   * This follows the same logic as your previous code:
   *
   * q_world_tool0 = q_world_grasp * q_grasp_tool
   *
   * Here, I assume the returned grasp_pose orientation is equivalent to the
   * marker/object grasp orientation, and the desired tool0 orientation is a
   * 180-degree rotation around the local x-axis of the grasp frame.
   *
   * You must adjust q_grasp_tool if your gripper frame convention differs.
   */

  tf2::Quaternion q_grasp_tool;
  tf2::Vector3 axis(1.0, 0.0, 0.0);
  q_grasp_tool.setRotation(axis, M_PI);
  q_grasp_tool.normalize();

  tf2::Quaternion q_world_grasp;
  tf2::fromMsg(grasp_pose.pose.orientation, q_world_grasp);
  q_world_grasp.normalize();

  tf2::Quaternion q_world_tool0 = q_world_grasp * q_grasp_tool;
  q_world_tool0.normalize();

  geometry_msgs::msg::Pose target_pose;
  target_pose.orientation = tf2::toMsg(q_world_tool0);

  /*
   * For a real pick, you usually do NOT want exactly the grasp pose position
   * as tool0 unless marker_to_grasp was calibrated to tool0.
   *
   * Here I assume the resolver's grasp_pose is already the desired tool0 pose.
   * If it is the object grasp frame, add an extra grasp_to_tool0 offset.
   */
  target_pose.position = grasp_pose.pose.position;

  return target_pose;
}

bool Ur5eArisePickTool::solveIkToJointTarget(
  const geometry_msgs::msg::Pose & target_pose,
  const std::string & target_ee_link,
  std::vector<double> & ik_joints)
{
  auto state = robot_->move_group.getCurrentState(1.0);
  if (!state) {
    RCLCPP_ERROR(this->get_logger(), "Failed to get current RobotState from MoveGroup.");
    return false;
  }

  const moveit::core::JointModelGroup * jmg =
    state->getJointModelGroup(robot_->PLANNING_GROUP);

  if (!jmg) {
    RCLCPP_ERROR(
      this->get_logger(),
      "JointModelGroup '%s' not found.",
      robot_->PLANNING_GROUP.c_str());
    return false;
  }

  bool ik_ok = false;

  const int attempts = 30;
  const double per_attempt_timeout = 0.02;

  for (int i = 0; i < attempts && !ik_ok; ++i) {
    ik_ok = state->setFromIK(
      jmg,
      target_pose,
      target_ee_link,
      per_attempt_timeout);

    if (ik_ok) {
      state->copyJointGroupPositions(jmg, ik_joints);
    }
  }

  if (!ik_ok) {
    RCLCPP_WARN(this->get_logger(), "IK result: FAILED.");
    return false;
  }

  std::ostringstream oss;
  for (double v : ik_joints) {
    oss << v << " ";
  }

  RCLCPP_INFO(this->get_logger(), "IK result: OK");
  RCLCPP_INFO(this->get_logger(), "IK joints: %s", oss.str().c_str());

  const Eigen::Isometry3d & T = state->getGlobalLinkTransform(target_ee_link);

  RCLCPP_INFO(
    this->get_logger(),
    "IK FK(%s) = [%.4f %.4f %.4f]",
    target_ee_link.c_str(),
    T.translation().x(),
    T.translation().y(),
    T.translation().z());

  return true;
}

bool Ur5eArisePickTool::checkCustomJointLimits(
  const moveit::core::JointModelGroup * jmg,
  const std::vector<double> & joint_values) const
{
  const std::vector<std::string> & joint_names = jmg->getVariableNames();

  for (size_t i = 0; i < joint_names.size() && i < joint_values.size(); ++i) {
    const auto * limit = findCustomLimit(joint_names[i]);
    if (!limit) {
      continue;
    }

    const double value = joint_values[i];

    if (value < limit->min || value > limit->max) {
      RCLCPP_WARN(
        this->get_logger(),
        "Rejecting IK: joint '%s' = %.6f outside [%.6f, %.6f].",
        joint_names[i].c_str(),
        value,
        limit->min,
        limit->max);
      return false;
    }
  }

  return true;
}

bool Ur5eArisePickTool::planAndExecuteJointTarget(
  const moveit::core::JointModelGroup * jmg,
  const std::vector<double> & ik_joints)
{
  (void)jmg;  // currently unused, but may be useful for more complex planning logic later
  robot_->move_group.clearPoseTargets();
  robot_->move_group.clearPathConstraints();
  robot_->move_group.setStartStateToCurrentState();

  const bool within_bounds = robot_->move_group.setJointValueTarget(ik_joints);
  if (!within_bounds) {
    RCLCPP_WARN(
      this->get_logger(),
      "Joint target reported out-of-bounds according to URDF limits.");
  }

  robot_->move_group.setPlanningTime(5.0);

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  const auto error_code = robot_->move_group.plan(plan);

  RCLCPP_INFO(this->get_logger(), "plan() error code: %d", error_code.val);

  const bool planning_success =
    (error_code == moveit::core::MoveItErrorCode::SUCCESS);

  if (!planning_success) {
    RCLCPP_ERROR(this->get_logger(), "Joint-space plan to IK goal failed.");
    return false;
  }

  if (!trajectoryRespectsCustomLimits(plan.trajectory.joint_trajectory)) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Planned trajectory violates custom joint limits.");
    return false;
  }

  const auto execute_code = robot_->move_group.execute(plan);

  if (execute_code != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(this->get_logger(), "Trajectory execution failed.");
    return false;
  }

  robot_->move_group.clearPathConstraints();
  robot_->move_group.clearPoseTargets();

  return true;
}

bool Ur5eArisePickTool::trajectoryRespectsCustomLimits(
  const trajectory_msgs::msg::JointTrajectory & trajectory) const
{
  for (const auto & point : trajectory.points) {
    for (size_t j = 0; j < trajectory.joint_names.size() &&
                       j < point.positions.size(); ++j)
    {
      const auto * limit = findCustomLimit(trajectory.joint_names[j]);
      if (!limit) {
        continue;
      }

      const double value = point.positions[j];

      if (value < limit->min || value > limit->max) {
        RCLCPP_WARN(
          this->get_logger(),
          "Trajectory violates custom limit: joint '%s' = %.6f outside [%.6f, %.6f].",
          trajectory.joint_names[j].c_str(),
          value,
          limit->min,
          limit->max);
        return false;
      }
    }
  }

  return true;
}

bool Ur5eArisePickTool::openGripper()
{
  return commandGripper(
    gripper_open_position_,
    gripper_velocity_,
    gripper_effort_);
}

bool Ur5eArisePickTool::closeGripper()
{
  return commandGripper(
    gripper_closed_position_,
    gripper_velocity_,
    gripper_effort_);
}

bool Ur5eArisePickTool::commandGripper(
  double position,
  double velocity,
  double effort)
{
  if (!gripper_client_->wait_for_action_server(std::chrono::seconds(3))) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Gripper action server '%s' is not available.",
      gripper_action_name_.c_str());
    return false;
  }

  ParallelGripperCommand::Goal goal;
  goal.command.name.push_back(gripper_joint_name_);
  goal.command.position.push_back(position);
  goal.command.velocity.push_back(velocity);
  goal.command.effort.push_back(effort);

  auto send_goal_options =
    rclcpp_action::Client<ParallelGripperCommand>::SendGoalOptions();

  auto goal_handle_future =
    gripper_client_->async_send_goal(goal, send_goal_options);

  if (goal_handle_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
    RCLCPP_ERROR(this->get_logger(), "Timeout while sending gripper goal.");
    return false;
  }

  auto goal_handle = goal_handle_future.get();

  if (!goal_handle) {
    RCLCPP_ERROR(this->get_logger(), "Gripper goal was rejected.");
    return false;
  }

  auto result_future = gripper_client_->async_get_result(goal_handle);

  if (result_future.wait_for(std::chrono::seconds(10)) != std::future_status::ready) {
    RCLCPP_ERROR(this->get_logger(), "Timeout while waiting for gripper result.");
    return false;
  }


  const auto wrapped_result = result_future.get();

  if (wrapped_result.code != rclcpp_action::ResultCode::SUCCEEDED) {
    RCLCPP_ERROR(this->get_logger(), "Gripper action did not succeed.");
    return false;
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Gripper command succeeded. position=%.4f velocity=%.4f effort=%.4f",
    position,
    velocity,
    effort);

  return true;
}

const Ur5eArisePickTool::JointLimit *
Ur5eArisePickTool::findCustomLimit(const std::string & joint_name) const
{
  for (const auto & limit : custom_joint_limits_) {
    if (limit.name == joint_name) {
      return &limit;
    }
  }

  return nullptr;
}

// Collision object management functions
//register objects in the pool of objects.
void Ur5eArisePickTool::registerCollisionObjectTemplate(
  const moveit_msgs::msg::CollisionObject & object)
{
  if (object.id.empty()) {
    RCLCPP_ERROR(this->get_logger(), "Cannot register collision object with empty id.");
    return;
  }

  collision_object_pool_[object.id] = object;

  RCLCPP_INFO(
    this->get_logger(),
    "Registered collision object template '%s' in pool.",
    object.id.c_str());
}

//activate the object in the planning scene with a specific pose,
bool Ur5eArisePickTool::activateCollisionObject(
  const std::string & object_id,
  const geometry_msgs::msg::Pose & pose,
  const std::string & frame_id)
{
  const auto it = collision_object_pool_.find(object_id);

  if (it == collision_object_pool_.end()) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Collision object '%s' was not found in pool.",
      object_id.c_str());
    return false;
  }

  moveit_msgs::msg::CollisionObject object = it->second;

  object.header.frame_id = frame_id;
  object.operation = moveit_msgs::msg::CollisionObject::ADD;

  if (object.primitive_poses.empty()) {
    object.primitive_poses.resize(1);
  }

  object.primitive_poses[0] = pose;

  auto active_it = std::find_if(
    active_collision_objects_.begin(),
    active_collision_objects_.end(),
    [&object_id](const moveit_msgs::msg::CollisionObject & active_object)
    {
      return active_object.id == object_id;
    });

  if (active_it != active_collision_objects_.end()) {
    *active_it = object;
  } else {
    active_collision_objects_.push_back(object);
  }

  const bool success =
    robot_->planning_scene_interface.applyCollisionObject(object);

  if (!success) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Failed to apply collision object '%s' to planning scene.",
      object_id.c_str());
    return false;
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Activated collision object '%s' in planning scene.",
    object_id.c_str());

  return true;
}


//deactivate/remove the object from the planning scene
bool Ur5eArisePickTool::deactivateCollisionObject(
  const std::string & object_id)
{
  active_collision_objects_.erase(
    std::remove_if(
      active_collision_objects_.begin(),
      active_collision_objects_.end(),
      [&object_id](const moveit_msgs::msg::CollisionObject & object)
      {
        return object.id == object_id;
      }),
    active_collision_objects_.end());

  std::vector<std::string> object_ids;
  object_ids.push_back(object_id);

  robot_->planning_scene_interface.removeCollisionObjects(object_ids);

  RCLCPP_INFO(
    this->get_logger(),
    "Removed world collision object '%s' from planning scene.",
    object_id.c_str());

  return true;
}

//attach the object to the robot (after picking)
bool Ur5eArisePickTool::attachCollisionObjectToRobot(
  const std::string & object_id,
  const std::string & link_name,
  const std::vector<std::string> & touch_links)
{
  const auto it = collision_object_pool_.find(object_id);

  if (it == collision_object_pool_.end()) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Cannot attach object '%s': not found in collision object pool.",
      object_id.c_str());
    return false;
  }

  moveit_msgs::msg::AttachedCollisionObject attached_object;

  attached_object.link_name = link_name;
  attached_object.object = it->second;
  attached_object.object.operation = moveit_msgs::msg::CollisionObject::ADD;

  /*
   * These links are allowed to touch the attached object.
   * Usually this includes gripper fingers, tool flange, suction cup, etc.
   */
  attached_object.touch_links = touch_links;

  /*
   * Remove the object from the world first.
   * Otherwise MoveIt may see duplicate geometry:
   * one in the world and one attached to the robot.
   */
  deactivateCollisionObject(object_id);

  const bool success =
    robot_->planning_scene_interface.applyAttachedCollisionObject(attached_object);

  if (!success) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Failed to attach collision object '%s' to link '%s'.",
      object_id.c_str(),
      link_name.c_str());
    return false;
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Attached collision object '%s' to robot link '%s'.",
    object_id.c_str(),
    link_name.c_str());

  return true;
}


//detach the object from the robot and return it to the world
bool Ur5eArisePickTool::detachCollisionObjectFromRobot(
  const std::string & object_id,
  const std::string & world_frame_id)
{
  moveit_msgs::msg::AttachedCollisionObject detach_object;
  detach_object.object.id = object_id;
  detach_object.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;

  const bool detach_success =
    robot_->planning_scene_interface.applyAttachedCollisionObject(detach_object);

  if (!detach_success) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Failed to detach collision object '%s'.",
      object_id.c_str());
    return false;
  }

  const auto it = collision_object_pool_.find(object_id);

  if (it == collision_object_pool_.end()) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Detached object '%s', but no template exists in pool to return it to world.",
      object_id.c_str());
    return false;
  }

  moveit_msgs::msg::CollisionObject world_object = it->second;
  world_object.header.frame_id = world_frame_id;
  world_object.operation = moveit_msgs::msg::CollisionObject::ADD;

  const bool world_success =
    robot_->planning_scene_interface.applyCollisionObject(world_object);

  if (!world_success) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Detached object '%s', but failed to re-add it to world.",
      object_id.c_str());
    return false;
  }

  active_collision_objects_.push_back(world_object);

  RCLCPP_INFO(
    this->get_logger(),
    "Detached object '%s' and returned it to world frame '%s'.",
    object_id.c_str(),
    world_frame_id.c_str());

  return true;
}

std::vector<moveit_msgs::msg::CollisionObject>
Ur5eArisePickTool::makeArucoHollowBoxCollisionObjects(
  const geometry_msgs::msg::PoseStamped & box_center_pose,
  const double outer_length,
  const double outer_width,
  const double wall_thickness,
  const double wall_height_z) const
{
  std::vector<moveit_msgs::msg::CollisionObject> walls;
  walls.reserve(4);

  if (outer_length <= 0.0 ||
      outer_width <= 0.0 ||
      wall_thickness <= 0.0 ||
      wall_height_z <= 0.0)
  {
    RCLCPP_ERROR(
      this->get_logger(),
      "Invalid hollow box dimensions. length=%.4f width=%.4f thickness=%.4f height=%.4f",
      outer_length,
      outer_width,
      wall_thickness,
      wall_height_z);
    return walls;
  }

  if (wall_thickness >= outer_length || wall_thickness >= outer_width) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Invalid hollow box: wall thickness %.4f is too large for outer size [%.4f, %.4f].",
      wall_thickness,
      outer_length,
      outer_width);
    return walls;
  }

  /*
   * T_frame_aruco:
   * Transform from aruco local frame to the pose frame, e.g. world.
   */
  tf2::Transform T_frame_aruco;
  tf2::fromMsg(box_center_pose.pose, T_frame_aruco);

  const std::string & frame_id = box_center_pose.header.frame_id;

  /*
   * We assume the hollow box is centered on the Aruco frame in x/y.
   *
   * Local Aruco frame convention used here:
   *   +Y = container length direction
   *   +X = container width direction
   *   +Z = wall height direction
   *
   * Wall centers in the Aruco frame:
   *
   *   wall_1: +Y side
   *   wall_2: -Y side
   *   wall_3: +X side
   *   wall_4: -X side
   */
  struct WallSpec
  {
    std::string id;
    double size_x;
    double size_y;
    double size_z;
    double local_x;
    double local_y;
    double local_z;
  };

  const double half_y = outer_length * 0.5;
  const double half_x = outer_width * 0.5;
  const double z_center = -wall_height_z * 0.5; // center of box is on the top of box. 

  const std::array<WallSpec, 4> specs = {{
    {
      "aruco_wall_1",
      outer_width,
      wall_thickness,
      wall_height_z,
      0.0,
      half_y - wall_thickness * 0.5,
      z_center
    },
    {
      "aruco_wall_2",
      outer_width,
      wall_thickness,
      wall_height_z,
      0.0,
      -half_y + wall_thickness * 0.5,
      z_center
    },
    {
      "aruco_wall_3",
      wall_thickness,
      outer_length,

      wall_height_z,
      half_x - wall_thickness * 0.5,
      0.0,
      z_center
    },
    {
      "aruco_wall_4",
      wall_thickness,
      outer_length,

      wall_height_z,
      -half_x + wall_thickness * 0.5,
      0.0,
      z_center
    }
  }};

  for (const auto & spec : specs) {
    moveit_msgs::msg::CollisionObject wall;
    wall.header.frame_id = frame_id;
    wall.id = spec.id;

    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    box.dimensions.resize(3);
    box.dimensions[shape_msgs::msg::SolidPrimitive::BOX_X] = spec.size_x;
    box.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Y] = spec.size_y;
    box.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Z] = spec.size_z;

    /*
     * Local wall pose relative to Aruco frame.
     */
    tf2::Transform T_center_box_to_center_of_wall;
    T_center_box_to_center_of_wall.setIdentity();
    T_center_box_to_center_of_wall.setOrigin(
      tf2::Vector3(
        spec.local_x,
        spec.local_y,
        spec.local_z));

    /*
     * No extra local rotation is needed because the wall boxes are axis-aligned
     * with the Aruco frame. The Aruco orientation itself rotates the whole box.
     */
    T_center_box_to_center_of_wall.setRotation(tf2::Quaternion(0.0, 0.0, 0.0, 1.0));

    /*
     * Transform wall pose back into the original Aruco pose frame, e.g. world.
     */
    const tf2::Transform T_frame_wall = T_frame_aruco * T_center_box_to_center_of_wall;

    geometry_msgs::msg::Pose wall_pose;
    wall_pose.position.x = T_frame_wall.getOrigin().x();
    wall_pose.position.y = T_frame_wall.getOrigin().y();
    wall_pose.position.z = T_frame_wall.getOrigin().z();
    wall_pose.orientation = tf2::toMsg(T_frame_wall.getRotation());
    wall.primitives.push_back(box);
    wall.primitive_poses.push_back(wall_pose);
    wall.operation = moveit_msgs::msg::CollisionObject::ADD;

    walls.push_back(wall);
  }

  return walls;
}

bool Ur5eArisePickTool::registerArucoHollowBoxCollisionObjects(
  const geometry_msgs::msg::PoseStamped & box_center_pose,
  const double outer_length_x,
  const double outer_width_y,
  const double wall_thickness,
  const double wall_height_z)
{
  const auto walls =
    makeArucoHollowBoxCollisionObjects(
      box_center_pose,
      outer_length_x,
      outer_width_y,
      wall_thickness,
      wall_height_z);

  if (walls.size() != 4) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Failed to create Aruco hollow box collision objects.");
    return false;
  }

  for (const auto & wall : walls) {
    registerCollisionObjectTemplate(wall);

    auto active_it = std::find_if(
      active_collision_objects_.begin(),
      active_collision_objects_.end(),
      [&wall](const moveit_msgs::msg::CollisionObject & active_object)
      {
        return active_object.id == wall.id;
      });

    if (active_it != active_collision_objects_.end()) {
      *active_it = wall;
    } else {
      active_collision_objects_.push_back(wall);
    }
  }

  const bool success =
    robot_->planning_scene_interface.applyCollisionObjects(walls);

  if (!success) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Failed to apply Aruco hollow box collision objects to planning scene.");
    return false;
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Registered and activated Aruco hollow box collision objects: aruco_wall_1..aruco_wall_4");
  return true;
}


bool Ur5eArisePickTool::attachArucoHollowBoxToRobot(
  const std::string & link_name,
  const std::vector<std::string> & touch_links)
{
  const std::vector<std::string> wall_ids = {
    "aruco_wall_1",
    "aruco_wall_2",
    "aruco_wall_3",
    "aruco_wall_4"
  };

  bool all_success = true;

  for (const auto & wall_id : wall_ids) {
    const bool success =
      attachCollisionObjectToRobot(
        wall_id,
        link_name,
        touch_links);

    if (!success) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Failed to attach wall '%s' to robot.",
        wall_id.c_str());
      all_success = false;
    }
  }

  return all_success;
}
bool Ur5eArisePickTool::detachArucoHollowBoxFromRobot(
  const std::string & world_frame_id)
{
  const std::vector<std::string> wall_ids = {
    "aruco_wall_1",
    "aruco_wall_2",
    "aruco_wall_3",
    "aruco_wall_4"
  };

  bool all_success = true;

  for (const auto & wall_id : wall_ids) {
    const bool success =
      detachCollisionObjectFromRobot(
        wall_id,
        world_frame_id);

    if (!success) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Failed to detach wall '%s' from robot.",
        wall_id.c_str());
      all_success = false;
    }
  }

  return all_success;
}
}  // namespace ur5e_motion_planning