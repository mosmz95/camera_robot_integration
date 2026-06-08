#ifndef UR5E_ARISE_PICK_TOOL_HPP
#define UR5E_ARISE_PICK_TOOL_HPP

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/quaternion.hpp"

#include "control_msgs/action/parallel_gripper_command.hpp"
#include "object_pose_interfaces/action/resolve_object_pose.hpp"

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "ur5e_motion_planning/moverobotclass.hpp"

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/robot_model/joint_model_group.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>

namespace ur5e_motion_planning
{

class Ur5eArisePickTool : public rclcpp::Node
{
public:
  using ResolveObjectPose = object_pose_interfaces::action::ResolveObjectPose;
  using ResolveObjectPoseGoalHandle =
    rclcpp_action::ClientGoalHandle<ResolveObjectPose>;

  using ParallelGripperCommand = control_msgs::action::ParallelGripperCommand;
  using GripperGoalHandle =
    rclcpp_action::ClientGoalHandle<ParallelGripperCommand>;

  explicit Ur5eArisePickTool(
    std::shared_ptr<moveit_interface_cpp::MoveRobotClass> robot);

  bool pickObject(
    const std::string & object_name,
    int32_t marker_id,
    const std::string & marker_frame,
    const std::string & target_frame);
  
  bool approachObject(
    const std::string & object_name,
    int32_t marker_id,
    const std::string & marker_frame,
    const std::string & target_frame);

  bool openGripper();
  bool closeGripper();

  // Collision object management
  using CollisionObject = moveit_msgs::msg::CollisionObject;

  std::map<std::string, CollisionObject> collision_object_pool_;
  std::vector<CollisionObject> active_collision_objects_;

  void registerCollisionObjectTemplate(const CollisionObject & object);

  bool activateCollisionObject(
    const std::string & object_id,
    const geometry_msgs::msg::Pose & pose,
    const std::string & frame_id = "world");

  bool deactivateCollisionObject(const std::string & object_id);

  bool attachCollisionObjectToRobot(
    const std::string & object_id,
    const std::string & link_name,
    const std::vector<std::string> & touch_links);

  bool detachCollisionObjectFromRobot(
    const std::string & object_id,
    const std::string & world_frame_id = "world");
  
  std::vector<moveit_msgs::msg::CollisionObject>
  makeArucoHollowBoxCollisionObjects(
    const geometry_msgs::msg::PoseStamped & aruco_pose,
    const double outer_length_x,
    const double outer_width_y,
    const double wall_thickness,
    const double wall_height_z ) const;
  
  bool registerArucoHollowBoxCollisionObjects(
    const geometry_msgs::msg::PoseStamped & aruco_pose,
    const double outer_length_x,
    const double outer_width_y,
    const double wall_thickness,
    const double wall_height_z );

  bool attachArucoHollowBoxToRobot(
    const std::string & link_name,
    const std::vector<std::string> & touch_links);

  bool detachArucoHollowBoxFromRobot(const std::string & world_frame_id);

  geometry_msgs::msg::PoseStamped last_resolved_object_pose_;  

private:
  struct JointLimit
  {
    std::string name;
    double min;
    double max;
  };

  std::optional<geometry_msgs::msg::PoseStamped> resolveObjectPose(
    const std::string & object_name,
    int32_t marker_id,
    const std::string & marker_frame,
    const std::string & target_frame);

  geometry_msgs::msg::Pose makeToolTargetPoseFromGraspPose(
    const geometry_msgs::msg::PoseStamped & grasp_pose) const;

  bool solveIkToJointTarget(
    const geometry_msgs::msg::Pose & target_pose,
    const std::string & target_ee_link,
    std::vector<double> & ik_joints);

  bool checkCustomJointLimits(
    const moveit::core::JointModelGroup * jmg,
    const std::vector<double> & joint_values) const;

  bool planAndExecuteJointTarget(
    const moveit::core::JointModelGroup * jmg,
    const std::vector<double> & ik_joints);

  bool trajectoryRespectsCustomLimits(
    const trajectory_msgs::msg::JointTrajectory & trajectory) const;

  bool commandGripper(
    double position,
    double velocity,
    double effort);

  const JointLimit * findCustomLimit(const std::string & joint_name) const;


  std::shared_ptr<moveit_interface_cpp::MoveRobotClass> robot_;

  rclcpp_action::Client<ResolveObjectPose>::SharedPtr resolve_pose_client_;
  rclcpp_action::Client<ParallelGripperCommand>::SharedPtr gripper_client_;

  std::string resolve_pose_action_name_{"/resolve_object_pose"};
  std::string gripper_action_name_{"/robotiq_gripper_controller/gripper_cmd"};

  std::string target_ee_link_{"tool0"};

  int default_required_samples_{10};
  double default_max_position_std_m_{0.010};
  double default_max_orientation_std_rad_{0.15};
  double default_resolver_timeout_sec_{2.0};

  double gripper_open_position_{0.0};
  double gripper_closed_position_{0.7929};
  double gripper_velocity_{0.1};
  double gripper_effort_{50.0};
  std::string gripper_joint_name_{"robotiq_85_left_knuckle_joint"};

  std::vector<JointLimit> custom_joint_limits_;
  
  



};

}  // namespace ur5e_motion_planning

#endif  // UR5E_ARISE_PICK_TOOL_HPP