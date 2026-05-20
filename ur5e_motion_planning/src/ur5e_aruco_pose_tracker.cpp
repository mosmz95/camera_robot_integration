#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <chrono>
#include <thread>
#include "ur5e_motion_planning/moverobotclass.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/transform.hpp"

#include "ur5e_motion_planning/ur5e_aruco_pose_tracker.hpp"
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <cmath>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>


RobotArucoPoseTracker::RobotArucoPoseTracker(std::shared_ptr<moveit_interface_cpp::MoveRobotClass>  robot)
  :Node("ur5e_aruco_pose_tracker"), robot{robot}{

  tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  
  timer_= this->create_wall_timer(std::chrono::milliseconds(1000),[this](){return this->callback_timer();});

  RCLCPP_INFO(this->get_logger(),"camera test node has been initialized");

  // const std::string planning_frame = robot->move_group.getPlanningFrame();
  // const std::string tip           = robot->move_group.getEndEffectorLink();
  // RCLCPP_INFO(this->get_logger(), "Planning frame: %s", planning_frame.c_str());
  // RCLCPP_INFO(this->get_logger(), "EEF link (MoveIt): %s", tip.c_str());
    
}

void RobotArucoPoseTracker::callback_timer(){

  std::string source_frame = "aruco_marker_0";
  std::string  target_frame = "world";
  rclcpp::Time now = this->get_clock()->now();
  geometry_msgs::msg::TransformStamped  tf_world_aruco;
  try {
    // tf_world_aruco = tf_buffer_->lookupTransform(target_frame,source_frame,now,std::chrono::milliseconds(50));
    // get the latest available value
    tf_world_aruco = tf_buffer_->lookupTransform(target_frame,source_frame,tf2::TimePointZero);

  } catch (const tf2::TransformException & ex) {
    RCLCPP_INFO(
      this->get_logger(), "Could not find a transform from %s to %s: %s",
      target_frame.c_str(), source_frame.c_str(), ex.what());
    return;
  }


  // the desired orientation of tool0 with respect to marker, 
  tf2::Quaternion q_marker_tool;
  tf2::Vector3 axis(1.0,0.0,0.0); // x axis
  double angle = M_PI; // Radian
  q_marker_tool.setRotation(axis,angle); 
  q_marker_tool.normalize();

  tf2::Quaternion q_world_marker;
  tf2::fromMsg(tf_world_aruco.transform.rotation, q_world_marker);
  q_world_marker.normalize();

  // find the desired orientation of tool0 expressed in the 'world' frame to be used in the IK.
  tf2::Quaternion q_world_tool0 = q_world_marker * q_marker_tool;
  q_world_tool0.normalize();

  geometry_msgs::msg::Quaternion msg_quat_world_tool0 = tf2::toMsg(q_world_tool0);

  std::string target_EE_link  = "tool0"; //"robotiq_85_right_finger_tip_link";
  const geometry_msgs::msg::PoseStamped current_ps = robot->move_group.getCurrentPose(target_EE_link);
  const geometry_msgs::msg::Quaternion current_orientation = current_ps.pose.orientation;

  RCLCPP_INFO(this->get_logger(),
              "Current pose (%s): pos=[%.4f %.4f %.4f] quat=[%.6f %.6f %.6f %.6f] frame_id='%s'",
              target_EE_link.c_str(),
              current_ps.pose.position.x, current_ps.pose.position.y, current_ps.pose.position.z,
              current_orientation.x, current_orientation.y, current_orientation.z, current_orientation.w,
              current_ps.header.frame_id.c_str());

  geometry_msgs::msg::Pose target_pose;
  target_pose.orientation = msg_quat_world_tool0;
  target_pose.position = current_ps.pose.position;
  // target_pose.position.x   = tf_world_aruco.transform.translation.x;
  // target_pose.position.y   = tf_world_aruco.transform.translation.y;
  // target_pose.position.z   = tf_world_aruco.transform.translation.z + 0.16;
  const std::string planning_frame = robot->move_group.getPlanningFrame();
  RCLCPP_INFO(this->get_logger(),
              "Goal pose (planning frame='%s'): pos=[%.4f %.4f %.4f] quat=[%.6f %.6f %.6f %.6f]",
              planning_frame.c_str(),
              target_pose.position.x, target_pose.position.y, target_pose.position.z,
              target_pose.orientation.x, target_pose.orientation.y,
              target_pose.orientation.z, target_pose.orientation.w);



              
  auto state = robot->move_group.getCurrentState(1.0);
  if (!state) {
    RCLCPP_ERROR(this->get_logger(), "Failed to get current RobotState from MoveGroup.");
    return;
  }

  const moveit::core::JointModelGroup* jmg = state->getJointModelGroup(robot->PLANNING_GROUP);
  if (!jmg) {
    RCLCPP_ERROR(this->get_logger(), "JointModelGroup '%s' not found in RobotState.",
                 robot->PLANNING_GROUP.c_str());
    return;
  }

  bool ik_ok = false;
  std::vector<double> ik_joints;

  // Try multiple times (Humble API doesn't accept attempts directly)
  const int attempts = 30;
  const double per_attempt_timeout = 0.02;  // seconds

  for (int i = 0; i < attempts && !ik_ok; ++i) {
    ik_ok = state->setFromIK(jmg, target_pose, target_EE_link, per_attempt_timeout);
    if (ik_ok) {
      state->copyJointGroupPositions(jmg, ik_joints);
    }
  }

  if (!ik_ok) {
    RCLCPP_WARN(this->get_logger(), "IK result: FAILED (no solution found for target pose).");
    return;
  }

  // Print IK joints
  {
    std::ostringstream oss;
    for (double v : ik_joints) oss << v << " ";
    RCLCPP_INFO(this->get_logger(), "IK result: OK");
    RCLCPP_INFO(this->get_logger(), "IK joints: %s", oss.str().c_str());
  }

  // Verify FK of IK solution (sanity)
  {
    const Eigen::Isometry3d& T = state->getGlobalLinkTransform(target_EE_link);
    RCLCPP_INFO(this->get_logger(), "IK FK(%s) = [%.4f %.4f %.4f]",
                target_EE_link.c_str(),
                T.translation().x(), T.translation().y(), T.translation().z());
  }




  const std::vector<std::string>& joint_names = jmg->getVariableNames();

  struct Limit { std::string name; double min; double max; };
  const std::vector<Limit> limits = {
      {"shoulder_pan_joint",   0.28*M_PI,  0.6*M_PI},
      {"shoulder_lift_joint", -2.0*M_PI,   2.0*M_PI},
      {"elbow_joint",         -2.0*M_PI,   2.0*M_PI},
      {"wrist_1_joint",        1.0*M_PI,   1.72*M_PI},
      {"wrist_2_joint",       -0.76*M_PI, -0.22*M_PI},
      {"wrist_3_joint",       -2.0*M_PI,   2.0*M_PI},
  };

  auto find_limit = [&](const std::string& jn) -> const Limit* {
    for (const auto& L : limits) {
      if (L.name == jn) return &L;
    }
    return nullptr;
  };

  for (size_t i = 0; i < joint_names.size() && i < ik_joints.size(); ++i) {
    const auto* L = find_limit(joint_names[i]);
    if (!L) continue; // no custom limit -> accept
    const double v = ik_joints[i];
    if (v < L->min || v > L->max) {
      RCLCPP_WARN(this->get_logger(),
                  "Rejecting IK: joint '%s' = %.6f outside [%.6f, %.6f]",
                  joint_names[i].c_str(), v, L->min, L->max);
      return;
    }
  }

  // ----------------------------
  // 5) Plan trajectory in JOINT space to IK goal joints
  // ----------------------------
  robot->move_group.clearPoseTargets();
  robot->move_group.clearPathConstraints();
  robot->move_group.setStartStateToCurrentState();

  bool within_bounds = robot->move_group.setJointValueTarget(ik_joints);
  if (!within_bounds) {
    RCLCPP_WARN(this->get_logger(), "Joint target reported out-of-bounds (URDF limits). Planning may clamp.");
  }

  robot->move_group.setPlanningTime(5.0);

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  auto ec = robot->move_group.plan(plan);

  RCLCPP_INFO(this->get_logger(), "plan() error code: %d", ec.val);
  const bool success = (ec == moveit::core::MoveItErrorCode::SUCCESS);

  RCLCPP_INFO(this->get_logger(), "Joint-space plan to IK goal: %s", success ? "SUCCESS" : "FAILED");
  if (!success) return;

  // Optional: validate trajectory stays within custom limits (whole path)
  // If you only care about final joint limits, you can remove this block.
  {
    const auto& traj = plan.trajectory.joint_trajectory;
    // traj.joint_names corresponds to the trajectory ordering
    auto limit_for = [&](const std::string& jn) -> const Limit* {
      for (const auto& L : limits) if (L.name == jn) return &L;
      return nullptr;
    };

    for (const auto& pt : traj.points) {
      for (size_t j = 0; j < traj.joint_names.size() && j < pt.positions.size(); ++j) {
        const auto* L = limit_for(traj.joint_names[j]);
        if (!L) continue;
        const double v = pt.positions[j];
        if (v < L->min || v > L->max) {
          RCLCPP_WARN(this->get_logger(),
                      "Planned trajectory violates custom limit: joint '%s' = %.6f outside [%.6f, %.6f]. Rejecting plan.",
                      traj.joint_names[j].c_str(), v, L->min, L->max);
          return;
        }
      }
    }
  }

  // Execute
  robot->move_group.execute(plan);
  robot->move_group.clearPathConstraints();
  robot->move_group.clearPoseTargets();


}

