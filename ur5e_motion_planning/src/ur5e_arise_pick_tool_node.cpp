#include <memory>
#include <string>
#include <thread>
#include <iostream>

#include "rclcpp/rclcpp.hpp"

#include "ur5e_motion_planning/moverobotclass.hpp"
#include "ur5e_motion_planning/ur5e_arise_pick_tool.hpp"

class MoveitDummyNode : public rclcpp::Node
{
public:
  explicit MoveitDummyNode(const rclcpp::NodeOptions & node_options)
  : Node("dummy_move_group", node_options)
  {
    RCLCPP_INFO(this->get_logger(), "Dummy MoveIt node has been initialized.");
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);

  auto node_movegroup =
    std::make_shared<MoveitDummyNode>(node_options);

  /*
   * This executor spins the MoveIt node.
   * MoveGroupInterface often needs the node to be spinning for state updates,
   * TF, planning-scene monitor, action clients, etc.
   */
  rclcpp::executors::SingleThreadedExecutor moveit_executor;
  moveit_executor.add_node(node_movegroup);

  std::thread moveit_spin_thread([&moveit_executor]() {
    moveit_executor.spin();
  });

  /*
   * Your MoveRobotClass constructor requires:
   *
   *   MoveRobotClass(std::string planninggroup_val,
   *                  std::shared_ptr<rclcpp::Node> node_val)
   *
   * For UR ROS 2 driver + MoveIt, your planning group is usually:
   *
   *   "ur_manipulator"
   */
  auto ur5e =
    std::make_shared<moveit_interface_cpp::MoveRobotClass>(
      "ur_manipulator",
      node_movegroup);

  auto pick_tool_node =
    std::make_shared<ur5e_motion_planning::Ur5eArisePickTool>(ur5e);

  /*
   * Parameters for one test pick.
   *
   * Example:
   *
   * ros2 run ur5e_motion_planning ur5e_arise_pick_tool_node \
   *   --ros-args \
   *   -p object_name:=object_1 \
   *   -p marker_id:=1 \
   *   -p marker_frame:=aruco_marker_1 \
   *   -p target_frame:=world \
   *   -p auto_start:=true
   */
  pick_tool_node->declare_parameter<std::string>("object_name", "object_1");
  pick_tool_node->declare_parameter<int>("marker_id", 1);
  pick_tool_node->declare_parameter<std::string>("marker_frame", "aruco_marker_1");
  pick_tool_node->declare_parameter<std::string>("target_frame", "world");
  pick_tool_node->declare_parameter<bool>("auto_start", true);

  const std::string object_name =
    pick_tool_node->get_parameter("object_name").as_string();

  const int marker_id =
    pick_tool_node->get_parameter("marker_id").as_int();

  const std::string marker_frame =
    pick_tool_node->get_parameter("marker_frame").as_string();

  const std::string target_frame =
    pick_tool_node->get_parameter("target_frame").as_string();

  const bool auto_start =
    pick_tool_node->get_parameter("auto_start").as_bool();

  /*
   * Spin the pick-tool node separately.
   *
   * This node contains action clients:
   *   - /resolve_object_pose
   *   - /robotiq_gripper_controller/gripper_cmd
   *
   * So it also needs to be spun while action results/feedback arrive.
   */
  rclcpp::executors::MultiThreadedExecutor pick_executor;
  pick_executor.add_node(pick_tool_node);

  std::thread pick_spin_thread([&pick_executor]() {
    pick_executor.spin();
  });

  if (auto_start) {
    RCLCPP_INFO(
      pick_tool_node->get_logger(),
      "Starting pickObject() for object='%s', marker_id=%d, marker_frame='%s', target_frame='%s'.",
      object_name.c_str(),
      marker_id,
      marker_frame.c_str(),
      target_frame.c_str());
    



    const bool success_approach =
      pick_tool_node->approachObject(
        object_name,
        static_cast<int32_t>(marker_id),
        marker_frame,
        target_frame);

    RCLCPP_INFO(
      pick_tool_node->get_logger(),
      "approachObject() result: %s",
      success_approach ? "SUCCESS" : "FAILED");
    
    if (success_approach) {
      RCLCPP_INFO(
        pick_tool_node->get_logger(),
        "Approach succeeded, proceeding with pickObject().");
        std::this_thread::sleep_for(std::chrono::seconds(5));  // Optional delay before pick
        
        const bool success =
          pick_tool_node->pickObject(
            object_name,
            static_cast<int32_t>(marker_id),
            marker_frame,
            target_frame);

        RCLCPP_INFO(
          pick_tool_node->get_logger(),
          "pickObject() result: %s",
          success ? "SUCCESS" : "FAILED");
        if (success) {
          pick_tool_node->registerArucoHollowBoxCollisionObjects(
              pick_tool_node->last_resolved_object_pose_, // use the last resolved pose for the box
              0.21, // outer_length
              0.14, // outer_width
              0.007, // wall_thickness
              0.08 );  // wall_height_z
          pick_tool_node->attachArucoHollowBoxToRobot("robotiq_85_left_finger_tip_link", {
            "robotiq_85_left_finger_tip_link",
            "robotiq_85_right_finger_tip_link",
            "robotiq_85_left_inner_knuckle_link",
            "robotiq_85_right_inner_knuckle_link"});
          std::this_thread::sleep_for(std::chrono::seconds(2)); 
          ur5e->goToJointGoal({79.77, -104.45, 125.59, 250.16, -85.88,-83.36 }, "Deg");
          std::this_thread::sleep_for(std::chrono::seconds(1));
          ur5e->goToJointGoal({80.0, -91.48, 135.00, 229.33, -86.22,-96.5 }, "Deg");
          if (!pick_tool_node->openGripper()) {
            RCLCPP_WARN(pick_tool_node->get_logger(), "Failed to open gripper before approach.");
          
          }
          pick_tool_node->detachArucoHollowBoxFromRobot("world");
        } else {
          RCLCPP_ERROR(
            pick_tool_node->get_logger(),
            "pickObject() failed for object '%s'.",
            object_name.c_str());
        }
      } else {
          RCLCPP_INFO(
            pick_tool_node->get_logger(),
            "auto_start is false. Node is spinning without executing pickObject().");}
    
  }

  pick_executor.cancel();
  moveit_executor.cancel();

  if (pick_spin_thread.joinable()) {
    pick_spin_thread.join();
  }

  if (moveit_spin_thread.joinable()) {
    moveit_spin_thread.join();
  }

  rclcpp::shutdown();
  return 0;
}