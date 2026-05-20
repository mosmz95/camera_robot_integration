#include "rclcpp/rclcpp.hpp"
#include "ur5e_motion_planning/moverobotclass.hpp"
#include "ur5e_motion_planning/ur5e_aruco_pose_tracker.hpp"

class MoveitDummyNode : public rclcpp::Node{

    public:
        MoveitDummyNode(rclcpp::NodeOptions& node_opt):Node("dummy_move_group",node_opt){
            RCLCPP_INFO(this->get_logger(),"Dummy node has been initializesd");
        }
};


int main(int argc, char **argv){

   

    rclcpp::init(argc,argv);
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);

    std::shared_ptr<MoveitDummyNode> node_movegroup = std::make_shared<MoveitDummyNode>(node_options);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node_movegroup);
    std::thread([&executor]() { executor.spin(); }).detach();

    std::shared_ptr<moveit_interface_cpp::MoveRobotClass> ur5e = std::make_shared<moveit_interface_cpp::MoveRobotClass>("ur_manipulator", node_movegroup);

    std::shared_ptr<RobotArucoPoseTracker> node2 = std::make_shared<RobotArucoPoseTracker>(ur5e);

    std::cout<<"Main thread is blocked "<<std::endl;
    rclcpp::executors::MultiThreadedExecutor executor2;
    executor2.add_node(node2);
    executor2.spin();
    std::cout<<"end effector:main 2"<<std::endl;

    return 0;
    
}


