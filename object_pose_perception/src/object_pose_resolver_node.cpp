#include "rclcpp/rclcpp.hpp"

#include "object_pose_perception/object_pose_resolver_action_server.hpp"



int main(int argc, char **argv){
    rclcpp::init(argc,argv);
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);

    auto node = std::make_shared<ObjectPoseResolverActionServer>(options);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}