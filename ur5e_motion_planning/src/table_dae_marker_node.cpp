#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>

class TableDaeMarkerNode : public rclcpp::Node
{
public:
  TableDaeMarkerNode()
  : Node("table_dae_marker_node")
  {
    this->declare_parameter<std::string>(
      "mesh_resource",
      "package://ur5e_motion_planning/meshes/table.dae");

    this->declare_parameter<std::string>("frame_id", "world");

    this->declare_parameter<double>("x", 1.2);
    this->declare_parameter<double>("y", -0.20);
    this->declare_parameter<double>("z", -0.785);

    this->declare_parameter<double>("qx", 0.0);
    this->declare_parameter<double>("qy", 0.0);
    this->declare_parameter<double>("qz", 0.0);
    this->declare_parameter<double>("qw", 1.0);

    this->declare_parameter<double>("scale_x", 0.001);
    this->declare_parameter<double>("scale_y", 0.001);
    this->declare_parameter<double>("scale_z", 0.001);

    this->declare_parameter<bool>("use_embedded_materials", true);

    marker_pub_ =
      this->create_publisher<visualization_msgs::msg::Marker>(
        "table_visual_marker",
        rclcpp::QoS(1).transient_local());

    timer_ =
      this->create_wall_timer(
        std::chrono::milliseconds(500),
        std::bind(&TableDaeMarkerNode::publishMarker, this));

    RCLCPP_INFO(this->get_logger(), "Table DAE marker publisher started.");
  }

private:
  void publishMarker()
  {
    const auto mesh_resource =
      this->get_parameter("mesh_resource").as_string();

    const auto frame_id =
      this->get_parameter("frame_id").as_string();

    visualization_msgs::msg::Marker marker;

    marker.header.frame_id = frame_id;
    marker.header.stamp = this->now();

    marker.ns = "table_visual";
    marker.id = 0;

    marker.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
    marker.action = visualization_msgs::msg::Marker::ADD;

    marker.mesh_resource = mesh_resource;
    marker.mesh_use_embedded_materials =
      this->get_parameter("use_embedded_materials").as_bool();

    marker.pose.position.x = this->get_parameter("x").as_double();
    marker.pose.position.y = this->get_parameter("y").as_double();
    marker.pose.position.z = this->get_parameter("z").as_double();

    marker.pose.orientation.x = this->get_parameter("qx").as_double();
    marker.pose.orientation.y = this->get_parameter("qy").as_double();
    marker.pose.orientation.z = this->get_parameter("qz").as_double();
    marker.pose.orientation.w = this->get_parameter("qw").as_double();

    marker.scale.x = this->get_parameter("scale_x").as_double();
    marker.scale.y = this->get_parameter("scale_y").as_double();
    marker.scale.z = this->get_parameter("scale_z").as_double();

    /*
     * Color is only used if embedded materials are disabled
     * or the mesh has no usable material.
     */
    marker.color.r = 0.7;
    marker.color.g = 0.7;
    marker.color.b = 0.7;
    marker.color.a = 1.0;

    /*
     * 0 duration means the marker persists until replaced or deleted.
     */
    marker.lifetime = rclcpp::Duration::from_seconds(0.0);

    marker_pub_->publish(marker);
  }

  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<TableDaeMarkerNode>();

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}