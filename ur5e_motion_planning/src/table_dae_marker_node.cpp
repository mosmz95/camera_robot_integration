#include <memory>
#include <string>
#include <chrono>

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>

class SceneDaeMarkerNode : public rclcpp::Node
{
public:
  SceneDaeMarkerNode()
  : Node("scene_dae_marker_node")
  {
    // Table mesh
    this->declare_parameter<std::string>(
      "table_mesh_resource",
      "package://ur5e_motion_planning/meshes/table.dae");

    // Image board mesh: this should be a DAE plane with your image as texture
    this->declare_parameter<std::string>(
      "image_mesh_resource",
      "package://ur5e_motion_planning/meshes/image_board.dae");
    this->declare_parameter<std::string>(
      "lablog_mesh_resource",
      "package://ur5e_motion_planning/meshes/lab_logo_board.dae");

    this->declare_parameter<std::string>("frame_id", "world");

    // Table pose
    this->declare_parameter<double>("table_x", -0.15);
    this->declare_parameter<double>("table_y", 1.20);
    this->declare_parameter<double>("table_z", -0.785);

    this->declare_parameter<double>("table_qx", 0.0);
    this->declare_parameter<double>("table_qy", 0.0);
    this->declare_parameter<double>("table_qz", 0.7071067811865476);
    this->declare_parameter<double>("table_qw", 0.7071067811865476);

    this->declare_parameter<double>("table_scale_x", 0.001);
    this->declare_parameter<double>("table_scale_y", 0.001);
    this->declare_parameter<double>("table_scale_z", 0.001);

    // Image DAE pose
    this->declare_parameter<double>("image_x", -0.6);
    this->declare_parameter<double>("image_y", 0.4);
    this->declare_parameter<double>("image_z", 0.4);

    this->declare_parameter<double>("image_qx", 0.5);
    this->declare_parameter<double>("image_qy", 0.5);
    this->declare_parameter<double>("image_qz", 0.5);
    this->declare_parameter<double>("image_qw", 0.5);

    this->declare_parameter<double>("image_scale_x", 0.3);
    this->declare_parameter<double>("image_scale_y", 0.3);
    this->declare_parameter<double>("image_scale_z", 0.3);

    // lab_logo

    this->declare_parameter<double>("lablog_x", -0.6);
    this->declare_parameter<double>("lablog_y", 0.4);
    this->declare_parameter<double>("lablog_z", 0.7);

    this->declare_parameter<double>("lablog_qx", 0.5);
    this->declare_parameter<double>("lablog_qy", 0.5);
    this->declare_parameter<double>("lablog_qz", 0.5);
    this->declare_parameter<double>("lablog_qw", 0.5);

    this->declare_parameter<double>("lablog_scale_x", 0.3);
    this->declare_parameter<double>("lablog_scale_y", 0.3);
    this->declare_parameter<double>("lablog_scale_z", 0.3);
    this->declare_parameter<bool>("use_embedded_materials", true);

    marker_pub_ =
      this->create_publisher<visualization_msgs::msg::Marker>(
        "scene_visual_markers",
        rclcpp::QoS(1).transient_local());

    timer_ =
      this->create_wall_timer(
        std::chrono::milliseconds(500),
        std::bind(&SceneDaeMarkerNode::publishMarkers, this));

    RCLCPP_INFO(this->get_logger(), "Scene DAE marker publisher started.");
  }

private:
  visualization_msgs::msg::Marker makeMeshMarker(
    const std::string & ns,
    int id,
    const std::string & mesh_resource,
    const std::string & frame_id,
    double x,
    double y,
    double z,
    double qx,
    double qy,
    double qz,
    double qw,
    double scale_x,
    double scale_y,
    double scale_z)
  {
    visualization_msgs::msg::Marker marker;

    marker.header.frame_id = frame_id;
    marker.header.stamp = this->now();

    marker.ns = ns;
    marker.id = id;

    marker.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
    marker.action = visualization_msgs::msg::Marker::ADD;

    marker.mesh_resource = mesh_resource;
    marker.mesh_use_embedded_materials =
      this->get_parameter("use_embedded_materials").as_bool();

    marker.pose.position.x = x;
    marker.pose.position.y = y;
    marker.pose.position.z = z;

    marker.pose.orientation.x = qx;
    marker.pose.orientation.y = qy;
    marker.pose.orientation.z = qz;
    marker.pose.orientation.w = qw;

    marker.scale.x = scale_x;
    marker.scale.y = scale_y;
    marker.scale.z = scale_z;

    // Used only if embedded materials are disabled or unavailable
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    marker.color.a = 1.0;

    marker.lifetime = rclcpp::Duration::from_seconds(0.0);

    return marker;
  }

  void publishMarkers()
  {
    const auto frame_id =
      this->get_parameter("frame_id").as_string();

    const auto table_mesh_resource =
      this->get_parameter("table_mesh_resource").as_string();

    const auto image_mesh_resource =
      this->get_parameter("image_mesh_resource").as_string();
    const auto lablog_mesh_resource =
      this->get_parameter("lablog_mesh_resource").as_string();

    auto table_marker = makeMeshMarker(
      "table_visual",
      0,
      table_mesh_resource,
      frame_id,
      this->get_parameter("table_x").as_double(),
      this->get_parameter("table_y").as_double(),
      this->get_parameter("table_z").as_double(),
      this->get_parameter("table_qx").as_double(),
      this->get_parameter("table_qy").as_double(),
      this->get_parameter("table_qz").as_double(),
      this->get_parameter("table_qw").as_double(),
      this->get_parameter("table_scale_x").as_double(),
      this->get_parameter("table_scale_y").as_double(),
      this->get_parameter("table_scale_z").as_double());

    auto image_marker = makeMeshMarker(
      "image_visual",
      1,
      image_mesh_resource,
      frame_id,
      this->get_parameter("image_x").as_double(),
      this->get_parameter("image_y").as_double(),
      this->get_parameter("image_z").as_double(),
      this->get_parameter("image_qx").as_double(),
      this->get_parameter("image_qy").as_double(),
      this->get_parameter("image_qz").as_double(),
      this->get_parameter("image_qw").as_double(),
      this->get_parameter("image_scale_x").as_double(),
      this->get_parameter("image_scale_y").as_double(),
      this->get_parameter("image_scale_z").as_double());

    auto lablog_marker = makeMeshMarker(
      "lablog_visual",
      2,
      lablog_mesh_resource,
      frame_id,
      this->get_parameter("lablog_x").as_double(),
      this->get_parameter("lablog_y").as_double(),
      this->get_parameter("lablog_z").as_double(),
      this->get_parameter("lablog_qx").as_double(),
      this->get_parameter("lablog_qy").as_double(),
      this->get_parameter("lablog_qz").as_double(),
      this->get_parameter("lablog_qw").as_double(),
      this->get_parameter("lablog_scale_x").as_double(),
      this->get_parameter("lablog_scale_y").as_double(),
      this->get_parameter("lablog_scale_z").as_double());

    marker_pub_->publish(table_marker);
    marker_pub_->publish(image_marker);
    marker_pub_->publish(lablog_marker);
  }

  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<SceneDaeMarkerNode>();

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}