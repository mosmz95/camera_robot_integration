#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/header.hpp>
#include <realsense2_camera_msgs/msg/rgbd.hpp>

#include <cv_bridge/cv_bridge.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "ur5e_motion_planning/aruco_kalman_wrapper.hpp"

class ArucoPoseEstimation : public rclcpp::Node
{
public:
  ArucoPoseEstimation()
  : Node("aruco_pose_estimation"),
    tf_broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(*this))
  {
    rgbd_topic_ = declare_parameter<std::string>("rgbd_topic", "/camera/camera/rgbd");
    camera_info_topic_ = declare_parameter<std::string>(
      "camera_info_topic", "/camera/camera/aligned_depth_to_color/camera_info");
    annotated_frame_topic_ = declare_parameter<std::string>(
      "annotated_frame_topic", "aruco/posetrack/frame");
    point_topic_ = declare_parameter<std::string>(
      "point_topic", "/aruco/point_color_optical");
    camera_frame_id_ = declare_parameter<std::string>(
      "camera_frame_id", "camera_color_optical_frame");

    depth_patch_size_ = declare_parameter<int>("depth_patch_size", 5);
    max_allowed_depth_diff_m_ = declare_parameter<double>("max_allowed_depth_diff_m", 0.01);
    draw_axis_length_m_ = declare_parameter<double>("draw_axis_length_m", 0.03);

    kalman_config_.process_position_noise = declare_parameter<double>(
      "kalman.process_position_noise", 1e-8);
    kalman_config_.process_orientation_noise = declare_parameter<double>(
      "kalman.process_orientation_noise", 1e-8);
    kalman_config_.measurement_position_noise = declare_parameter<double>(
      "kalman.measurement_position_noise", 1e-4);
    kalman_config_.measurement_orientation_noise = declare_parameter<double>(
      "kalman.measurement_orientation_noise", 1e-2);
    kalman_config_.initial_position_covariance = declare_parameter<double>(
      "kalman.initial_position_covariance", 1.0);
    kalman_config_.initial_orientation_covariance = declare_parameter<double>(
      "kalman.initial_orientation_covariance", 1.0);

    // Each marker spec is: "id:dictionary_class:size_m"
    // Example:
    //   "0:DICT_6X6_50:0.027"
    //   "7:DICT_4X4_50:0.0463"
    const std::vector<std::string> marker_specs = declare_parameter<std::vector<std::string>>(
      "markers",
      std::vector<std::string>{"0:DICT_6X6_50:0.027"});

    parseMarkerSpecs(marker_specs);

    annotated_frame_pub_ = create_publisher<sensor_msgs::msg::Image>(
      annotated_frame_topic_, rclcpp::QoS(1));

    aruco_center_pose_pub_ = create_publisher<geometry_msgs::msg::PointStamped>(
      point_topic_, rclcpp::QoS(1));

    rgbd_sub_ = create_subscription<realsense2_camera_msgs::msg::RGBD>(
      rgbd_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&ArucoPoseEstimation::rgbdCallback, this, std::placeholders::_1));

    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&ArucoPoseEstimation::cameraInfoCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "ArUco pose estimation node has started.");
    RCLCPP_INFO(get_logger(), "Configured %zu marker(s).", marker_configs_.size());
  }

private:
  struct MarkerConfig
  {
    int id = -1;
    std::string dictionary_name;
    cv::aruco::PREDEFINED_DICTIONARY_NAME dictionary_enum;
    double size_m = 0.0;
  };

  static std::string trim(const std::string & input)
  {
    const auto begin = std::find_if_not(input.begin(), input.end(), [](unsigned char c) {
      return std::isspace(c);
    });

    const auto end = std::find_if_not(input.rbegin(), input.rend(), [](unsigned char c) {
      return std::isspace(c);
    }).base();

    if (begin >= end) {
      return "";
    }

    return std::string(begin, end);
  }

  static std::vector<std::string> split(const std::string & input, char delimiter)
  {
    std::vector<std::string> tokens;
    std::stringstream ss(input);
    std::string token;

    while (std::getline(ss, token, delimiter)) {
      tokens.push_back(trim(token));
    }

    return tokens;
  }

  static std::string sanitizeFrameToken(std::string text)
  {
    for (char & c : text) {
      if (!std::isalnum(static_cast<unsigned char>(c))) {
        c = '_';
      }
    }
    return text;
  }

  static std::string markerKey(const std::string & dictionary_name, int id)
  {
    return dictionary_name + ":" + std::to_string(id);
  }

  static cv::aruco::PREDEFINED_DICTIONARY_NAME dictionaryFromString(const std::string & name)
  {
    static const std::unordered_map<std::string, cv::aruco::PREDEFINED_DICTIONARY_NAME> table = {
      {"DICT_4X4_50", cv::aruco::DICT_4X4_50},
      {"DICT_4X4_100", cv::aruco::DICT_4X4_100},
      {"DICT_4X4_250", cv::aruco::DICT_4X4_250},
      {"DICT_4X4_1000", cv::aruco::DICT_4X4_1000},
      {"DICT_5X5_50", cv::aruco::DICT_5X5_50},
      {"DICT_5X5_100", cv::aruco::DICT_5X5_100},
      {"DICT_5X5_250", cv::aruco::DICT_5X5_250},
      {"DICT_5X5_1000", cv::aruco::DICT_5X5_1000},
      {"DICT_6X6_50", cv::aruco::DICT_6X6_50},
      {"DICT_6X6_100", cv::aruco::DICT_6X6_100},
      {"DICT_6X6_250", cv::aruco::DICT_6X6_250},
      {"DICT_6X6_1000", cv::aruco::DICT_6X6_1000},
      {"DICT_7X7_50", cv::aruco::DICT_7X7_50},
      {"DICT_7X7_100", cv::aruco::DICT_7X7_100},
      {"DICT_7X7_250", cv::aruco::DICT_7X7_250},
      {"DICT_7X7_1000", cv::aruco::DICT_7X7_1000},
      {"DICT_ARUCO_ORIGINAL", cv::aruco::DICT_ARUCO_ORIGINAL},
      {"ARUCO_ORIGINAL", cv::aruco::DICT_ARUCO_ORIGINAL}
    };

    const auto it = table.find(name);
    if (it == table.end()) {
      throw std::runtime_error("Unknown ArUco dictionary class: " + name);
    }

    return it->second;
  }

  void parseMarkerSpecs(const std::vector<std::string> & marker_specs)
  {
    if (marker_specs.empty()) {
      throw std::runtime_error("Parameter 'markers' is empty.");
    }

    marker_configs_.clear();
    configs_by_dictionary_.clear();
    dictionaries_.clear();

    for (const auto & spec : marker_specs) {
      const auto tokens = split(spec, ':');
      if (tokens.size() != 3) {
        throw std::runtime_error(
          "Invalid marker spec '" + spec + "'. Expected format: id:dictionary_class:size_m");
      }

      MarkerConfig config;
      config.id = std::stoi(tokens[0]);
      config.dictionary_name = tokens[1];
      config.dictionary_enum = dictionaryFromString(config.dictionary_name);
      config.size_m = std::stod(tokens[2]);

      if (config.id < 0) {
        throw std::runtime_error("Marker ID must be non-negative in spec: " + spec);
      }

      if (config.size_m <= 0.0) {
        throw std::runtime_error("Marker size must be positive in spec: " + spec);
      }

      const std::string key = markerKey(config.dictionary_name, config.id);
      if (marker_configs_.count(key) > 0) {
        throw std::runtime_error("Duplicate marker config: " + key);
      }

      marker_configs_[key] = config;
      configs_by_dictionary_[config.dictionary_name][config.id] = config;

      if (dictionaries_.count(config.dictionary_name) == 0) {
        dictionaries_[config.dictionary_name] = cv::aruco::getPredefinedDictionary(config.dictionary_enum);
      }

      RCLCPP_INFO(
        get_logger(),
        "Configured marker id=%d dictionary=%s size=%.6f m",
        config.id,
        config.dictionary_name.c_str(),
        config.size_m);
    }
  }

  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    if (camera_info_ready_) {
      return;
    }

    camera_matrix_ = cv::Mat::zeros(3, 3, CV_64F);
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        camera_matrix_.at<double>(row, col) = msg->k[row * 3 + col];
      }
    }

    camera_distortion_ = cv::Mat(static_cast<int>(msg->d.size()), 1, CV_64F);
    for (size_t i = 0; i < msg->d.size(); ++i) {
      camera_distortion_.at<double>(static_cast<int>(i), 0) = msg->d[i];
    }

    camera_info_ready_ = true;
    RCLCPP_INFO(get_logger(), "Camera calibration received.");
  }

  void rgbdCallback(const realsense2_camera_msgs::msg::RGBD::SharedPtr msg)
  {
    cv_bridge::CvImagePtr depth_ptr;
    cv_bridge::CvImagePtr bgr_ptr;

    try {
      depth_ptr = cv_bridge::toCvCopy(msg->depth, msg->depth.encoding);
      bgr_ptr = cv_bridge::toCvCopy(msg->rgb, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge conversion failed: %s", e.what());
      return;
    }

    cv::Mat depth_img = depth_ptr->image;
    cv::Mat bgr = bgr_ptr->image;

    cv::Mat gray;
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);

    if (!camera_info_ready_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "No camera info yet. The ArUco pose cannot be computed.");
      publishAnnotatedFrame(bgr, msg->rgb.header);
      return;
    }

    const double fx = camera_matrix_.at<double>(0, 0);
    const double fy = camera_matrix_.at<double>(1, 1);
    const double cx = camera_matrix_.at<double>(0, 2);
    const double cy = camera_matrix_.at<double>(1, 2);

    const auto stamp = get_clock()->now();

    for (const auto & dict_pair : dictionaries_) {
      const std::string & dictionary_name = dict_pair.first;
      const auto & dictionary = dict_pair.second;

      std::vector<std::vector<cv::Point2f>> aruco_corners;
      std::vector<int> aruco_ids;
      std::vector<std::vector<cv::Point2f>> rejected;

      cv::aruco::detectMarkers(
        gray,
        dictionary,
        aruco_corners,
        aruco_ids,
        aruco_params_,
        rejected);

      if (aruco_ids.empty()) {
        continue;
      }

      for (size_t i = 0; i < aruco_ids.size(); ++i) {
        const int marker_id = aruco_ids[i];

        const auto dict_config_it = configs_by_dictionary_.find(dictionary_name);
        if (dict_config_it == configs_by_dictionary_.end()) {
          continue;
        }

        const auto marker_config_it = dict_config_it->second.find(marker_id);
        if (marker_config_it == dict_config_it->second.end()) {
          // Detected marker is not one of the configured targets.
          continue;
        }

        const MarkerConfig & marker_config = marker_config_it->second;

        cv::Vec3d rvec_raw;
        cv::Vec3d aruco_tvec;
        const bool pose_ok = estimateSingleMarkerPose(
          aruco_corners[i],
          marker_config.size_m,
          rvec_raw,
          aruco_tvec);

        if (!pose_ok) {
          RCLCPP_WARN(
            get_logger(),
            "solvePnP failed for marker %d in dictionary %s.",
            marker_id,
            dictionary_name.c_str());
          continue;
        }

        const cv::Point2f center_px = computeMarkerCenter(aruco_corners[i]);
        const int u = static_cast<int>(std::lround(center_px.x));
        const int v = static_cast<int>(std::lround(center_px.y));

        const std::optional<double> depth_m = getValidDepthInMeter(
          depth_img,
          u,
          v,
          depth_patch_size_);

        const double aruco_z = aruco_tvec[2];
        bool use_depth = false;
        cv::Vec3d final_tvec = aruco_tvec;

        if (depth_m.has_value()) {
          const double diff_mm = (aruco_z - depth_m.value()) * 1000.0;

          if (std::abs(aruco_z - depth_m.value()) < max_allowed_depth_diff_m_) {
            use_depth = true;
          } else {
            RCLCPP_WARN(
              get_logger(),
              "Marker %d depth rejected. Difference too large: %.2f mm",
              marker_id,
              diff_mm);

            RCLCPP_INFO(
              get_logger(),
              "Marker %d depth rejected. Depth center Z: %.4f m | ArUco center Z: %.4f m | Difference: %.2f mm",
              marker_id,
              depth_m.value(),
              aruco_z,
              diff_mm);
          }
        } else {
          RCLCPP_WARN(
            get_logger(),
            "Marker %d has no valid depth. Using ArUco translation estimate.",
            marker_id);
        }

        if (use_depth) {
          const double z = depth_m.value();
          const double x = (static_cast<double>(u) - cx) * z / fx;
          const double y = (static_cast<double>(v) - cy) * z / fy;

          const cv::Vec3d depth_tvec(x, y, z);
          const cv::Vec3d diff_tvec_m = aruco_tvec - depth_tvec;
          const cv::Vec3d diff_tvec_mm = diff_tvec_m * 1000.0;

          RCLCPP_INFO(
            get_logger(),
            "Marker %d translation comparison:\n"
            "  ArUco tvec [m]: x=%.4f, y=%.4f, z=%.4f\n"
            "  Depth tvec [m]: x=%.4f, y=%.4f, z=%.4f\n"
            "  Difference [mm], ArUco - Depth: dx=%.2f, dy=%.2f, dz=%.2f",
            marker_id,
            aruco_tvec[0], aruco_tvec[1], aruco_tvec[2],
            depth_tvec[0], depth_tvec[1], depth_tvec[2],
            diff_tvec_mm[0], diff_tvec_mm[1], diff_tvec_mm[2]);

          final_tvec = depth_tvec;
        } else {
          RCLCPP_INFO(
            get_logger(),
            "Marker %d using ARUCO translation: x=%.4f, y=%.4f, z=%.4f",
            marker_id,
            final_tvec[0],
            final_tvec[1],
            final_tvec[2]);
        }

        const std::string filter_key = markerKey(dictionary_name, marker_id);
        auto filter_it = kalman_filters_.find(filter_key);
        if (filter_it == kalman_filters_.end()) {
          filter_it = kalman_filters_.emplace(filter_key, ArucoPoseKalmanQuat(kalman_config_)).first;
        }

      

        cv::Vec3d rvec_filtered;
        cv::Vec3d tvec_filtered;
        filter_it->second.filterRvecTvec(
        rvec_raw,
        final_tvec,
        rvec_filtered,
        tvec_filtered);

        const cv::Vec4d q_filtered =
          filter_it->second.getFilteredQuaternion();





        publishTransform(
          stamp,
          dictionary_name,
          marker_id,
          tvec_filtered,
          q_filtered);

        publishPoint(
          stamp,
          marker_id,
          tvec_filtered);

        drawMarkerOutput(
          bgr,
          aruco_corners[i],
          marker_id,
          dictionary_name,
          use_depth,
          u,
          v,
          rvec_filtered,
          tvec_filtered,
          marker_config.size_m);
      }
    }

    publishAnnotatedFrame(bgr, msg->rgb.header);
  }

  bool estimateSingleMarkerPose(
    const std::vector<cv::Point2f> & corners,
    double marker_size_m,
    cv::Vec3d & rvec,
    cv::Vec3d & tvec) const
  {
    if (corners.size() != 4) {
      return false;
    }

    const double s = marker_size_m / 2.0;

    // Corner order follows OpenCV ArUco convention:
    // top-left, top-right, bottom-right, bottom-left.
    const std::vector<cv::Point3f> object_points = {
      cv::Point3f(static_cast<float>(-s), static_cast<float>( s), 0.0f),
      cv::Point3f(static_cast<float>( s), static_cast<float>( s), 0.0f),
      cv::Point3f(static_cast<float>( s), static_cast<float>(-s), 0.0f),
      cv::Point3f(static_cast<float>(-s), static_cast<float>(-s), 0.0f)
    };

    try {
      return cv::solvePnP(
        object_points,
        corners,
        camera_matrix_,
        camera_distortion_,
        rvec,
        tvec,
        false,
        cv::SOLVEPNP_IPPE_SQUARE);
    } catch (const cv::Exception & e) {
      RCLCPP_WARN(get_logger(), "solvePnP exception: %s", e.what());
      return false;
    }
  }

  static cv::Point2f computeMarkerCenter(const std::vector<cv::Point2f> & corners)
  {
    cv::Point2f center(0.0f, 0.0f);
    for (const auto & p : corners) {
      center += p;
    }
    center *= 1.0f / static_cast<float>(corners.size());
    return center;
  }

  std::optional<double> getValidDepthInMeter(
    const cv::Mat & depth_img,
    int u,
    int v,
    int patch_size) const
  {
    if (depth_img.empty()) {
      return std::nullopt;
    }

    if (depth_img.channels() != 1) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Depth image has %d channels. Expected 1 channel.",
        depth_img.channels());
      return std::nullopt;
    }

    const int width = depth_img.cols;
    const int height = depth_img.rows;

    if (u < 0 || u >= width || v < 0 || v >= height) {
      return std::nullopt;
    }

    patch_size = std::max(1, patch_size);
    const int half = patch_size / 2;

    const int u_min = std::max(0, u - half);
    const int u_max = std::min(width, u + half + 1);
    const int v_min = std::max(0, v - half);
    const int v_max = std::min(height, v + half + 1);

    std::vector<double> valid_depths_m;
    valid_depths_m.reserve(static_cast<size_t>((u_max - u_min) * (v_max - v_min)));

    for (int row = v_min; row < v_max; ++row) {
      for (int col = u_min; col < u_max; ++col) {
        double value_m = 0.0;
        bool valid = false;

        if (depth_img.type() == CV_16UC1) {
          const uint16_t value_mm = depth_img.at<uint16_t>(row, col);
          if (value_mm > 0) {
            value_m = static_cast<double>(value_mm) * 0.001;
            valid = true;
          }
        } else if (depth_img.type() == CV_32FC1) {
          const float value = depth_img.at<float>(row, col);
          if (std::isfinite(value) && value > 0.0f) {
            value_m = static_cast<double>(value);
            valid = true;
          }
        } else if (depth_img.type() == CV_64FC1) {
          const double value = depth_img.at<double>(row, col);
          if (std::isfinite(value) && value > 0.0) {
            value_m = value;
            valid = true;
          }
        } else {
          RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            2000,
            "Unsupported depth image type: %d",
            depth_img.type());
          return std::nullopt;
        }

        if (valid) {
          valid_depths_m.push_back(value_m);
        }
      }
    }

    if (valid_depths_m.empty()) {
      return std::nullopt;
    }

    const auto mid_it = valid_depths_m.begin() + static_cast<long>(valid_depths_m.size() / 2);
    std::nth_element(valid_depths_m.begin(), mid_it, valid_depths_m.end());

    return *mid_it;
  }

  void publishTransform(
    const rclcpp::Time & stamp,
    const std::string & dictionary_name,
    int marker_id,
    const cv::Vec3d & tvec,
    const cv::Vec4d & quaternion_xyzw)
  {
    geometry_msgs::msg::TransformStamped tf_msg;

    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = camera_frame_id_;
    tf_msg.child_frame_id = "aruco_marker_" + sanitizeFrameToken(dictionary_name) + "_" +
      std::to_string(marker_id);

    tf_msg.transform.translation.x = tvec[0];
    tf_msg.transform.translation.y = tvec[1];
    tf_msg.transform.translation.z = tvec[2];

    tf_msg.transform.rotation.x = quaternion_xyzw[0];
    tf_msg.transform.rotation.y = quaternion_xyzw[1];
    tf_msg.transform.rotation.z = quaternion_xyzw[2];
    tf_msg.transform.rotation.w = quaternion_xyzw[3];

    tf_broadcaster_->sendTransform(tf_msg);
  }

  void publishPoint(
    const rclcpp::Time & stamp,
    int marker_id,
    const cv::Vec3d & tvec)
  {
    (void)marker_id;

    geometry_msgs::msg::PointStamped point_msg;
    point_msg.header.stamp = stamp;
    point_msg.header.frame_id = camera_frame_id_;

    point_msg.point.x = tvec[0];
    point_msg.point.y = tvec[1];
    point_msg.point.z = tvec[2];

    aruco_center_pose_pub_->publish(point_msg);
  }

  void drawMarkerOutput(
    cv::Mat & bgr,
    const std::vector<cv::Point2f> & corners,
    int marker_id,
    const std::string & dictionary_name,
    bool use_depth,
    int u,
    int v,
    const cv::Vec3d & rvec_filtered,
    const cv::Vec3d & tvec_filtered,
    double marker_size_m)
  {
    std::vector<std::vector<cv::Point2f>> one_marker = {corners};
    std::vector<int> one_id = {marker_id};

    cv::aruco::drawDetectedMarkers(bgr, one_marker, one_id);

    const double axis_length = draw_axis_length_m_ > 0.0 ? draw_axis_length_m_ : marker_size_m * 0.5;

    cv::drawFrameAxes(
      bgr,
      camera_matrix_,
      camera_distortion_,
      rvec_filtered,
      tvec_filtered,
      axis_length);

    const std::string source_text = use_depth ? "DEPTH" : "ARUCO";
    const int text_x = u + 10;
    const int text_y = v - 10;

    cv::circle(bgr, cv::Point(u, v), 4, cv::Scalar(0, 0, 255), -1);

    cv::putText(
      bgr,
      "ID:" + std::to_string(marker_id) + " " + dictionary_name + " " + source_text,
      cv::Point(text_x, text_y - 45),
      cv::FONT_HERSHEY_SIMPLEX,
      0.5,
      cv::Scalar(0, 255, 255),
      2,
      cv::LINE_AA);
  }

  void publishAnnotatedFrame(
    const cv::Mat & bgr,
    const std_msgs::msg::Header & header)
  {
    auto annotated_msg = cv_bridge::CvImage(header, sensor_msgs::image_encodings::BGR8, bgr).toImageMsg();
    annotated_frame_pub_->publish(*annotated_msg);
  }

private:
  std::string rgbd_topic_;
  std::string camera_info_topic_;
  std::string annotated_frame_topic_;
  std::string point_topic_;
  std::string camera_frame_id_;

  int depth_patch_size_ = 5;
  double max_allowed_depth_diff_m_ = 0.01;
  double draw_axis_length_m_ = 0.03;

  bool camera_info_ready_ = false;
  cv::Mat camera_matrix_;
  cv::Mat camera_distortion_;

  cv::Ptr<cv::aruco::DetectorParameters> aruco_params_ = cv::aruco::DetectorParameters::create();

  std::unordered_map<std::string, MarkerConfig> marker_configs_;
  std::unordered_map<std::string, std::unordered_map<int, MarkerConfig>> configs_by_dictionary_;
  std::unordered_map<std::string, cv::Ptr<cv::aruco::Dictionary>> dictionaries_;
  std::unordered_map<std::string, ArucoPoseKalmanQuat> kalman_filters_;

  ArucoPoseKalmanQuat::Config kalman_config_;

  rclcpp::Subscription<realsense2_camera_msgs::msg::RGBD>::SharedPtr rgbd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr annotated_frame_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr aruco_center_pose_pub_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ArucoPoseEstimation>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
