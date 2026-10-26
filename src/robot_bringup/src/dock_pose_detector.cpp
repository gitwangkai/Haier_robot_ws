// Copyright (c) 2026 Haier Robotics. All rights reserved.
// Author: Gemini & Antigravity Pair Programming
// Description: Pure 2D LiDAR Dual-Reflector Charging Dock Pose Detector Node

#include "robot_bringup/lidar_dock_detector_core.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <chrono>
#include <memory>
#include <string>
#include <vector>

namespace robot_bringup {

class DockPoseDetectorNode : public rclcpp::Node {
 public:
  explicit DockPoseDetectorNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
      : Node("dock_pose_detector", options) {
    // Declare and retrieve parameters
    declare_parameter<std::string>("scan_topic", "/scan");
    declare_parameter<std::string>("pose_topic", "detected_dock_pose");
    declare_parameter<std::string>("marker_topic", "dock_detector_markers");
    declare_parameter<std::string>("cloud_topic", "dock_reflector_cloud");

    declare_parameter<double>("min_range", 0.15);
    declare_parameter<double>("max_range", 2.80);
    declare_parameter<double>("min_intensity_nominal", 200.0);
    declare_parameter<double>("min_intensity_oblique", 160.0);
    declare_parameter<int>("cluster_max_index_diff", 2);
    declare_parameter<int>("cluster_min_points", 1);
    declare_parameter<int>("cluster_max_points", 15);
    declare_parameter<double>("cluster_max_width", 0.09);
    declare_parameter<double>("pair_target_distance", 0.154);
    declare_parameter<double>("pair_distance_tolerance", 0.025);
    declare_parameter<bool>("check_valley", true);
    declare_parameter<double>("valley_max_intensity", 140.0);
    declare_parameter<double>("ema_alpha", 0.35);
    declare_parameter<int>("max_lost_frames", 5);
    declare_parameter<bool>("publish_markers", true);
    declare_parameter<bool>("publish_cloud", true);
    declare_parameter<bool>("enable_single_fallback", false);
    declare_parameter<int>("single_cluster_min_points", 3);

    LoadConfig();

    detector_core_ = std::make_unique<LidarDockDetectorCore>(config_);

    // Subscriptions & Publishers
    const std::string scan_topic = get_parameter("scan_topic").as_string();
    const std::string pose_topic = get_parameter("pose_topic").as_string();
    const std::string marker_topic = get_parameter("marker_topic").as_string();
    const std::string cloud_topic = get_parameter("cloud_topic").as_string();

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic, rclcpp::SensorDataQoS(),
        std::bind(&DockPoseDetectorNode::ScanCallback, this, std::placeholders::_1));

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(pose_topic, 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(marker_topic, 10);
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(cloud_topic, 10);

    RCLCPP_INFO(get_logger(),
                "Pure 2D LiDAR Dock Detector initialized. Subscribed to %s, publishing to %s",
                scan_topic.c_str(), pose_topic.c_str());
  }

 private:
  void LoadConfig() {
    config_.min_range = get_parameter("min_range").as_double();
    config_.max_range = get_parameter("max_range").as_double();
    config_.min_intensity_nominal = get_parameter("min_intensity_nominal").as_double();
    config_.min_intensity_oblique = get_parameter("min_intensity_oblique").as_double();
    config_.cluster_max_index_diff = get_parameter("cluster_max_index_diff").as_int();
    config_.cluster_min_points = static_cast<size_t>(get_parameter("cluster_min_points").as_int());
    config_.cluster_max_points = static_cast<size_t>(get_parameter("cluster_max_points").as_int());
    config_.cluster_max_width = get_parameter("cluster_max_width").as_double();
    config_.pair_target_distance = get_parameter("pair_target_distance").as_double();
    config_.pair_distance_tolerance = get_parameter("pair_distance_tolerance").as_double();
    config_.check_valley = get_parameter("check_valley").as_bool();
    config_.valley_max_intensity = get_parameter("valley_max_intensity").as_double();
    config_.ema_alpha = get_parameter("ema_alpha").as_double();
    config_.max_lost_frames = get_parameter("max_lost_frames").as_int();
    config_.enable_single_fallback = get_parameter("enable_single_fallback").as_bool();
    config_.single_cluster_min_points = static_cast<size_t>(get_parameter("single_cluster_min_points").as_int());

    publish_markers_ = get_parameter("publish_markers").as_bool();
    publish_cloud_ = get_parameter("publish_cloud").as_bool();
  }

  void ScanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan_msg) {
    LaserScanInput input;
    input.angle_min = scan_msg->angle_min;
    input.angle_max = scan_msg->angle_max;
    input.angle_increment = scan_msg->angle_increment;
    input.range_min = scan_msg->range_min;
    input.range_max = scan_msg->range_max;
    input.ranges = scan_msg->ranges;
    input.intensities = scan_msg->intensities;

    DetectedDockPose dock_pose;
    const bool success = detector_core_->ProcessScan(input, dock_pose);

    if (success && dock_pose.valid) {
      // 1. Publish PoseStamped
      geometry_msgs::msg::PoseStamped pose_msg;
      pose_msg.header = scan_msg->header;
      pose_msg.pose.position.x = dock_pose.x;
      pose_msg.pose.position.y = dock_pose.y;
      pose_msg.pose.position.z = dock_pose.z;
      pose_msg.pose.orientation.x = 0.0;
      pose_msg.pose.orientation.y = 0.0;
      pose_msg.pose.orientation.z = dock_pose.qz;
      pose_msg.pose.orientation.w = dock_pose.qw;
      pose_pub_->publish(pose_msg);

      // 2. Publish RViz Markers
      if (publish_markers_) {
        PublishMarkers(scan_msg->header, dock_pose);
      }

      // 3. Publish Debug PointCloud
      if (publish_cloud_) {
        PublishPointCloud(scan_msg->header, dock_pose);
      }
    } else {
      if (publish_markers_) {
        ClearMarkers(scan_msg->header);
      }
    }
  }

  void PublishMarkers(const std_msgs::msg::Header &header, const DetectedDockPose &dock) {
    visualization_msgs::msg::MarkerArray array;

    // Marker 0: Left Stripe (Blue Cylinder)
    visualization_msgs::msg::Marker left_marker;
    left_marker.header = header;
    left_marker.ns = "dock_reflector";
    left_marker.id = 0;
    left_marker.type = visualization_msgs::msg::Marker::CYLINDER;
    left_marker.action = visualization_msgs::msg::Marker::ADD;
    left_marker.pose.position.x = dock.cluster_left.center_x;
    left_marker.pose.position.y = dock.cluster_left.center_y;
    left_marker.pose.position.z = 0.0;
    left_marker.pose.orientation.w = 1.0;
    left_marker.scale.x = 0.03;
    left_marker.scale.y = 0.03;
    left_marker.scale.z = 0.15;
    left_marker.color.r = 0.1f;
    left_marker.color.g = 0.6f;
    left_marker.color.b = 1.0f;
    left_marker.color.a = 0.9f;
    array.markers.push_back(left_marker);

    // Marker 1: Right Stripe (Blue Cylinder)
    visualization_msgs::msg::Marker right_marker = left_marker;
    right_marker.id = 1;
    right_marker.pose.position.x = dock.cluster_right.center_x;
    right_marker.pose.position.y = dock.cluster_right.center_y;
    array.markers.push_back(right_marker);

    // Marker 2: Dock Center Normal Arrow (Green Arrow pointing outward)
    visualization_msgs::msg::Marker arrow_marker;
    arrow_marker.header = header;
    arrow_marker.ns = "dock_normal";
    arrow_marker.id = 2;
    arrow_marker.type = visualization_msgs::msg::Marker::ARROW;
    arrow_marker.action = visualization_msgs::msg::Marker::ADD;
    arrow_marker.pose.position.x = dock.x;
    arrow_marker.pose.position.y = dock.y;
    arrow_marker.pose.position.z = 0.0;
    arrow_marker.pose.orientation.z = dock.qz;
    arrow_marker.pose.orientation.w = dock.qw;
    arrow_marker.scale.x = 0.25; // Arrow length
    arrow_marker.scale.y = 0.03; // Arrow width
    arrow_marker.scale.z = 0.03; // Arrow height
    arrow_marker.color.r = 0.1f;
    arrow_marker.color.g = 0.9f;
    arrow_marker.color.b = 0.2f;
    arrow_marker.color.a = 0.9f;
    array.markers.push_back(arrow_marker);

    // Marker 3: Info Text
    visualization_msgs::msg::Marker text_marker;
    text_marker.header = header;
    text_marker.ns = "dock_text";
    text_marker.id = 3;
    text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text_marker.action = visualization_msgs::msg::Marker::ADD;
    text_marker.pose.position.x = dock.x;
    text_marker.pose.position.y = dock.y;
    text_marker.pose.position.z = 0.20;
    text_marker.scale.z = 0.06; // Text size
    text_marker.color.r = 1.0f;
    text_marker.color.g = 1.0f;
    text_marker.color.b = 1.0f;
    text_marker.color.a = 1.0f;

    char buf[128];
    snprintf(buf, sizeof(buf), "Dock: R=%.2fm, Yaw=%.1f deg, D=%.1fcm",
             dock.range, dock.yaw * 180.0 / M_PI, dock.center_distance * 100.0);
    text_marker.text = buf;
    array.markers.push_back(text_marker);

    marker_pub_->publish(array);
  }

  void ClearMarkers(const std_msgs::msg::Header &header) {
    visualization_msgs::msg::MarkerArray array;
    for (int id = 0; id <= 3; ++id) {
      visualization_msgs::msg::Marker m;
      m.header = header;
      m.id = id;
      m.action = visualization_msgs::msg::Marker::DELETE;
      array.markers.push_back(m);
    }
    marker_pub_->publish(array);
  }

  void PublishPointCloud(const std_msgs::msg::Header &header, const DetectedDockPose &dock) {
    sensor_msgs::msg::PointCloud2 cloud_msg;
    cloud_msg.header = header;

    sensor_msgs::PointCloud2Modifier modifier(cloud_msg);
    modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
    const size_t total_pts = dock.cluster_left.points.size() + dock.cluster_right.points.size();
    modifier.resize(total_pts);

    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud_msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud_msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud_msg, "z");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_r(cloud_msg, "r");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_g(cloud_msg, "g");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_b(cloud_msg, "b");

    auto append_cluster = [&](const ReflectorCluster &c, uint8_t r, uint8_t g, uint8_t b) {
      for (const auto &p : c.points) {
        *iter_x = static_cast<float>(p.x);
        *iter_y = static_cast<float>(p.y);
        *iter_z = 0.0f;
        *iter_r = r;
        *iter_g = g;
        *iter_b = b;
        ++iter_x; ++iter_y; ++iter_z;
        ++iter_r; ++iter_g; ++iter_b;
      }
    };

    append_cluster(dock.cluster_left, 255, 50, 50);    // Red
    append_cluster(dock.cluster_right, 50, 255, 50);   // Green

    cloud_pub_->publish(cloud_msg);
  }

  DetectorConfig config_;
  std::unique_ptr<LidarDockDetectorCore> detector_core_;
  bool publish_markers_{true};
  bool publish_cloud_{true};

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
};

} // namespace robot_bringup

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robot_bringup::DockPoseDetectorNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
