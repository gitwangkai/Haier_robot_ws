
#include "aid_costmap_plugin/rgbd_cliff_layer.hpp"
namespace aid_costmap_plugin {

void RGBDCliffLayer::onInitialize() {
  auto nh = node_.lock();
  if (!nh) {
    throw std::runtime_error{"Failed to lock node"};
  }
  current_ = true;
  rolling_window_ = layered_costmap_->isRolling();
  global_frame_ = layered_costmap_->getGlobalFrameID();

  // 参数声明
  nh->declare_parameter<double>("region_size", 3.0);
  nh->declare_parameter<double>("forward_offset", 1.5);
  nh->declare_parameter<double>("ground_height_min", -0.03);
  nh->declare_parameter<double>("ground_height_max", 0.03);
  nh->declare_parameter<std::string>("point_cloud_topic",
                                     "/camera/depth/points");
  nh->declare_parameter<std::string>("robot_frame", "base_link");
  nh->declare_parameter<double>("voxel_leaf_scale", 1.0);

  nh->get_parameter("region_size", region_size_);
  nh->get_parameter("forward_offset", forward_offset_);
  nh->get_parameter("ground_height_min", ground_height_min_);
  nh->get_parameter("ground_height_max", ground_height_max_);
  nh->get_parameter("point_cloud_topic", point_cloud_topic_);
  nh->get_parameter("robot_frame", robot_frame_);
  nh->get_parameter("voxel_leaf_scale", voxel_leaf_scale_);

  // TF
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(nh->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // 点云订阅
  pointcloud_sub_ = nh->create_subscription<sensor_msgs::msg::PointCloud2>(
      point_cloud_topic_, 10,
      std::bind(&RGBDCliffLayer::pointCloudCallback, this,
                std::placeholders::_1));

  // 可视化 Marker
  marker_pub_ = nh->create_publisher<visualization_msgs::msg::Marker>(
      "vision_costmap_polygon", 1);

  RCLCPP_INFO(logger_, "RGBDCliffLayer initialized.");
}

void RGBDCliffLayer::updateBounds(double robot_x, double robot_y,
                                  double robot_yaw, double* min_x,
                                  double* min_y, double* max_x, double* max_y) {
  std::lock_guard<std::mutex> lock(mutex_);

  double half = region_size_ / 2.0;
  double cx = robot_x + forward_offset_ * cos(robot_yaw);
  double cy = robot_y + forward_offset_ * sin(robot_yaw);

  // 计算旋转正方形四个顶点
  polygon_points_.clear();
  polygon_points_.push_back(
      std::make_pair(cx - half * cos(robot_yaw) + half * sin(robot_yaw),
                     cy - half * sin(robot_yaw) - half * cos(robot_yaw)));
  polygon_points_.push_back(
      std::make_pair(cx + half * cos(robot_yaw) + half * sin(robot_yaw),
                     cy + half * sin(robot_yaw) - half * cos(robot_yaw)));
  polygon_points_.push_back(
      std::make_pair(cx + half * cos(robot_yaw) - half * sin(robot_yaw),
                     cy + half * sin(robot_yaw) + half * cos(robot_yaw)));
  polygon_points_.push_back(
      std::make_pair(cx - half * cos(robot_yaw) - half * sin(robot_yaw),
                     cy - half * sin(robot_yaw) + half * cos(robot_yaw)));

  publishPolygonMarker();
}

void RGBDCliffLayer::updateCosts(nav2_costmap_2d::Costmap2D& master_grid,
                                 int min_i, int min_j, int max_i, int max_j) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (local_map_.empty()) return;

  for (int i = min_i; i < max_i; ++i) {
    for (int j = min_j; j < max_j; ++j) {
      master_grid.setCost(i, j, local_map_[i][j]);
    }
  }
}
void RGBDCliffLayer::deactivate() {
  RCLCPP_INFO(logger_, "RGBDCliffLayer deactivated.");
  pointcloud_sub_.reset();
  marker_pub_.reset();
}

void RGBDCliffLayer::activate() {
  auto nh = node_.lock();
  marker_pub_ = nh->create_publisher<visualization_msgs::msg::Marker>(
      "vision_costmap_polygon", 1);
  pointcloud_sub_ = nh->create_subscription<sensor_msgs::msg::PointCloud2>(
      point_cloud_topic_, 10,
      std::bind(&RGBDCliffLayer::pointCloudCallback, this,
                std::placeholders::_1));
  RCLCPP_INFO(logger_, "RGBDCliffLayer activated.");
}

void RGBDCliffLayer::reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  local_map_.clear();
  RCLCPP_INFO(logger_, "RGBDCliffLayer reset.");
}
/**
 * @brief If clearing operations should be processed on this layer or not
 */
bool RGBDCliffLayer::isClearable() { return false; }

void RGBDCliffLayer::pointCloudCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud_msg) {
  std::lock_guard<std::mutex> lock(mutex_);

  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
      new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromROSMsg(*cloud_msg, *cloud);

  // 坐标系检查与转换
  std::string cloud_frame = cloud_msg->header.frame_id;
  if (cloud_frame != robot_frame_) {
    try {
      geometry_msgs::msg::TransformStamped tf_transform_to_base;
      tf_transform_to_base = tf_buffer_->lookupTransform(
          robot_frame_, cloud_frame, tf2::TimePointZero,
          tf2::durationFromSec(20));
      pcl_ros::transformPointCloud(*cloud, *cloud, tf_transform_to_base);

    } catch (tf2::TransformException& ex) {
      RCLCPP_WARN(logger_, "TF returned a transform exception to frame %s: %s",
                  robot_frame_.c_str(), ex.what());
      return;
    }
  }

  // 初始化 local_map_
  if (local_map_.empty()) {
    local_map_.resize(
        getSizeInCellsX(),
        std::vector<unsigned char>(getSizeInCellsY(),
                                   nav2_costmap_2d::LETHAL_OBSTACLE));
  }

  // VoxelGrid 滤波
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(
      new pcl::PointCloud<pcl::PointXYZ>());
  pcl::VoxelGrid<pcl::PointXYZ> voxel;
  voxel.setInputCloud(cloud);
  double leaf = getResolution() * voxel_leaf_scale_;
  voxel.setLeafSize(leaf, leaf, leaf);
  voxel.filter(*cloud_filtered);

  // 擦除地面障碍物
  for (const auto& pt : cloud_filtered->points) {
    if (pt.z > ground_height_min_ && pt.z < ground_height_max_) {
      unsigned int mx, my;
      if (worldToMap(pt.x, pt.y, mx, my)) {
        local_map_[mx][my] = nav2_costmap_2d::FREE_SPACE;
      }
    }
  }
}

void RGBDCliffLayer::publishPolygonMarker() {
  auto nh = node_.lock();
  if (!nh) return;

  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = robot_frame_;
  marker.header.stamp = nh->now();
  marker.ns = "vision_costmap";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.scale.x = 0.05;
  marker.color.r = 0.0;
  marker.color.g = 1.0;
  marker.color.b = 0.0;
  marker.color.a = 1.0;

  for (auto& pt : polygon_points_) {
    geometry_msgs::msg::Point p;
    p.x = pt.first;
    p.y = pt.second;
    p.z = 0.0;
    marker.points.push_back(p);
  }
  marker.points.push_back(marker.points.front());
  marker_pub_->publish(marker);
}

}  // namespace aid_costmap_plugin

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(aid_costmap_plugin::RGBDCliffLayer,
                       nav2_costmap_2d::Layer)
