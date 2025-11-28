// frontier_costmap_plugin.hpp
#ifndef FRONTIER_COSTMAP_PLUGIN_HPP_
#define FRONTIER_COSTMAP_PLUGIN_HPP_
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <cmath>
#include <geometry_msgs/msg/point.hpp>
#include <memory>
#include <mutex>
#include <pcl_ros/transforms.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>

#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"

namespace aid_costmap_plugin {

class RGBDCliffLayer : public nav2_costmap_2d::CostmapLayer {
 public:
  RGBDCliffLayer() {
    costmap_ =
        NULL;  // this is the unsigned char* member of parent class Costmap2D.
  }

  virtual void onInitialize();
  virtual void updateBounds(double robot_x, double robot_y, double robot_yaw,
                            double* min_x, double* min_y, double* max_x,
                            double* max_y);
  virtual void updateCosts(nav2_costmap_2d::Costmap2D& master_grid, int min_i,
                           int min_j, int max_i, int max_j);

  virtual void reset();
  virtual bool isClearable();
  virtual void activate();
  virtual void deactivate();

 protected:
  void pointCloudCallback(
      const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void processGroundPoints(const sensor_msgs::msg::PointCloud2& cloud);
  void updateFrontierRegion(double robot_x, double robot_y, double robot_yaw);
  bool worldToMap(double wx, double wy, unsigned int& mx, unsigned int& my);
  void mapToWorld(unsigned int mx, unsigned int my, double& wx, double& wy);
  void clearObstacleAt(unsigned int mx, unsigned int my);
  void publishPolygonMarker();

  // Parameters
  std::mutex mutex_;
  double region_size_;
  double forward_offset_;
  double ground_height_min_;
  double ground_height_max_;
  double voxel_leaf_scale_;
  std::string point_cloud_topic_;
  std::string robot_frame_;

  std::vector<std::vector<unsigned char>> local_map_;
  std::vector<std::pair<double, double>> polygon_points_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
      pointcloud_sub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  bool rolling_window_;
  std::string global_frame_;
  rclcpp::Logger logger_{rclcpp::get_logger("RGBDCliffLayer")};
};

}  // namespace aid_costmap_plugin

#endif  // FRONTIER_COSTMAP_PLUGIN_HPP_