#include <pcl/filters/crop_box.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/segment_differences.h>
#include <pcl/segmentation/progressive_morphological_filter.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/features/normal_3d.h>

#include <tf2/LinearMath/Transform.h>
#include <tf2/transform_datatypes.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <deque>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <iostream>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl_ros/transforms.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <vector>

#include "aid_opencl_process/opencl_pointcloud_processor.hpp"
#include "aid_opencl_process/pointcloud_types.hpp"
#include "aid_robot_msgs/msg/filter_cloud.hpp"
#include "nav2_costmap_2d/footprint_subscriber.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "pointcloud_filter/config.h"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/create_timer_ros.h"

typedef std::vector<CloudT::Ptr> RampCloudArray;

class PointCloudFilter : public nav2_util::LifecycleNode {
 public:
  explicit PointCloudFilter(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

  ~PointCloudFilter();

 protected:
  /**
   * @brief Configure lifecycle server
   */
  nav2_util::CallbackReturn on_configure(
      const rclcpp_lifecycle::State& state) override;

  /**
   * @brief Activate lifecycle server
   */
  nav2_util::CallbackReturn on_activate(
      const rclcpp_lifecycle::State& state) override;

  /**
   * @brief Deactivate lifecycle server
   */
  nav2_util::CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State& state) override;

  /**
   * @brief Cleanup lifecycle server
   */
  nav2_util::CallbackReturn on_cleanup(
      const rclcpp_lifecycle::State& state) override;

  /**
   * @brief Shutdown lifecycle server
   */
  nav2_util::CallbackReturn on_shutdown(
      const rclcpp_lifecycle::State& state) override;

  rclcpp::Node::SharedPtr nh_;

  bool load_map_success_;

  std::shared_ptr<Config> cfg_;
  rclcpp_lifecycle::LifecyclePublisher<
      aid_robot_msgs::msg::FilterCloud>::SharedPtr pub_cloud_all_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      pub_cloud_filter_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      pub_cloud_clear_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      pub_cloud_ground_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
      laser_cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr map_sub_;

  geometry_msgs::msg::TransformStamped tf_transform_to_base;
  geometry_msgs::msg::TransformStamped tf_transform_stamped_base;
  geometry_msgs::msg::TransformStamped tf_transform_ramp_;
  CloudT::Ptr cloud_body_ptr_;
  CloudT::Ptr global_map_ptr_;

  // pointcloud_filter Parameters
  bool USE_PCA_BOX;
  bool USE_TRACKING;
  float voxel_grid_size_;
  float ramp_voxel_grid_size_;
  Eigen::Vector4f roi_max_point_, roi_min_point_;
  Eigen::Vector4f blind_area_max_point_, blind_area_min_point_;
  
  RampCloudArray ramp_cloud_array_;

  float CLUSTER_THRESH;
  int CLUSTER_MAX_SIZE, CLUSTER_MIN_SIZE;
  float DISPLACEMENT_THRESH, IOU_THRESH;
  float diff_distance_threshold_;
  nav_msgs::msg::Odometry odom_;
  std::mutex odom_mutex_;
  std::deque<CloudT> deque_body_cloud_;
  double ror_radius_;
  int ror_min_pts_;
    int curvature_k_search_;
    bool use_opencl_point_filters_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  tf2::Duration transform_tolerance_;
  std::unique_ptr<nav2_costmap_2d::FootprintSubscriber> footprint_sub_;
    std::unique_ptr<OpenClPointCloudProcessor> opencl_processor_;
  rclcpp::Logger logger_{rclcpp::get_logger("point_cloud_filter")};
  bool is_odom_data_received_;
  
  // Dynamic parameter callback
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

  void CloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  void CropCloud(CloudT::Ptr input_cloud_ptr, CloudT::Ptr roi_out_cloud_ptr,
                 CloudT::Ptr roi_in_cloud_ptr);
  void VoxelFilter(CloudT::Ptr in_cloud_ptr, CloudT::Ptr out_cloud_ptr,
                   float voxel_grid_size);
  void CloudSegmentDiff(CloudT::Ptr cloud_a, CloudT::Ptr cloud_b);
  void OdomCallback(const nav_msgs::msg::Odometry::SharedPtr odom_ptr);
  void CreateBodyCloud(CloudT::Ptr in_cloud_ptr);
  void CropBlindAreaCloud(CloudT::Ptr input_cloud_ptr);
    void PlanRemove(CloudT::Ptr& in_cloud_ptr,
                                    CloudT::Ptr& out_cloud_ptr,
                                    CloudT::Ptr& ground_cloud_ptr);
  void CropCloud(CloudT::Ptr input_cloud_ptr, CloudT::Ptr roi_in_cloud_ptr,
                 Rectangle rectangle);
  void RampRemove(CloudT::Ptr in_cloud_ptr, CloudT::Ptr out_cloud_ptr);
  void MapCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    bool PartitionCloudWithOpenCl(const CloudT::Ptr& input_cloud_ptr,
                                                                CloudT::Ptr& part_up,
                                                                CloudT::Ptr& part_down);
    bool FilterCloudWithOpenCl(const CloudT::Ptr& input_cloud_ptr,
                                                         CloudT::Ptr& output_cloud_ptr);
  
  // Dynamic parameter callback
  rcl_interfaces::msg::SetParametersResult dynamicParametersCallback(
      const std::vector<rclcpp::Parameter>& parameters);
  void removeGroundByCurvature(
    const CloudT::Ptr& input_cloud,
    CloudT::Ptr& ground_cloud,
    CloudT::Ptr& non_ground_cloud,
    float curvature_threshold = 0.02f);
};