#pragma once

#include <Eigen/Core>

#include <memory>

#include "aid_opencl_process/pointcloud_types.hpp"
#include "rclcpp/logger.hpp"

class OpenClPointCloudProcessor {
 public:
  explicit OpenClPointCloudProcessor(
      const rclcpp::Logger& logger =
          rclcpp::get_logger("opencl_pointcloud_processor"));
  ~OpenClPointCloudProcessor();

  OpenClPointCloudProcessor(const OpenClPointCloudProcessor&) = delete;
  OpenClPointCloudProcessor& operator=(const OpenClPointCloudProcessor&) =
      delete;

  bool Partition(const CloudT& input_cloud,
                 bool enable_blind_area,
                 const Eigen::Vector4f& blind_min_point,
                 const Eigen::Vector4f& blind_max_point,
                 float segment_min_z,
                 float segment_max_z,
                 CloudT::Ptr& part_up,
                 CloudT::Ptr& part_down);

  bool FilterBaseBounds(const CloudT& input_cloud,
                        float base_max_x,
                        float base_max_y,
                        float base_min_y,
                        CloudT::Ptr& output_cloud);

  bool RemoveGroundByCurvature(const CloudT& input_cloud,
                               int k_search,
                               float curvature_threshold,
                               CloudT::Ptr& ground_cloud,
                               CloudT::Ptr& non_ground_cloud);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
