#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

#include "rclcpp/logger.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

class OpenClPointCloudRosConverter {
 public:
  explicit OpenClPointCloudRosConverter(
      const rclcpp::Logger& logger =
          rclcpp::get_logger("opencl_pointcloud_ros_converter"));
  ~OpenClPointCloudRosConverter();

  OpenClPointCloudRosConverter(const OpenClPointCloudRosConverter&) = delete;
  OpenClPointCloudRosConverter& operator=(
      const OpenClPointCloudRosConverter&) = delete;

  bool ConvertXyz(sensor_msgs::msg::PointCloud2& point_cloud,
                  const void* input_data,
                  size_t point_count,
                  size_t input_step,
                  size_t input_x_offset,
                  size_t input_y_offset,
                  size_t input_z_offset,
                  size_t output_x_offset,
                  size_t output_y_offset,
                  size_t output_z_offset,
                  bool& is_dense);

  bool ConvertXyzRgb(sensor_msgs::msg::PointCloud2& point_cloud,
                     const void* input_data,
                     size_t point_count,
                     size_t input_step,
                     size_t input_x_offset,
                     size_t input_y_offset,
                     size_t input_z_offset,
                     size_t input_r_offset,
                     size_t input_g_offset,
                     size_t input_b_offset,
                     size_t output_x_offset,
                     size_t output_y_offset,
                     size_t output_z_offset,
                     size_t output_rgb_offset,
                     bool& is_dense);

  bool ConvertDepth(sensor_msgs::msg::PointCloud2& point_cloud,
                    const void* depth_data,
                    size_t output_point_count,
                    uint32_t depth_cols,
                    uint32_t depth_rows,
                    uint32_t depth_step_pixels,
                    uint32_t output_cols,
                    uint32_t min_depth_mm,
                    uint32_t max_depth_mm,
                    float fx,
                    float fy,
                    float cx,
                    float cy,
                    size_t output_x_offset,
                    size_t output_y_offset,
                    size_t output_z_offset,
                    bool& is_dense);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
