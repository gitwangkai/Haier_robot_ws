#pragma once

#include <memory>
#include <vector>

#include "cartographer/sensor/point_cloud.h"
#include "rclcpp/logger.hpp"

class OpenClLaserScanPointCloudConverter {
 public:
  explicit OpenClLaserScanPointCloudConverter(
      const rclcpp::Logger& logger =
          rclcpp::get_logger("opencl_laser_scan_point_cloud_converter"));
  ~OpenClLaserScanPointCloudConverter();

  OpenClLaserScanPointCloudConverter(
      const OpenClLaserScanPointCloudConverter&) = delete;
  OpenClLaserScanPointCloudConverter& operator=(
      const OpenClLaserScanPointCloudConverter&) = delete;

  ::cartographer::sensor::PointCloudWithIntensities Convert(
      const std::vector<float>& ranges,
      const std::vector<float>& intensities,
      float angle_min,
      float angle_increment,
      float time_increment,
      float range_min,
      float range_max);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};