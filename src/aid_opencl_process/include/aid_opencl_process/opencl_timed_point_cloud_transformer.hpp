#pragma once

#include <memory>

#include "cartographer/sensor/point_cloud.h"
#include "cartographer/transform/rigid_transform.h"
#include "rclcpp/logger.hpp"

class OpenClTimedPointCloudTransformer {
 public:
  explicit OpenClTimedPointCloudTransformer(
      const rclcpp::Logger& logger =
          rclcpp::get_logger("opencl_timed_point_cloud_transformer"));
  ~OpenClTimedPointCloudTransformer();

  OpenClTimedPointCloudTransformer(
      const OpenClTimedPointCloudTransformer&) = delete;
  OpenClTimedPointCloudTransformer& operator=(
      const OpenClTimedPointCloudTransformer&) = delete;

  ::cartographer::sensor::TimedPointCloud Transform(
      const ::cartographer::sensor::TimedPointCloud& input,
      const ::cartographer::transform::Rigid3f& transform);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};