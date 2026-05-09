#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

#include "rclcpp/logger.hpp"

class OpenClImageProcessor {
 public:
  explicit OpenClImageProcessor(
      const rclcpp::Logger& logger =
          rclcpp::get_logger("opencl_image_processor"));
  ~OpenClImageProcessor();

  OpenClImageProcessor(const OpenClImageProcessor&) = delete;
  OpenClImageProcessor& operator=(const OpenClImageProcessor&) = delete;

  bool IsAvailable() const;

  bool ConvertYuyvToRgb(const uint8_t* src,
                        size_t src_size,
                        int width,
                        int height,
                        uint8_t* dest,
                        size_t dest_size);

  bool ConvertUyvyToRgb(const uint8_t* src,
                        size_t src_size,
                        int width,
                        int height,
                        uint8_t* dest,
                        size_t dest_size);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};