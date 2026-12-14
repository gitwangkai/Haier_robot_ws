#include <tf2_ros/transform_broadcaster.h>
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <limits>
#include <vector>
#include "aid_opencl_process/opencl_pointcloud_ros_converter.hpp"
#include "deptrum_ros_driver/camera_parameters.h"
#include "deptrum_ros_driver/ros2_device.h"
#include "glog/logging.h"
#include "opencv2/highgui/highgui.hpp"
using namespace std;
using namespace deptrum;

namespace {
constexpr float kMillimetersToMeters = 0.001f;

std::string LowerCopy(std::string value) {
  std::transform(value.begin(),
                 value.end(),
                 value.begin(),
                 [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
  return value;
}

bool WantsOpenClPointCloudBackend(const std::string& pointcloud_backend) {
  const std::string backend = LowerCopy(pointcloud_backend);
  return backend == "opencl" || backend == "gpu";
}

bool UsesDepthOpenClPointCloudSource(const std::string& pointcloud_source) {
  const std::string source = LowerCopy(pointcloud_source);
  return source == "depth" || source == "depth_opencl" || source == "depth-opencl";
}

bool UsesSdkPointCloudSource(const std::string& pointcloud_source) {
  const std::string source = LowerCopy(pointcloud_source);
  return source.empty() || source == "sdk";
}

int SanitizedPointCloudDownsample(int pointcloud_downsample) {
  return std::max(1, pointcloud_downsample);
}

uint32_t SanitizedDepthLimit(int configured_value, uint32_t fallback_value) {
  if (configured_value <= 0) {
    return fallback_value;
  }
  return static_cast<uint32_t>(configured_value);
}

void LogOpenClFallbackOnce(const std::string& pointcloud_backend) {
  static bool logged = false;
  if (logged || !WantsOpenClPointCloudBackend(pointcloud_backend)) {
    return;
  }
  logged = true;
  LOG(WARNING) << "OpenCL point cloud conversion failed, falling back to CPU backend.";
}

void WriteFloat(std::vector<uint8_t>& data, size_t offset, float value) {
  std::memcpy(data.data() + offset, &value, sizeof(value));
}

void WriteRgb(std::vector<uint8_t>& data,
              size_t offset,
              uint8_t r,
              uint8_t g,
              uint8_t b) {
  const uint32_t rgb = (static_cast<uint32_t>(r) << 16) |
                       (static_cast<uint32_t>(g) << 8) |
                       static_cast<uint32_t>(b);
  float packed_rgb = 0.0f;
  static_assert(sizeof(packed_rgb) == sizeof(rgb), "rgb packing size mismatch");
  std::memcpy(&packed_rgb, &rgb, sizeof(rgb));
  WriteFloat(data, offset, packed_rgb);
}

size_t PointCloudFieldOffset(const sensor_msgs::msg::PointCloud2& point_cloud,
                             const std::string& field_name) {
  for (const auto& field : point_cloud.fields) {
    if (field.name == field_name) {
      return field.offset;
    }
  }
  return std::numeric_limits<size_t>::max();
}

OpenClPointCloudRosConverter& GetOpenClPointCloudConverter() {
  static OpenClPointCloudRosConverter converter(
      rclcpp::get_logger("deptrum_opencl_pointcloud"));
  return converter;
}

bool TryPointCloudOpenClXyz(sensor_msgs::msg::PointCloud2& point_cloud,
                            const deptrum::stream::StreamFrame& point_frame,
                            size_t point_count,
                            size_t output_x_offset,
                            size_t output_y_offset,
                            size_t output_z_offset,
                            bool& is_dense) {
  return GetOpenClPointCloudConverter().ConvertXyz(point_cloud,
                                                   point_frame.data.get(),
                                                   point_count,
                                                   sizeof(deptrum::PointXyz<float>),
                                                   offsetof(deptrum::PointXyz<float>, x),
                                                   offsetof(deptrum::PointXyz<float>, y),
                                                   offsetof(deptrum::PointXyz<float>, z),
                                                   output_x_offset,
                                                   output_y_offset,
                                                   output_z_offset,
                                                   is_dense);
}

bool TryPointCloudOpenClXyzRgb(sensor_msgs::msg::PointCloud2& point_cloud,
                               const deptrum::stream::StreamFrame& point_frame,
                               size_t point_count,
                               size_t output_x_offset,
                               size_t output_y_offset,
                               size_t output_z_offset,
                               size_t output_rgb_offset,
                               bool& is_dense) {
  return GetOpenClPointCloudConverter().ConvertXyzRgb(point_cloud,
                                                      point_frame.data.get(),
                                                      point_count,
                                                      sizeof(deptrum::PointXyzRgb<float>),
                                                      offsetof(deptrum::PointXyzRgb<float>, x),
                                                      offsetof(deptrum::PointXyzRgb<float>, y),
                                                      offsetof(deptrum::PointXyzRgb<float>, z),
                                                      offsetof(deptrum::PointXyzRgb<float>, r),
                                                      offsetof(deptrum::PointXyzRgb<float>, g),
                                                      offsetof(deptrum::PointXyzRgb<float>, b),
                                                      output_x_offset,
                                                      output_y_offset,
                                                      output_z_offset,
                                                      output_rgb_offset,
                                                      is_dense);
}

bool TryPointCloudOpenClDepth(sensor_msgs::msg::PointCloud2& point_cloud,
                              const deptrum::stream::StreamFrame& depth_frame,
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
                              bool& is_dense) {
  return GetOpenClPointCloudConverter().ConvertDepth(point_cloud,
                                                     depth_frame.data.get(),
                                                     output_point_count,
                                                     depth_cols,
                                                     depth_rows,
                                                     depth_step_pixels,
                                                     output_cols,
                                                     min_depth_mm,
                                                     max_depth_mm,
                                                     fx,
                                                     fy,
                                                     cx,
                                                     cy,
                                                     output_x_offset,
                                                     output_y_offset,
                                                     output_z_offset,
                                                     is_dense);
}
}  // namespace

RosDevice::RosDevice(std::shared_ptr<rclcpp::Node> node) : node_(node), camera_parameters_(node) {
  running_.store(false);
  node_->declare_parameter<bool>("rgb_enable", true);
  node_->declare_parameter<bool>("ir_enable", true);
  node_->declare_parameter<bool>("depth_enable", true);
  node_->declare_parameter<bool>("point_cloud_enable", true);
  node_->declare_parameter<bool>("rgbd_enable", false);
  node_->declare_parameter<bool>("flag_enable", true);
  node_->declare_parameter<bool>("outlier_point_removal_flag", false);
  node_->declare_parameter<bool>("shuffle_enable", false);
  node_->declare_parameter<bool>("undistortion_enable", false);
  node_->declare_parameter<bool>("exposure_enable", false);
  node_->declare_parameter<bool>("gain_enable", false);
  node_->declare_parameter<bool>("heart_enable", false);
  node_->declare_parameter<bool>("stream_sdk_log_enable", true);
  node_->declare_parameter<bool>("depth_correction", false);
  node_->declare_parameter<bool>("align_mode", false);
  node_->declare_parameter<int>("boot_order", 1);
  node_->declare_parameter<int>("ir_fps", 15);
  node_->declare_parameter<int>("rgb_fps", 25);
  node_->declare_parameter<int>("resolution_mode_index", 0);
  node_->declare_parameter<int>("device_numbers", 1);
  node_->declare_parameter<int>("heart_timeout_times", 8);
  node_->declare_parameter<int>("exposure_time", 1000);
  node_->declare_parameter<int>("gain_value", 20);
  node_->declare_parameter<int>("filter_type", 1);
  node_->declare_parameter<int>("ir_frequency_fusion_threshold", 16);
  node_->declare_parameter<float>("depth_frequency_fusion_threshold", 300.f);
  node_->declare_parameter<float>("ratio_scatter_filter_threshold", 0.04f);
  node_->declare_parameter<std::string>("serial_number", std::string(""));
  node_->declare_parameter<std::string>("update_file_path", std::string(""));
  node_->declare_parameter<std::string>("usb_port_number", std::string(""));
  node_->declare_parameter<std::string>("log_dir", std::string("/tmp/"));
  node_->declare_parameter<std::string>("pointcloud_backend", std::string("opencl"));
  node_->declare_parameter<std::string>("pointcloud_source", std::string("sdk"));
  node_->declare_parameter<int>("threshold_size", 110);
  node_->declare_parameter<float>("laser_power", 1.0f);
  node_->declare_parameter<int>("minimum_filter_depth_value", 150);
  node_->declare_parameter<int>("maximum_filter_depth_value", 4000);
  node_->declare_parameter<int>("pointcloud_downsample", 1);
  node_->declare_parameter<int>("slam_mode", 0);
  node_->declare_parameter<int>("stof_minimum_range", 10);
  node_->declare_parameter<int>("mtof_filter_level", 1);
  node_->declare_parameter<int>("stof_filter_level", 1);
  node_->declare_parameter<int>("mtof_crop_up", 50);
  node_->declare_parameter<int>("mtof_crop_down", 80);
  node_->declare_parameter<int>("ext_rgb_mode", 0);
  node_->declare_parameter<bool>("enable_imu", 1);

  node_->get_parameter<bool>("rgb_enable", params_.rgb_enable);
  node_->get_parameter<bool>("ir_enable", params_.ir_enable);
  node_->get_parameter<bool>("depth_enable", params_.depth_enable);
  node_->get_parameter<bool>("point_cloud_enable", params_.point_cloud_enable);
  node_->get_parameter<bool>("rgbd_enable", params_.rgbd_enable);
  node_->get_parameter<bool>("flag_enable", params_.flag_enable);
  node_->get_parameter<bool>("outlier_point_removal_flag", params_.outlier_point_removal_flag);
  node_->get_parameter<bool>("shuffle_enable", params_.shuffle_enable);
  node_->get_parameter<bool>("undistortion_enable", params_.undistortion_enable);
  node_->get_parameter<bool>("exposure_enable", params_.exposure_enable);
  node_->get_parameter<bool>("gain_enable", params_.gain_enable);
  node_->get_parameter<bool>("heart_enable", params_.heart_enable);
  node_->get_parameter<bool>("stream_sdk_log_enable", params_.stream_sdk_log_enable);
  node_->get_parameter<bool>("depth_correction", params_.depth_correction);
  node_->get_parameter<bool>("align_mode", params_.align_mode);

  node_->get_parameter<int>("boot_order", params_.boot_order);
  node_->get_parameter<int>("ir_fps", params_.ir_fps);
  node_->get_parameter<int>("rgb_fps", params_.rgb_fps);
  node_->get_parameter<int>("resolution_mode_index", params_.resolution_mode_index);
  node_->get_parameter<int>("device_numbers", params_.device_numbers);
  node_->get_parameter<int>("heart_timeout_times", params_.heart_timeout_times);
  node_->get_parameter<int>("exposure_time", params_.exposure_time);
  node_->get_parameter<int>("gain_value", params_.gain_value);
  node_->get_parameter<int>("filter_type", params_.filter_type);
  node_->get_parameter<int>("ir_frequency_fusion_threshold", params_.ir_th);
  node_->get_parameter<float>("depth_frequency_fusion_threshold", params_.depth_th);
  node_->get_parameter<float>("ratio_scatter_filter_threshold", params_.ratio_th);
  node_->get_parameter<int>("threshold_size", params_.threshold_size);
  node_->get_parameter<std::string>("serial_number", params_.serial_number);
  node_->get_parameter<std::string>("update_file_path", params_.update_file_path);
  node_->get_parameter<std::string>("usb_port_number", params_.usb_port_number);
  node_->get_parameter<std::string>("log_dir", params_.log_dir);
  node_->get_parameter<std::string>("pointcloud_backend", params_.pointcloud_backend);
  node_->get_parameter<std::string>("pointcloud_source", params_.pointcloud_source);
  node_->get_parameter<float>("laser_power", params_.laser_power);
  node_->get_parameter<int>("minimum_filter_depth_value", params_.minimum_filter_depth_value);
  node_->get_parameter<int>("maximum_filter_depth_value", params_.maximum_filter_depth_value);
  node_->get_parameter<int>("pointcloud_downsample", params_.pointcloud_downsample);
  node_->get_parameter<int>("slam_mode", params_.slam_mode);
  node_->get_parameter<int>("mtof_filter_level", params_.mtof_filter_level);
  node_->get_parameter<int>("stof_filter_level", params_.stof_filter_level);
  node_->get_parameter<int>("mtof_crop_up", params_.mtof_crop_up);
  node_->get_parameter<int>("mtof_crop_down", params_.mtof_crop_down);
  node_->get_parameter<int>("ext_rgb_mode", params_.ext_rgb_mode);
  node_->get_parameter<bool>("enable_imu", params_.enable_imu);

  node_->get_parameter<int>("stof_minimum_range", params_.stof_minimum_range);
  std::string info_log = params_.log_dir + "deptrum_ros_driver_";
  google::SetLogDestination(0, info_log.c_str());

  handle_ = std::bind(&RosDevice::DeviceConnectCb,
                      this,
                      std::placeholders::_1,
                      std::placeholders::_2);
  deptrum::stream::DeviceManager::GetInstance()->RegisterDeviceConnectedCallback(handle_);
  upgrade_handle_ = std::bind(&RosDevice::UpgradeProgress, this, std::placeholders::_1);
}
RosDevice::~RosDevice() {
  if (device_ != nullptr) {
    LOG(INFO) << "close device...";
    device_->Close();
  }
  LOG(INFO) << "quit succeed";
}

bool RosDevice::UseDepthOpenClPointCloudSource() const {
  return UsesDepthOpenClPointCloudSource(params_.pointcloud_source);
}

bool RosDevice::UseSdkPointCloudSource() const {
  return UsesSdkPointCloudSource(params_.pointcloud_source);
}

int RosDevice::rgb_frame_publish(const deptrum::stream::StreamFrame& rgb_frame,
                                 const builtin_interfaces::msg::Time& capture_time) {
  sensor_msgs::msg::Image::UniquePtr rgb_raw_frame(new sensor_msgs::msg::Image());
  // int status = RgbFrameToRos(rgb_raw_frame, rgb_frame);
  // if (status != 0)
  //   return -1;

  cv_bridge::CvImage cvi_rgb;

  if (rgb_frame.rows * 1.5f * rgb_frame.cols == rgb_frame.size) {
    cv::Mat yuvimg(rgb_frame.rows * 1.5f, rgb_frame.cols, CV_8UC1, rgb_frame.data.get());
    cv::Mat rgb_mat(rgb_frame.rows, rgb_frame.cols, CV_8UC3);
    cv::cvtColor(yuvimg, rgb_mat, cv::COLOR_YUV2BGR_NV12);
    cvi_rgb.header.stamp = capture_time;
    cvi_rgb.header.frame_id = camera_parameters_.rgb_camera_frame_;
    // rgb_raw_frame->height = rgb_frame.rows;
    // rgb_raw_frame->width = rgb_frame.cols;
    cvi_rgb.encoding = "bgr8";
    // cvi_rgb.is_bigendian = false;
    cvi_rgb.image = rgb_mat;
    sensor_msgs::msg::Image im_rgb;
    cvi_rgb.toImageMsg(im_rgb);
    rgb_pub_->publish(im_rgb);
  } else {
    cv::Mat cv_rgb(rgb_frame.rows, rgb_frame.cols, CV_8UC3, rgb_frame.data.get());
    cvi_rgb.header.stamp = capture_time;
    cvi_rgb.header.frame_id = camera_parameters_.rgb_camera_frame_;
    // rgb_raw_frame->height = rgb_frame.rows;
    // rgb_raw_frame->width = rgb_frame.cols;
    cvi_rgb.encoding = "bgr8";
    // cvi_rgb.is_bigendian = false;
    cvi_rgb.image = cv_rgb;
    sensor_msgs::msg::Image im_rgb;
    cvi_rgb.toImageMsg(im_rgb);
    rgb_pub_->publish(im_rgb);
  }

  return 0;
}

int RosDevice::ir_frame_publish(const deptrum::stream::StreamFrame& ir_frame,
                                const builtin_interfaces::msg::Time& capture_time) {
  sensor_msgs::msg::Image::UniquePtr ir_raw_frame(new sensor_msgs::msg::Image());
  cv::Mat cv_ir(ir_frame.rows, ir_frame.cols, CV_8UC1, ir_frame.data.get());

  cv_bridge::CvImage cvi_ir;

  cvi_ir.header.stamp = capture_time;
  cvi_ir.header.frame_id = camera_parameters_.depth_camera_frame_;
  cvi_ir.encoding = "mono8";
  cvi_ir.image = cv_ir;
  sensor_msgs::msg::Image im_ir;
  cvi_ir.toImageMsg(im_ir);
  ir_pub_->publish(im_ir);
  return 0;
}
int RosDevice::depth_frame_publish(const deptrum::stream::StreamFrame& depth_frame,
                                   const builtin_interfaces::msg::Time& capture_time) {
  sensor_msgs::msg::Image::UniquePtr depth_raw_frame(new sensor_msgs::msg::Image());
  // int status = RgbFrameToRos(rgb_raw_frame, rgb_frame);
  // if (status != 0)
  //   return -1;
  cv::Mat cv_depth(depth_frame.rows, depth_frame.cols, CV_16UC1, depth_frame.data.get());

  cv_bridge::CvImage cvi_depth;

  cvi_depth.header.stamp = capture_time;
  cvi_depth.header.frame_id = camera_parameters_.depth_camera_frame_;
  cvi_depth.encoding = "mono16";
  cvi_depth.image = cv_depth;
  sensor_msgs::msg::Image im_depth;
  cvi_depth.toImageMsg(im_depth);
  depth_pub_->publish(im_depth);
  return 0;
}

int RosDevice::DepthFrameToPointCloudRos(sensor_msgs::msg::PointCloud2& point_cloud,
                                         const deptrum::stream::StreamFrame& depth_frame) {
  if (depth_frame.cols <= 0 || depth_frame.rows <= 0) {
    LOG(ERROR) << "Invalid depth frame size: rows=" << depth_frame.rows
               << ", cols=" << depth_frame.cols;
    return -1;
  }

  const size_t depth_pixel_count = static_cast<size_t>(depth_frame.cols) * depth_frame.rows;
  const size_t expected_depth_bytes = depth_pixel_count * sizeof(uint16_t);
  if (depth_frame.size < static_cast<int>(expected_depth_bytes)) {
    LOG(ERROR) << "Depth frame data is too small: size=" << depth_frame.size
               << ", expected=" << expected_depth_bytes;
    return -1;
  }

  const deptrum::Intrinsic& intri = camera_parameters_.ir_intri_;
  const float fx = intri.focal_length[0];
  const float fy = intri.focal_length[1];
  const float cx = intri.principal_point[0];
  const float cy = intri.principal_point[1];
  if (fx <= 0.0f || fy <= 0.0f) {
    LOG(ERROR) << "Invalid depth camera intrinsics: fx=" << fx << ", fy=" << fy;
    return -1;
  }

  const int downsample = SanitizedPointCloudDownsample(params_.pointcloud_downsample);
  const size_t output_width =
      (static_cast<size_t>(depth_frame.cols) + downsample - 1) / downsample;
  const size_t output_height =
      (static_cast<size_t>(depth_frame.rows) + downsample - 1) / downsample;
  const size_t point_count = output_width * output_height;

  point_cloud.is_bigendian = false;
  sensor_msgs::PointCloud2Modifier pcd_modifier(point_cloud);
  pcd_modifier.setPointCloud2FieldsByString(1, "xyz");
  pcd_modifier.resize(point_count);
  point_cloud.height = output_height;
  point_cloud.width = output_width;
  point_cloud.row_step = point_cloud.point_step * point_cloud.width;

  const size_t x_offset = PointCloudFieldOffset(point_cloud, "x");
  const size_t y_offset = PointCloudFieldOffset(point_cloud, "y");
  const size_t z_offset = PointCloudFieldOffset(point_cloud, "z");
  if (x_offset == std::numeric_limits<size_t>::max() ||
      y_offset == std::numeric_limits<size_t>::max() ||
      z_offset == std::numeric_limits<size_t>::max()) {
    LOG(ERROR) << "PointCloud2 xyz fields are missing";
    return -1;
  }

  if (point_count == 0) {
    point_cloud.is_dense = true;
    return 0;
  }

  const uint32_t min_depth_mm = SanitizedDepthLimit(params_.minimum_filter_depth_value, 1);
  const uint32_t requested_max_depth_mm = SanitizedDepthLimit(
      params_.maximum_filter_depth_value,
      std::numeric_limits<uint16_t>::max());
  const uint32_t max_depth_mm = std::max(min_depth_mm, requested_max_depth_mm);

  if (WantsOpenClPointCloudBackend(params_.pointcloud_backend)) {
    bool opencl_is_dense = false;
    if (TryPointCloudOpenClDepth(point_cloud,
                                 depth_frame,
                                 point_count,
                                 static_cast<uint32_t>(depth_frame.cols),
                                 static_cast<uint32_t>(depth_frame.rows),
                                 static_cast<uint32_t>(downsample),
                                 static_cast<uint32_t>(output_width),
                                 min_depth_mm,
                                 max_depth_mm,
                                 fx,
                                 fy,
                                 cx,
                                 cy,
                                 x_offset,
                                 y_offset,
                                 z_offset,
                                 opencl_is_dense)) {
      point_cloud.is_dense = opencl_is_dense;
      return 0;
    }
    LogOpenClFallbackOnce(params_.pointcloud_backend);
  }

  const uint16_t* depth_data = static_cast<const uint16_t*>(depth_frame.data.get());
  const float nan = std::numeric_limits<float>::quiet_NaN();
  bool is_dense = true;
  size_t output_index = 0;
  for (size_t output_row = 0; output_row < output_height; ++output_row) {
    const size_t src_row = output_row * downsample;
    for (size_t output_col = 0; output_col < output_width; ++output_col) {
      const size_t src_col = output_col * downsample;
      const uint32_t depth_mm = depth_data[src_row * depth_frame.cols + src_col];
      const size_t point_offset = output_index * point_cloud.point_step;
      ++output_index;

      if (depth_mm == 0 || depth_mm < min_depth_mm || depth_mm > max_depth_mm) {
        WriteFloat(point_cloud.data, point_offset + x_offset, nan);
        WriteFloat(point_cloud.data, point_offset + y_offset, nan);
        WriteFloat(point_cloud.data, point_offset + z_offset, nan);
        is_dense = false;
        continue;
      }

      const float z = static_cast<float>(depth_mm) * kMillimetersToMeters;
      const float x = (static_cast<float>(src_col) - cx) * z / fx;
      const float y = (static_cast<float>(src_row) - cy) * z / fy;
      WriteFloat(point_cloud.data, point_offset + x_offset, x);
      WriteFloat(point_cloud.data, point_offset + y_offset, y);
      WriteFloat(point_cloud.data, point_offset + z_offset, z);
    }
  }
  point_cloud.is_dense = is_dense;
  return 0;
}

std::string RosDevice::FrameModeToString(deptrum::FrameMode mode) {
  std::string mode_str = {};
  switch (mode) {
    case kInvalid:
      mode_str = "kInvalid";
      break;
    case kRes320x240RgbJpeg:
      mode_str = "kRes320x240RgbJpeg";
      break;
    case kRes400x256RgbJpeg:
      mode_str = "kRes400x256RgbJpeg";
      break;
    case kRes480x640RgbJpeg:
      mode_str = "kRes480x640RgbJpeg";
      break;
    case kRes640x480RgbJpeg:
      mode_str = "kRes640x480RgbJpeg";
      break;
    case kRes800x512RgbJpeg:
      mode_str = "kRes800x512RgbJpeg";
      break;
    case kRes960x1280RgbJpeg:
      mode_str = "kRes960x1280RgbJpeg";
      break;
    case kRes1280x960RgbJpeg:
      mode_str = "kRes1280x960RgbJpeg";
      break;
    case kRes1600x1080RgbJpeg:
      mode_str = "kRes1600x1080RgbJpeg";
      break;
    case kRes320x240Ir8Bit:
      mode_str = "kRes320x240Ir8Bit";
      break;
    case kRes400x640Ir8Bit:
      mode_str = "kRes400x640Ir8Bit";
      break;
    case kRes400x640Ir16Bit:
      mode_str = "kRes400x640Ir16Bit";
      break;
    case kRes480x640Ir8Bit:
      mode_str = "kRes480x640Ir8Bit";
      break;
    case kRes480x640Ir16Bit:
      mode_str = "kRes480x640Ir16Bit";
      break;
    case kRes640x480Ir8Bit:
      mode_str = "kRes640x480Ir8Bit";
      break;
    case kRes800x1280Ir8Bit:
      mode_str = "kRes800x1280Ir8Bit";
      break;
    case kRes800x1280Ir16Bit:
      mode_str = "kRes800x1280Ir16Bit";
      break;
    case kRes240x180Depth16Bit:
      mode_str = "kRes240x180Depth16Bit";
      break;
    case kRes640x480Depth16Bit:
      mode_str = "kRes640x480Depth16Bit";
      break;
    case kRes400x640Depth16Bit:
      mode_str = "kRes400x640Depth16Bit";
      break;
    case kRes480x640Depth16Bit:
      mode_str = "kRes480x640Depth16Bit";
      break;
    case kRes800x1280Depth16Bit:
      mode_str = "kRes800x1280Depth16Bit";
      break;
    case kRes640x400RgbYuv:
      mode_str = "kRes640x400RgbYuv";
      break;
    case kRes480x300RgbYuv:
      mode_str = "kRes480x300RgbYuv";
      break;
    case kRes320x200RgbYuv:
      mode_str = "kRes320x200RgbYuv";
      break;
    case kRes650x800Ir8Bit:
      mode_str = "kRes650x800Ir8Bit";
      break;
    case kRes736x480Ir8Bit:
      mode_str = "kRes736x480Ir8Bit";
      break;
    case kRes640x400Ir8Bit:
      mode_str = "kRes640x400Ir8Bit";
      break;
    case kRes480x300Ir8Bit:
      mode_str = "kRes480x300Depth16Bit";
      break;
    case kRes1080x1920RgbJpeg:
      mode_str = "kRes1080x1920RgbJpeg";
      break;
    case kRes320x200Ir8Bit:
      mode_str = "kRes320x200Ir8Bit";
      break;

    default:
      LOG(WARNING) << "unknown frame mode!!"
                   << "mode=" << (int) mode;
  }
  return mode_str;
}

std::string RosDevice::mat_type2encoding(int mat_type) {
  switch (mat_type) {
    case CV_8UC1:
      return "mono8";
    case CV_8UC3:
      return "bgr8";
    case CV_16SC1:
      return "mono16";
    case CV_8UC4:
      return "rgba8";
    default:
      throw std::runtime_error("Unsupported encoding type");
  }
}

void RosDevice::TimestampToRos(const uint64_t& frame_timestamp_us,
                               builtin_interfaces::msg::Time& ros_time) {
  // double frame_timestamp_sec = static_cast<double>(frame_timestamp_ms) / 1000.0;
  ros_time.sec = static_cast<builtin_interfaces::msg::Time::_sec_type>(frame_timestamp_us /
                                                                       1000000);
  ros_time.nanosec = frame_timestamp_us % 1000000 * 1000;
}

void RosDevice::PrintFPS() {
  static int count = 0;
  count++;
  static auto start_getframe = std::chrono::high_resolution_clock::now();

  if (count % 10 == 0) {
    auto end_getframe = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double, std::micro> tm = end_getframe - start_getframe;

    std::cout << "fps = " << 10000000 / tm.count() << std::endl;

    start_getframe = std::chrono::high_resolution_clock::now();
  }
}

void RosDevice::DeviceConnectCb(int flag, const deptrum::DeviceInformation& device_information) {
  if (1 == flag) {
    LOG(INFO) << "Device [model=" << device_information.model.c_str()
              << ",ir_camera.serial_num=" << device_information.ir_camera.serial_number.c_str()
              << "ir_camera.pid=" << device_information.ir_camera.pid << "]connected";
    if (device_ != nullptr) {
      LOG(INFO) << "[hot plug]reset device parms";
      if (!SetDeviceParams(device_)) {
        LOG(WARNING) << "[hot plug]set device params error";
      }
    }
    hot_plug_num++;
  } else if (2 == flag) {
    LOG(INFO) << "Device [model=" << device_information.model
              << ",ir_camera.serial_num=" << device_information.ir_camera.serial_number
              << "ir_camera.pid=" << device_information.ir_camera.pid << "]disconnected";
  } else {
    LOG(WARNING) << "not known (dis)connect flag, flag=" << flag;
  }
#ifdef SYSTEM_STATUS_TRANSFORM
  if (device_ != nullptr) {
    stellar_monitor_status_.device_information_ = device_information;
    stellar_monitor_status_.device_connect_status_ = flag;
    stellar_monitor_status_.depth_ir_time_out_num_ = 0;
    stellar_monitor_status_.point_cloud_time_out_num_ = 0;
    stellar_monitor_status_.StartPublishStatus();
  }
#endif
  return;
}

void RosDevice::UpgradeProgress(int process) {
  LOG(INFO) << "upgrade progress:" << process << "percent";
}

void RosDevice::FramePublisherThread() {
  int status;
  builtin_interfaces::msg::Time capture_time;

  sensor_msgs::msg::CameraInfo rgb_camera_info;
  camera_parameters_.GetRgbCameraInfo(rgb_camera_info);

  sensor_msgs::msg::CameraInfo ir_camera_info;
  camera_parameters_.GetIrCameraInfo(ir_camera_info);

  deptrum::stream::StreamFrames frames;
  rclcpp::WallRate loop_rate(params_.ir_fps);
  // sensor_msgs::PointCloud2 colored_msg;
  while (running_ && rclcpp::ok()) {
    status = streams_->GetFrames(frames, 2000);
    if (status != 0) {
      if (status == 0x42005) {
        LOG(WARNING) << "BOOT_ORDER_" << params_.boot_order << "::Get frames timeout!";
        continue;
      } else if (status == 0x2100c) {
        LOG(WARNING) << "BOOT_ORDER_" << params_.boot_order << "::Device disconnect!";
        std::this_thread::sleep_for(std::chrono::milliseconds(2000));
        continue;
      } else {
        LOG(ERROR) << "BOOT_ORDER_" << params_.boot_order << "::Get frames error," << status;
        // rclcpp::shutdown();
        // exit(status);
        continue;
      }
    }

    for (int i = 0; i < frames.count; i++) {
      auto frame = frames.frame_ptr[i];
      TimestampToRos(frame->timestamp * 1000, capture_time);
      if (frame->frame_type == deptrum::FrameType::kRgbFrame && params_.rgb_enable) {
        status = rgb_frame_publish(*frame, capture_time);
        if (status != 0) {
          LOG(ERROR) << "BOOT_ORDER_" << params_.boot_order << "::Failed to get rgb frame";
          rclcpp::shutdown();
          exit(status);
        }
      }
      if (frame->frame_type == deptrum::FrameType::kDepthFrame) {
        if (params_.depth_enable) {
          status = depth_frame_publish(*frame, capture_time);
          if (status != 0) {
            LOG(ERROR) << "BOOT_ORDER_" << params_.boot_order << "::Failed to get depth frame";
            rclcpp::shutdown();
            exit(status);
          }
        }
        if (UseDepthOpenClPointCloudSource() && params_.point_cloud_enable) {
          sensor_msgs::msg::PointCloud2 tmp_point_cloud;
          status = DepthFrameToPointCloudRos(tmp_point_cloud, *frame);
          if (status != 0) {
            LOG(ERROR) << "Failed to build OpenCL depth point cloud frame";
            rclcpp::shutdown();
            exit(status);
          }
          tmp_point_cloud.header.stamp = capture_time;
          tmp_point_cloud.header.frame_id = camera_parameters_.depth_camera_frame_;
          pointcloud_publisher_->publish(tmp_point_cloud);
        }
      }
      if (frame->frame_type == deptrum::FrameType::kIrFrame && params_.ir_enable) {
        status = ir_frame_publish(*frame, capture_time);
        if (status != 0) {
          LOG(ERROR) << "BOOT_ORDER_" << params_.boot_order << "::Failed to get ir frame";
          rclcpp::shutdown();
          exit(status);
        }
      }
      if ((frame->frame_type == deptrum::FrameType::kRgbdPointCloudFrame ||
           frame->frame_type == deptrum::FrameType::kPointCloudFrame) &&
          params_.point_cloud_enable && UseSdkPointCloudSource()) {
        // TimestampToRos(frame->timestamp, capture_time);
        sensor_msgs::msg::PointCloud2 tmp_point_cloud;
        if (frame->frame_type == deptrum::FrameType::kPointCloudFrame) {
          status = PointCloudFrameToRos(tmp_point_cloud, *frame);
        } else if (frame->frame_type == deptrum::FrameType::kRgbdPointCloudFrame) {
          status = PointCloudFrameToColorRos(tmp_point_cloud, *frame);
        } else {
          continue;
        }
        if (status != 0) {
          LOG(ERROR) << "Failed to get point cloud frame";
          rclcpp::shutdown();
          exit(status);
        }
        tmp_point_cloud.header.stamp = capture_time;
        tmp_point_cloud.header.frame_id = camera_parameters_.depth_camera_frame_;
        pointcloud_publisher_->publish(tmp_point_cloud);
      }
    }

    if (params_.ir_enable || params_.depth_enable || params_.point_cloud_enable) {
      ir_camera_info.header.stamp = capture_time;
      ir_camerainfo_publisher_->publish(ir_camera_info);
    }

    if (params_.rgb_enable) {
      rgb_camera_info.header.stamp = capture_time;
      rgb_camerainfo_publisher_->publish(rgb_camera_info);
    }

    loop_rate.sleep();
  }
}

int RosDevice::PointCloudFrameToRos(sensor_msgs::msg::PointCloud2& point_cloud,
                                    const deptrum::stream::StreamFrame& point_frame) {
  point_cloud.is_bigendian = false;

  const size_t point_count = point_frame.size / sizeof(PointXyz<float>);
  // LOG(INFO) << "point_count=" << point_count << ","
  //           << "point_frame.size=" << point_frame.size << ","
  //           << "sizeof(PointXyz<float>)=" << sizeof(PointXyz<float>);

  sensor_msgs::PointCloud2Modifier pcd_modifier(point_cloud);
  pcd_modifier.setPointCloud2FieldsByString(1, "xyz");
  pcd_modifier.resize(point_count);

  point_cloud.height = point_frame.rows;
  point_cloud.width = point_frame.cols;
  if (static_cast<size_t>(point_cloud.height) * point_cloud.width != point_count) {
    point_cloud.height = 1;
    point_cloud.width = point_count;
  }
  point_cloud.row_step = point_cloud.point_step * point_cloud.width;

  const size_t x_offset = PointCloudFieldOffset(point_cloud, "x");
  const size_t y_offset = PointCloudFieldOffset(point_cloud, "y");
  const size_t z_offset = PointCloudFieldOffset(point_cloud, "z");
  if (x_offset == std::numeric_limits<size_t>::max() ||
      y_offset == std::numeric_limits<size_t>::max() ||
      z_offset == std::numeric_limits<size_t>::max()) {
    LOG(ERROR) << "PointCloud2 xyz fields are missing";
    return -1;
  }

  if (point_count == 0) {
    point_cloud.is_dense = true;
    return 0;
  }

  if (WantsOpenClPointCloudBackend(params_.pointcloud_backend)) {
    bool opencl_is_dense = false;
    if (TryPointCloudOpenClXyz(point_cloud,
                               point_frame,
                               point_count,
                               x_offset,
                               y_offset,
                               z_offset,
                               opencl_is_dense)) {
      point_cloud.is_dense = opencl_is_dense;
      return 0;
    }
    LogOpenClFallbackOnce(params_.pointcloud_backend);
  }

  const deptrum::PointXyz<float>* current_point = static_cast<const deptrum::PointXyz<float>*>(
      point_frame.data.get());
  const float nan = std::numeric_limits<float>::quiet_NaN();
  bool is_dense = true;
  for (size_t i = 0; i < point_count; i++) {
    const deptrum::PointXyz<float>& point = current_point[i];
    const size_t point_offset = i * point_cloud.point_step;
    if (point.z <= 0.0f) {
      WriteFloat(point_cloud.data, point_offset + x_offset, nan);
      WriteFloat(point_cloud.data, point_offset + y_offset, nan);
      WriteFloat(point_cloud.data, point_offset + z_offset, nan);
      is_dense = false;
      continue;
    }
    WriteFloat(point_cloud.data, point_offset + x_offset, point.x * kMillimetersToMeters);
    WriteFloat(point_cloud.data, point_offset + y_offset, point.y * kMillimetersToMeters);
    WriteFloat(point_cloud.data, point_offset + z_offset, point.z * kMillimetersToMeters);
  }
  point_cloud.is_dense = is_dense;
  return 0;
}

int RosDevice::PointCloudFrameToColorRos(sensor_msgs::msg::PointCloud2& point_cloud,
                                         const deptrum::stream::StreamFrame& point_frame) {
  point_cloud.is_bigendian = false;

  const size_t point_count = point_frame.size / sizeof(PointXyzRgb<float>);

  sensor_msgs::PointCloud2Modifier pcd_modifier(point_cloud);
  pcd_modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
  pcd_modifier.resize(point_count);

  point_cloud.height = point_frame.rows;
  point_cloud.width = point_frame.cols;
  if (static_cast<size_t>(point_cloud.height) * point_cloud.width != point_count) {
    point_cloud.height = 1;
    point_cloud.width = point_count;
  }
  point_cloud.row_step = point_cloud.point_step * point_cloud.width;

  const size_t x_offset = PointCloudFieldOffset(point_cloud, "x");
  const size_t y_offset = PointCloudFieldOffset(point_cloud, "y");
  const size_t z_offset = PointCloudFieldOffset(point_cloud, "z");
  const size_t rgb_offset = PointCloudFieldOffset(point_cloud, "rgb");
  if (x_offset == std::numeric_limits<size_t>::max() ||
      y_offset == std::numeric_limits<size_t>::max() ||
      z_offset == std::numeric_limits<size_t>::max() ||
      rgb_offset == std::numeric_limits<size_t>::max()) {
    LOG(ERROR) << "PointCloud2 xyz/rgb fields are missing";
    return -1;
  }

  if (point_count == 0) {
    point_cloud.is_dense = true;
    return 0;
  }

  if (WantsOpenClPointCloudBackend(params_.pointcloud_backend)) {
    bool opencl_is_dense = false;
    if (TryPointCloudOpenClXyzRgb(point_cloud,
                                  point_frame,
                                  point_count,
                                  x_offset,
                                  y_offset,
                                  z_offset,
                                  rgb_offset,
                                  opencl_is_dense)) {
      point_cloud.is_dense = opencl_is_dense;
      return 0;
    }
    LogOpenClFallbackOnce(params_.pointcloud_backend);
  }

  const deptrum::PointXyzRgb<float>* current_point = static_cast<const deptrum::PointXyzRgb<float>*>(
      point_frame.data.get());
  const float nan = std::numeric_limits<float>::quiet_NaN();
  bool is_dense = true;
  for (size_t i = 0; i < point_count; i++) {
    const deptrum::PointXyzRgb<float>& point = current_point[i];
    const size_t point_offset = i * point_cloud.point_step;

    if (point.z <= 0.0f) {
      WriteFloat(point_cloud.data, point_offset + x_offset, nan);
      WriteFloat(point_cloud.data, point_offset + y_offset, nan);
      WriteFloat(point_cloud.data, point_offset + z_offset, nan);
      WriteRgb(point_cloud.data, point_offset + rgb_offset, 0, 0, 0);
      is_dense = false;
      continue;
    }
    WriteFloat(point_cloud.data, point_offset + x_offset, point.x * kMillimetersToMeters);
    WriteFloat(point_cloud.data, point_offset + y_offset, point.y * kMillimetersToMeters);
    WriteFloat(point_cloud.data, point_offset + z_offset, point.z * kMillimetersToMeters);
    WriteRgb(point_cloud.data, point_offset + rgb_offset, point.r, point.g, point.b);
  }
  point_cloud.is_dense = is_dense;
  return 0;
}
