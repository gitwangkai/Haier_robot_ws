#include "aid_opencl_process/opencl_laser_scan_point_cloud_converter.hpp"

#include <cmath>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "rclcpp/rclcpp.hpp"

#ifndef CL_TARGET_OPENCL_VERSION
#define CL_TARGET_OPENCL_VERSION 120
#endif

#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
#include <CL/opencl.h>
#endif

namespace {

constexpr size_t kMinRangeCountForOpenCl = 512;

struct PackedTimedPoint {
  float x;
  float y;
  float z;
  float time;
};

::cartographer::sensor::PointCloudWithIntensities CpuConvertLaserScan(
    const std::vector<float>& ranges,
    const std::vector<float>& intensities,
    float angle_min,
    float angle_increment,
    float time_increment,
    float range_min,
    float range_max) {
  ::cartographer::sensor::PointCloudWithIntensities output;
  output.points.reserve(ranges.size());
  output.intensities.reserve(ranges.size());

  const bool has_intensities = !intensities.empty();
  float angle = angle_min;
  for (size_t index = 0; index < ranges.size(); ++index) {
    const float range = ranges[index];
    if (std::isfinite(range) && range_min <= range && range <= range_max) {
      const Eigen::AngleAxisf rotation(angle, Eigen::Vector3f::UnitZ());
      output.points.push_back({rotation * (range * Eigen::Vector3f::UnitX()),
                               static_cast<float>(index) * time_increment});
      output.intensities.push_back(has_intensities ? intensities[index] : 0.f);
    }
    angle += angle_increment;
  }

  return output;
}

#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
const char* kLaserScanOpenClSource = R"CLC(
__kernel void laser_scan_to_points(__global const float* ranges,
                                   __global float4* points,
                                   __global uchar* valid_flags,
                                   const uint point_count,
                                   const float angle_min,
                                   const float angle_increment,
                                   const float time_increment,
                                   const float range_min,
                                   const float range_max) {
  const uint index = get_global_id(0);
  if (index >= point_count) {
    return;
  }

  const float range = ranges[index];
  const int is_valid = isfinite(range) && range >= range_min && range <= range_max;
  valid_flags[index] = (uchar)(is_valid ? 1 : 0);
  if (!is_valid) {
    points[index] = (float4)(0.0f, 0.0f, 0.0f, 0.0f);
    return;
  }

  const float angle = mad((float)index, angle_increment, angle_min);
  const float x = range * cos(angle);
  const float y = range * sin(angle);
  points[index] = (float4)(x, y, 0.0f, (float)index * time_increment);
}
)CLC";

std::string OpenClPlatformInfoString(cl_platform_id platform,
                                     cl_platform_info param) {
  size_t size = 0;
  if (clGetPlatformInfo(platform, param, 0, nullptr, &size) != CL_SUCCESS ||
      size == 0) {
    return {};
  }

  std::string value(size, '\0');
  if (clGetPlatformInfo(platform, param, size, value.data(), nullptr) !=
      CL_SUCCESS) {
    return {};
  }

  if (!value.empty() && value.back() == '\0') {
    value.pop_back();
  }
  return value;
}

std::string OpenClDeviceInfoString(cl_device_id device, cl_device_info param) {
  size_t size = 0;
  if (clGetDeviceInfo(device, param, 0, nullptr, &size) != CL_SUCCESS ||
      size == 0) {
    return {};
  }

  std::string value(size, '\0');
  if (clGetDeviceInfo(device, param, size, value.data(), nullptr) !=
      CL_SUCCESS) {
    return {};
  }

  if (!value.empty() && value.back() == '\0') {
    value.pop_back();
  }
  return value;
}
#endif

}  // namespace

class OpenClLaserScanPointCloudConverter::Impl {
 public:
  explicit Impl(const rclcpp::Logger& logger) : logger_(logger) {}

  ~Impl() {
#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
    Release();
#endif
  }

  ::cartographer::sensor::PointCloudWithIntensities Convert(
      const std::vector<float>& ranges,
      const std::vector<float>& intensities,
      float angle_min,
      float angle_increment,
      float time_increment,
      float range_min,
      float range_max) {
    if (ranges.empty()) {
      return {};
    }

    if (!intensities.empty() && intensities.size() != ranges.size()) {
      LogRuntimeFallbackOnce(
          "Laser scan intensity count mismatch; using CPU fallback.");
      return CpuConvertLaserScan(ranges, intensities, angle_min,
                                 angle_increment, time_increment, range_min,
                                 range_max);
    }

    if (ranges.size() < kMinRangeCountForOpenCl) {
      return CpuConvertLaserScan(ranges, intensities, angle_min,
                                 angle_increment, time_increment, range_min,
                                 range_max);
    }

    std::lock_guard<std::mutex> lock(mutex_);

#ifndef AID_POINTCLOUD_FILTER_HAS_OPENCL
    LogUnavailableOnce(
        "OpenCL backend was not compiled in; using CPU laser scan conversion.");
    return CpuConvertLaserScan(ranges, intensities, angle_min,
                               angle_increment, time_increment, range_min,
                               range_max);
#else
    if (!Initialize()) {
      return CpuConvertLaserScan(ranges, intensities, angle_min,
                                 angle_increment, time_increment, range_min,
                                 range_max);
    }

    if (!PrepareBuffers(ranges.size()) || !UploadInput(ranges)) {
      LogRuntimeFallbackOnce(
          "OpenCL laser scan conversion setup failed; using CPU fallback.");
      return CpuConvertLaserScan(ranges, intensities, angle_min,
                                 angle_increment, time_increment, range_min,
                                 range_max);
    }

    cl_uint argument_index = 0;
    if (!SetArg(kernel_, argument_index, input_ranges_buffer_) ||
        !SetArg(kernel_, argument_index, output_points_buffer_) ||
        !SetArg(kernel_, argument_index, output_valid_flags_buffer_) ||
        !SetUIntArg(kernel_, argument_index, ranges.size()) ||
        !SetFloatArg(kernel_, argument_index, angle_min) ||
        !SetFloatArg(kernel_, argument_index, angle_increment) ||
        !SetFloatArg(kernel_, argument_index, time_increment) ||
        !SetFloatArg(kernel_, argument_index, range_min) ||
        !SetFloatArg(kernel_, argument_index, range_max)) {
      LogRuntimeFallbackOnce(
          "OpenCL laser scan conversion argument setup failed; using CPU fallback.");
      return CpuConvertLaserScan(ranges, intensities, angle_min,
                                 angle_increment, time_increment, range_min,
                                 range_max);
    }

    if (!RunKernel(ranges.size()) || !ReadOutput()) {
      LogRuntimeFallbackOnce(
          "OpenCL laser scan conversion execution failed; using CPU fallback.");
      return CpuConvertLaserScan(ranges, intensities, angle_min,
                                 angle_increment, time_increment, range_min,
                                 range_max);
    }

    return UnpackOutput(intensities);
#endif
  }

 private:
#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
  bool Initialize() {
    if (initialization_attempted_) {
      return initialized_;
    }
    initialization_attempted_ = true;

    cl_uint platform_count = 0;
    cl_int status = clGetPlatformIDs(0, nullptr, &platform_count);
    if (status != CL_SUCCESS || platform_count == 0) {
      RCLCPP_WARN(logger_, "OpenCL platform not found, status=%d", status);
      return false;
    }

    std::vector<cl_platform_id> platforms(platform_count);
    status = clGetPlatformIDs(platform_count, platforms.data(), nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clGetPlatformIDs failed, status=%d", status);
      return false;
    }

    cl_platform_id selected_platform = nullptr;
    for (const auto& platform : platforms) {
      cl_uint device_count = 0;
      status = clGetDeviceIDs(platform, CL_DEVICE_TYPE_GPU, 0, nullptr,
                              &device_count);
      if (status != CL_SUCCESS || device_count == 0) {
        continue;
      }

      std::vector<cl_device_id> devices(device_count);
      status = clGetDeviceIDs(platform, CL_DEVICE_TYPE_GPU, device_count,
                              devices.data(), nullptr);
      if (status == CL_SUCCESS && !devices.empty()) {
        selected_platform = platform;
        device_ = devices.front();
        break;
      }
    }

    if (device_ == nullptr) {
      RCLCPP_WARN(logger_, "OpenCL GPU device not found");
      return false;
    }

    context_ = clCreateContext(nullptr, 1, &device_, nullptr, nullptr, &status);
    if (status != CL_SUCCESS || context_ == nullptr) {
      RCLCPP_WARN(logger_, "clCreateContext failed, status=%d", status);
      return false;
    }

    queue_ = clCreateCommandQueue(context_, device_, 0, &status);
    if (status != CL_SUCCESS || queue_ == nullptr) {
      RCLCPP_WARN(logger_, "clCreateCommandQueue failed, status=%d", status);
      Release();
      return false;
    }

    const size_t source_length = std::strlen(kLaserScanOpenClSource);
    program_ = clCreateProgramWithSource(context_, 1, &kLaserScanOpenClSource,
                                         &source_length, &status);
    if (status != CL_SUCCESS || program_ == nullptr) {
      RCLCPP_WARN(logger_, "clCreateProgramWithSource failed, status=%d",
                  status);
      Release();
      return false;
    }

    status = clBuildProgram(program_, 1, &device_, nullptr, nullptr, nullptr);
    if (status != CL_SUCCESS) {
      size_t log_size = 0;
      clGetProgramBuildInfo(program_, device_, CL_PROGRAM_BUILD_LOG, 0,
                            nullptr, &log_size);
      std::string build_log(log_size, '\0');
      if (log_size > 0) {
        clGetProgramBuildInfo(program_, device_, CL_PROGRAM_BUILD_LOG, log_size,
                              build_log.data(), nullptr);
      }
      RCLCPP_WARN(logger_,
                  "OpenCL laser scan kernel build failed, status=%d, log=%s",
                  status, build_log.c_str());
      Release();
      return false;
    }

    kernel_ = clCreateKernel(program_, "laser_scan_to_points", &status);
    if (status != CL_SUCCESS || kernel_ == nullptr) {
      RCLCPP_WARN(logger_,
                  "clCreateKernel laser_scan_to_points failed, status=%d",
                  status);
      Release();
      return false;
    }

    initialized_ = true;
    RCLCPP_INFO(logger_,
                "OpenCL laser scan converter initialized: platform=%s, device=%s",
                OpenClPlatformInfoString(selected_platform, CL_PLATFORM_NAME)
                    .c_str(),
                OpenClDeviceInfoString(device_, CL_DEVICE_NAME).c_str());
    return true;
  }

  bool PrepareBuffers(size_t point_count) {
    const size_t point_bytes = point_count * sizeof(PackedTimedPoint);
    const size_t range_bytes = point_count * sizeof(float);
    const size_t valid_bytes = point_count * sizeof(cl_uchar);
    if (host_points_.size() != point_count) {
      host_points_.resize(point_count);
      host_valid_flags_.resize(point_count);
    }
    return EnsureBuffer(input_ranges_buffer_, input_ranges_capacity_,
                        CL_MEM_READ_ONLY, range_bytes) &&
           EnsureBuffer(output_points_buffer_, output_points_capacity_,
                        CL_MEM_WRITE_ONLY, point_bytes) &&
           EnsureBuffer(output_valid_flags_buffer_, output_valid_flags_capacity_,
                        CL_MEM_WRITE_ONLY, valid_bytes);
  }

  bool EnsureBuffer(cl_mem& buffer,
                    size_t& capacity,
                    cl_mem_flags flags,
                    size_t bytes) {
    if (bytes <= capacity && buffer != nullptr) {
      return true;
    }
    if (buffer != nullptr) {
      clReleaseMemObject(buffer);
      buffer = nullptr;
      capacity = 0;
    }

    cl_int status = CL_SUCCESS;
    buffer = clCreateBuffer(context_, flags, bytes, nullptr, &status);
    if (status != CL_SUCCESS || buffer == nullptr) {
      RCLCPP_WARN(logger_, "clCreateBuffer failed, bytes=%zu, status=%d", bytes,
                  status);
      return false;
    }
    capacity = bytes;
    return true;
  }

  bool UploadInput(const std::vector<float>& ranges) {
    const size_t bytes = ranges.size() * sizeof(float);
    const cl_int status = clEnqueueWriteBuffer(queue_, input_ranges_buffer_,
                                               CL_TRUE, 0, bytes, ranges.data(),
                                               0, nullptr, nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clEnqueueWriteBuffer input failed, status=%d",
                  status);
      return false;
    }
    return true;
  }

  bool SetArg(cl_kernel kernel, cl_uint& argument_index, cl_mem value) {
    const cl_int status =
        clSetKernelArg(kernel, argument_index++, sizeof(value), &value);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clSetKernelArg buffer failed, status=%d", status);
      return false;
    }
    return true;
  }

  bool SetUIntArg(cl_kernel kernel, cl_uint& argument_index, size_t value) {
    const cl_uint cl_value = static_cast<cl_uint>(value);
    const cl_int status =
        clSetKernelArg(kernel, argument_index++, sizeof(cl_value), &cl_value);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clSetKernelArg uint failed, status=%d", status);
      return false;
    }
    return true;
  }

  bool SetFloatArg(cl_kernel kernel, cl_uint& argument_index, float value) {
    const cl_int status =
        clSetKernelArg(kernel, argument_index++, sizeof(value), &value);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clSetKernelArg float failed, status=%d", status);
      return false;
    }
    return true;
  }

  bool RunKernel(size_t point_count) {
    const size_t global_work_size = point_count;
    cl_int status = clEnqueueNDRangeKernel(queue_, kernel_, 1, nullptr,
                                           &global_work_size, nullptr, 0,
                                           nullptr, nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clEnqueueNDRangeKernel failed, status=%d", status);
      return false;
    }

    status = clFinish(queue_);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clFinish failed, status=%d", status);
      return false;
    }
    return true;
  }

  bool ReadOutput() {
    const size_t point_bytes = host_points_.size() * sizeof(PackedTimedPoint);
    cl_int status = clEnqueueReadBuffer(queue_, output_points_buffer_, CL_TRUE,
                                        0, point_bytes, host_points_.data(), 0,
                                        nullptr, nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clEnqueueReadBuffer points failed, status=%d",
                  status);
      return false;
    }

    const size_t valid_bytes = host_valid_flags_.size() * sizeof(cl_uchar);
    status = clEnqueueReadBuffer(queue_, output_valid_flags_buffer_, CL_TRUE, 0,
                                 valid_bytes, host_valid_flags_.data(), 0,
                                 nullptr, nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clEnqueueReadBuffer valid flags failed, status=%d",
                  status);
      return false;
    }
    return true;
  }

  ::cartographer::sensor::PointCloudWithIntensities UnpackOutput(
      const std::vector<float>& intensities) const {
    ::cartographer::sensor::PointCloudWithIntensities output;
    output.points.reserve(host_points_.size());
    output.intensities.reserve(host_points_.size());

    const bool has_intensities = !intensities.empty();
    for (size_t index = 0; index < host_points_.size(); ++index) {
      if (host_valid_flags_[index] == 0) {
        continue;
      }

      const auto& point = host_points_[index];
      output.points.push_back(
          {Eigen::Vector3f{point.x, point.y, point.z}, point.time});
      output.intensities.push_back(has_intensities ? intensities[index] : 0.f);
    }

    return output;
  }

  void Release() {
    if (kernel_ != nullptr) {
      clReleaseKernel(kernel_);
      kernel_ = nullptr;
    }
    if (program_ != nullptr) {
      clReleaseProgram(program_);
      program_ = nullptr;
    }
    if (input_ranges_buffer_ != nullptr) {
      clReleaseMemObject(input_ranges_buffer_);
      input_ranges_buffer_ = nullptr;
      input_ranges_capacity_ = 0;
    }
    if (output_points_buffer_ != nullptr) {
      clReleaseMemObject(output_points_buffer_);
      output_points_buffer_ = nullptr;
      output_points_capacity_ = 0;
    }
    if (output_valid_flags_buffer_ != nullptr) {
      clReleaseMemObject(output_valid_flags_buffer_);
      output_valid_flags_buffer_ = nullptr;
      output_valid_flags_capacity_ = 0;
    }
    if (queue_ != nullptr) {
      clReleaseCommandQueue(queue_);
      queue_ = nullptr;
    }
    if (context_ != nullptr) {
      clReleaseContext(context_);
      context_ = nullptr;
    }
    device_ = nullptr;
    initialized_ = false;
  }
#endif

  void LogUnavailableOnce(const char* message) {
    if (unavailable_logged_) {
      return;
    }
    unavailable_logged_ = true;
    RCLCPP_INFO(logger_, "%s", message);
  }

  void LogRuntimeFallbackOnce(const char* message) {
    if (runtime_fallback_logged_) {
      return;
    }
    runtime_fallback_logged_ = true;
    RCLCPP_WARN(logger_, "%s", message);
  }

  rclcpp::Logger logger_;
  std::mutex mutex_;
  bool unavailable_logged_ = false;
  bool runtime_fallback_logged_ = false;

#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
  bool initialization_attempted_ = false;
  bool initialized_ = false;
  cl_context context_ = nullptr;
  cl_command_queue queue_ = nullptr;
  cl_program program_ = nullptr;
  cl_kernel kernel_ = nullptr;
  cl_device_id device_ = nullptr;
  cl_mem input_ranges_buffer_ = nullptr;
  cl_mem output_points_buffer_ = nullptr;
  cl_mem output_valid_flags_buffer_ = nullptr;
  size_t input_ranges_capacity_ = 0;
  size_t output_points_capacity_ = 0;
  size_t output_valid_flags_capacity_ = 0;
  std::vector<PackedTimedPoint> host_points_;
  std::vector<cl_uchar> host_valid_flags_;
#endif
};

OpenClLaserScanPointCloudConverter::OpenClLaserScanPointCloudConverter(
    const rclcpp::Logger& logger)
    : impl_(std::make_unique<Impl>(logger)) {}

OpenClLaserScanPointCloudConverter::~OpenClLaserScanPointCloudConverter() =
    default;

::cartographer::sensor::PointCloudWithIntensities
OpenClLaserScanPointCloudConverter::Convert(const std::vector<float>& ranges,
                                            const std::vector<float>& intensities,
                                            float angle_min,
                                            float angle_increment,
                                            float time_increment,
                                            float range_min,
                                            float range_max) {
  return impl_->Convert(ranges, intensities, angle_min, angle_increment,
                        time_increment, range_min, range_max);
}