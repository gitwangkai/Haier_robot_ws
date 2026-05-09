#include "aid_opencl_process/opencl_timed_point_cloud_transformer.hpp"

#include <cstring>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#ifndef CL_TARGET_OPENCL_VERSION
#define CL_TARGET_OPENCL_VERSION 120
#endif

#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
#include <CL/opencl.h>
#endif

namespace {

constexpr size_t kMinPointCountForOpenCl = 512;

struct PackedTimedPoint {
  float x;
  float y;
  float z;
  float time;
};

::cartographer::sensor::TimedPointCloud CpuTransformTimedPointCloud(
    const ::cartographer::sensor::TimedPointCloud& input,
    const ::cartographer::transform::Rigid3f& transform) {
  return ::cartographer::sensor::TransformTimedPointCloud(input, transform);
}

#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
const char* kTimedPointCloudTransformOpenClSource = R"CLC(
__kernel void transform_timed_points(__global const float4* input,
                                     __global float4* output,
                                     const uint point_count,
                                     const float r00,
                                     const float r01,
                                     const float r02,
                                     const float r10,
                                     const float r11,
                                     const float r12,
                                     const float r20,
                                     const float r21,
                                     const float r22,
                                     const float tx,
                                     const float ty,
                                     const float tz) {
  const uint index = get_global_id(0);
  if (index >= point_count) {
    return;
  }

  const float4 point = input[index];
  output[index] = (float4)(r00 * point.x + r01 * point.y + r02 * point.z + tx,
                           r10 * point.x + r11 * point.y + r12 * point.z + ty,
                           r20 * point.x + r21 * point.y + r22 * point.z + tz,
                           point.w);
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

class OpenClTimedPointCloudTransformer::Impl {
 public:
  explicit Impl(const rclcpp::Logger& logger) : logger_(logger) {}

  ::cartographer::sensor::TimedPointCloud Transform(
      const ::cartographer::sensor::TimedPointCloud& input,
      const ::cartographer::transform::Rigid3f& transform) {
    if (input.empty()) {
      return {};
    }

    if (input.size() < kMinPointCountForOpenCl) {
      return CpuTransformTimedPointCloud(input, transform);
    }

    std::lock_guard<std::mutex> lock(mutex_);

#ifndef AID_POINTCLOUD_FILTER_HAS_OPENCL
    LogUnavailableOnce(
        "OpenCL backend was not compiled in; using CPU timed point cloud transform.");
    return CpuTransformTimedPointCloud(input, transform);
#else
    if (!Initialize()) {
      return CpuTransformTimedPointCloud(input, transform);
    }

    if (!PrepareBuffers(input.size()) || !PackInput(input) || !UploadInput()) {
      LogRuntimeFallbackOnce(
          "OpenCL timed point cloud transform setup failed; using CPU fallback.");
      return CpuTransformTimedPointCloud(input, transform);
    }

    const Eigen::Matrix3f rotation = transform.rotation().toRotationMatrix();
    const Eigen::Vector3f translation = transform.translation();
    cl_uint argument_index = 0;
    if (!SetArg(transform_kernel_, argument_index, input_buffer_) ||
        !SetArg(transform_kernel_, argument_index, output_buffer_) ||
        !SetUIntArg(transform_kernel_, argument_index, input.size()) ||
        !SetFloatArg(transform_kernel_, argument_index, rotation(0, 0)) ||
        !SetFloatArg(transform_kernel_, argument_index, rotation(0, 1)) ||
        !SetFloatArg(transform_kernel_, argument_index, rotation(0, 2)) ||
        !SetFloatArg(transform_kernel_, argument_index, rotation(1, 0)) ||
        !SetFloatArg(transform_kernel_, argument_index, rotation(1, 1)) ||
        !SetFloatArg(transform_kernel_, argument_index, rotation(1, 2)) ||
        !SetFloatArg(transform_kernel_, argument_index, rotation(2, 0)) ||
        !SetFloatArg(transform_kernel_, argument_index, rotation(2, 1)) ||
        !SetFloatArg(transform_kernel_, argument_index, rotation(2, 2)) ||
        !SetFloatArg(transform_kernel_, argument_index, translation.x()) ||
        !SetFloatArg(transform_kernel_, argument_index, translation.y()) ||
        !SetFloatArg(transform_kernel_, argument_index, translation.z())) {
      LogRuntimeFallbackOnce(
          "OpenCL timed point cloud transform argument setup failed; using CPU fallback.");
      return CpuTransformTimedPointCloud(input, transform);
    }

    if (!RunKernel(input.size()) || !ReadOutput()) {
      LogRuntimeFallbackOnce(
          "OpenCL timed point cloud transform execution failed; using CPU fallback.");
      return CpuTransformTimedPointCloud(input, transform);
    }

    return UnpackOutput();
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

    const size_t source_length =
        std::strlen(kTimedPointCloudTransformOpenClSource);
    program_ = clCreateProgramWithSource(
        context_, 1, &kTimedPointCloudTransformOpenClSource, &source_length,
        &status);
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
                  "OpenCL timed point cloud kernel build failed, status=%d, log=%s",
                  status, build_log.c_str());
      Release();
      return false;
    }

    transform_kernel_ =
        clCreateKernel(program_, "transform_timed_points", &status);
    if (status != CL_SUCCESS || transform_kernel_ == nullptr) {
      RCLCPP_WARN(logger_,
                  "clCreateKernel transform_timed_points failed, status=%d",
                  status);
      Release();
      return false;
    }

    initialized_ = true;
    RCLCPP_INFO(logger_,
                "OpenCL timed point cloud transformer initialized: platform=%s, device=%s",
                OpenClPlatformInfoString(selected_platform, CL_PLATFORM_NAME)
                    .c_str(),
                OpenClDeviceInfoString(device_, CL_DEVICE_NAME).c_str());
    return true;
  }

  bool PrepareBuffers(size_t point_count) {
    const size_t bytes = point_count * sizeof(PackedTimedPoint);
    if (host_input_.size() != point_count) {
      host_input_.resize(point_count);
      host_output_.resize(point_count);
    }
    return EnsureBuffer(input_buffer_, input_capacity_, CL_MEM_READ_ONLY,
                        bytes) &&
           EnsureBuffer(output_buffer_, output_capacity_, CL_MEM_WRITE_ONLY,
                        bytes);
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

  bool PackInput(const ::cartographer::sensor::TimedPointCloud& input) {
    if (host_input_.size() != input.size()) {
      return false;
    }
    for (size_t index = 0; index < input.size(); ++index) {
      const auto& point = input[index];
      host_input_[index] = PackedTimedPoint{point.position.x(),
                                            point.position.y(),
                                            point.position.z(), point.time};
    }
    return true;
  }

  bool UploadInput() {
    const size_t bytes = host_input_.size() * sizeof(PackedTimedPoint);
    const cl_int status = clEnqueueWriteBuffer(queue_, input_buffer_, CL_TRUE, 0,
                                               bytes, host_input_.data(), 0,
                                               nullptr, nullptr);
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
    cl_int status = clEnqueueNDRangeKernel(queue_, transform_kernel_, 1,
                                           nullptr, &global_work_size, nullptr,
                                           0, nullptr, nullptr);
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
    const size_t bytes = host_output_.size() * sizeof(PackedTimedPoint);
    const cl_int status = clEnqueueReadBuffer(queue_, output_buffer_, CL_TRUE, 0,
                                              bytes, host_output_.data(), 0,
                                              nullptr, nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clEnqueueReadBuffer output failed, status=%d",
                  status);
      return false;
    }
    return true;
  }

  ::cartographer::sensor::TimedPointCloud UnpackOutput() const {
    ::cartographer::sensor::TimedPointCloud output;
    output.reserve(host_output_.size());
    for (const auto& point : host_output_) {
      output.push_back({Eigen::Vector3f{point.x, point.y, point.z}, point.time});
    }
    return output;
  }

  void Release() {
    if (transform_kernel_ != nullptr) {
      clReleaseKernel(transform_kernel_);
      transform_kernel_ = nullptr;
    }
    if (program_ != nullptr) {
      clReleaseProgram(program_);
      program_ = nullptr;
    }
    if (input_buffer_ != nullptr) {
      clReleaseMemObject(input_buffer_);
      input_buffer_ = nullptr;
      input_capacity_ = 0;
    }
    if (output_buffer_ != nullptr) {
      clReleaseMemObject(output_buffer_);
      output_buffer_ = nullptr;
      output_capacity_ = 0;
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
  cl_kernel transform_kernel_ = nullptr;
  cl_device_id device_ = nullptr;
  cl_mem input_buffer_ = nullptr;
  cl_mem output_buffer_ = nullptr;
  size_t input_capacity_ = 0;
  size_t output_capacity_ = 0;
  std::vector<PackedTimedPoint> host_input_;
  std::vector<PackedTimedPoint> host_output_;
#endif
};

OpenClTimedPointCloudTransformer::OpenClTimedPointCloudTransformer(
    const rclcpp::Logger& logger)
    : impl_(std::make_unique<Impl>(logger)) {}

OpenClTimedPointCloudTransformer::~OpenClTimedPointCloudTransformer() = default;

::cartographer::sensor::TimedPointCloud
OpenClTimedPointCloudTransformer::Transform(
    const ::cartographer::sensor::TimedPointCloud& input,
    const ::cartographer::transform::Rigid3f& transform) {
  return impl_->Transform(input, transform);
}