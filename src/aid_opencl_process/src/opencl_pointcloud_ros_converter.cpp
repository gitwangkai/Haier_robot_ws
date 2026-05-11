#include "aid_opencl_process/opencl_pointcloud_ros_converter.hpp"

#include <cstring>
#include <limits>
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

#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
const char* kPointCloudOpenClSource = R"CLC(
#define DEPTRUM_NAN as_float(0x7fc00000U)

inline void clear_point(__global uchar* output, uint output_base, uint output_step) {
  for (uint byte_index = 0; byte_index < output_step; ++byte_index) {
    output[output_base + byte_index] = (uchar)0;
  }
}

inline float read_float_at(__global const uchar* input, uint offset) {
  return *(__global const float*)(input + offset);
}

inline void write_float_at(__global uchar* output, uint offset, float value) {
  *(__global float*)(output + offset) = value;
}

inline void write_rgb_at(__global uchar* output, uint offset, uchar r, uchar g, uchar b) {
  *(__global uint*)(output + offset) = ((uint)r << 16) | ((uint)g << 8) | (uint)b;
}

__kernel void deptrum_xyz_to_ros(__global const uchar* input,
                                 __global uchar* output,
                                 const uint point_count,
                                 const uint input_step,
                                 const uint input_x_offset,
                                 const uint input_y_offset,
                                 const uint input_z_offset,
                                 const uint output_step,
                                 const uint output_x_offset,
                                 const uint output_y_offset,
                                 const uint output_z_offset,
                                 volatile __global uint* invalid_count) {
  const uint index = get_global_id(0);
  if (index >= point_count) {
    return;
  }

  const uint input_base = index * input_step;
  const uint output_base = index * output_step;
  clear_point(output, output_base, output_step);

  const float x = read_float_at(input, input_base + input_x_offset);
  const float y = read_float_at(input, input_base + input_y_offset);
  const float z = read_float_at(input, input_base + input_z_offset);

  if (z <= 0.0f) {
    write_float_at(output, output_base + output_x_offset, DEPTRUM_NAN);
    write_float_at(output, output_base + output_y_offset, DEPTRUM_NAN);
    write_float_at(output, output_base + output_z_offset, DEPTRUM_NAN);
    atomic_inc(invalid_count);
    return;
  }

  write_float_at(output, output_base + output_x_offset, x * 0.001f);
  write_float_at(output, output_base + output_y_offset, y * 0.001f);
  write_float_at(output, output_base + output_z_offset, z * 0.001f);
}

__kernel void deptrum_xyzrgb_to_ros(__global const uchar* input,
                                    __global uchar* output,
                                    const uint point_count,
                                    const uint input_step,
                                    const uint input_x_offset,
                                    const uint input_y_offset,
                                    const uint input_z_offset,
                                    const uint input_r_offset,
                                    const uint input_g_offset,
                                    const uint input_b_offset,
                                    const uint output_step,
                                    const uint output_x_offset,
                                    const uint output_y_offset,
                                    const uint output_z_offset,
                                    const uint output_rgb_offset,
                                    volatile __global uint* invalid_count) {
  const uint index = get_global_id(0);
  if (index >= point_count) {
    return;
  }

  const uint input_base = index * input_step;
  const uint output_base = index * output_step;
  clear_point(output, output_base, output_step);

  const float x = read_float_at(input, input_base + input_x_offset);
  const float y = read_float_at(input, input_base + input_y_offset);
  const float z = read_float_at(input, input_base + input_z_offset);
  const uchar r = input[input_base + input_r_offset];
  const uchar g = input[input_base + input_g_offset];
  const uchar b = input[input_base + input_b_offset];

  if (z <= 0.0f) {
    write_float_at(output, output_base + output_x_offset, DEPTRUM_NAN);
    write_float_at(output, output_base + output_y_offset, DEPTRUM_NAN);
    write_float_at(output, output_base + output_z_offset, DEPTRUM_NAN);
    write_rgb_at(output, output_base + output_rgb_offset, 0, 0, 0);
    atomic_inc(invalid_count);
    return;
  }

  write_float_at(output, output_base + output_x_offset, x * 0.001f);
  write_float_at(output, output_base + output_y_offset, y * 0.001f);
  write_float_at(output, output_base + output_z_offset, z * 0.001f);
  write_rgb_at(output, output_base + output_rgb_offset, r, g, b);
}

__kernel void deptrum_depth16_to_ros_xyz(__global const ushort* depth,
                                         __global uchar* output,
                                         const uint output_point_count,
                                         const uint depth_cols,
                                         const uint depth_rows,
                                         const uint depth_step_pixels,
                                         const uint output_cols,
                                         const uint output_step,
                                         const uint output_x_offset,
                                         const uint output_y_offset,
                                         const uint output_z_offset,
                                         const uint min_depth_mm,
                                         const uint max_depth_mm,
                                         const float fx,
                                         const float fy,
                                         const float cx,
                                         const float cy,
                                         volatile __global uint* invalid_count) {
  const uint index = get_global_id(0);
  if (index >= output_point_count) {
    return;
  }

  const uint output_base = index * output_step;
  clear_point(output, output_base, output_step);

  const uint output_col = index % output_cols;
  const uint output_row = index / output_cols;
  const uint src_col = output_col * depth_step_pixels;
  const uint src_row = output_row * depth_step_pixels;

  if (src_col >= depth_cols || src_row >= depth_rows) {
    write_float_at(output, output_base + output_x_offset, DEPTRUM_NAN);
    write_float_at(output, output_base + output_y_offset, DEPTRUM_NAN);
    write_float_at(output, output_base + output_z_offset, DEPTRUM_NAN);
    atomic_inc(invalid_count);
    return;
  }

  const uint depth_mm = (uint)depth[src_row * depth_cols + src_col];
  if (depth_mm == 0 || depth_mm < min_depth_mm || depth_mm > max_depth_mm) {
    write_float_at(output, output_base + output_x_offset, DEPTRUM_NAN);
    write_float_at(output, output_base + output_y_offset, DEPTRUM_NAN);
    write_float_at(output, output_base + output_z_offset, DEPTRUM_NAN);
    atomic_inc(invalid_count);
    return;
  }

  const float z = (float)depth_mm * 0.001f;
  const float x = (((float)src_col) - cx) * z / fx;
  const float y = (((float)src_row) - cy) * z / fy;

  write_float_at(output, output_base + output_x_offset, x);
  write_float_at(output, output_base + output_y_offset, y);
  write_float_at(output, output_base + output_z_offset, z);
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
  if (clGetPlatformInfo(platform, param, size, &value[0], nullptr) !=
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
  if (clGetDeviceInfo(device, param, size, &value[0], nullptr) != CL_SUCCESS) {
    return {};
  }
  if (!value.empty() && value.back() == '\0') {
    value.pop_back();
  }
  return value;
}
#endif

}  // namespace

class OpenClPointCloudRosConverter::Impl {
 public:
  explicit Impl(const rclcpp::Logger& logger) : logger_(logger) {}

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
                  bool& is_dense) {
#ifndef AID_POINTCLOUD_FILTER_HAS_OPENCL
    LogUnavailableOnce(
        "OpenCL backend was not compiled in; using CPU point cloud conversion.");
    (void)point_cloud;
    (void)input_data;
    (void)point_count;
    (void)input_step;
    (void)input_x_offset;
    (void)input_y_offset;
    (void)input_z_offset;
    (void)output_x_offset;
    (void)output_y_offset;
    (void)output_z_offset;
    (void)is_dense;
    return false;
#else
    if (!Initialize()) {
      return false;
    }

    const size_t input_bytes = point_count * input_step;
    if (!PrepareBuffers(input_bytes, point_cloud.data.size())) {
      return false;
    }

    cl_uint argument_index = 0;
    if (!BeginKernel(input_data, input_bytes) ||
        !SetArg(xyz_kernel_, argument_index, input_buffer_) ||
        !SetArg(xyz_kernel_, argument_index, output_buffer_) ||
        !SetUIntArg(xyz_kernel_, argument_index, point_count) ||
        !SetUIntArg(xyz_kernel_, argument_index, input_step) ||
        !SetUIntArg(xyz_kernel_, argument_index, input_x_offset) ||
        !SetUIntArg(xyz_kernel_, argument_index, input_y_offset) ||
        !SetUIntArg(xyz_kernel_, argument_index, input_z_offset) ||
        !SetUIntArg(xyz_kernel_, argument_index, point_cloud.point_step) ||
        !SetUIntArg(xyz_kernel_, argument_index, output_x_offset) ||
        !SetUIntArg(xyz_kernel_, argument_index, output_y_offset) ||
        !SetUIntArg(xyz_kernel_, argument_index, output_z_offset) ||
        !SetArg(xyz_kernel_, argument_index, invalid_count_buffer_)) {
      return false;
    }

    return FinishKernel(xyz_kernel_, point_count, point_cloud.data, is_dense);
#endif
  }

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
                     bool& is_dense) {
#ifndef AID_POINTCLOUD_FILTER_HAS_OPENCL
    LogUnavailableOnce(
        "OpenCL backend was not compiled in; using CPU point cloud conversion.");
    (void)point_cloud;
    (void)input_data;
    (void)point_count;
    (void)input_step;
    (void)input_x_offset;
    (void)input_y_offset;
    (void)input_z_offset;
    (void)input_r_offset;
    (void)input_g_offset;
    (void)input_b_offset;
    (void)output_x_offset;
    (void)output_y_offset;
    (void)output_z_offset;
    (void)output_rgb_offset;
    (void)is_dense;
    return false;
#else
    if (!Initialize()) {
      return false;
    }

    const size_t input_bytes = point_count * input_step;
    if (!PrepareBuffers(input_bytes, point_cloud.data.size())) {
      return false;
    }

    cl_uint argument_index = 0;
    if (!BeginKernel(input_data, input_bytes) ||
        !SetArg(xyzrgb_kernel_, argument_index, input_buffer_) ||
        !SetArg(xyzrgb_kernel_, argument_index, output_buffer_) ||
        !SetUIntArg(xyzrgb_kernel_, argument_index, point_count) ||
        !SetUIntArg(xyzrgb_kernel_, argument_index, input_step) ||
        !SetUIntArg(xyzrgb_kernel_, argument_index, input_x_offset) ||
        !SetUIntArg(xyzrgb_kernel_, argument_index, input_y_offset) ||
        !SetUIntArg(xyzrgb_kernel_, argument_index, input_z_offset) ||
        !SetUIntArg(xyzrgb_kernel_, argument_index, input_r_offset) ||
        !SetUIntArg(xyzrgb_kernel_, argument_index, input_g_offset) ||
        !SetUIntArg(xyzrgb_kernel_, argument_index, input_b_offset) ||
        !SetUIntArg(xyzrgb_kernel_, argument_index, point_cloud.point_step) ||
        !SetUIntArg(xyzrgb_kernel_, argument_index, output_x_offset) ||
        !SetUIntArg(xyzrgb_kernel_, argument_index, output_y_offset) ||
        !SetUIntArg(xyzrgb_kernel_, argument_index, output_z_offset) ||
        !SetUIntArg(xyzrgb_kernel_, argument_index, output_rgb_offset) ||
        !SetArg(xyzrgb_kernel_, argument_index, invalid_count_buffer_)) {
      return false;
    }

    return FinishKernel(xyzrgb_kernel_, point_count, point_cloud.data,
                        is_dense);
#endif
  }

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
                    bool& is_dense) {
#ifndef AID_POINTCLOUD_FILTER_HAS_OPENCL
    LogUnavailableOnce(
        "OpenCL backend was not compiled in; using CPU point cloud conversion.");
    (void)point_cloud;
    (void)depth_data;
    (void)output_point_count;
    (void)depth_cols;
    (void)depth_rows;
    (void)depth_step_pixels;
    (void)output_cols;
    (void)min_depth_mm;
    (void)max_depth_mm;
    (void)fx;
    (void)fy;
    (void)cx;
    (void)cy;
    (void)output_x_offset;
    (void)output_y_offset;
    (void)output_z_offset;
    (void)is_dense;
    return false;
#else
    if (!Initialize()) {
      return false;
    }

    const size_t input_bytes = static_cast<size_t>(depth_cols) * depth_rows *
                               sizeof(uint16_t);
    if (!PrepareBuffers(input_bytes, point_cloud.data.size())) {
      return false;
    }

    cl_uint argument_index = 0;
    if (!BeginKernel(depth_data, input_bytes) ||
        !SetArg(depth_kernel_, argument_index, input_buffer_) ||
        !SetArg(depth_kernel_, argument_index, output_buffer_) ||
        !SetUIntArg(depth_kernel_, argument_index, output_point_count) ||
        !SetUIntArg(depth_kernel_, argument_index, depth_cols) ||
        !SetUIntArg(depth_kernel_, argument_index, depth_rows) ||
        !SetUIntArg(depth_kernel_, argument_index, depth_step_pixels) ||
        !SetUIntArg(depth_kernel_, argument_index, output_cols) ||
        !SetUIntArg(depth_kernel_, argument_index, point_cloud.point_step) ||
        !SetUIntArg(depth_kernel_, argument_index, output_x_offset) ||
        !SetUIntArg(depth_kernel_, argument_index, output_y_offset) ||
        !SetUIntArg(depth_kernel_, argument_index, output_z_offset) ||
        !SetUIntArg(depth_kernel_, argument_index, min_depth_mm) ||
        !SetUIntArg(depth_kernel_, argument_index, max_depth_mm) ||
        !SetFloatArg(depth_kernel_, argument_index, fx) ||
        !SetFloatArg(depth_kernel_, argument_index, fy) ||
        !SetFloatArg(depth_kernel_, argument_index, cx) ||
        !SetFloatArg(depth_kernel_, argument_index, cy) ||
        !SetArg(depth_kernel_, argument_index, invalid_count_buffer_)) {
      return false;
    }

    return FinishKernel(depth_kernel_, output_point_count, point_cloud.data,
                        is_dense);
#endif
  }

 private:
  void LogUnavailableOnce(const char* message) {
    if (logged_unavailable_) {
      return;
    }
    logged_unavailable_ = true;
    RCLCPP_WARN(logger_, "%s", message);
  }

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

    const size_t source_length = std::strlen(kPointCloudOpenClSource);
    program_ = clCreateProgramWithSource(context_, 1, &kPointCloudOpenClSource,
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
      clGetProgramBuildInfo(program_, device_, CL_PROGRAM_BUILD_LOG, 0, nullptr,
                            &log_size);
      std::string build_log(log_size, '\0');
      if (log_size > 0) {
        clGetProgramBuildInfo(program_, device_, CL_PROGRAM_BUILD_LOG, log_size,
                              &build_log[0], nullptr);
      }
      RCLCPP_WARN(logger_,
                  "OpenCL point cloud kernel build failed, status=%d, log=%s",
                  status, build_log.c_str());
      Release();
      return false;
    }

    xyz_kernel_ = clCreateKernel(program_, "deptrum_xyz_to_ros", &status);
    if (status != CL_SUCCESS || xyz_kernel_ == nullptr) {
      RCLCPP_WARN(logger_,
                  "clCreateKernel deptrum_xyz_to_ros failed, status=%d", status);
      Release();
      return false;
    }

    xyzrgb_kernel_ = clCreateKernel(program_, "deptrum_xyzrgb_to_ros", &status);
    if (status != CL_SUCCESS || xyzrgb_kernel_ == nullptr) {
      RCLCPP_WARN(logger_,
                  "clCreateKernel deptrum_xyzrgb_to_ros failed, status=%d",
                  status);
      Release();
      return false;
    }

    depth_kernel_ = clCreateKernel(program_, "deptrum_depth16_to_ros_xyz",
                                   &status);
    if (status != CL_SUCCESS || depth_kernel_ == nullptr) {
      RCLCPP_WARN(logger_,
                  "clCreateKernel deptrum_depth16_to_ros_xyz failed, status=%d",
                  status);
      Release();
      return false;
    }

    initialized_ = true;
    RCLCPP_INFO(logger_,
                "OpenCL point cloud converter initialized: platform=%s, device=%s",
                OpenClPlatformInfoString(selected_platform, CL_PLATFORM_NAME)
                    .c_str(),
                OpenClDeviceInfoString(device_, CL_DEVICE_NAME).c_str());
    return true;
  }

  bool PrepareBuffers(size_t input_bytes, size_t output_bytes) {
    return EnsureBuffer(input_buffer_, input_capacity_, CL_MEM_READ_ONLY,
                        input_bytes) &&
           EnsureBuffer(output_buffer_, output_capacity_, CL_MEM_READ_WRITE,
                        output_bytes) &&
           EnsureBuffer(invalid_count_buffer_, invalid_count_capacity_,
                        CL_MEM_READ_WRITE, sizeof(cl_uint));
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

  bool BeginKernel(const void* input_data, size_t input_bytes) {
    cl_int status = clEnqueueWriteBuffer(queue_, input_buffer_, CL_TRUE, 0,
                                         input_bytes, input_data, 0, nullptr,
                                         nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clEnqueueWriteBuffer input failed, status=%d",
                  status);
      return false;
    }

    const cl_uint zero = 0;
    status = clEnqueueWriteBuffer(queue_, invalid_count_buffer_, CL_TRUE, 0,
                                  sizeof(zero), &zero, 0, nullptr, nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_,
                  "clEnqueueWriteBuffer invalid count failed, status=%d",
                  status);
      return false;
    }
    return true;
  }

  bool FinishKernel(cl_kernel kernel,
                    size_t point_count,
                    std::vector<uint8_t>& output_data,
                    bool& is_dense) {
    const size_t global_work_size = point_count;
    cl_int status = clEnqueueNDRangeKernel(queue_, kernel, 1, nullptr,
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

    status = clEnqueueReadBuffer(queue_, output_buffer_, CL_TRUE, 0,
                                 output_data.size(), output_data.data(), 0,
                                 nullptr, nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clEnqueueReadBuffer output failed, status=%d",
                  status);
      return false;
    }

    cl_uint invalid_count = 0;
    status = clEnqueueReadBuffer(queue_, invalid_count_buffer_, CL_TRUE, 0,
                                 sizeof(invalid_count), &invalid_count, 0,
                                 nullptr, nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_,
                  "clEnqueueReadBuffer invalid count failed, status=%d",
                  status);
      return false;
    }
    is_dense = invalid_count == 0;
    return true;
  }

  bool SetArg(cl_kernel kernel, cl_uint& argument_index, cl_mem buffer) {
    const cl_int status =
        clSetKernelArg(kernel, argument_index, sizeof(buffer), &buffer);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clSetKernelArg failed, index=%u, status=%d",
                  argument_index, status);
      return false;
    }
    ++argument_index;
    return true;
  }

  bool SetUIntArg(cl_kernel kernel, cl_uint& argument_index, size_t value) {
    if (value > std::numeric_limits<cl_uint>::max()) {
      RCLCPP_WARN(logger_, "OpenCL argument is too large for cl_uint, value=%zu",
                  value);
      return false;
    }
    const cl_uint arg_value = static_cast<cl_uint>(value);
    const cl_int status =
        clSetKernelArg(kernel, argument_index, sizeof(arg_value), &arg_value);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clSetKernelArg failed, index=%u, status=%d",
                  argument_index, status);
      return false;
    }
    ++argument_index;
    return true;
  }

  bool SetFloatArg(cl_kernel kernel, cl_uint& argument_index, float value) {
    const cl_int status =
        clSetKernelArg(kernel, argument_index, sizeof(value), &value);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clSetKernelArg failed, index=%u, status=%d",
                  argument_index, status);
      return false;
    }
    ++argument_index;
    return true;
  }

  void Release() {
    if (input_buffer_ != nullptr) {
      clReleaseMemObject(input_buffer_);
      input_buffer_ = nullptr;
    }
    if (output_buffer_ != nullptr) {
      clReleaseMemObject(output_buffer_);
      output_buffer_ = nullptr;
    }
    if (invalid_count_buffer_ != nullptr) {
      clReleaseMemObject(invalid_count_buffer_);
      invalid_count_buffer_ = nullptr;
    }
    if (xyz_kernel_ != nullptr) {
      clReleaseKernel(xyz_kernel_);
      xyz_kernel_ = nullptr;
    }
    if (xyzrgb_kernel_ != nullptr) {
      clReleaseKernel(xyzrgb_kernel_);
      xyzrgb_kernel_ = nullptr;
    }
    if (depth_kernel_ != nullptr) {
      clReleaseKernel(depth_kernel_);
      depth_kernel_ = nullptr;
    }
    if (program_ != nullptr) {
      clReleaseProgram(program_);
      program_ = nullptr;
    }
    if (queue_ != nullptr) {
      clReleaseCommandQueue(queue_);
      queue_ = nullptr;
    }
    if (context_ != nullptr) {
      clReleaseContext(context_);
      context_ = nullptr;
    }
    input_capacity_ = 0;
    output_capacity_ = 0;
    invalid_count_capacity_ = 0;
    initialized_ = false;
  }
#endif

  rclcpp::Logger logger_;
  bool logged_unavailable_ = false;

#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
  bool initialization_attempted_ = false;
  bool initialized_ = false;
  cl_device_id device_ = nullptr;
  cl_context context_ = nullptr;
  cl_command_queue queue_ = nullptr;
  cl_program program_ = nullptr;
  cl_kernel xyz_kernel_ = nullptr;
  cl_kernel xyzrgb_kernel_ = nullptr;
  cl_kernel depth_kernel_ = nullptr;
  cl_mem input_buffer_ = nullptr;
  cl_mem output_buffer_ = nullptr;
  cl_mem invalid_count_buffer_ = nullptr;
  size_t input_capacity_ = 0;
  size_t output_capacity_ = 0;
  size_t invalid_count_capacity_ = 0;
#endif
};

OpenClPointCloudRosConverter::OpenClPointCloudRosConverter(
    const rclcpp::Logger& logger)
    : impl_(std::make_unique<Impl>(logger)) {}

OpenClPointCloudRosConverter::~OpenClPointCloudRosConverter() = default;

bool OpenClPointCloudRosConverter::ConvertXyz(
    sensor_msgs::msg::PointCloud2& point_cloud,
    const void* input_data,
    size_t point_count,
    size_t input_step,
    size_t input_x_offset,
    size_t input_y_offset,
    size_t input_z_offset,
    size_t output_x_offset,
    size_t output_y_offset,
    size_t output_z_offset,
    bool& is_dense) {
  return impl_->ConvertXyz(point_cloud, input_data, point_count, input_step,
                           input_x_offset, input_y_offset, input_z_offset,
                           output_x_offset, output_y_offset, output_z_offset,
                           is_dense);
}

bool OpenClPointCloudRosConverter::ConvertXyzRgb(
    sensor_msgs::msg::PointCloud2& point_cloud,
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
    bool& is_dense) {
  return impl_->ConvertXyzRgb(
      point_cloud, input_data, point_count, input_step, input_x_offset,
      input_y_offset, input_z_offset, input_r_offset, input_g_offset,
      input_b_offset, output_x_offset, output_y_offset, output_z_offset,
      output_rgb_offset, is_dense);
}

bool OpenClPointCloudRosConverter::ConvertDepth(
    sensor_msgs::msg::PointCloud2& point_cloud,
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
    bool& is_dense) {
  return impl_->ConvertDepth(point_cloud, depth_data, output_point_count,
                             depth_cols, depth_rows, depth_step_pixels,
                             output_cols, min_depth_mm, max_depth_mm, fx, fy,
                             cx, cy, output_x_offset, output_y_offset,
                             output_z_offset, is_dense);
}
