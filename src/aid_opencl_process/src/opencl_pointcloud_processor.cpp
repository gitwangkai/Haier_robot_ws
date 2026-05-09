#include "aid_opencl_process/opencl_pointcloud_processor.hpp"

#include <algorithm>
#include <array>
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

constexpr int kOpenClMaxCurvatureNeighbors = 64;

void PrepareOutputCloud(const CloudT::Ptr& cloud, size_t point_count) {
  if (!cloud) {
    return;
  }

  cloud->clear();
  cloud->points.resize(point_count);
  cloud->width = static_cast<uint32_t>(point_count);
  cloud->height = point_count == 0 ? 0U : 1U;
  cloud->is_dense = false;
}

#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
const char* kPointFilterOpenClSource = R"CLC(
__kernel void partition_points(__global const float4* input,
                               const uint point_count,
                               const int enable_blind_area,
                               const float blind_min_x,
                               const float blind_min_y,
                               const float blind_min_z,
                               const float blind_max_x,
                               const float blind_max_y,
                               const float blind_max_z,
                               const float segment_min_z,
                               const float segment_max_z,
                               __global float4* part_up,
                               __global float4* part_down,
                               volatile __global uint* up_count,
                               volatile __global uint* down_count) {
  const uint index = get_global_id(0);
  if (index >= point_count) {
    return;
  }

  const float4 point = input[index];
  if (enable_blind_area &&
      point.x >= blind_min_x && point.x <= blind_max_x &&
      point.y >= blind_min_y && point.y <= blind_max_y &&
      point.z >= blind_min_z && point.z <= blind_max_z) {
    return;
  }

  if (point.z >= segment_min_z && point.z <= segment_max_z) {
    const uint output_index = atomic_inc(down_count);
    part_down[output_index] = point;
    return;
  }

  const uint output_index = atomic_inc(up_count);
  part_up[output_index] = point;
}

__kernel void filter_base_bounds(__global const float4* input,
                                 const uint point_count,
                                 const float base_max_x,
                                 const float base_max_y,
                                 const float base_min_y,
                                 __global float4* output,
                                 volatile __global uint* output_count) {
  const uint index = get_global_id(0);
  if (index >= point_count) {
    return;
  }

  const float4 point = input[index];
  if (point.x < base_max_x && point.y < base_max_y && point.y > base_min_y) {
    const uint output_index = atomic_inc(output_count);
    output[output_index] = point;
  }
}

inline float symmetric_det3(float a00, float a01, float a02,
                            float a11, float a12, float a22) {
  return a00 * (a11 * a22 - a12 * a12) -
         a01 * (a01 * a22 - a12 * a02) +
         a02 * (a01 * a12 - a11 * a02);
}

inline float smallest_eigenvalue(float a00, float a01, float a02,
                                 float a11, float a12, float a22) {
  const float p1 = a01 * a01 + a02 * a02 + a12 * a12;
  if (p1 <= 1.0e-12f) {
    return fmin(a00, fmin(a11, a22));
  }

  const float q = (a00 + a11 + a22) / 3.0f;
  const float b00 = a00 - q;
  const float b11 = a11 - q;
  const float b22 = a22 - q;
  const float p2 = b00 * b00 + b11 * b11 + b22 * b22 + 2.0f * p1;
  const float p = sqrt(fmax(p2 / 6.0f, 0.0f));
  if (p <= 1.0e-12f) {
    return q;
  }

  const float inv_p = 1.0f / p;
  const float c00 = b00 * inv_p;
  const float c01 = a01 * inv_p;
  const float c02 = a02 * inv_p;
  const float c11 = b11 * inv_p;
  const float c12 = a12 * inv_p;
  const float c22 = b22 * inv_p;
  const float r = clamp(symmetric_det3(c00, c01, c02, c11, c12, c22) * 0.5f,
                        -1.0f, 1.0f);
  const float phi = acos(r) / 3.0f;
  const float two_p = 2.0f * p;
  const float eig0 = q + two_p * cos(phi);
  const float eig2 = q + two_p * cos(phi + 2.09439510239f);
  const float eig1 = 3.0f * q - eig0 - eig2;
  return fmin(eig0, fmin(eig1, eig2));
}

__kernel void remove_ground_by_curvature(
    __global const float4* input,
    const uint point_count,
    const uint k_search,
    const float curvature_threshold,
    __global float4* ground,
    __global float4* non_ground,
    volatile __global uint* ground_count,
    volatile __global uint* non_ground_count) {
  const uint index = get_global_id(0);
  if (index >= point_count) {
    return;
  }

  const uint neighbor_count = min(k_search, point_count);
  if (neighbor_count < 3) {
    const uint output_index = atomic_inc(non_ground_count);
    non_ground[output_index] = input[index];
    return;
  }

  float best_distances[64];
  uint best_indices[64];
  for (uint i = 0; i < neighbor_count; ++i) {
    best_distances[i] = MAXFLOAT;
    best_indices[i] = index;
  }

  const float4 current = input[index];
  for (uint candidate = 0; candidate < point_count; ++candidate) {
    const float4 other = input[candidate];
    const float dx = other.x - current.x;
    const float dy = other.y - current.y;
    const float dz = other.z - current.z;
    const float distance = dx * dx + dy * dy + dz * dz;

    if (distance >= best_distances[neighbor_count - 1]) {
      continue;
    }

    int insert_pos = (int)neighbor_count - 1;
    while (insert_pos > 0 && distance < best_distances[insert_pos - 1]) {
      best_distances[insert_pos] = best_distances[insert_pos - 1];
      best_indices[insert_pos] = best_indices[insert_pos - 1];
      --insert_pos;
    }
    best_distances[insert_pos] = distance;
    best_indices[insert_pos] = candidate;
  }

  float mean_x = 0.0f;
  float mean_y = 0.0f;
  float mean_z = 0.0f;
  for (uint i = 0; i < neighbor_count; ++i) {
    const float4 neighbor = input[best_indices[i]];
    mean_x += neighbor.x;
    mean_y += neighbor.y;
    mean_z += neighbor.z;
  }
  const float inv_neighbor_count = 1.0f / (float)neighbor_count;
  mean_x *= inv_neighbor_count;
  mean_y *= inv_neighbor_count;
  mean_z *= inv_neighbor_count;

  float cov_xx = 0.0f;
  float cov_xy = 0.0f;
  float cov_xz = 0.0f;
  float cov_yy = 0.0f;
  float cov_yz = 0.0f;
  float cov_zz = 0.0f;
  for (uint i = 0; i < neighbor_count; ++i) {
    const float4 neighbor = input[best_indices[i]];
    const float x = neighbor.x - mean_x;
    const float y = neighbor.y - mean_y;
    const float z = neighbor.z - mean_z;
    cov_xx += x * x;
    cov_xy += x * y;
    cov_xz += x * z;
    cov_yy += y * y;
    cov_yz += y * z;
    cov_zz += z * z;
  }

  cov_xx *= inv_neighbor_count;
  cov_xy *= inv_neighbor_count;
  cov_xz *= inv_neighbor_count;
  cov_yy *= inv_neighbor_count;
  cov_yz *= inv_neighbor_count;
  cov_zz *= inv_neighbor_count;

  const float trace = cov_xx + cov_yy + cov_zz;
  const float curvature = trace <= 1.0e-9f
                              ? 0.0f
                              : smallest_eigenvalue(cov_xx, cov_xy, cov_xz,
                                                    cov_yy, cov_yz,
                                                    cov_zz) /
                                    trace;
  if (curvature < curvature_threshold) {
    const uint output_index = atomic_inc(ground_count);
    ground[output_index] = current;
    return;
  }

  const uint output_index = atomic_inc(non_ground_count);
  non_ground[output_index] = current;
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

class OpenClPointCloudProcessor::Impl {
 public:
  explicit Impl(const rclcpp::Logger& logger) : logger_(logger) {}

  bool Partition(const CloudT& input_cloud,
                 bool enable_blind_area,
                 const Eigen::Vector4f& blind_min_point,
                 const Eigen::Vector4f& blind_max_point,
                 float segment_min_z,
                 float segment_max_z,
                 CloudT::Ptr& part_up,
                 CloudT::Ptr& part_down) {
    if (input_cloud.empty()) {
      if (part_up) {
        part_up->clear();
      }
      if (part_down) {
        part_down->clear();
      }
      return true;
    }

#ifndef AID_POINTCLOUD_FILTER_HAS_OPENCL
    LogUnavailableOnce(
        "OpenCL backend was not compiled in; using CPU point partition.");
    (void)enable_blind_area;
    (void)blind_min_point;
    (void)blind_max_point;
    (void)segment_min_z;
    (void)segment_max_z;
    (void)part_up;
    (void)part_down;
    return false;
#else
    if (!EnsureInitialized() || !PreparePointBuffers(input_cloud.size()) ||
        !UploadInputCloud(input_cloud) || !ResetCounts(2)) {
      return false;
    }

    cl_uint arg_index = 0;
    if (!SetKernelArg(partition_kernel_, arg_index, input_buffer_) ||
        !SetUIntArg(partition_kernel_, arg_index, input_cloud.size()) ||
        !SetIntArg(partition_kernel_, arg_index, enable_blind_area ? 1 : 0) ||
        !SetFloatArg(partition_kernel_, arg_index, blind_min_point[0]) ||
        !SetFloatArg(partition_kernel_, arg_index, blind_min_point[1]) ||
        !SetFloatArg(partition_kernel_, arg_index, blind_min_point[2]) ||
        !SetFloatArg(partition_kernel_, arg_index, blind_max_point[0]) ||
        !SetFloatArg(partition_kernel_, arg_index, blind_max_point[1]) ||
        !SetFloatArg(partition_kernel_, arg_index, blind_max_point[2]) ||
        !SetFloatArg(partition_kernel_, arg_index, segment_min_z) ||
        !SetFloatArg(partition_kernel_, arg_index, segment_max_z) ||
        !SetKernelArg(partition_kernel_, arg_index, part_up_buffer_) ||
        !SetKernelArg(partition_kernel_, arg_index, part_down_buffer_) ||
        !SetKernelArg(partition_kernel_, arg_index, part_up_count_buffer_) ||
        !SetKernelArg(partition_kernel_, arg_index,
                      part_down_count_buffer_)) {
      return false;
    }

    if (!RunKernel(partition_kernel_, input_cloud.size())) {
      return false;
    }

    std::array<cl_uint, 2> counts{0, 0};
    if (!ReadCounts(counts.data(), counts.size())) {
      return false;
    }

    if (!part_up) {
      part_up = CloudT::Ptr(new CloudT());
    }
    if (!part_down) {
      part_down = CloudT::Ptr(new CloudT());
    }
    PrepareOutputCloud(part_up, counts[0]);
    PrepareOutputCloud(part_down, counts[1]);

    if (!ReadCloudBuffer(part_up_buffer_, counts[0], part_up) ||
        !ReadCloudBuffer(part_down_buffer_, counts[1], part_down)) {
      return false;
    }
    return true;
#endif
  }

  bool FilterBaseBounds(const CloudT& input_cloud,
                        float base_max_x,
                        float base_max_y,
                        float base_min_y,
                        CloudT::Ptr& output_cloud) {
    if (input_cloud.empty()) {
      if (output_cloud) {
        output_cloud->clear();
      }
      return true;
    }

#ifndef AID_POINTCLOUD_FILTER_HAS_OPENCL
    LogUnavailableOnce(
        "OpenCL backend was not compiled in; using CPU base bounds filter.");
    (void)base_max_x;
    (void)base_max_y;
    (void)base_min_y;
    (void)output_cloud;
    return false;
#else
    if (!EnsureInitialized() || !PreparePointBuffers(input_cloud.size()) ||
        !UploadInputCloud(input_cloud) || !ResetCounts(1)) {
      return false;
    }

    cl_uint arg_index = 0;
    if (!SetKernelArg(filter_kernel_, arg_index, input_buffer_) ||
        !SetUIntArg(filter_kernel_, arg_index, input_cloud.size()) ||
        !SetFloatArg(filter_kernel_, arg_index, base_max_x) ||
        !SetFloatArg(filter_kernel_, arg_index, base_max_y) ||
        !SetFloatArg(filter_kernel_, arg_index, base_min_y) ||
        !SetKernelArg(filter_kernel_, arg_index, filtered_buffer_) ||
        !SetKernelArg(filter_kernel_, arg_index, part_up_count_buffer_)) {
      return false;
    }

    if (!RunKernel(filter_kernel_, input_cloud.size())) {
      return false;
    }

    cl_uint output_count = 0;
    if (!ReadCounts(&output_count, 1)) {
      return false;
    }

    if (!output_cloud) {
      output_cloud = CloudT::Ptr(new CloudT());
    }
    PrepareOutputCloud(output_cloud, output_count);
    return ReadCloudBuffer(filtered_buffer_, output_count, output_cloud);
#endif
  }

  bool RemoveGroundByCurvature(const CloudT& input_cloud,
                               int k_search,
                               float curvature_threshold,
                               CloudT::Ptr& ground_cloud,
                               CloudT::Ptr& non_ground_cloud) {
    if (input_cloud.empty()) {
      if (ground_cloud) {
        ground_cloud->clear();
      }
      if (non_ground_cloud) {
        non_ground_cloud->clear();
      }
      return true;
    }

#ifndef AID_POINTCLOUD_FILTER_HAS_OPENCL
    LogUnavailableOnce(
        "OpenCL backend was not compiled in; using CPU curvature ground removal.");
    (void)k_search;
    (void)curvature_threshold;
    (void)ground_cloud;
    (void)non_ground_cloud;
    return false;
#else
    if (!EnsureInitialized() || !PreparePointBuffers(input_cloud.size()) ||
        !UploadInputCloud(input_cloud) || !ResetCounts(2)) {
      return false;
    }

    const size_t limited_k_search = static_cast<size_t>(std::max(
        3, std::min(k_search, kOpenClMaxCurvatureNeighbors)));

    cl_uint arg_index = 0;
    if (!SetKernelArg(ground_kernel_, arg_index, input_buffer_) ||
        !SetUIntArg(ground_kernel_, arg_index, input_cloud.size()) ||
        !SetUIntArg(ground_kernel_, arg_index, limited_k_search) ||
        !SetFloatArg(ground_kernel_, arg_index, curvature_threshold) ||
        !SetKernelArg(ground_kernel_, arg_index, part_up_buffer_) ||
        !SetKernelArg(ground_kernel_, arg_index, part_down_buffer_) ||
        !SetKernelArg(ground_kernel_, arg_index, part_up_count_buffer_) ||
        !SetKernelArg(ground_kernel_, arg_index, part_down_count_buffer_)) {
      return false;
    }

    if (!RunKernel(ground_kernel_, input_cloud.size())) {
      return false;
    }

    std::array<cl_uint, 2> counts{0, 0};
    if (!ReadCounts(counts.data(), counts.size())) {
      return false;
    }

    if (!ground_cloud) {
      ground_cloud = CloudT::Ptr(new CloudT());
    }
    if (!non_ground_cloud) {
      non_ground_cloud = CloudT::Ptr(new CloudT());
    }
    PrepareOutputCloud(ground_cloud, counts[0]);
    PrepareOutputCloud(non_ground_cloud, counts[1]);

    if (!ReadCloudBuffer(part_up_buffer_, counts[0], ground_cloud) ||
        !ReadCloudBuffer(part_down_buffer_, counts[1], non_ground_cloud)) {
      return false;
    }
    return true;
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
  bool EnsureInitialized() {
    if (initialization_attempted_) {
      return initialized_;
    }
    initialization_attempted_ = true;

    if (sizeof(PointT) != sizeof(cl_float4)) {
      RCLCPP_WARN(
          logger_,
          "PointXYZ size (%zu) does not match OpenCL float4 (%zu); using CPU fallback.",
          sizeof(PointT), sizeof(cl_float4));
      return false;
    }

    cl_uint platform_count = 0;
    cl_int status = clGetPlatformIDs(0, nullptr, &platform_count);
    if (status != CL_SUCCESS || platform_count == 0) {
      RCLCPP_WARN(logger_,
                  "OpenCL platform not found, status=%d. Using CPU fallback.",
                  status);
      return false;
    }

    std::vector<cl_platform_id> platforms(platform_count);
    status = clGetPlatformIDs(platform_count, platforms.data(), nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_,
                  "clGetPlatformIDs failed, status=%d. Using CPU fallback.",
                  status);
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
      RCLCPP_WARN(logger_, "OpenCL GPU device not found. Using CPU fallback.");
      return false;
    }

    context_ = clCreateContext(nullptr, 1, &device_, nullptr, nullptr, &status);
    if (status != CL_SUCCESS || context_ == nullptr) {
      RCLCPP_WARN(logger_,
                  "clCreateContext failed, status=%d. Using CPU fallback.",
                  status);
      Release();
      return false;
    }

    queue_ = clCreateCommandQueue(context_, device_, 0, &status);
    if (status != CL_SUCCESS || queue_ == nullptr) {
      RCLCPP_WARN(
          logger_,
          "clCreateCommandQueue failed, status=%d. Using CPU fallback.",
          status);
      Release();
      return false;
    }

    const size_t source_length = std::strlen(kPointFilterOpenClSource);
    program_ = clCreateProgramWithSource(context_, 1, &kPointFilterOpenClSource,
                                         &source_length, &status);
    if (status != CL_SUCCESS || program_ == nullptr) {
      RCLCPP_WARN(
          logger_,
          "clCreateProgramWithSource failed, status=%d. Using CPU fallback.",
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
      RCLCPP_WARN(
          logger_,
          "OpenCL point filter build failed, status=%d, log=%s. Using CPU fallback.",
          status, build_log.c_str());
      Release();
      return false;
    }

    partition_kernel_ = clCreateKernel(program_, "partition_points", &status);
    if (status != CL_SUCCESS || partition_kernel_ == nullptr) {
      RCLCPP_WARN(
          logger_,
          "clCreateKernel partition_points failed, status=%d. Using CPU fallback.",
          status);
      Release();
      return false;
    }

    filter_kernel_ = clCreateKernel(program_, "filter_base_bounds", &status);
    if (status != CL_SUCCESS || filter_kernel_ == nullptr) {
      RCLCPP_WARN(
          logger_,
          "clCreateKernel filter_base_bounds failed, status=%d. Using CPU fallback.",
          status);
      Release();
      return false;
    }

    ground_kernel_ =
        clCreateKernel(program_, "remove_ground_by_curvature", &status);
    if (status != CL_SUCCESS || ground_kernel_ == nullptr) {
      RCLCPP_WARN(
          logger_,
          "clCreateKernel remove_ground_by_curvature failed, status=%d. Using CPU fallback.",
          status);
      Release();
      return false;
    }

    initialized_ = true;
    RCLCPP_INFO(logger_,
                "OpenCL point filter initialized: platform=%s, device=%s",
                OpenClPlatformInfoString(selected_platform, CL_PLATFORM_NAME)
                    .c_str(),
                OpenClDeviceInfoString(device_, CL_DEVICE_NAME).c_str());
    return true;
  }

  bool PreparePointBuffers(size_t point_count) {
    const size_t point_bytes = point_count * sizeof(cl_float4);
    return EnsureBuffer(input_buffer_, input_capacity_, CL_MEM_READ_ONLY,
                        point_bytes) &&
           EnsureBuffer(part_up_buffer_, part_up_capacity_, CL_MEM_READ_WRITE,
                        point_bytes) &&
           EnsureBuffer(part_down_buffer_, part_down_capacity_, CL_MEM_READ_WRITE,
                        point_bytes) &&
           EnsureBuffer(filtered_buffer_, filtered_capacity_, CL_MEM_READ_WRITE,
                        point_bytes) &&
           EnsureBuffer(part_up_count_buffer_, part_up_count_capacity_,
                        CL_MEM_READ_WRITE, sizeof(cl_uint)) &&
           EnsureBuffer(part_down_count_buffer_, part_down_count_capacity_,
                        CL_MEM_READ_WRITE, sizeof(cl_uint));
  }

  bool EnsureBuffer(cl_mem& buffer,
                    size_t& capacity,
                    cl_mem_flags flags,
                    size_t bytes) {
    if (bytes == 0) {
      return true;
    }
    if (buffer != nullptr && bytes <= capacity) {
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

  bool UploadInputCloud(const CloudT& input_cloud) {
    const size_t point_bytes = input_cloud.size() * sizeof(cl_float4);
    const cl_int status = clEnqueueWriteBuffer(queue_, input_buffer_, CL_TRUE, 0,
                                               point_bytes,
                                               input_cloud.points.data(), 0,
                                               nullptr, nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clEnqueueWriteBuffer input failed, status=%d",
                  status);
      return false;
    }
    return true;
  }

  bool ResetCounts(size_t count) {
    const cl_uint zero = 0;
    if (count >= 1) {
      const cl_int status = clEnqueueWriteBuffer(
          queue_, part_up_count_buffer_, CL_TRUE, 0, sizeof(zero), &zero, 0,
          nullptr, nullptr);
      if (status != CL_SUCCESS) {
        RCLCPP_WARN(logger_,
                    "clEnqueueWriteBuffer count reset failed, status=%d",
                    status);
        return false;
      }
    }
    if (count >= 2) {
      const cl_int status = clEnqueueWriteBuffer(
          queue_, part_down_count_buffer_, CL_TRUE, 0, sizeof(zero), &zero, 0,
          nullptr, nullptr);
      if (status != CL_SUCCESS) {
        RCLCPP_WARN(logger_,
                    "clEnqueueWriteBuffer count reset failed, status=%d",
                    status);
        return false;
      }
    }
    return true;
  }

  bool RunKernel(cl_kernel kernel, size_t point_count) {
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
    return true;
  }

  bool ReadCounts(cl_uint* counts, size_t count) {
    if (count >= 1) {
      const cl_int status = clEnqueueReadBuffer(queue_, part_up_count_buffer_,
                                                CL_TRUE, 0, sizeof(cl_uint),
                                                counts, 0, nullptr, nullptr);
      if (status != CL_SUCCESS) {
        RCLCPP_WARN(logger_,
                    "clEnqueueReadBuffer count failed, status=%d", status);
        return false;
      }
    }
    if (count >= 2) {
      const cl_int status = clEnqueueReadBuffer(
          queue_, part_down_count_buffer_, CL_TRUE, 0, sizeof(cl_uint),
          counts + 1, 0, nullptr, nullptr);
      if (status != CL_SUCCESS) {
        RCLCPP_WARN(logger_,
                    "clEnqueueReadBuffer count failed, status=%d", status);
        return false;
      }
    }
    return true;
  }

  bool ReadCloudBuffer(cl_mem buffer,
                       cl_uint point_count,
                       const CloudT::Ptr& cloud) {
    if (point_count == 0) {
      return true;
    }

    const size_t point_bytes = static_cast<size_t>(point_count) *
                               sizeof(cl_float4);
    const cl_int status = clEnqueueReadBuffer(queue_, buffer, CL_TRUE, 0,
                                              point_bytes, cloud->points.data(),
                                              0, nullptr, nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clEnqueueReadBuffer output failed, status=%d",
                  status);
      return false;
    }
    return true;
  }

  bool SetKernelArg(cl_kernel kernel, cl_uint& arg_index, cl_mem buffer) {
    const cl_int status =
        clSetKernelArg(kernel, arg_index, sizeof(buffer), &buffer);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clSetKernelArg buffer failed, index=%u, status=%d",
                  arg_index, status);
      return false;
    }
    ++arg_index;
    return true;
  }

  bool SetUIntArg(cl_kernel kernel, cl_uint& arg_index, size_t value) {
    if (value > std::numeric_limits<cl_uint>::max()) {
      RCLCPP_WARN(logger_, "OpenCL argument too large for cl_uint: %zu", value);
      return false;
    }
    const cl_uint cast_value = static_cast<cl_uint>(value);
    const cl_int status =
        clSetKernelArg(kernel, arg_index, sizeof(cast_value), &cast_value);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clSetKernelArg uint failed, index=%u, status=%d",
                  arg_index, status);
      return false;
    }
    ++arg_index;
    return true;
  }

  bool SetIntArg(cl_kernel kernel, cl_uint& arg_index, int value) {
    const cl_int status = clSetKernelArg(kernel, arg_index, sizeof(value), &value);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clSetKernelArg int failed, index=%u, status=%d",
                  arg_index, status);
      return false;
    }
    ++arg_index;
    return true;
  }

  bool SetFloatArg(cl_kernel kernel, cl_uint& arg_index, float value) {
    const cl_int status = clSetKernelArg(kernel, arg_index, sizeof(value), &value);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clSetKernelArg float failed, index=%u, status=%d",
                  arg_index, status);
      return false;
    }
    ++arg_index;
    return true;
  }

  void Release() {
    if (input_buffer_ != nullptr) {
      clReleaseMemObject(input_buffer_);
      input_buffer_ = nullptr;
    }
    if (part_up_buffer_ != nullptr) {
      clReleaseMemObject(part_up_buffer_);
      part_up_buffer_ = nullptr;
    }
    if (part_down_buffer_ != nullptr) {
      clReleaseMemObject(part_down_buffer_);
      part_down_buffer_ = nullptr;
    }
    if (filtered_buffer_ != nullptr) {
      clReleaseMemObject(filtered_buffer_);
      filtered_buffer_ = nullptr;
    }
    if (part_up_count_buffer_ != nullptr) {
      clReleaseMemObject(part_up_count_buffer_);
      part_up_count_buffer_ = nullptr;
    }
    if (part_down_count_buffer_ != nullptr) {
      clReleaseMemObject(part_down_count_buffer_);
      part_down_count_buffer_ = nullptr;
    }
    if (partition_kernel_ != nullptr) {
      clReleaseKernel(partition_kernel_);
      partition_kernel_ = nullptr;
    }
    if (filter_kernel_ != nullptr) {
      clReleaseKernel(filter_kernel_);
      filter_kernel_ = nullptr;
    }
    if (ground_kernel_ != nullptr) {
      clReleaseKernel(ground_kernel_);
      ground_kernel_ = nullptr;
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
    device_ = nullptr;
    input_capacity_ = 0;
    part_up_capacity_ = 0;
    part_down_capacity_ = 0;
    filtered_capacity_ = 0;
    part_up_count_capacity_ = 0;
    part_down_count_capacity_ = 0;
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
  cl_kernel partition_kernel_ = nullptr;
  cl_kernel filter_kernel_ = nullptr;
  cl_kernel ground_kernel_ = nullptr;
  cl_mem input_buffer_ = nullptr;
  cl_mem part_up_buffer_ = nullptr;
  cl_mem part_down_buffer_ = nullptr;
  cl_mem filtered_buffer_ = nullptr;
  cl_mem part_up_count_buffer_ = nullptr;
  cl_mem part_down_count_buffer_ = nullptr;
  size_t input_capacity_ = 0;
  size_t part_up_capacity_ = 0;
  size_t part_down_capacity_ = 0;
  size_t filtered_capacity_ = 0;
  size_t part_up_count_capacity_ = 0;
  size_t part_down_count_capacity_ = 0;
#endif
};

OpenClPointCloudProcessor::OpenClPointCloudProcessor(const rclcpp::Logger& logger)
    : impl_(std::make_unique<Impl>(logger)) {}

OpenClPointCloudProcessor::~OpenClPointCloudProcessor() = default;

bool OpenClPointCloudProcessor::Partition(const CloudT& input_cloud,
                                          bool enable_blind_area,
                                          const Eigen::Vector4f& blind_min_point,
                                          const Eigen::Vector4f& blind_max_point,
                                          float segment_min_z,
                                          float segment_max_z,
                                          CloudT::Ptr& part_up,
                                          CloudT::Ptr& part_down) {
  return impl_->Partition(input_cloud, enable_blind_area, blind_min_point,
                          blind_max_point, segment_min_z, segment_max_z,
                          part_up, part_down);
}

bool OpenClPointCloudProcessor::FilterBaseBounds(const CloudT& input_cloud,
                                                 float base_max_x,
                                                 float base_max_y,
                                                 float base_min_y,
                                                 CloudT::Ptr& output_cloud) {
  return impl_->FilterBaseBounds(input_cloud, base_max_x, base_max_y,
                                 base_min_y, output_cloud);
}

bool OpenClPointCloudProcessor::RemoveGroundByCurvature(
    const CloudT& input_cloud,
    int k_search,
    float curvature_threshold,
    CloudT::Ptr& ground_cloud,
    CloudT::Ptr& non_ground_cloud) {
  return impl_->RemoveGroundByCurvature(input_cloud, k_search,
                                        curvature_threshold, ground_cloud,
                                        non_ground_cloud);
}
