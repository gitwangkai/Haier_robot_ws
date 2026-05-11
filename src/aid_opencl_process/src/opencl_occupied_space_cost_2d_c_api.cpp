#include "aid_opencl_process/opencl_occupied_space_cost_2d_c_api.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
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

// Benchmarks on the target Adreno platform showed the OpenCL path only starts
// to beat the CPU path for larger 2D scans, so keep small lidar frames on CPU.
constexpr size_t kMinPointCountForOpenCl = 8192;

struct PackedPoint2D {
  float x;
  float y;
};

struct PackedOutput2D {
  float residual;
  float dresidual_dworld_x;
  float dresidual_dworld_y;
  float padding;
};

double SampleGridValue(const std::vector<float>& grid_values,
                       int num_x_cells,
                       int num_y_cells,
                       int row,
                       int column,
                       float max_correspondence_cost) {
  if (row < 0 || column < 0 || row >= num_y_cells || column >= num_x_cells) {
    return static_cast<double>(max_correspondence_cost);
  }
  return static_cast<double>(grid_values[row * num_x_cells + column]);
}

void CubicHermiteSpline(double p0,
                        double p1,
                        double p2,
                        double p3,
                        double x,
                        double* f,
                        double* dfdx) {
  const double a = 0.5 * (-p0 + 3. * p1 - 3. * p2 + p3);
  const double b = 0.5 * (2. * p0 - 5. * p1 + 4. * p2 - p3);
  const double c = 0.5 * (-p0 + p2);
  const double d = p1;

  if (f != nullptr) {
    *f = d + x * (c + x * (b + x * a));
  }
  if (dfdx != nullptr) {
    *dfdx = c + x * (2. * b + 3. * a * x);
  }
}

void EvaluateBicubic(const std::vector<float>& grid_values,
                     int num_x_cells,
                     int num_y_cells,
                     double row_coordinate,
                     double column_coordinate,
                     float max_correspondence_cost,
                     double* value,
                     double* dvalue_drow,
                     double* dvalue_dcolumn) {
  const int row = static_cast<int>(std::floor(row_coordinate));
  const int column = static_cast<int>(std::floor(column_coordinate));
  const double row_fraction = row_coordinate - row;
  const double column_fraction = column_coordinate - column;

  double row_values[4] = {0., 0., 0., 0.};
  double drow_values_dcolumn[4] = {0., 0., 0., 0.};
  for (int row_offset = -1; row_offset <= 2; ++row_offset) {
    const int sample_row = row + row_offset;
    const double p0 = SampleGridValue(grid_values, num_x_cells, num_y_cells,
                                      sample_row, column - 1,
                                      max_correspondence_cost);
    const double p1 = SampleGridValue(grid_values, num_x_cells, num_y_cells,
                                      sample_row, column,
                                      max_correspondence_cost);
    const double p2 = SampleGridValue(grid_values, num_x_cells, num_y_cells,
                                      sample_row, column + 1,
                                      max_correspondence_cost);
    const double p3 = SampleGridValue(grid_values, num_x_cells, num_y_cells,
                                      sample_row, column + 2,
                                      max_correspondence_cost);
    CubicHermiteSpline(p0, p1, p2, p3, column_fraction,
                       &row_values[row_offset + 1],
                       &drow_values_dcolumn[row_offset + 1]);
  }

  CubicHermiteSpline(row_values[0], row_values[1], row_values[2], row_values[3],
                     row_fraction, value, dvalue_drow);
  if (dvalue_dcolumn != nullptr) {
    CubicHermiteSpline(drow_values_dcolumn[0], drow_values_dcolumn[1],
                       drow_values_dcolumn[2], drow_values_dcolumn[3],
                       row_fraction, dvalue_dcolumn, nullptr);
  }
}

#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
const char* kOccupiedSpaceCost2DOpenClSource = R"CLC(
inline float sample_grid(__global const float* grid_values,
                         const int num_x_cells,
                         const int num_y_cells,
                         const int row,
                         const int column,
                         const float max_correspondence_cost) {
  if (row < 0 || column < 0 || row >= num_y_cells || column >= num_x_cells) {
    return max_correspondence_cost;
  }
  return grid_values[row * num_x_cells + column];
}

inline void cubic_hermite(const float p0,
                          const float p1,
                          const float p2,
                          const float p3,
                          const float x,
                          __private float* value,
                          __private float* derivative) {
  const float a = 0.5f * (-p0 + 3.0f * p1 - 3.0f * p2 + p3);
  const float b = 0.5f * (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3);
  const float c = 0.5f * (-p0 + p2);
  const float d = p1;

  if (value != 0) {
    *value = d + x * (c + x * (b + x * a));
  }
  if (derivative != 0) {
    *derivative = c + x * (2.0f * b + 3.0f * a * x);
  }
}

inline void bicubic(__global const float* grid_values,
                    const int num_x_cells,
                    const int num_y_cells,
                    const float row_coordinate,
                    const float column_coordinate,
                    const float max_correspondence_cost,
                    __private float* value,
                    __private float* dvalue_drow,
                    __private float* dvalue_dcolumn) {
  const int row = (int)floor(row_coordinate);
  const int column = (int)floor(column_coordinate);
  const float row_fraction = row_coordinate - (float)row;
  const float column_fraction = column_coordinate - (float)column;

  float row_values[4];
  float drow_values_dcolumn[4];
  for (int row_offset = -1; row_offset <= 2; ++row_offset) {
    const int sample_row = row + row_offset;
    const float p0 = sample_grid(grid_values, num_x_cells, num_y_cells,
                                 sample_row, column - 1,
                                 max_correspondence_cost);
    const float p1 = sample_grid(grid_values, num_x_cells, num_y_cells,
                                 sample_row, column,
                                 max_correspondence_cost);
    const float p2 = sample_grid(grid_values, num_x_cells, num_y_cells,
                                 sample_row, column + 1,
                                 max_correspondence_cost);
    const float p3 = sample_grid(grid_values, num_x_cells, num_y_cells,
                                 sample_row, column + 2,
                                 max_correspondence_cost);
    cubic_hermite(p0, p1, p2, p3, column_fraction,
                  &row_values[row_offset + 1],
                  &drow_values_dcolumn[row_offset + 1]);
  }

  cubic_hermite(row_values[0], row_values[1], row_values[2], row_values[3],
                row_fraction, value, dvalue_drow);
  cubic_hermite(drow_values_dcolumn[0], drow_values_dcolumn[1],
                drow_values_dcolumn[2], drow_values_dcolumn[3], row_fraction,
                dvalue_dcolumn, 0);
}

__kernel void evaluate_occupied_space_cost_2d(
    __global const float2* points,
    __global const float* grid_values,
    __global float4* output,
    const uint point_count,
    const int num_x_cells,
    const int num_y_cells,
    const float resolution,
    const float max_x,
    const float max_y,
    const float max_correspondence_cost,
    const float scaling_factor,
    const float translation_x,
    const float translation_y,
    const float cos_theta,
    const float sin_theta) {
  const uint index = get_global_id(0);
  if (index >= point_count) {
    return;
  }

  const float2 point = points[index];
  const float world_x = cos_theta * point.x - sin_theta * point.y + translation_x;
  const float world_y = sin_theta * point.x + cos_theta * point.y + translation_y;
  const float row_coordinate = (max_x - world_x) / resolution - 0.5f;
  const float column_coordinate = (max_y - world_y) / resolution - 0.5f;

  float value = 0.0f;
  float dvalue_drow = 0.0f;
  float dvalue_dcolumn = 0.0f;
  bicubic(grid_values, num_x_cells, num_y_cells, row_coordinate,
          column_coordinate, max_correspondence_cost, &value, &dvalue_drow,
          &dvalue_dcolumn);

  const float inv_resolution = -1.0f / resolution;
  output[index] = (float4)(scaling_factor * value,
                           scaling_factor * dvalue_drow * inv_resolution,
                           scaling_factor * dvalue_dcolumn * inv_resolution,
                           0.0f);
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

class OpenClOccupiedSpaceCost2DContext {
 public:
  OpenClOccupiedSpaceCost2DContext(const float* points_xy,
                                   size_t point_count,
                                   const float* grid_values,
                                   int num_x_cells,
                                   int num_y_cells,
                                   double resolution,
                                   double max_x,
                                   double max_y,
                                   float max_correspondence_cost,
                                   double scaling_factor)
      : logger_(rclcpp::get_logger("opencl_occupied_space_cost_2d")),
        point_count_(point_count),
        num_x_cells_(num_x_cells),
        num_y_cells_(num_y_cells),
        resolution_(resolution),
        max_x_(max_x),
        max_y_(max_y),
        max_correspondence_cost_(max_correspondence_cost),
        scaling_factor_(scaling_factor),
        points_xy_(point_count),
        grid_values_(static_cast<size_t>(num_x_cells) * num_y_cells),
        host_output_(point_count) {
    if (points_xy != nullptr && point_count_ > 0) {
      std::memcpy(points_xy_.data(), points_xy,
                  point_count_ * sizeof(PackedPoint2D));
    }
    if (grid_values != nullptr && !grid_values_.empty()) {
      std::memcpy(grid_values_.data(), grid_values,
                  grid_values_.size() * sizeof(float));
    }
  }

  ~OpenClOccupiedSpaceCost2DContext() {
#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
    Release();
#endif
  }

  bool Evaluate(double translation_x,
                double translation_y,
                double rotation,
                double* residuals,
                double* dresidual_dworld_x,
                double* dresidual_dworld_y) {
    if (residuals == nullptr) {
      return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);

#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
    if (point_count_ >= kMinPointCountForOpenCl && EnsureOpenClReady() &&
        RunOpenCl(translation_x, translation_y, rotation)) {
      CopyOutput(residuals, dresidual_dworld_x, dresidual_dworld_y);
      return true;
    }
#else
    LogUnavailableOnce(
        "OpenCL backend was not compiled in; using CPU occupied space cost evaluation.");
#endif

    EvaluateOnCpu(translation_x, translation_y, rotation, residuals,
                  dresidual_dworld_x, dresidual_dworld_y);
    return true;
  }

 private:
  void CopyOutput(double* residuals,
                  double* dresidual_dworld_x,
                  double* dresidual_dworld_y) const {
    for (size_t i = 0; i < host_output_.size(); ++i) {
      residuals[i] = static_cast<double>(host_output_[i].residual);
      if (dresidual_dworld_x != nullptr) {
        dresidual_dworld_x[i] =
            static_cast<double>(host_output_[i].dresidual_dworld_x);
      }
      if (dresidual_dworld_y != nullptr) {
        dresidual_dworld_y[i] =
            static_cast<double>(host_output_[i].dresidual_dworld_y);
      }
    }
  }

  void EvaluateOnCpu(double translation_x,
                     double translation_y,
                     double rotation,
                     double* residuals,
                     double* dresidual_dworld_x,
                     double* dresidual_dworld_y) const {
    const double cos_theta = std::cos(rotation);
    const double sin_theta = std::sin(rotation);
    const double inv_resolution = -1.0 / resolution_;
    for (size_t i = 0; i < point_count_; ++i) {
      const double point_x = static_cast<double>(points_xy_[i].x);
      const double point_y = static_cast<double>(points_xy_[i].y);
      const double world_x = cos_theta * point_x - sin_theta * point_y +
                             translation_x;
      const double world_y = sin_theta * point_x + cos_theta * point_y +
                             translation_y;
      const double row_coordinate = (max_x_ - world_x) / resolution_ - 0.5;
      const double column_coordinate = (max_y_ - world_y) / resolution_ - 0.5;
      double value = 0.;
      double dvalue_drow = 0.;
      double dvalue_dcolumn = 0.;
      EvaluateBicubic(grid_values_, num_x_cells_, num_y_cells_, row_coordinate,
                      column_coordinate, max_correspondence_cost_, &value,
                      &dvalue_drow, &dvalue_dcolumn);
      residuals[i] = scaling_factor_ * value;
      if (dresidual_dworld_x != nullptr) {
        dresidual_dworld_x[i] = scaling_factor_ * dvalue_drow * inv_resolution;
      }
      if (dresidual_dworld_y != nullptr) {
        dresidual_dworld_y[i] =
            scaling_factor_ * dvalue_dcolumn * inv_resolution;
      }
    }
  }

#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
  bool EnsureOpenClReady() {
    if (opencl_setup_attempted_) {
      return opencl_ready_;
    }
    opencl_setup_attempted_ = true;

    if (!InitializeOpenCl() || !PrepareBuffers() || !UploadStaticData()) {
      Release();
      opencl_ready_ = false;
      LogRuntimeFallbackOnce(
          "OpenCL occupied space cost setup failed; using CPU fallback.");
      return false;
    }
    opencl_ready_ = true;
    return true;
  }

  bool InitializeOpenCl() {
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
      return false;
    }

    const size_t source_length = std::strlen(kOccupiedSpaceCost2DOpenClSource);
    program_ = clCreateProgramWithSource(context_, 1,
                                         &kOccupiedSpaceCost2DOpenClSource,
                                         &source_length, &status);
    if (status != CL_SUCCESS || program_ == nullptr) {
      RCLCPP_WARN(logger_, "clCreateProgramWithSource failed, status=%d",
                  status);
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
                  "OpenCL occupied space cost kernel build failed, status=%d, log=%s",
                  status, build_log.c_str());
      return false;
    }

    kernel_ = clCreateKernel(program_, "evaluate_occupied_space_cost_2d",
                             &status);
    if (status != CL_SUCCESS || kernel_ == nullptr) {
      RCLCPP_WARN(logger_,
                  "clCreateKernel evaluate_occupied_space_cost_2d failed, status=%d",
                  status);
      return false;
    }

    RCLCPP_INFO(logger_,
                "OpenCL occupied space evaluator initialized: platform=%s, device=%s",
                OpenClPlatformInfoString(selected_platform, CL_PLATFORM_NAME)
                    .c_str(),
                OpenClDeviceInfoString(device_, CL_DEVICE_NAME).c_str());
    return true;
  }

  bool PrepareBuffers() {
    return EnsureBuffer(points_buffer_, points_capacity_, CL_MEM_READ_ONLY,
                        point_count_ * sizeof(PackedPoint2D)) &&
           EnsureBuffer(grid_buffer_, grid_capacity_, CL_MEM_READ_ONLY,
                        grid_values_.size() * sizeof(float)) &&
           EnsureBuffer(output_buffer_, output_capacity_, CL_MEM_WRITE_ONLY,
                        host_output_.size() * sizeof(PackedOutput2D));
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

  bool UploadStaticData() {
    cl_int status = clEnqueueWriteBuffer(queue_, points_buffer_, CL_TRUE, 0,
                                         point_count_ * sizeof(PackedPoint2D),
                                         points_xy_.data(), 0, nullptr,
                                         nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clEnqueueWriteBuffer points failed, status=%d",
                  status);
      return false;
    }

    status = clEnqueueWriteBuffer(queue_, grid_buffer_, CL_TRUE, 0,
                                  grid_values_.size() * sizeof(float),
                                  grid_values_.data(), 0, nullptr, nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clEnqueueWriteBuffer grid failed, status=%d",
                  status);
      return false;
    }
    return true;
  }

  bool SetArg(cl_uint& argument_index, cl_mem buffer) {
    const cl_int status =
        clSetKernelArg(kernel_, argument_index++, sizeof(buffer), &buffer);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clSetKernelArg buffer failed, status=%d", status);
      return false;
    }
    return true;
  }

  bool SetUIntArg(cl_uint& argument_index, size_t value) {
    const cl_uint cl_value = static_cast<cl_uint>(value);
    const cl_int status = clSetKernelArg(kernel_, argument_index++,
                                         sizeof(cl_value), &cl_value);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clSetKernelArg uint failed, status=%d", status);
      return false;
    }
    return true;
  }

  bool SetIntArg(cl_uint& argument_index, int value) {
    const cl_int status =
        clSetKernelArg(kernel_, argument_index++, sizeof(value), &value);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clSetKernelArg int failed, status=%d", status);
      return false;
    }
    return true;
  }

  bool SetFloatArg(cl_uint& argument_index, float value) {
    const cl_int status =
        clSetKernelArg(kernel_, argument_index++, sizeof(value), &value);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clSetKernelArg float failed, status=%d", status);
      return false;
    }
    return true;
  }

  bool RunOpenCl(double translation_x, double translation_y, double rotation) {
    const float cos_theta = static_cast<float>(std::cos(rotation));
    const float sin_theta = static_cast<float>(std::sin(rotation));
    cl_uint argument_index = 0;
    if (!SetArg(argument_index, points_buffer_) ||
        !SetArg(argument_index, grid_buffer_) ||
        !SetArg(argument_index, output_buffer_) ||
        !SetUIntArg(argument_index, point_count_) ||
        !SetIntArg(argument_index, num_x_cells_) ||
        !SetIntArg(argument_index, num_y_cells_) ||
        !SetFloatArg(argument_index, static_cast<float>(resolution_)) ||
        !SetFloatArg(argument_index, static_cast<float>(max_x_)) ||
        !SetFloatArg(argument_index, static_cast<float>(max_y_)) ||
        !SetFloatArg(argument_index, max_correspondence_cost_) ||
        !SetFloatArg(argument_index, static_cast<float>(scaling_factor_)) ||
        !SetFloatArg(argument_index, static_cast<float>(translation_x)) ||
        !SetFloatArg(argument_index, static_cast<float>(translation_y)) ||
        !SetFloatArg(argument_index, cos_theta) ||
        !SetFloatArg(argument_index, sin_theta)) {
      return false;
    }

    const size_t global_work_size = point_count_;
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

    status = clEnqueueReadBuffer(queue_, output_buffer_, CL_TRUE, 0,
                                 host_output_.size() * sizeof(PackedOutput2D),
                                 host_output_.data(), 0, nullptr, nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "clEnqueueReadBuffer output failed, status=%d",
                  status);
      return false;
    }
    return true;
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
    if (points_buffer_ != nullptr) {
      clReleaseMemObject(points_buffer_);
      points_buffer_ = nullptr;
      points_capacity_ = 0;
    }
    if (grid_buffer_ != nullptr) {
      clReleaseMemObject(grid_buffer_);
      grid_buffer_ = nullptr;
      grid_capacity_ = 0;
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
  mutable std::mutex mutex_;
  const size_t point_count_;
  const int num_x_cells_;
  const int num_y_cells_;
  const double resolution_;
  const double max_x_;
  const double max_y_;
  const float max_correspondence_cost_;
  const double scaling_factor_;
  std::vector<PackedPoint2D> points_xy_;
  std::vector<float> grid_values_;
  std::vector<PackedOutput2D> host_output_;
  bool unavailable_logged_ = false;
  bool runtime_fallback_logged_ = false;

#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
  bool opencl_setup_attempted_ = false;
  bool opencl_ready_ = false;
  cl_context context_ = nullptr;
  cl_command_queue queue_ = nullptr;
  cl_program program_ = nullptr;
  cl_kernel kernel_ = nullptr;
  cl_device_id device_ = nullptr;
  cl_mem points_buffer_ = nullptr;
  cl_mem grid_buffer_ = nullptr;
  cl_mem output_buffer_ = nullptr;
  size_t points_capacity_ = 0;
  size_t grid_capacity_ = 0;
  size_t output_capacity_ = 0;
#endif
};

}  // namespace

struct AidOpenClOccupiedSpaceCost2DHandle {
  std::unique_ptr<OpenClOccupiedSpaceCost2DContext> context;
};

extern "C" AidOpenClOccupiedSpaceCost2DHandle*
aid_opencl_create_occupied_space_cost_2d(const float* points_xy,
                                         size_t point_count,
                                         const float* grid_values,
                                         int num_x_cells,
                                         int num_y_cells,
                                         double resolution,
                                         double max_x,
                                         double max_y,
                                         float max_correspondence_cost,
                                         double scaling_factor) {
  if (points_xy == nullptr || grid_values == nullptr || point_count == 0 ||
      num_x_cells <= 0 || num_y_cells <= 0 || resolution <= 0.) {
    return nullptr;
  }

  auto* handle = new AidOpenClOccupiedSpaceCost2DHandle();
  handle->context = std::make_unique<OpenClOccupiedSpaceCost2DContext>(
      points_xy, point_count, grid_values, num_x_cells, num_y_cells,
      resolution, max_x, max_y, max_correspondence_cost, scaling_factor);
  return handle;
}

extern "C" int aid_opencl_evaluate_occupied_space_cost_2d(
    AidOpenClOccupiedSpaceCost2DHandle* handle,
    double translation_x,
    double translation_y,
    double rotation,
    double* residuals,
    double* dresidual_dworld_x,
    double* dresidual_dworld_y) {
  if (handle == nullptr || !handle->context) {
    return 0;
  }
  return handle->context->Evaluate(translation_x, translation_y, rotation,
                                   residuals, dresidual_dworld_x,
                                   dresidual_dworld_y)
             ? 1
             : 0;
}

extern "C" void aid_opencl_destroy_occupied_space_cost_2d(
    AidOpenClOccupiedSpaceCost2DHandle* handle) {
  delete handle;
}