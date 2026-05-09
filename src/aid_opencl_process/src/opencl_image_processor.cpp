#include "aid_opencl_process/opencl_image_processor.hpp"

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
const char* kImageOpenClSource = R"CLC(
inline uchar clip_value(int value) {
  return (uchar)clamp(value, 0, 255);
}

inline uchar3 yuv_to_rgb(uchar y, uchar u_raw, uchar v_raw) {
  const int y2 = (int)y;
  const int u2 = (int)u_raw - 128;
  const int v2 = (int)v_raw - 128;
  const int r2 = y2 + ((v2 * 37221) >> 15);
  const int g2 = y2 - (((u2 * 12975) + (v2 * 18949)) >> 15);
  const int b2 = y2 + ((u2 * 66883) >> 15);
  return (uchar3)(clip_value(r2), clip_value(g2), clip_value(b2));
}

__kernel void yuyv_to_rgb(__global const uchar* src,
                          const uint pair_count,
                          __global uchar* dst) {
  const uint index = get_global_id(0);
  if (index >= pair_count) {
    return;
  }

  const uint input_offset = index * 4;
  const uint output_offset = index * 6;
  const uchar y0 = src[input_offset + 0];
  const uchar u = src[input_offset + 1];
  const uchar y1 = src[input_offset + 2];
  const uchar v = src[input_offset + 3];
  const uchar3 rgb0 = yuv_to_rgb(y0, u, v);
  const uchar3 rgb1 = yuv_to_rgb(y1, u, v);

  dst[output_offset + 0] = rgb0.x;
  dst[output_offset + 1] = rgb0.y;
  dst[output_offset + 2] = rgb0.z;
  dst[output_offset + 3] = rgb1.x;
  dst[output_offset + 4] = rgb1.y;
  dst[output_offset + 5] = rgb1.z;
}

__kernel void uyvy_to_rgb(__global const uchar* src,
                          const uint pair_count,
                          __global uchar* dst) {
  const uint index = get_global_id(0);
  if (index >= pair_count) {
    return;
  }

  const uint input_offset = index * 4;
  const uint output_offset = index * 6;
  const uchar u = src[input_offset + 0];
  const uchar y0 = src[input_offset + 1];
  const uchar v = src[input_offset + 2];
  const uchar y1 = src[input_offset + 3];
  const uchar3 rgb0 = yuv_to_rgb(y0, u, v);
  const uchar3 rgb1 = yuv_to_rgb(y1, u, v);

  dst[output_offset + 0] = rgb0.x;
  dst[output_offset + 1] = rgb0.y;
  dst[output_offset + 2] = rgb0.z;
  dst[output_offset + 3] = rgb1.x;
  dst[output_offset + 4] = rgb1.y;
  dst[output_offset + 5] = rgb1.z;
}
)CLC";

std::string OpenClPlatformInfoString(cl_platform_id platform,
                                     cl_platform_info param) {
  size_t value_size = 0;
  if (clGetPlatformInfo(platform, param, 0, nullptr, &value_size) != CL_SUCCESS ||
      value_size == 0) {
    return {};
  }

  std::string value(value_size, '\0');
  if (clGetPlatformInfo(platform, param, value_size, value.data(), nullptr) != CL_SUCCESS) {
    return {};
  }

  if (!value.empty() && value.back() == '\0') {
    value.pop_back();
  }
  return value;
}

std::string OpenClDeviceInfoString(cl_device_id device, cl_device_info param) {
  size_t value_size = 0;
  if (clGetDeviceInfo(device, param, 0, nullptr, &value_size) != CL_SUCCESS ||
      value_size == 0) {
    return {};
  }

  std::string value(value_size, '\0');
  if (clGetDeviceInfo(device, param, value_size, value.data(), nullptr) != CL_SUCCESS) {
    return {};
  }

  if (!value.empty() && value.back() == '\0') {
    value.pop_back();
  }
  return value;
}
#endif

}  // namespace

class OpenClImageProcessor::Impl {
 public:
  explicit Impl(const rclcpp::Logger& logger) : logger_(logger) { Initialize(); }

  ~Impl() {
#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
    if (input_buffer_ != nullptr) {
      clReleaseMemObject(input_buffer_);
    }
    if (output_buffer_ != nullptr) {
      clReleaseMemObject(output_buffer_);
    }
    if (yuyv_kernel_ != nullptr) {
      clReleaseKernel(yuyv_kernel_);
    }
    if (uyvy_kernel_ != nullptr) {
      clReleaseKernel(uyvy_kernel_);
    }
    if (program_ != nullptr) {
      clReleaseProgram(program_);
    }
    if (queue_ != nullptr) {
      clReleaseCommandQueue(queue_);
    }
    if (context_ != nullptr) {
      clReleaseContext(context_);
    }
#endif
  }

  bool IsAvailable() const { return available_; }

  bool ConvertYuyvToRgb(const uint8_t* src,
                        size_t src_size,
                        int width,
                        int height,
                        uint8_t* dest,
                        size_t dest_size) {
    return Convert(src, src_size, width, height, dest, dest_size, yuyv_kernel_);
  }

  bool ConvertUyvyToRgb(const uint8_t* src,
                        size_t src_size,
                        int width,
                        int height,
                        uint8_t* dest,
                        size_t dest_size) {
    return Convert(src, src_size, width, height, dest, dest_size, uyvy_kernel_);
  }

 private:
  void Initialize() {
#ifndef AID_POINTCLOUD_FILTER_HAS_OPENCL
    RCLCPP_WARN_ONCE(
        logger_,
        "OpenCL backend was not compiled in; using CPU image color conversion.");
    return;
#else
    cl_uint platform_count = 0;
    cl_int status = clGetPlatformIDs(0, nullptr, &platform_count);
    if (status != CL_SUCCESS || platform_count == 0) {
      RCLCPP_WARN(logger_, "OpenCL platform not found, status=%d", status);
      return;
    }

    std::vector<cl_platform_id> platforms(platform_count);
    status = clGetPlatformIDs(platform_count, platforms.data(), nullptr);
    if (status != CL_SUCCESS) {
      RCLCPP_WARN(logger_, "Failed to enumerate OpenCL platforms, status=%d", status);
      return;
    }

    cl_platform_id selected_platform = nullptr;
    cl_device_id selected_device = nullptr;
    for (const auto& platform : platforms) {
      cl_uint device_count = 0;
      status = clGetDeviceIDs(platform, CL_DEVICE_TYPE_GPU, 0, nullptr, &device_count);
      if (status != CL_SUCCESS || device_count == 0) {
        continue;
      }

      std::vector<cl_device_id> devices(device_count);
      status = clGetDeviceIDs(platform, CL_DEVICE_TYPE_GPU, device_count,
                              devices.data(), nullptr);
      if (status != CL_SUCCESS || devices.empty()) {
        continue;
      }

      selected_platform = platform;
      selected_device = devices.front();
      break;
    }

    if (selected_platform == nullptr || selected_device == nullptr) {
      RCLCPP_WARN(logger_, "OpenCL GPU device not found for image conversion");
      return;
    }

    device_ = selected_device;
    context_ = clCreateContext(nullptr, 1, &device_, nullptr, nullptr, &status);
    if (status != CL_SUCCESS || context_ == nullptr) {
      RCLCPP_WARN(logger_, "Failed to create OpenCL context, status=%d", status);
      return;
    }

    queue_ = clCreateCommandQueue(context_, device_, 0, &status);
    if (status != CL_SUCCESS || queue_ == nullptr) {
      RCLCPP_WARN(logger_, "Failed to create OpenCL command queue, status=%d", status);
      return;
    }

    const size_t source_length = std::strlen(kImageOpenClSource);
    program_ = clCreateProgramWithSource(context_, 1, &kImageOpenClSource,
                                         &source_length, &status);
    if (status != CL_SUCCESS || program_ == nullptr) {
      RCLCPP_WARN(logger_, "Failed to create OpenCL image program, status=%d", status);
      return;
    }

    status = clBuildProgram(program_, 1, &device_, nullptr, nullptr, nullptr);
    if (status != CL_SUCCESS) {
      size_t log_size = 0;
      clGetProgramBuildInfo(program_, device_, CL_PROGRAM_BUILD_LOG, 0, nullptr,
                            &log_size);
      std::string build_log(log_size, '\0');
      if (log_size > 0) {
        clGetProgramBuildInfo(program_, device_, CL_PROGRAM_BUILD_LOG, log_size,
                              build_log.data(), nullptr);
      }
      RCLCPP_WARN(logger_,
                  "OpenCL image kernel build failed, status=%d, log=%s",
                  status, build_log.c_str());
      return;
    }

    yuyv_kernel_ = clCreateKernel(program_, "yuyv_to_rgb", &status);
    if (status != CL_SUCCESS || yuyv_kernel_ == nullptr) {
      RCLCPP_WARN(logger_, "Failed to create YUYV OpenCL kernel, status=%d", status);
      return;
    }

    uyvy_kernel_ = clCreateKernel(program_, "uyvy_to_rgb", &status);
    if (status != CL_SUCCESS || uyvy_kernel_ == nullptr) {
      RCLCPP_WARN(logger_, "Failed to create UYVY OpenCL kernel, status=%d", status);
      return;
    }

    available_ = true;
    RCLCPP_INFO(logger_, "OpenCL image processor initialized: platform=%s, device=%s",
                OpenClPlatformInfoString(selected_platform, CL_PLATFORM_NAME).c_str(),
                OpenClDeviceInfoString(device_, CL_DEVICE_NAME).c_str());
#endif
  }

  bool Convert(const uint8_t* src,
               size_t src_size,
               int width,
               int height,
               uint8_t* dest,
               size_t dest_size,
#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
               cl_kernel kernel
#else
               void* kernel
#endif
  ) {
    (void)kernel;
    if (!available_ || src == nullptr || dest == nullptr || width <= 0 || height <= 0) {
      return false;
    }

    const size_t pixel_count = static_cast<size_t>(width) * static_cast<size_t>(height);
    if ((pixel_count & 1U) != 0U) {
      WarnRuntimeOnce("OpenCL color conversion requires an even number of pixels.");
      return false;
    }

    const size_t expected_src_size = pixel_count * 2U;
    const size_t expected_dest_size = pixel_count * 3U;
    if (src_size < expected_src_size || dest_size < expected_dest_size) {
      WarnRuntimeOnce("OpenCL color conversion received mismatched buffer sizes.");
      return false;
    }

#ifndef AID_POINTCLOUD_FILTER_HAS_OPENCL
    return false;
#else
    if (!EnsureBuffers(expected_src_size, expected_dest_size)) {
      return false;
    }

    if (pixel_count / 2U > static_cast<size_t>(std::numeric_limits<cl_uint>::max())) {
      WarnRuntimeOnce("OpenCL color conversion argument exceeds cl_uint range.");
      return false;
    }
    const cl_uint pair_count = static_cast<cl_uint>(pixel_count / 2U);

    cl_int status = clEnqueueWriteBuffer(queue_, input_buffer_, CL_TRUE, 0,
                                         expected_src_size, src, 0, nullptr, nullptr);
    if (status != CL_SUCCESS) {
      WarnRuntimeOnce("Failed to upload YUV frame to OpenCL device.");
      return false;
    }

    status = clSetKernelArg(kernel, 0, sizeof(cl_mem), &input_buffer_);
    status |= clSetKernelArg(kernel, 1, sizeof(cl_uint), &pair_count);
    status |= clSetKernelArg(kernel, 2, sizeof(cl_mem), &output_buffer_);
    if (status != CL_SUCCESS) {
      WarnRuntimeOnce("Failed to configure OpenCL color conversion kernel.");
      return false;
    }

    const size_t global_work_size = static_cast<size_t>(pair_count);
    status = clEnqueueNDRangeKernel(queue_, kernel, 1, nullptr, &global_work_size,
                                    nullptr, 0, nullptr, nullptr);
    if (status != CL_SUCCESS) {
      WarnRuntimeOnce("Failed to launch OpenCL color conversion kernel.");
      return false;
    }

    status = clFinish(queue_);
    if (status != CL_SUCCESS) {
      WarnRuntimeOnce("OpenCL color conversion queue did not complete cleanly.");
      return false;
    }

    status = clEnqueueReadBuffer(queue_, output_buffer_, CL_TRUE, 0,
                                 expected_dest_size, dest, 0, nullptr, nullptr);
    if (status != CL_SUCCESS) {
      WarnRuntimeOnce("Failed to download RGB frame from OpenCL device.");
      return false;
    }

    return true;
#endif
  }

  bool EnsureBuffers(size_t input_size, size_t output_size) {
#ifndef AID_POINTCLOUD_FILTER_HAS_OPENCL
    (void)input_size;
    (void)output_size;
    return false;
#else
    cl_int status = CL_SUCCESS;
    if (input_buffer_ == nullptr || input_capacity_ < input_size) {
      if (input_buffer_ != nullptr) {
        clReleaseMemObject(input_buffer_);
        input_buffer_ = nullptr;
      }
      input_buffer_ = clCreateBuffer(context_, CL_MEM_READ_ONLY, input_size, nullptr, &status);
      if (status != CL_SUCCESS || input_buffer_ == nullptr) {
        WarnRuntimeOnce("Failed to allocate OpenCL input buffer for image conversion.");
        return false;
      }
      input_capacity_ = input_size;
    }

    if (output_buffer_ == nullptr || output_capacity_ < output_size) {
      if (output_buffer_ != nullptr) {
        clReleaseMemObject(output_buffer_);
        output_buffer_ = nullptr;
      }
      output_buffer_ =
          clCreateBuffer(context_, CL_MEM_WRITE_ONLY, output_size, nullptr, &status);
      if (status != CL_SUCCESS || output_buffer_ == nullptr) {
        WarnRuntimeOnce("Failed to allocate OpenCL output buffer for image conversion.");
        return false;
      }
      output_capacity_ = output_size;
    }

    return true;
#endif
  }

  void WarnRuntimeOnce(const char* message) {
    if (runtime_warning_logged_) {
      return;
    }
    runtime_warning_logged_ = true;
    RCLCPP_WARN(logger_, "%s Falling back to CPU color conversion.", message);
  }

  rclcpp::Logger logger_;
  bool available_ = false;
  bool runtime_warning_logged_ = false;

#ifdef AID_POINTCLOUD_FILTER_HAS_OPENCL
  cl_device_id device_ = nullptr;
  cl_context context_ = nullptr;
  cl_command_queue queue_ = nullptr;
  cl_program program_ = nullptr;
  cl_kernel yuyv_kernel_ = nullptr;
  cl_kernel uyvy_kernel_ = nullptr;
  cl_mem input_buffer_ = nullptr;
  cl_mem output_buffer_ = nullptr;
  size_t input_capacity_ = 0;
  size_t output_capacity_ = 0;
#else
  void* yuyv_kernel_ = nullptr;
  void* uyvy_kernel_ = nullptr;
#endif
};

OpenClImageProcessor::OpenClImageProcessor(const rclcpp::Logger& logger)
    : impl_(std::make_unique<Impl>(logger)) {}

OpenClImageProcessor::~OpenClImageProcessor() = default;

bool OpenClImageProcessor::IsAvailable() const { return impl_->IsAvailable(); }

bool OpenClImageProcessor::ConvertYuyvToRgb(const uint8_t* src,
                                            size_t src_size,
                                            int width,
                                            int height,
                                            uint8_t* dest,
                                            size_t dest_size) {
  return impl_->ConvertYuyvToRgb(src, src_size, width, height, dest, dest_size);
}

bool OpenClImageProcessor::ConvertUyvyToRgb(const uint8_t* src,
                                            size_t src_size,
                                            int width,
                                            int height,
                                            uint8_t* dest,
                                            size_t dest_size) {
  return impl_->ConvertUyvyToRgb(src, src_size, width, height, dest, dest_size);
}