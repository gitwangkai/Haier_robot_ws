// Copyright 2014 Robert Bosch, LLC
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Robert Bosch, LLC nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <memory>
#include <algorithm>
#include <cstring>
#include <limits>
#include <sstream>
#include <string>
#include <vector>
#include <filesystem>

#include <libusb-1.0/libusb.h>

#include <opencv2/core.hpp>
#include "usb_cam/usb_cam_node.hpp"
#include "usb_cam/utils.hpp"

const char BASE_TOPIC_NAME[] = "image_raw";

namespace usb_cam
{

namespace
{

int on_usb_camera_hotplug(
  libusb_context *, libusb_device * dev,
  libusb_hotplug_event event, void * user_data)
{
  auto * node = static_cast<UsbCamNode *>(user_data);
  struct libusb_device_descriptor desc;
  if (libusb_get_device_descriptor(dev, &desc) != 0) {
    return 0;
  }
  // Check if device is on the target port: bus 3, port path 3-1-1
  const uint8_t target_bus = 3;
  const uint8_t target_port_path[] = {3, 1, 1};
  const size_t target_port_len = 3;
  
  uint8_t bus_num = libusb_get_bus_number(dev);
  uint8_t port_nums[16];
  int port_count = libusb_get_port_numbers(dev, port_nums, 16);
  
  // Verify bus matches
  if (bus_num != target_bus) {
    return 0;
  }
  // Verify port path matches
  if (port_count != static_cast<int>(target_port_len)) {
    return 0;
  }
  for (size_t i = 0; i < target_port_len; ++i) {
    if (port_nums[i] != target_port_path[i]) {
      return 0;
    }
  }
  
  if (event == LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED) {
    RCLCPP_INFO(
      node->get_logger(),
      "libusb: camera arrived at port 3-3-1-1 "
      "(vid=0x%04x pid=0x%04x)",
      desc.idVendor, desc.idProduct);
    node->m_needs_reconnect = true;
  } else if (event == LIBUSB_HOTPLUG_EVENT_DEVICE_LEFT) {
    RCLCPP_WARN(
      node->get_logger(),
      "libusb: camera unplugged from port 3-3-1-1 "
      "(vid=0x%04x pid=0x%04x)",
      desc.idVendor, desc.idProduct);
  }
  return 0;
}

void rotate_image_180(sensor_msgs::msg::Image & image)
{
  const size_t total_pixels = static_cast<size_t>(image.width) * static_cast<size_t>(image.height);
  if (total_pixels < 2 || image.data.empty()) {
    return;
  }

  // Fast path: OpenCV's in-place flip is SIMD-optimized on most platforms.
  if (image.step > 0) {
    const size_t row_step = static_cast<size_t>(image.step);
    const size_t expected_size = row_step * static_cast<size_t>(image.height);
    if (expected_size == image.data.size() &&
      image.step % image.width == 0 &&
      image.width <= static_cast<uint32_t>(std::numeric_limits<int>::max()) &&
      image.height <= static_cast<uint32_t>(std::numeric_limits<int>::max()))
    {
      const size_t channels = image.step / image.width;
      if (channels > 0 && channels <= 4) {
        cv::Mat mat(
          static_cast<int>(image.height),
          static_cast<int>(image.width),
          CV_8UC(static_cast<int>(channels)),
          image.data.data(),
          row_step);
        cv::flip(mat, mat, -1);
        return;
      }
    }
  }

  if (image.data.size() % total_pixels != 0) {
    return;
  }

  const size_t pixel_stride = image.data.size() / total_pixels;
  if (pixel_stride == 0) {
    return;
  }

  uint8_t * front_ptr = image.data.data();
  uint8_t * back_ptr = image.data.data() + ((total_pixels - 1) * pixel_stride);
  thread_local std::vector<uint8_t> scratch;
  scratch.resize(pixel_stride);
  for (size_t i = 0; i < total_pixels / 2; ++i) {
    std::memcpy(scratch.data(), front_ptr, pixel_stride);
    std::memcpy(front_ptr, back_ptr, pixel_stride);
    std::memcpy(back_ptr, scratch.data(), pixel_stride);
    front_ptr += pixel_stride;
    back_ptr -= pixel_stride;
  }
}

}  // namespace

UsbCamNode::UsbCamNode(const rclcpp::NodeOptions & node_options)
: Node("usb_cam", node_options),
  m_camera(new usb_cam::UsbCam()),
  m_image_msg(new sensor_msgs::msg::Image()),
  m_compressed_img_msg(nullptr),
  // Publishers are created lazily in update() the first time a subscriber
  // appears, and destroyed again when the last subscriber leaves. Combined
  // with the lazy V4L2 stream start, this ensures the camera consumes zero
  // USB bandwidth (and presents zero topic endpoints) when nobody is listening.
  m_image_publisher(nullptr),
  m_compressed_image_publisher(nullptr),
  m_compressed_cam_info_publisher(nullptr),
  m_parameters(),
  m_camera_info_msg(new sensor_msgs::msg::CameraInfo()),
  m_service_capture(
    this->create_service<std_srvs::srv::SetBool>(
      "set_capture",
      std::bind(
        &UsbCamNode::service_capture,
        this,
        std::placeholders::_1,
        std::placeholders::_2,
        std::placeholders::_3)))
{
  // declare params
  this->declare_parameter("camera_name", "default_cam");
  this->declare_parameter("camera_info_url", "");
  this->declare_parameter("framerate", 30.0);
  this->declare_parameter("frame_id", "default_cam");
  this->declare_parameter("image_height", 480);
  this->declare_parameter("image_width", 640);
  this->declare_parameter("io_method", "mmap");
  this->declare_parameter("pixel_format", "yuyv");
  this->declare_parameter("av_device_format", "YUV422P");
  this->declare_parameter("video_device", "/dev/video0");
  this->declare_parameter("brightness", -65);  // 0-255, -1 "leave alone"
  this->declare_parameter("contrast", -1);    // 0-255, -1 "leave alone"
  this->declare_parameter("saturation", -1);  // 0-255, -1 "leave alone"
  this->declare_parameter("sharpness", -1);   // 0-255, -1 "leave alone"
  this->declare_parameter("gain", -1);        // 0-100?, -1 "leave alone"
  this->declare_parameter("auto_white_balance", true);
  this->declare_parameter("white_balance", 4000);
  this->declare_parameter("autoexposure", true);
  this->declare_parameter("exposure", 100);
  this->declare_parameter("autofocus", false);

  this->declare_parameter("focus", -1);  // 0-255, -1 "leave alone"
  this->declare_parameter("hue", -41);             // -40 ~ 40
  this->declare_parameter("gamma", -1);           // 72 ~ 500
  this->declare_parameter("power_line_frequency", -1);  // 0=Disabled,1=50Hz,2=60Hz
  this->declare_parameter("backlight_compensation", -1); // 0~2
  this->declare_parameter("exposure_dynamic_framerate", false);
  this->declare_parameter("use_opencl_color_convert", false);
  this->declare_parameter("rotate_180", false);
  get_params();
  init();
  m_parameters_callback_handle = add_on_set_parameters_callback(
    std::bind(
      &UsbCamNode::parameters_callback, this,
      std::placeholders::_1));
}

UsbCamNode::~UsbCamNode()
{
  RCLCPP_WARN(this->get_logger(), "Shutting down");
  m_image_msg.reset();
  m_compressed_img_msg.reset();
  m_camera_info_msg.reset();
  m_camera_info.reset();
  m_timer.reset();
  m_service_capture.reset();
  m_parameters_callback_handle.reset();
  stop_usb_monitor();

  delete (m_camera);
}

void UsbCamNode::service_capture(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
  std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  (void) request_header;
  if (request->data) {
    m_camera->start_capturing();
    response->message = "Start Capturing";
  } else {
    m_camera->stop_capturing();
    response->message = "Stop Capturing";
  }
}

std::string resolve_device_path(const std::string & path)
{
  if (std::filesystem::is_symlink(path)) {
    std::filesystem::path target_path = std::filesystem::read_symlink(path);

    // if the target path is relative, resolve it
    if (target_path.is_relative()) {
      target_path = std::filesystem::absolute(path).parent_path() / target_path;
      target_path = std::filesystem::canonical(target_path);
    }

    return target_path.string();
  }
  return path;
}

void UsbCamNode::init()
{
  while (m_parameters.frame_id == "") {
    RCLCPP_WARN_ONCE(
      this->get_logger(), "Required Parameters not set...waiting until they are set");
    get_params();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }

  // load the camera info
  m_camera_info.reset(
    new camera_info_manager::CameraInfoManager(
      this, m_parameters.camera_name, m_parameters.camera_info_url));
  // check for default camera info
  if (!m_camera_info->isCalibrated()) {
    m_camera_info->setCameraName(m_parameters.device_name);
    m_camera_info_msg->header.frame_id = m_parameters.frame_id;
    m_camera_info_msg->width = m_parameters.image_width;
    m_camera_info_msg->height = m_parameters.image_height;
    m_camera_info->setCameraInfo(*m_camera_info_msg);
  }

  // Check if given device name is an available v4l2 device
  auto available_devices = usb_cam::utils::available_devices();
  if (available_devices.find(m_parameters.device_name) == available_devices.end()) {
    RCLCPP_ERROR_STREAM(
      this->get_logger(),
      "Device specified is not available or is not a vaild V4L2 device: `" <<
        m_parameters.device_name << "`"
    );
    RCLCPP_INFO(this->get_logger(), "Available V4L2 devices are:");
    for (const auto & device : available_devices) {
      RCLCPP_INFO_STREAM(this->get_logger(), "    " << device.first);
      RCLCPP_INFO_STREAM(this->get_logger(), "        " << device.second.card);
    }
    rclcpp::shutdown();
    return;
  }

  // if pixel format is equal to 'mjpeg', i.e. raw mjpeg stream, prepare the
  // compressed image message (publishers themselves are created lazily in
  // update() when a subscriber appears).
  if (m_parameters.pixel_format_name == "mjpeg" || m_parameters.pixel_format_name == "raw_mjpeg") {
    m_compressed_img_msg.reset(new sensor_msgs::msg::CompressedImage());
    m_compressed_img_msg->header.frame_id = m_parameters.frame_id;
  }

  m_image_msg->header.frame_id = m_parameters.frame_id;
  RCLCPP_INFO(
    this->get_logger(), "Starting '%s' (%s) at %dx%d via %s (%s) at %i FPS",
    m_parameters.camera_name.c_str(), m_parameters.device_name.c_str(),
    m_parameters.image_width, m_parameters.image_height, m_parameters.io_method_name.c_str(),
    m_parameters.pixel_format_name.c_str(), m_parameters.framerate);
  // set the IO method
  io_method_t io_method =
    usb_cam::utils::io_method_from_string(m_parameters.io_method_name);
  if (io_method == usb_cam::utils::IO_METHOD_UNKNOWN) {
    RCLCPP_ERROR_ONCE(
      this->get_logger(),
      "Unknown IO method '%s'", m_parameters.io_method_name.c_str());
    rclcpp::shutdown();
    return;
  }

  // configure the camera (opens the V4L2 device, allocates buffers, sets format)
  // NOTE: we intentionally do NOT call m_camera->start() here. Starting the V4L2
  // stream (VIDIOC_STREAMON) reserves USB isochronous bandwidth, which can fail
  // when another camera on the same USB controller is already streaming -
  // especially for high-bandwidth formats like yuyv. Streaming is started lazily
  // in update() the first time a subscriber connects, and stopped again when the
  // last subscriber leaves.
  m_camera->configure(m_parameters, io_method);

  set_v4l2_params();

  m_streaming = false;

  // TODO(lucasw) should this check a little faster than expected frame rate?
  // TODO(lucasw) how to do small than ms, or fractional ms- std::chrono::nanoseconds?
  const int period_ms = 1000.0 / m_parameters.framerate;
  m_timer = this->create_wall_timer(
    std::chrono::milliseconds(static_cast<int64_t>(period_ms)),
    std::bind(&UsbCamNode::update, this));
  RCLCPP_INFO_STREAM(this->get_logger(), "Timer triggering every " << period_ms << " ms");

  start_usb_monitor();
}

void UsbCamNode::get_params()
{
  auto parameters_client = std::make_shared<rclcpp::SyncParametersClient>(this);
  auto parameters = parameters_client->get_parameters(
    {
      "camera_name", "camera_info_url", "frame_id", "framerate", "image_height", "image_width",
      "io_method", "pixel_format", "av_device_format", "video_device", "brightness", "contrast",
      "saturation", "sharpness", "gain", "auto_white_balance", "white_balance", "autoexposure",
      "exposure", "autofocus", "focus" , "hue", "gamma", "power_line_frequency", "backlight_compensation",
      "exposure_dynamic_framerate", "use_opencl_color_convert", "rotate_180"
    }
  );

  assign_params(parameters);
}

void UsbCamNode::assign_params(const std::vector<rclcpp::Parameter> & parameters)
{
  for (auto & parameter : parameters) {
    if (parameter.get_name() == "camera_name") {
      RCLCPP_INFO(this->get_logger(), "camera_name value: %s", parameter.value_to_string().c_str());
      m_parameters.camera_name = parameter.value_to_string();
    } else if (parameter.get_name() == "camera_info_url") {
      m_parameters.camera_info_url = parameter.value_to_string();
    } else if (parameter.get_name() == "frame_id") {
      m_parameters.frame_id = parameter.value_to_string();
    } else if (parameter.get_name() == "framerate") {
      RCLCPP_WARN(this->get_logger(), "framerate: %f", parameter.as_double());
      m_parameters.framerate = parameter.as_double();
    } else if (parameter.get_name() == "image_height") {
      m_parameters.image_height = parameter.as_int();
    } else if (parameter.get_name() == "image_width") {
      m_parameters.image_width = parameter.as_int();
    } else if (parameter.get_name() == "io_method") {
      m_parameters.io_method_name = parameter.value_to_string();
    } else if (parameter.get_name() == "pixel_format") {
      m_parameters.pixel_format_name = parameter.value_to_string();
    } else if (parameter.get_name() == "av_device_format") {
      m_parameters.av_device_format = parameter.value_to_string();
    } else if (parameter.get_name() == "video_device") {
      m_parameters.device_name = resolve_device_path(parameter.value_to_string());
    } else if (parameter.get_name() == "brightness") {
      m_parameters.brightness = parameter.as_int();
    } else if (parameter.get_name() == "contrast") {
      m_parameters.contrast = parameter.as_int();
    } else if (parameter.get_name() == "saturation") {
      m_parameters.saturation = parameter.as_int();
    } else if (parameter.get_name() == "sharpness") {
      m_parameters.sharpness = parameter.as_int();
    } else if (parameter.get_name() == "gain") {
      m_parameters.gain = parameter.as_int();
    } else if (parameter.get_name() == "auto_white_balance") {
      m_parameters.auto_white_balance = parameter.as_bool();
    } else if (parameter.get_name() == "white_balance") {
      m_parameters.white_balance = parameter.as_int();
    } else if (parameter.get_name() == "autoexposure") {
      m_parameters.autoexposure = parameter.as_bool();
    } else if (parameter.get_name() == "exposure") {
      m_parameters.exposure = parameter.as_int();
    } else if (parameter.get_name() == "autofocus") {
      m_parameters.autofocus = parameter.as_bool();
    } else if (parameter.get_name() == "focus") {
      m_parameters.focus = parameter.as_int();
    } else if (parameter.get_name() == "hue") {
      m_parameters.hue = parameter.as_int();
    } else if (parameter.get_name() == "gamma") {
      m_parameters.gamma = parameter.as_int();
    } else if (parameter.get_name() == "power_line_frequency") {
      m_parameters.power_line_frequency = parameter.as_int();
    } else if (parameter.get_name() == "backlight_compensation") {
      m_parameters.backlight_compensation = parameter.as_int();
    } else if (parameter.get_name() == "exposure_dynamic_framerate") {
      m_parameters.exposure_dynamic_framerate = parameter.as_bool();
    } else if (parameter.get_name() == "use_opencl_color_convert") {
      m_parameters.use_opencl_color_convert = parameter.as_bool();
    } else if (parameter.get_name() == "rotate_180") {
      m_parameters.rotate_180 = parameter.as_bool();
    } else {
      RCLCPP_WARN(this->get_logger(), "Invalid parameter name: %s", parameter.get_name().c_str());
    }
  }
}

/// @brief Send current parameters to V4L2 device
/// TODO(flynneva): should this actuaully be part of UsbCam class?
void UsbCamNode::set_v4l2_params()
{


  // check auto white balance
  if (m_parameters.auto_white_balance) {
    m_camera->set_v4l_parameter("white_balance_automatic", 1);
    RCLCPP_INFO(this->get_logger(), "Setting 'white_balance_automatic' to %d", 1);
  } else {
    RCLCPP_INFO(this->get_logger(), "Setting 'white_balance' to %d", m_parameters.white_balance);
    m_camera->set_v4l_parameter("white_balance_automatic", 0);
    m_camera->set_v4l_parameter("white_balance_temperature", m_parameters.white_balance);
  }

  // check auto exposure
  if (!m_parameters.autoexposure) {
    RCLCPP_INFO(this->get_logger(), "Setting 'exposure_auto' to %d", 1);
    RCLCPP_INFO(this->get_logger(), "Setting 'exposure' to %d", m_parameters.exposure);
    // turn down exposure control (from max of 3)
    m_camera->set_v4l_parameter("auto_exposure", 1);
    // change the exposure level
    m_camera->set_v4l_parameter("exposure_time_absolute", m_parameters.exposure);
  } else {
    RCLCPP_INFO(this->get_logger(), "Setting 'exposure_auto' to %d", 3);
    m_camera->set_v4l_parameter("auto_exposure", 3);
  }

  // check auto focus
  if (m_parameters.autofocus) {
    m_camera->set_auto_focus(1);
    RCLCPP_INFO(this->get_logger(), "Setting 'focus_auto' to %d", 1);
    m_camera->set_v4l_parameter("focus_auto", 1);
  } else {
    RCLCPP_INFO(this->get_logger(), "Setting 'focus_auto' to %d", 0);
    m_camera->set_v4l_parameter("focus_auto", 0);
    if (m_parameters.focus >= 0) {
      RCLCPP_INFO(this->get_logger(), "Setting 'focus_absolute' to %d", m_parameters.focus);
      m_camera->set_v4l_parameter("focus_absolute", m_parameters.focus);
    }
  }

  if (m_parameters.hue >= -40) {
    RCLCPP_INFO(this->get_logger(), "Setting 'hue' to %d", m_parameters.hue);
    m_camera->set_v4l_parameter("hue", m_parameters.hue);
  }

  if (m_parameters.gamma >= 0) {
    RCLCPP_INFO(this->get_logger(), "Setting 'gamma' to %d", m_parameters.gamma);
    m_camera->set_v4l_parameter("gamma", m_parameters.gamma);
  }

  if (m_parameters.power_line_frequency >= 0) {
    RCLCPP_INFO(this->get_logger(), "Setting 'power_line_frequency' to %d", m_parameters.power_line_frequency);
    m_camera->set_v4l_parameter("power_line_frequency", m_parameters.power_line_frequency);
  }

  if (m_parameters.backlight_compensation >= 0) {
    RCLCPP_INFO(this->get_logger(), "Setting 'backlight_compensation' to %d", m_parameters.backlight_compensation);
    m_camera->set_v4l_parameter("backlight_compensation", m_parameters.backlight_compensation);
  }

  if (m_parameters.exposure_dynamic_framerate) {
    m_camera->set_v4l_parameter("exposure_dynamic_framerate", 1);
    RCLCPP_INFO(this->get_logger(), "Setting 'exposure_dynamic_framerate' to 1");
  } else {
    m_camera->set_v4l_parameter("exposure_dynamic_framerate", 0);
    RCLCPP_INFO(this->get_logger(), "Setting 'exposure_dynamic_framerate' to 0");
  }

    // set camera parameters
  if (m_parameters.brightness >= -64) {
    RCLCPP_INFO(this->get_logger(), "Setting 'brightness' to %d", m_parameters.brightness);
    m_camera->set_v4l_parameter("brightness", m_parameters.brightness);
  }

  if (m_parameters.contrast >= 0) {
    RCLCPP_INFO(this->get_logger(), "Setting 'contrast' to %d", m_parameters.contrast);
    m_camera->set_v4l_parameter("contrast", m_parameters.contrast);
  }

  if (m_parameters.saturation >= 0) {
    RCLCPP_INFO(this->get_logger(), "Setting 'saturation' to %d", m_parameters.saturation);
    m_camera->set_v4l_parameter("saturation", m_parameters.saturation);
  }

  if (m_parameters.sharpness >= 0) {
    RCLCPP_INFO(this->get_logger(), "Setting 'sharpness' to %d", m_parameters.sharpness);
    m_camera->set_v4l_parameter("sharpness", m_parameters.sharpness);
  }

  if (m_parameters.gain >= 0) {
    RCLCPP_INFO(this->get_logger(), "Setting 'gain' to %d", m_parameters.gain);
    m_camera->set_v4l_parameter("gain", m_parameters.gain);
  }

}

bool UsbCamNode::take_and_send_image()
{
  // Only resize if required
  if (m_image_msg->data.size() != m_camera->get_image_size_in_bytes()) {
    m_image_msg->width = m_camera->get_image_width();
    m_image_msg->height = m_camera->get_image_height();
    m_image_msg->encoding = m_camera->get_pixel_format()->ros();
    m_image_msg->step = m_camera->get_image_step();
    if (m_image_msg->step == 0) {
      // Some formats don't have a linesize specified by v4l2
      // Fall back to manually calculating it step = size / height
      m_image_msg->step = m_camera->get_image_size_in_bytes() / m_image_msg->height;
    }
    m_image_msg->data.resize(m_camera->get_image_size_in_bytes());
  }

  // grab the image, pass image msg buffer to fill
  m_camera->get_image(reinterpret_cast<char *>(&m_image_msg->data[0]));
  if (m_parameters.rotate_180) {
    rotate_image_180(*m_image_msg);
  }

  auto stamp = m_camera->get_image_timestamp();
  m_image_msg->header.stamp.sec = stamp.tv_sec;
  m_image_msg->header.stamp.nanosec = stamp.tv_nsec;

  *m_camera_info_msg = m_camera_info->getCameraInfo();
  m_camera_info_msg->header = m_image_msg->header;

  // update() guarantees this is only called when there is at least one subscriber,
  // so we can publish unconditionally here.
  m_image_publisher->publish(*m_image_msg, *m_camera_info_msg);
  return true;
}

bool UsbCamNode::discard_frame()
{
  if (m_image_msg->data.size() != m_camera->get_image_size_in_bytes()) {
    m_image_msg->width = m_camera->get_image_width();
    m_image_msg->height = m_camera->get_image_height();
    m_image_msg->encoding = m_camera->get_pixel_format()->ros();
    m_image_msg->step = m_camera->get_image_step();
    if (m_image_msg->step == 0) {
      m_image_msg->step = m_camera->get_image_size_in_bytes() / m_image_msg->height;
    }
    m_image_msg->data.resize(m_camera->get_image_size_in_bytes());
  }

  m_camera->get_image(reinterpret_cast<char *>(&m_image_msg->data[0]));
  return true;
}

bool UsbCamNode::take_and_send_image_mjpeg()
{
  // Only resize if required
  if (m_compressed_img_msg->data.size() != m_camera->get_image_size_in_bytes()) {
    m_compressed_img_msg->format = "jpeg";
    m_compressed_img_msg->data.resize(m_camera->get_image_size_in_bytes());
  }

  // grab the image, pass image msg buffer to fill
  m_camera->get_image(reinterpret_cast<char *>(&m_compressed_img_msg->data[0]));

  if (m_parameters.rotate_180) {
    RCLCPP_WARN_ONCE(
      this->get_logger(),
      "Parameter 'rotate_180' is ignored for MJPEG streams; use an uncompressed RGB/YUV format instead.");
  }

  auto stamp = m_camera->get_image_timestamp();
  m_compressed_img_msg->header.stamp.sec = stamp.tv_sec;
  m_compressed_img_msg->header.stamp.nanosec = stamp.tv_nsec;

  *m_camera_info_msg = m_camera_info->getCameraInfo();
  m_camera_info_msg->header = m_compressed_img_msg->header;

  m_compressed_image_publisher->publish(*m_compressed_img_msg);
  m_compressed_cam_info_publisher->publish(*m_camera_info_msg);

  // Also publish to image_raw with the same JPEG data for subscribers on that topic
  m_image_msg->header = m_compressed_img_msg->header;
  m_image_msg->width = m_camera->get_image_width();
  m_image_msg->height = m_camera->get_image_height();
  m_image_msg->encoding = "jpeg";
  m_image_msg->step = 0;
  m_image_msg->data = m_compressed_img_msg->data;
  m_raw_mjpeg_image_publisher->publish(*m_image_msg);

  return true;
}

rcl_interfaces::msg::SetParametersResult UsbCamNode::parameters_callback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  RCLCPP_DEBUG(this->get_logger(), "Setting parameters for %s", m_parameters.camera_name.c_str());
  m_timer->reset();
  assign_params(parameters);
  set_v4l2_params();
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  result.reason = "success";
  return result;
}

void UsbCamNode::stop_usb_monitor()
{
  m_usb_monitor_running = false;
  if (m_usb_monitor_thread.joinable()) {
    m_usb_monitor_thread.join();
  }
  if (m_hotplug_handle != static_cast<libusb_hotplug_callback_handle>(-1)) {
    libusb_hotplug_deregister_callback(m_libusb_ctx, m_hotplug_handle);
    m_hotplug_handle = static_cast<libusb_hotplug_callback_handle>(-1);
  }
  if (m_libusb_ctx) {
    libusb_exit(m_libusb_ctx);
    m_libusb_ctx = nullptr;
  }
  RCLCPP_INFO(this->get_logger(), "libusb: hotplug monitor stopped");
}

void UsbCamNode::check_device_connection() {
  if (m_camera->get_fd() >= 0) {
    if (::access(m_parameters.device_name.c_str(), F_OK) == 0) {
      return;  // device file exists, fd is genuinely alive
    }
    RCLCPP_WARN(this->get_logger(),
      "Watchdog: device '%s' no longer exists, forcing reconnect",m_parameters.device_name.c_str());
    delete m_camera;
    m_camera = new usb_cam::UsbCam();
  }

  try {
    const std::string raw_video_device =
      this->get_parameter("video_device").as_string();
    // 重新解析 udev 符号链接
    m_parameters.device_name = resolve_device_path(raw_video_device);
  } catch (const std::exception & e) {
    RCLCPP_INFO(this->get_logger(),"Failed to re-resolve device path: %s", e.what());
  }

  const io_method_t io_method =
    usb_cam::utils::io_method_from_string(m_parameters.io_method_name);
  if (io_method == usb_cam::utils::IO_METHOD_UNKNOWN) {
    return;
  }

  try {
    m_camera->configure(m_parameters, io_method); // 重新打开设备、分配 buffer、设置格式
    set_v4l2_params(); // 重新设置亮度对比度等参数
    m_streaming = false;
    RCLCPP_INFO(
      this->get_logger(),
      "Watchdog: reopened V4L2 device '%s'",
      m_parameters.device_name.c_str());
  } catch (const std::exception & e) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 10000,
      "Watchdog: reopen '%s' failed (will retry next tick): %s",
      m_parameters.device_name.c_str(), e.what());
    m_needs_reconnect = true;
  } catch (const char * e) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 10000,
      "Watchdog: reopen failed (will retry next tick): %s", e);
    m_needs_reconnect = true;
  } catch (...) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 10000,
      "Watchdog: reopen failed (will retry next tick)");
    m_needs_reconnect = true;
  }
}

void UsbCamNode::start_usb_monitor() {
  int rc = libusb_init(&m_libusb_ctx);
  if (rc < 0) {
    RCLCPP_ERROR(this->get_logger(),
      "libusb: init failed: %s", libusb_error_name(rc));
    return;
  }
  const auto ev = static_cast<libusb_hotplug_event>(
    LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED |
    LIBUSB_HOTPLUG_EVENT_DEVICE_LEFT);
  rc = libusb_hotplug_register_callback(
    m_libusb_ctx, ev, LIBUSB_HOTPLUG_NO_FLAGS,
    LIBUSB_HOTPLUG_MATCH_ANY,  // any vendor_id
    LIBUSB_HOTPLUG_MATCH_ANY,  // any product_id
    LIBUSB_HOTPLUG_MATCH_ANY,  // any device_class
    on_usb_camera_hotplug, this, &m_hotplug_handle);
  if (rc < 0) {
    RCLCPP_ERROR(this->get_logger(),"libusb: hotplug register failed: %s",libusb_error_name(rc));
    libusb_exit(m_libusb_ctx);
    m_libusb_ctx = nullptr;
    return;
  }
  RCLCPP_INFO(this->get_logger(),"libusb: hotplug monitor started port 3-3-1-1");
  m_usb_monitor_running = true;
  m_usb_monitor_thread = std::thread([this]() {
    while (m_usb_monitor_running) {
      struct timeval tv;
      tv.tv_sec = 1;
      tv.tv_usec = 0;
      libusb_handle_events_timeout(m_libusb_ctx, &tv);
    }
    RCLCPP_INFO(this->get_logger(), "libusb: event loop stopped");
  });
}

void UsbCamNode::update()
{
  // Build the fully-qualified output topic names so we can ask the ROS graph
  // about subscribers WITHOUT needing to keep a publisher alive.
  const std::string ns = this->get_namespace();
  const std::string prefix = (ns == "/") ? std::string("/") : (ns + "/");
  const std::string image_topic = prefix + std::string(BASE_TOPIC_NAME);
  const std::string compressed_topic = image_topic + "/compressed";

  if (m_needs_reconnect.exchange(false)) { // 如果之前是 true，就清零并进入
    check_device_connection();
  }

  // Query the ROS graph directly. This works even when our local publisher
  // doesn't exist yet, which lets us detect the "first subscriber" event and
  // only then create the publisher + start the V4L2 stream.
  // Note: we intentionally do NOT count subscribers on camera_info, because
  // ros2 tools (daemon, rqt_image_view, etc.) routinely subscribe to it
  // implicitly and would keep the V4L2 stream alive forever.
  const size_t image_sub_count =
    this->count_subscribers(image_topic) +
    this->count_subscribers(compressed_topic);
  const bool has_subscribers = (image_sub_count > 0);

  // --- Publisher lifecycle: create on first subscriber, destroy on last ---
  if (has_subscribers && !m_image_publisher) {
    m_image_publisher = std::make_shared<image_transport::CameraPublisher>(
      image_transport::create_camera_publisher(
        this, BASE_TOPIC_NAME,
        rclcpp::QoS{2}.get_rmw_qos_profile()));

    if (m_parameters.pixel_format_name == "mjpeg" ||
        m_parameters.pixel_format_name == "raw_mjpeg") {
      m_compressed_image_publisher =
        this->create_publisher<sensor_msgs::msg::CompressedImage>(
          std::string(BASE_TOPIC_NAME) + "/compressed", rclcpp::QoS(2));
      m_raw_mjpeg_image_publisher =
        this->create_publisher<sensor_msgs::msg::Image>(
          std::string(BASE_TOPIC_NAME), rclcpp::QoS(2));
      m_compressed_cam_info_publisher =
        this->create_publisher<sensor_msgs::msg::CameraInfo>(
          "camera_info", rclcpp::QoS(2));
    }
    RCLCPP_INFO(
      this->get_logger(),
      "Subscriber detected on '%s' (count=%zu): created publishers",
      image_topic.c_str(), image_sub_count);
  } else if (!has_subscribers && m_image_publisher) {
    m_image_publisher.reset();
    m_compressed_image_publisher.reset();
    m_raw_mjpeg_image_publisher.reset();
    m_compressed_cam_info_publisher.reset();
    RCLCPP_INFO(
      this->get_logger(),
      "No subscribers on '%s': destroyed publishers", image_topic.c_str());
  }

  // --- V4L2 stream lifecycle: only stream when someone is listening ---
  // This is what actually frees the USB bandwidth.
  if (has_subscribers && !m_streaming) {
    try {
      m_camera->start_capturing();
      m_streaming = true;
      m_startup_frames_to_discard = static_cast<int>(m_camera->number_of_buffers());
      while (m_startup_frames_to_discard-- > 0) {
        discard_frame();
      }
      RCLCPP_INFO(
        this->get_logger(),
        "Started V4L2 stream on '%s'", m_parameters.device_name.c_str());
      return;
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Unable to start V4L2 stream on '%s' (will reopen via watchdog): %s",
        m_parameters.device_name.c_str(), e.what());
      delete m_camera;
      m_camera = new usb_cam::UsbCam();
      m_streaming = false;
      return;
    }
  } else if (!has_subscribers && m_streaming) {
    try {
      m_camera->stop_capturing();
      RCLCPP_INFO(
        this->get_logger(),
        "Stopped V4L2 stream on '%s' to free USB bandwidth",
        m_parameters.device_name.c_str());
    } catch (const std::exception & e) {
      RCLCPP_WARN(
        this->get_logger(), "Error stopping V4L2 stream: %s", e.what());
    }
    m_streaming = false;
    m_startup_frames_to_discard = 0;
    return;
  }

  if (!has_subscribers || !m_streaming) {
    return;
  }

  if (!m_camera->is_capturing()) {
    return;
  }

  // If the camera exposure longer higher than the framerate period
  // then that caps the framerate.
  try {
    bool isSuccessful = (m_parameters.pixel_format_name == "mjpeg" || m_parameters.pixel_format_name == "raw_mjpeg") ?
      take_and_send_image_mjpeg() :
      take_and_send_image();
    if (!isSuccessful) {
      RCLCPP_WARN_ONCE(this->get_logger(), "USB camera did not respond in time.");
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Capture on '%s' failed: %s. Will reopen via watchdog.",
      m_parameters.device_name.c_str(), e.what());
    delete m_camera;
    m_camera = new usb_cam::UsbCam();
    m_streaming = false;
  }
}
}  // namespace usb_cam


#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(usb_cam::UsbCamNode)
