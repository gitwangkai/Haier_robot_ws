// Copyright 2023 Evan Flynn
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
//    * Neither the name of the Evan Flynn nor the names of its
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


#ifndef USB_CAM__FORMATS__MJPEG_HPP_
#define USB_CAM__FORMATS__MJPEG_HPP_
///
/// @file Most of this code follows the example provided by ffmpeg:
///
/// https://www.ffmpeg.org/doxygen/5.1/decode__video_8c_source.html
/// https://www.ffmpeg.org/doxygen/4.0/decode__video_8c_source.html
///

#include <iostream>


extern "C" {
#include "linux/videodev2.h"
}

#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"

#include "usb_cam/formats/pixel_format_base.hpp"
#include "usb_cam/formats/av_pixel_format_helper.hpp"


namespace usb_cam
{
namespace formats
{

class RAW_MJPEG : public pixel_format_base
{
public:
  explicit RAW_MJPEG(const format_arguments_t & args = format_arguments_t())
  : pixel_format_base(
      "raw_mjpeg",
      V4L2_PIX_FMT_MJPEG,
      get_ros_pixel_format_from_av_format(args.av_device_format_str),
      get_channels_from_av_format(args.av_device_format_str),
      get_bit_depth_from_av_format(args.av_device_format_str),
      false)
  {}
};

class MJPEG2RGB : public pixel_format_base
{
public:
  explicit MJPEG2RGB(const format_arguments_t & args = format_arguments_t())
  : pixel_format_base(
      "mjpeg2rgb",
      V4L2_PIX_FMT_MJPEG,
      usb_cam::constants::RGB8,
      3,
      8,
      true),
    m_width(args.width),
    m_height(args.height)
  {}

  /// @brief Decode MJPEG frame to RGB using OpenCV (libjpeg-turbo with NEON acceleration).
  /// This replaces the ffmpeg path which had no accelerated yuv422p→rgb24 on ARM.
  void convert(const char * & src, char * & dest, const int & bytes_used) override
  {
    // Wrap source MJPEG data without copying
    cv::Mat jpeg_data(1, bytes_used, CV_8UC1,
      const_cast<void *>(reinterpret_cast<const void *>(src)));

    // Decode JPEG → BGR using libjpeg-turbo (NEON-optimized on ARM)
    cv::Mat bgr = cv::imdecode(jpeg_data, cv::IMREAD_COLOR);
    if (bgr.empty()) {
      std::cerr << "MJPEG2RGB: failed to decode MJPEG frame" << std::endl;
      return;
    }

    // Convert BGR → RGB directly into destination buffer (NEON-optimized channel swap)
    cv::Mat rgb(m_height, m_width, CV_8UC3, dest);
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
  }

private:
  int m_width;
  int m_height;
};

}  // namespace formats
}  // namespace usb_cam

#endif  // USB_CAM__FORMATS__MJPEG_HPP_
