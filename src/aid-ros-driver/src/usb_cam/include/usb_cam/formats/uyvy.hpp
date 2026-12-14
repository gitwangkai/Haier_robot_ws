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


#ifndef USB_CAM__FORMATS__UYVY_HPP_
#define USB_CAM__FORMATS__UYVY_HPP_

#include <memory>

#include "opencv2/imgproc.hpp"
#include "aid_opencl_process/opencl_image_processor.hpp"
#include "linux/videodev2.h"

#include "usb_cam/formats/pixel_format_base.hpp"
#include "usb_cam/formats/utils.hpp"


namespace usb_cam
{
namespace formats
{

class UYVY : public pixel_format_base
{
public:
  explicit UYVY(const format_arguments_t & args = format_arguments_t())
  : pixel_format_base(
      "uyvy",
      V4L2_PIX_FMT_UYVY,
      usb_cam::constants::YUV422,
      2,
      8,
      false)
  {
    (void)args;
  }
};


class UYVY2RGB : public pixel_format_base
{
public:
  explicit UYVY2RGB(const format_arguments_t & args = format_arguments_t())
  : pixel_format_base(
      "uyvy2rgb",
      V4L2_PIX_FMT_UYVY,
      usb_cam::constants::RGB8,
      3,
      8,
      true),
    m_number_of_pixels(args.pixels),
    m_width(args.width),
    m_height(args.height),
    m_opencl_processor(args.use_opencl_color_convert ?
      std::make_shared<OpenClImageProcessor>() : nullptr)
  {}

  /// @brief In this format each four bytes is two pixels.
  /// Each four bytes is two Y's, a Cb and a Cr.
  /// Each Y goes to one of the pixels, and the Cb and Cr belong to both pixels.
  /// As you can see, the Cr and Cb components have half the horizontal resolution
  /// of the Y component. V4L2_PIX_FMT_UYVY is known in the Windows environment as YUY2.
  ///
  /// Source: https://www.linuxtv.org/downloads/v4l-dvb-apis-old/V4L2-PIX-FMT-YUYV.html
  ///
  // Use `INDENT-OFF` here to disable uncrustify for this function due to
  // differing uncrustify formats for different distros
  // *INDENT-OFF*
  void convert(const char * & src, char * & dest, const int & bytes_used) override
  {
    if (m_opencl_processor &&
      m_opencl_processor->ConvertUyvyToRgb(
        reinterpret_cast<const uint8_t *>(src),
        static_cast<size_t>(bytes_used),
        m_width,
        m_height,
        reinterpret_cast<uint8_t *>(dest),
        m_number_of_pixels * 3U))
    {
      return;
    }

    // CPU fallback: use OpenCV's NEON-optimized YUV→RGB conversion
    (void)bytes_used;
    cv::Mat uyvy(m_height, m_width, CV_8UC2, const_cast<char *>(src));
    cv::Mat rgb(m_height, m_width, CV_8UC3, dest);
    cv::cvtColor(uyvy, rgb, cv::COLOR_YUV2RGB_UYVY);
  }
  // *INDENT-ON*

private:
  size_t m_number_of_pixels;
  int m_width;
  int m_height;
  std::shared_ptr<OpenClImageProcessor> m_opencl_processor;
};

}  // namespace formats
}  // namespace usb_cam

#endif  // USB_CAM__FORMATS__UYVY_HPP_
