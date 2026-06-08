/**
 * Copyright (c) 2017, California Institute of Technology.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 * The views and conclusions contained in the software and documentation are
 * those of the authors and should not be interpreted as representing official
 * policies, either expressed or implied, of the California Institute of
 * Technology.
 */

#include "apriltag_ros/continuous_detector.hpp"
#include "opencv2/imgcodecs.hpp"

using namespace apriltag_ros;

ContinuousDetector::ContinuousDetector(const rclcpp::NodeOptions & options)
: nh_(std::make_shared<rclcpp::Node>("apriltag_node", options)), custom_qos_(1)
{
    rclcpp::uninstall_signal_handlers();

    // Declare and get parameters
    draw_tag_detections_image_ = nh_->declare_parameter<bool>("publish_tag_detections_image", false);
    std::string tag_detections_image_topic = nh_->declare_parameter<std::string>("tag_detections_image_topic", "tag_detections_image");
    image_topic_ = nh_->declare_parameter<std::string>("image_topic", "color/image_raw");
    std::string camera_info_topic = nh_->declare_parameter<std::string>("camera_info_topic", "color/camera_info");
    queue_size_ = nh_->declare_parameter<int>("queue_size", 1);
    std::string tag_detections_topic = nh_->declare_parameter<std::string>("tag_detections_topic", "tag_detections");
    alpha_ = nh_->declare_parameter<double>("contrast_alpha", 1.5);  // 对比度系数
    beta_  = nh_->declare_parameter<int>("contrast_beta", 0);        // 亮度偏移
    tag_detector_ = std::shared_ptr<TagDetector>(new TagDetector(nh_));

    // Image_transport
    it_ = std::make_shared<image_transport::ImageTransport>(nh_);

    // 单独订阅 camera_info
    camera_info_sub_ = nh_->create_subscription<sensor_msgs::msg::CameraInfo>(
        camera_info_topic, queue_size_,
        std::bind(&ContinuousDetector::CameraInfoCallback, this, std::placeholders::_1));

    // 图像订阅默认不创建，等 enable_detection 服务开启后再订阅

    tag_detections_publisher_ = nh_->create_publisher<apriltag_ros_interfaces::msg::AprilTagDetectionArray>(tag_detections_topic, 10);


     detection_service_ = nh_->create_service<std_srvs::srv::SetBool>(
        "enable_detection",
        std::bind(&ContinuousDetector::detectionServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
    if (draw_tag_detections_image_)
    {
        tag_detections_image_publisher_ = it_->advertise(tag_detections_image_topic, 1);
    }
}
void ContinuousDetector::detectionServiceCallback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
    enable_detection_ = request->data;
    if (enable_detection_) {
        // 开启检测时订阅图像
        if (!image_sub_) {
            image_sub_ = it_->subscribe(image_topic_, queue_size_,
                                        &ContinuousDetector::ImageCallbackImage, this);
        }
    } else {
        // 关闭检测时取消订阅图像
        image_sub_.shutdown();
        last_image_.reset();
    }
    response->success = true;
    response->message = enable_detection_ ? "Detection enabled" : "Detection disabled";
    RCLCPP_INFO(nh_->get_logger(), "Detection switch: %s", response->message.c_str());
}

void ContinuousDetector::ImageCallbackImage(const sensor_msgs::msg::Image::ConstSharedPtr& image_rect)
{
    last_image_ = image_rect;
    TryProcess();
}

void ContinuousDetector::CameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr& camera_info)
{
    last_camera_info_ = camera_info;
    //TryProcess();
}

void ContinuousDetector::TryProcess()
{

    if (!enable_detection_) {
        return;  // 检测被关闭
    }
    
    if (!last_image_ || !last_camera_info_) {

        return; // 等待两个消息都收到
    }

    sensor_msgs::msg::Image::ConstSharedPtr image_rect = last_image_;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info = last_camera_info_;

    try
    {
        if (image_rect->encoding == "jpeg" || image_rect->encoding == "jpg") {
            // Decode JPEG data directly with OpenCV
            cv::Mat jpeg_data(1, image_rect->data.size(), CV_8UC1,
                const_cast<uint8_t*>(image_rect->data.data()));
            cv::Mat decoded = cv::imdecode(jpeg_data, cv::IMREAD_COLOR);
            if (decoded.empty()) {
                RCLCPP_ERROR(nh_->get_logger(), "Failed to decode JPEG image");
                return;
            }
            cv_image_ = std::make_shared<cv_bridge::CvImage>(
                image_rect->header, "bgr8", decoded);
        } else {
            cv_image_ = cv_bridge::toCvCopy(image_rect, image_rect->encoding);
        }
    }
    catch (cv_bridge::Exception& e)
    {
        RCLCPP_ERROR(nh_->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }
    cv_image_->image.convertTo(cv_image_->image, -1, alpha_, beta_);

    // Publish detected tags
    tag_detections_publisher_->publish(
        tag_detector_->detectTags(cv_image_, camera_info));

    if (draw_tag_detections_image_)
    {
        tag_detector_->drawDetections(cv_image_);
        tag_detections_image_publisher_.publish(cv_image_->toImageMsg());
    }

    // 清掉缓存，避免处理旧数据
    last_image_.reset();
    // last_camera_info_.reset();
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr
ContinuousDetector::get_node_base_interface() const
{
    return this->nh_->get_node_base_interface();
}

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(apriltag_ros::ContinuousDetector)