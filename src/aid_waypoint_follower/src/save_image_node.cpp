#include <filesystem>

#include "cv_bridge/cv_bridge.h"
#include "aid_robot_py/srv/save_image.hpp"
#include "opencv2/opencv.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;
using std::placeholders::_2;
#define READ_PARAM(TYPE, NAME, VAR, INIT)   \
  VAR = INIT;                               \
  this->declare_parameter<TYPE>(NAME, VAR); \
  this->get_parameter(NAME, VAR);

class ImageSaverNode : public rclcpp::Node {
 public:
  ImageSaverNode() : Node("image_saver_node") {
    std::string save_dir_as_string;
    READ_PARAM(std::string, "save_image_dir", save_dir_as_string,
               "/tmp/waypoint_images");
    save_dir_ = save_dir_as_string;
    try {
      if (!std::filesystem::exists(save_dir_)) {
        RCLCPP_WARN(logger_,
                    "Provided save directory for photo at waypoint plugin does "
                    "not exist,"
                    "provided directory is: %s, the directory will be created "
                    "automatically.",
                    save_dir_.c_str());
        if (!std::filesystem::create_directory(save_dir_)) {
          RCLCPP_ERROR(logger_,
                       "Failed to create directory!: %s required by photo at "
                       "waypoint plugin, "
                       "exiting the plugin with failure!",
                       save_dir_.c_str());
        }
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR(
          logger_,
          "Exception (%s) thrown while attempting to create image capture "
          "directory."
          " This task executor is being disabled as it cannot save images.",
          e.what());
    }

    subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/camera/image_raw", 10,
        std::bind(&ImageSaverNode::image_callback, this, _1));

    service_ = this->create_service<aid_robot_py::srv::SaveImage>(
        "save_image_service",
        std::bind(&ImageSaverNode::save_image_callback, this, _1, _2));

    RCLCPP_INFO(this->get_logger(), "Image saver node initialized");
  }

 private:
  void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(image_mutex_);
    latest_image_ = msg;
  }

  void save_image_callback(
      const aid_robot_py::srv::SaveImage::Request::SharedPtr request,
      aid_robot_py::srv::SaveImage::Response::SharedPtr response) {
    std::lock_guard<std::mutex> lock(image_mutex_);

    if (!latest_image_) {
      response->success = false;
      response->message = "No image available";
      RCLCPP_WARN(this->get_logger(), "Save request failed: No image received");
      return;
    }

    try {
      cv_bridge::CvImagePtr cv_image =
          cv_bridge::toCvCopy(*latest_image_, latest_image_->encoding);
      std::string filename = save_dir_ + "/" + request->filename;
      if (cv::imwrite(filename, cv_image->image)) {
        response->success = true;
        response->message = "Image saved to: " + filename;
        RCLCPP_INFO(this->get_logger(), "Successfully saved image to: %s",
                    filename.c_str());
      } else {
        response->success = false;
        response->message = "Failed to write file";
        RCLCPP_ERROR(this->get_logger(), "File write failed for path: %s",
                     filename.c_str());
      }
    } catch (const cv_bridge::Exception& e) {
      response->success = false;
      response->message = "Image conversion failed: " + std::string(e.what());
      RCLCPP_ERROR(this->get_logger(), "CV Bridge error: %s", e.what());
    } catch (const cv::Exception& e) {
      response->success = false;
      response->message = "OpenCV error: " + std::string(e.what());
      RCLCPP_ERROR(this->get_logger(), "OpenCV error: %s", e.what());
    }
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rclcpp::Service<aid_robot_py::srv::SaveImage>::SharedPtr service_;
  sensor_msgs::msg::Image::SharedPtr latest_image_;
  std::mutex image_mutex_;
  std::string save_dir_;
  rclcpp::Logger logger_{rclcpp::get_logger("image_saver_node")};
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImageSaverNode>());
  rclcpp::shutdown();
  return 0;
}
