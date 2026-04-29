#include "robot_bringup/release_info_server.hpp"

#include <yaml-cpp/yaml.h>

#include <stdexcept>
#include <string>

namespace release_info
{

ReleaseInfoServer::ReleaseInfoServer(const rclcpp::NodeOptions & options)
: Node("release_info_server", options)
{
  this->declare_parameter<std::string>("yaml_path", "");
  const std::string yaml_path = this->get_parameter("yaml_path").as_string();

  loadReleaseInfo(yaml_path);

  service_ = this->create_service<std_srvs::srv::Trigger>(
    "get_release_info",
    std::bind(
      &ReleaseInfoServer::handleTrigger, this,
      std::placeholders::_1, std::placeholders::_2));

  RCLCPP_INFO(this->get_logger(), "ReleaseInfoServer started, version: %s", version_.c_str());
}

void ReleaseInfoServer::loadReleaseInfo(const std::string & yaml_path)
{
  if (yaml_path.empty()) {
    RCLCPP_ERROR(this->get_logger(), "yaml_path parameter is empty");
    return;
  }

  try {
    const YAML::Node config = YAML::LoadFile(yaml_path);

    if (config["version"] && !config["version"].IsNull()) {
      version_ = config["version"].as<std::string>();
    }

    if (config["description"] && !config["description"].IsNull()) {
      description_ = config["description"].as<std::string>();
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "Failed to load release_info yaml: %s", e.what());
  }
}

void ReleaseInfoServer::handleTrigger(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  if (version_.empty() || description_.empty()) {
    response->success = false;
    response->message = "string is null, get version failed";
    return;
  }

  response->success = true;
  response->message = "version: " + version_ + ", description: " + description_;
}

}  // namespace release_info

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<release_info::ReleaseInfoServer>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
