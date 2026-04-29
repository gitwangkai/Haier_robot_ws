#ifndef ROBOT_BRINGUP__RELEASE_INFO_SERVER_HPP_
#define ROBOT_BRINGUP__RELEASE_INFO_SERVER_HPP_

#include <string>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace release_info
{

class ReleaseInfoServer : public rclcpp::Node
{
public:
  explicit ReleaseInfoServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void loadReleaseInfo(const std::string & yaml_path);

  void handleTrigger(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  std::string version_;
  std::string description_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_;
};

}  // namespace release_info

#endif  // ROBOT_BRINGUP__RELEASE_INFO_SERVER_HPP_
