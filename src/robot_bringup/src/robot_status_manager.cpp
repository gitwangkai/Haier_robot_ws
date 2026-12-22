/******************************************************************************
 * Copyright (c) 2023 dongfang chen
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of chassis_comm nor the
 *       names of its contributors may be used to endorse or promote products
 *       derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 *ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 *LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 *CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 *SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 *INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 *CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 *ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *POSSIBILITY OF SUCH DAMAGE.
 *****************************************************************************/
#include <boost/asio.hpp>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "aid_robot_msgs/srv/control_launch.hpp"
#include "aid_robot_msgs/srv/get_current_map.hpp"
#include "aid_robot_msgs/srv/get_string.hpp"
#include "aid_robot_msgs/srv/map_operation.hpp"
#include "aid_robot_msgs/srv/set_string.hpp"
#include "aid_robot_msgs/srv/status_change.hpp"

#include "cartographer_ros_msgs/msg/trajectory_states.hpp"
#include "cartographer_ros_msgs/srv/finish_trajectory.hpp"
#include "cartographer_ros_msgs/srv/get_trajectory_states.hpp"
#include "cartographer_ros_msgs/srv/write_state.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_map_server/map_saver.hpp"
#include "nav2_msgs/srv/load_map.hpp"
#include "nav2_msgs/srv/save_map.hpp"
#include "nav2_msgs/srv/manage_lifecycle_nodes.hpp"
#include "rclcpp/rclcpp.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "robot_bringup/map_utils.hpp"
#include "robot_bringup/map_save_transaction.hpp"
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <nlohmann/json.hpp>

#include "glog/logging.h"
#include <filesystem>

using namespace std::chrono_literals;
using namespace std::placeholders;

class StatusManagerNode : public rclcpp::Node {
 private:
  enum class NavigationActivity { kUnknown, kInactive, kActive };

  std::string maping_launch_file;
    std::string continue_mapping_launch_file;
  std::string localization_launch_file;
  std::string navigation_launch_file;
  std::string rrt_launch_file_;
    std::string active_mapping_launch_file_;
  std::string map_filepath_;
  std::shared_ptr<rclcpp::Node> nh_;
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string set_status_;
  std::string control_model_;
  std::string slam_status_;
  std::string map_filename_;
  bool use_sim_time_;
  bool autonomous_mapping_active_ = false;
  bool active_mapping_launch_running_ = false;
  bool autonomous_mapping_launch_running_ = false;
  bool rrt_running_ = false;
  bool navigation_exploration_profile_ = false;
  bool navigation_launch_autostart_disabled_ = false;
  bool navigation_state_before_autonomous_mapping_valid_ = false;
  bool navigation_was_active_before_autonomous_mapping_ = false;

  rclcpp::executors::SingleThreadedExecutor::SharedPtr callback_group_executor_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;

  rclcpp::Service<aid_robot_msgs::srv::StatusChange>::SharedPtr
      status_change_server_;
  rclcpp::Service<aid_robot_msgs::srv::MapOperation>::SharedPtr
      map_save_server_;
  rclcpp::Service<aid_robot_msgs::srv::MapOperation>::SharedPtr
      map_save_evidence_server_;
  const std::string map_save_instance_ = std::to_string(::getpid()) + "_" +
      std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
  rclcpp::Client<aid_robot_msgs::srv::ControlLaunch>::SharedPtr   
   start_launch_client_;
  rclcpp::Client<aid_robot_msgs::srv::ControlLaunch>::SharedPtr
      stop_launch_client_;
  rclcpp::Client<nav2_msgs::srv::LoadMap>::SharedPtr     
  map_server_client_;

  rclcpp::Client<nav2_msgs::srv::SaveMap>::SharedPtr map_saver_client_;

  rclcpp::Client<aid_robot_msgs::srv::GetCurrentMap>::SharedPtr get_current_map_client_;

  rclcpp::Client<cartographer_ros_msgs::srv::WriteState>::SharedPtr write_state_client_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
      init_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
      base_link_pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      initialpose_pub_;
  geometry_msgs::msg::PoseStamped latest_robot_pose_;
  bool has_latest_robot_pose_ = false;
  std::chrono::steady_clock::time_point latest_robot_pose_at_{};
  // Pose captured while mapping, reused as localization initial pose after switching to localization
  geometry_msgs::msg::PoseStamped saved_localization_pose_;
  bool has_saved_localization_pose_ = false;
  rclcpp::Service<aid_robot_msgs::srv::GetString>::SharedPtr ip_server_;
  rclcpp::Client<nav2_msgs::srv::LoadMap>::SharedPtr change_map_client_;
  rclcpp::Client<nav2_msgs::srv::ManageLifecycleNodes>::SharedPtr
      lifecycle_manager_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr
      lifecycle_navigation_is_active_client_;
  rclcpp::Client<aid_robot_msgs::srv::SetString>::SharedPtr
      motor_mode_client_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr
      exploration_enable_client_;

  std::string ResolveLaunchFile(const std::string & package_name,
                                const std::string & launch_file) {
    const auto package_share_dir =
        ament_index_cpp::get_package_share_directory(package_name);
    const auto launch_path =
        std::filesystem::path(package_share_dir) / "launch" / launch_file;

    if (!std::filesystem::exists(launch_path)) {
      throw std::runtime_error("Launch file not found: " + launch_path.string());
    }

    return launch_path.string();
  }

  std::string ResolvePackageFile(const std::string & package_name,
                                 const std::string & relative_path) {
    const auto package_share_dir =
        ament_index_cpp::get_package_share_directory(package_name);
    const auto file_path = std::filesystem::path(package_share_dir) /
        relative_path;

    if (!std::filesystem::exists(file_path)) {
      throw std::runtime_error("Package file not found: " + file_path.string());
    }

    return file_path.string();
  }

  bool FinishTrajectory(const int trajectory_id) {
    auto node = rclcpp::Node::make_shared("finish_trajectory_client");

    auto finish_trajectory_client =
        node->create_client<cartographer_ros_msgs::srv::FinishTrajectory>(
            "finish_trajectory");
    auto request = std::make_shared<
        cartographer_ros_msgs::srv::FinishTrajectory::Request>();
    request->trajectory_id = trajectory_id;
    if (false == finish_trajectory_client->wait_for_service(std::chrono::seconds(5))) {
      RCLCPP_INFO(
          rclcpp::get_logger("finish_trajectory_client"),
          "Wait finish_trajectory failed,service not available, return ...");
      return false;
    }
    auto result = finish_trajectory_client->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node, result,
                                           std::chrono::seconds(5)) ==
        rclcpp::FutureReturnCode::SUCCESS) {
      const auto response = result.get();
      if (response->status.code != 0) {
        RCLCPP_ERROR(rclcpp::get_logger("finish_trajectory_client"),
                     "finish_trajectory(%d) failed: %s", trajectory_id,
                     response->status.message.c_str());
        return false;
      }
      RCLCPP_INFO_STREAM(rclcpp::get_logger("finish_trajectory_client"),
                         "trajectory_id:" << trajectory_id
                                            << " message:"
                                            << response->status.message);
    } else {
      RCLCPP_ERROR(rclcpp::get_logger("finish_trajectory_client"),
                   "Failed to call service finish_trajectory");
      return false;
    }
    return true;
  }

  bool FinishAllActiveTrajectories() {
    auto node = rclcpp::Node::make_shared("get_trajectory_states_client");
    auto get_trajectory_states_client =
        node->create_client<cartographer_ros_msgs::srv::GetTrajectoryStates>(
            "get_trajectory_states");
    auto request = std::make_shared<
        cartographer_ros_msgs::srv::GetTrajectoryStates::Request>();

    if (false == get_trajectory_states_client->wait_for_service(std::chrono::seconds(5))) {
      RCLCPP_INFO(
          rclcpp::get_logger("get_trajectory_states_client"),
          "Wait get_trajectory_states failed, service not available, return ...");
      return false;
    }

    auto result = get_trajectory_states_client->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node, result,
                                           std::chrono::seconds(5)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(rclcpp::get_logger("get_trajectory_states_client"),
                   "Failed to call service get_trajectory_states");
      return false;
    }

    const auto response = result.get();
    if (response->status.code != 0) {
      RCLCPP_ERROR(rclcpp::get_logger("get_trajectory_states_client"),
                   "get_trajectory_states failed: %s",
                   response->status.message.c_str());
      return false;
    }

    const auto& trajectory_states = response->trajectory_states;
    const size_t state_count = std::min(trajectory_states.trajectory_id.size(),
                                        trajectory_states.trajectory_state.size());

    bool found_active_trajectory = false;
    for (size_t index = 0; index < state_count; ++index) {
      if (trajectory_states.trajectory_state[index] !=
          cartographer_ros_msgs::msg::TrajectoryStates::ACTIVE) {
        continue;
      }

      found_active_trajectory = true;
      if (!FinishTrajectory(trajectory_states.trajectory_id[index])) {
        return false;
      }
    }

    if (!found_active_trajectory) {
      RCLCPP_WARN(rclcpp::get_logger("get_trajectory_states_client"),
                  "No active trajectories found before saving map.");
    }
    return true;
  }

  bool WaitForLoadedCartographerState(
      std::chrono::seconds timeout = std::chrono::seconds(30)) {
    auto probe_node = rclcpp::Node::make_shared(
        "cartographer_state_readiness_probe");
    auto client = probe_node->create_client<
        cartographer_ros_msgs::srv::GetTrajectoryStates>(
            "get_trajectory_states");
    const auto deadline = std::chrono::steady_clock::now() + timeout;

    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      if (!client->wait_for_service(std::chrono::milliseconds(500))) {
        continue;
      }
      auto request = std::make_shared<
          cartographer_ros_msgs::srv::GetTrajectoryStates::Request>();
      auto future = client->async_send_request(request);
      if (rclcpp::spin_until_future_complete(
              probe_node, future, std::chrono::seconds(2)) ==
          rclcpp::FutureReturnCode::SUCCESS) {
        const auto response = future.get();
        if (response->status.code == 0) {
          const auto & states = response->trajectory_states;
          const size_t count = std::min(
              states.trajectory_id.size(), states.trajectory_state.size());
          for (size_t index = 0; index < count; ++index) {
            if (states.trajectory_state[index] !=
                cartographer_ros_msgs::msg::TrajectoryStates::DELETED) {
              return true;
            }
          }
        }
      }
      rclcpp::sleep_for(std::chrono::milliseconds(250));
    }

    RCLCPP_ERROR(get_logger(),
                 "Cartographer did not report a loaded trajectory before timeout");
    return false;
  }

  void GetIpHandleRequest(
      const std::shared_ptr<aid_robot_msgs::srv::GetString::Request> request,
      std::shared_ptr<aid_robot_msgs::srv::GetString::Response> response) {
    (void)request;

    std::string ip_address = GetIpAddress();

    if (ip_address.empty()) {
      response->success = false;
      response->message = "Failed to get IP address";
      RCLCPP_ERROR(get_logger(), "Failed to get IP address");
    } else {
      response->success = true;
      response->message = "Success";
      response->result = ip_address;
      RCLCPP_INFO(get_logger(), "IP Address: %s", ip_address.c_str());
    }
  }

  bool ChangeMap(const std::string& map_filepath) {

    if (!change_map_client_->wait_for_service(std::chrono::seconds(5))) {
      RCLCPP_INFO(node_->get_logger(), "change map service not available");
      return false;
    }
    auto request = std::make_shared<nav2_msgs::srv::LoadMap::Request>();
    request->map_url = map_filepath;

    auto future = change_map_client_->async_send_request(request);
    rclcpp::spin_until_future_complete(node_, future);

    auto status = future.get()->result;
    if (status != nav2_msgs::srv::LoadMap::Response::RESULT_SUCCESS) {
      RCLCPP_ERROR(node_->get_logger(), "Change map request failed!");
      return false;
    } else {
      RCLCPP_INFO(node_->get_logger(), "Change map request was successful!");
      return true;
    }
    return true;
  }

  std::string GetIpAddress() {
    int sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    std::string ip;
    if (sockfd == -1) {
      perror("socket");
      return "";
    }

    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    strncpy(ifr.ifr_name, "wlan0", IFNAMSIZ - 1);

    if (ioctl(sockfd, SIOCGIFADDR, &ifr) == -1) {
      perror("ioctl");
      close(sockfd);
      return "";
    }

    close(sockfd);

    struct sockaddr_in *addr = (struct sockaddr_in *)&ifr.ifr_addr;
    char ip_address[INET_ADDRSTRLEN];
    inet_ntop(AF_INET, &addr->sin_addr, ip_address, INET_ADDRSTRLEN);
    ip.append(ip_address);
    return ip;
  }

  bool CartographerSaveMap(std::string filename) {

    auto request =
        std::make_shared<cartographer_ros_msgs::srv::WriteState::Request>();
    request->filename = std::getenv("HOME") + filename + ".pbstream";
    if (false == write_state_client_->wait_for_service(std::chrono::seconds(5))) {
      RCLCPP_INFO(rclcpp::get_logger("write_state_client"),
                  "Wait write_state failed, service not available, return ...");
      return false;
    }
    auto result = write_state_client_->async_send_request(request);
    // Serialization can take longer than the default service wait.
    if (rclcpp::spin_until_future_complete(node_, result,
                                           std::chrono::seconds(30)) ==
        rclcpp::FutureReturnCode::SUCCESS) {
      const auto service_response = result.get();
      if (!service_response) {
        RCLCPP_ERROR(get_logger(), "Cartographer returned no WriteState response");
        return false;
      }
      RCLCPP_INFO_STREAM(rclcpp::get_logger("write_state_client"),
                         "message:" << service_response->status.message);
      if (service_response->status.code != 0) {
        RCLCPP_ERROR(get_logger(), "Cartographer rejected WriteState");
        return false;
      }
    } else {
      RCLCPP_ERROR(rclcpp::get_logger("write_state_client"),
                   "Failed to call service write_state");
      return false;
    }
    return true;
  }

  bool GetCurrentMap(std::string &filename) {

    auto request =
        std::make_shared<aid_robot_msgs::srv::GetCurrentMap::Request>();

    if (false == get_current_map_client_->wait_for_service(std::chrono::seconds(5))) {
      RCLCPP_INFO(
          rclcpp::get_logger("get_current_map_client"),
          "Wait finish_trajectory failed,service not available, return ...");
      return false;
    }
    auto result = get_current_map_client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, result,
                                           std::chrono::seconds(5)) ==
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_INFO_STREAM(rclcpp::get_logger("get_current_map_client"),
                         "message:success");
      auto service_response = result.get();
      if(service_response->success==false){
        RCLCPP_ERROR(rclcpp::get_logger("get_current_map_client"),
                   "get current map failed");
        return false;
      }

      if(service_response->map_file.empty()){
        RCLCPP_ERROR(rclcpp::get_logger("get_current_map_client"),
                   "map file name is empty");
        return false;
      }
      filename = service_response->map_file;
    } else {
      RCLCPP_ERROR(rclcpp::get_logger("get_current_map_client"),
                   "Failed to call service get_current_map_idp");
      return false;
    }
    return true;
  }
  bool MapSaverSaveMap(std::string filename) {

    filename = std::getenv("HOME") + filename;
    nav2_map_server::SaveParameters save_parameters;
    save_parameters.map_file_name = filename;
    save_parameters.image_format = "png";
    save_parameters.free_thresh = 0.196;
    save_parameters.occupied_thresh = 0.65;
    save_parameters.mode = nav2_map_server::MapMode::Scale;
    try {
      auto map_saver = std::make_shared<nav2_map_server::MapSaver>();
      map_saver->on_configure(rclcpp_lifecycle::State());
      if (map_saver->saveMapTopicToFile("map", save_parameters)) {
        return true;
      } else {
        return false;
      }
    } catch (std::exception &e) {
      RCLCPP_ERROR(rclcpp::get_logger("map_saver_client_"),
                   "Unexpected problem appear: %s", e.what());
      return false;
    }

    return true;
  }

  bool MapSaverSaveMap2(std::string filename) {

    filename = std::getenv("HOME") + filename;

    auto request = std::make_shared<nav2_msgs::srv::SaveMap::Request>();
    request->map_url = filename;
    request->image_format = "png";
    request->map_topic = "map";
          RCLCPP_INFO(
          rclcpp::get_logger("rclcpp"),
          "Save map to %s",filename.c_str());
    if (false == map_saver_client_->wait_for_service(std::chrono::seconds(5))) {
      RCLCPP_INFO(
          rclcpp::get_logger("rclcpp"),
          "Wait map_saver/save_map failed,service not available, return ...");
      return false;
    }
    auto result = map_saver_client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, result,
                                           std::chrono::seconds(5)) ==
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_INFO_STREAM(rclcpp::get_logger("map_saver_client"),
                         "message:success");

    } else {
      RCLCPP_ERROR(rclcpp::get_logger("map_saver_client"),
                   "Failed to call service /map_saver/save_map");
      return false;
    }
    return true;
  }
  bool MapServerLoadMap(std::string filename) {

    auto request = std::make_shared<nav2_msgs::srv::LoadMap::Request>();
    request->map_url = std::getenv("HOME") + filename;
    if (false == map_server_client_->wait_for_service(std::chrono::seconds(5))) {
      RCLCPP_INFO(
          rclcpp::get_logger("map_server_client"),
          "Wait map_server/load_map failed,service not available, return ...");
      return false;
    }
    auto result = map_server_client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, result,
                                           std::chrono::seconds(5)) ==
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_INFO_STREAM(rclcpp::get_logger("map_server_client"),
                         "message:success");
    } else {
      RCLCPP_ERROR(rclcpp::get_logger("map_server_client"),
                   "Failed to call service /map_server/load_map");
      return false;
    }
    return true;
  }

  void TimerCallback() {  // RCLCPP_INFO(this->get_logger(), "Timer callback");
    std_msgs::msg::String status;
    status.data = slam_status_ + "+" + control_model_;
    status_pub_->publish(status);
  }

  void InitPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr pose) {
    geometry_msgs::msg::PoseStamped p = *pose;
  }

  void BaseLinkPoseCallback(
      const geometry_msgs::msg::PoseStamped::SharedPtr pose) {
    latest_robot_pose_ = *pose;
    has_latest_robot_pose_ = true;
    latest_robot_pose_at_ = std::chrono::steady_clock::now();
  }

  bool HasFreshRobotPose() const {
    return has_latest_robot_pose_ &&
        latest_robot_pose_at_ != std::chrono::steady_clock::time_point{} &&
        std::chrono::steady_clock::now() - latest_robot_pose_at_ <=
            std::chrono::seconds(5);
  }

  // Publish current localization pose as the initial pose for continue mapping to cartographer_relocalization_bridge
  bool PublishInitialPose(const geometry_msgs::msg::PoseStamped &pose) {
    geometry_msgs::msg::PoseWithCovarianceStamped init_pose;
    init_pose.header.stamp = this->now();
    init_pose.header.frame_id = "map";
    init_pose.pose.pose = pose.pose;
    // Covariance follows RViz SetInitialPose defaults
    init_pose.pose.covariance[0] = 0.25;   // x
    init_pose.pose.covariance[7] = 0.25;   // y
    init_pose.pose.covariance[35] = 0.06853891909124548;  // yaw

    // Wait for continue_mapping's cartographer_relocalization_bridge to subscribe to /initialpose, up to 5s
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (initialpose_pub_->get_subscription_count() == 0) {
      if (std::chrono::steady_clock::now() >= deadline) {
        RCLCPP_ERROR(node_->get_logger(),
                     "No subscriber on /initialpose after 5s; pose not published");
        return false;
      }
      rclcpp::sleep_for(std::chrono::milliseconds(100));
    }

    auto probe_node = rclcpp::Node::make_shared("cartographer_pose_ack_probe");
    auto states_client = probe_node->create_client<
        cartographer_ros_msgs::srv::GetTrajectoryStates>("get_trajectory_states");
    auto get_states = [&states_client, &probe_node](
        cartographer_ros_msgs::msg::TrajectoryStates &states) {
      if (!states_client->wait_for_service(std::chrono::seconds(2))) {
        return false;
      }
      auto request = std::make_shared<
          cartographer_ros_msgs::srv::GetTrajectoryStates::Request>();
      auto future = states_client->async_send_request(request);
      if (rclcpp::spin_until_future_complete(
              probe_node, future, std::chrono::seconds(2)) !=
          rclcpp::FutureReturnCode::SUCCESS) {
        return false;
      }
      const auto response = future.get();
      if (response->status.code != 0) {
        return false;
      }
      states = response->trajectory_states;
      return true;
    };

    cartographer_ros_msgs::msg::TrajectoryStates before_pose;
    if (!get_states(before_pose)) {
      RCLCPP_ERROR(get_logger(),
                   "Could not snapshot Cartographer trajectories before initial pose");
      return false;
    }
    std::vector<int32_t> previous_ids;
    const size_t before_count = std::min(
        before_pose.trajectory_id.size(), before_pose.trajectory_state.size());
    for (size_t index = 0; index < before_count; ++index) {
      if (before_pose.trajectory_state[index] !=
          cartographer_ros_msgs::msg::TrajectoryStates::DELETED) {
        previous_ids.push_back(before_pose.trajectory_id[index]);
      }
    }

    initialpose_pub_->publish(init_pose);
    RCLCPP_INFO(node_->get_logger(),
                "Publish current localization pose to /initialpose for "
                "continue mapping: x=%.3f y=%.3f",
                pose.pose.position.x, pose.pose.position.y);

    const auto trajectory_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(15);
    while (rclcpp::ok() &&
           std::chrono::steady_clock::now() < trajectory_deadline) {
      cartographer_ros_msgs::msg::TrajectoryStates after_pose;
      if (get_states(after_pose)) {
        const size_t after_count = std::min(
            after_pose.trajectory_id.size(), after_pose.trajectory_state.size());
        for (size_t index = 0; index < after_count; ++index) {
          if (after_pose.trajectory_state[index] ==
                  cartographer_ros_msgs::msg::TrajectoryStates::ACTIVE &&
              std::find(previous_ids.begin(), previous_ids.end(),
                        after_pose.trajectory_id[index]) == previous_ids.end()) {
            RCLCPP_INFO(get_logger(),
                        "Cartographer accepted initial pose and started trajectory %d",
                        after_pose.trajectory_id[index]);
            return true;
          }
        }
      }
      rclcpp::sleep_for(std::chrono::milliseconds(250));
    }

    RCLCPP_ERROR(get_logger(),
                 "Cartographer did not start a new active trajectory after initial pose");
    return false;
  }

  bool ControlNavigation(uint8_t command) {

    auto request =
        std::make_shared<nav2_msgs::srv::ManageLifecycleNodes::Request>();
    request->command = command;

    if (!lifecycle_manager_client_->wait_for_service(std::chrono::seconds(2))) {
      RCLCPP_ERROR(node_->get_logger(), "Service not available");
      return false;
    }

    auto result = lifecycle_manager_client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, result,
                                          std::chrono::seconds(5)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(node_->get_logger(), "Service call failed");
      return false;
    }
    return result.get()->success;
  }

  bool PauseNavigation() {
    return ControlNavigation(
        nav2_msgs::srv::ManageLifecycleNodes::Request::PAUSE);
  }

  bool ResumeNavigation() {
    return ControlNavigation(
        nav2_msgs::srv::ManageLifecycleNodes::Request::RESUME);
  }
  NavigationActivity QueryNavigationActivity() {
    auto request =
        std::make_shared<std_srvs::srv::Trigger::Request>();

    if (!lifecycle_navigation_is_active_client_->wait_for_service(std::chrono::seconds(2))) {
      RCLCPP_ERROR(node_->get_logger(), "Service not available");
      return NavigationActivity::kUnknown;
    }

    auto result = lifecycle_navigation_is_active_client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, result,
                                          std::chrono::seconds(5)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(node_->get_logger(), "Service call failed");
      return NavigationActivity::kUnknown;
    }
    return result.get()->success ?
        NavigationActivity::kActive : NavigationActivity::kInactive;
  }

  bool PauseNavigationSafely() {
    const auto before = QueryNavigationActivity();
    if (before == NavigationActivity::kUnknown) {
      return false;
    }
    if (before == NavigationActivity::kInactive) {
      return true;
    }
    if (!PauseNavigation()) {
      RCLCPP_ERROR(node_->get_logger(), "Nav2 pause request failed");
      return false;
    }
    if (QueryNavigationActivity() != NavigationActivity::kInactive) {
      RCLCPP_ERROR(node_->get_logger(),
                   "Nav2 pause was not confirmed by its activity service");
      return false;
    }
    return true;
  }

  bool SetMotorMode(const std::string& mode) {
    auto request = std::make_shared<aid_robot_msgs::srv::SetString::Request>();
    request->data = mode;


    if (!motor_mode_client_->wait_for_service(std::chrono::seconds(5))) {
      RCLCPP_ERROR(node_->get_logger(), "Motor mode service not available");
      return false;
    }

    auto result = motor_mode_client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, result, std::chrono::seconds(5)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(node_->get_logger(), "Motor mode service call failed");
      return false;
    }

    auto response = result.get();
    if (response->success) {
      RCLCPP_INFO(node_->get_logger(), "Motor mode set: %s", response->message.c_str());
      return true;
    } else {
      RCLCPP_ERROR(node_->get_logger(), "Failed to set motor mode: %s", response->message.c_str());
      return false;
    }
  }

  // Set the just-saved map as the current map in the map manager DB.
  // The map is assumed to already be registered (handled by the frontend),
  // and the "set as current" step is performed by the map manager (Python)
  // when the frontend calls add_map.

  bool StopActiveMappingLaunch() {
    if (!active_mapping_launch_running_) {
      if (autonomous_mapping_active_) {
        autonomous_mapping_launch_running_ = false;
      }
      return true;
    }
    const bool stopped = StopLaunch(active_mapping_launch_file_);
    if (stopped) {
      active_mapping_launch_running_ = false;
      if (autonomous_mapping_active_) {
        autonomous_mapping_launch_running_ = false;
      }
    }
    return stopped;
  }

  void MapSaveEvidenceCallback(
      const std::shared_ptr<aid_robot_msgs::srv::MapOperation::Request> request,
      std::shared_ptr<aid_robot_msgs::srv::MapOperation::Response> response) {
    try {
      const char *home = std::getenv("HOME");
      const auto directory = robot_bringup::MapDirectory(home ? home : "");
      const auto basename = robot_bringup::MapSaveBasename(request->map_file_name);
      nlohmann::json data = {
          {"guardVersion", 1}, {"instance", map_save_instance_},
          {"mapDirectory", directory}, {"filePath", directory + "/" + basename},
          {"slamStatus", slam_status_}, {"controlModel", control_model_},
          {"runtimeMap", map_filename_}, {"poseFresh", HasFreshRobotPose()},
          {"evidence", "filesystem_stat"}};
      for (const auto *extension : {"pbstream", "yaml", "pgm"}) {
        const auto file = robot_bringup::InspectMapFile(directory + "/" + basename + "." + extension);
        data["files"][extension] = {
            {"exists", file.exists}, {"regular", file.regular}, {"bytes", file.bytes}};
      }
      response->success = true;
      response->message = data.dump();
    } catch (const std::exception &error) {
      response->success = false;
      response->message = error.what();
    }
  }

  void SaveMapCallback(
      const std::shared_ptr<aid_robot_msgs::srv::MapOperation::Request> request,
      std::shared_ptr<aid_robot_msgs::srv::MapOperation::Response> response) {
    if (slam_status_ == "mapping") {
      std::unique_ptr<robot_bringup::MapSaveTransaction> save;
      try {
        const char *home = std::getenv("HOME");
        save = std::make_unique<robot_bringup::MapSaveTransaction>(
            home ? home : "", request->map_file_name);
      } catch (const std::exception &error) {
        response->success = false;
        response->message = error.what();
        return;  // Reject before finishing trajectories or changing mode.
      }
      if (!HasFreshRobotPose()) {
        has_saved_localization_pose_ = false;
        response->success = false;
        response->message =
            "cannot save and switch to localization without a fresh robot pose";
        RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
        return;
      }

      if (autonomous_mapping_active_ && !StopAutonomousExploration()) {
        response->success = false;
        response->message = "could not stop autonomous exploration safely";
        return;
      }

      // Capture current localization pose before tearing down mapping nodes,
      // so it can be reused as the initial pose when switching to localization.
      has_saved_localization_pose_ = false;
      saved_localization_pose_ = latest_robot_pose_;
      has_saved_localization_pose_ = true;
      RCLCPP_INFO(rclcpp::get_logger("robot_status_manager"),
                  "Recorded localization pose before saving map: x=%.3f y=%.3f",
                  saved_localization_pose_.pose.position.x,
                  saved_localization_pose_.pose.position.y);

      if (FinishAllActiveTrajectories() == false) {
        response->message = "Finish trajectory failde";
        RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager"),
                           response->message);
        response->success = false;
        if (!StopActiveMappingLaunch()) {
          SetFaultState(
              "map save failed and mapping launch stop could not be confirmed");
          response->message += "; mapping shutdown is unconfirmed; status is fault";
          return;
        }
        if (autonomous_mapping_active_) {
          if (!ModeSet("localization")) {
            response->message += "; localization restore failed";
          }
        } else {
          slam_status_ = "idle";
          TimerCallback();
        }
        return;
      }

      if (CartographerSaveMap(save->staged_request()) == false) {
        response->message = "cartographer save failed; staging retained: " + save->staged_stem();
        RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager"),
                           response->message);
        response->success = false;
        if (!StopActiveMappingLaunch()) {
          SetFaultState(
              "Cartographer map save failed and mapping launch stop could not be confirmed");
          response->message += "; mapping shutdown is unconfirmed; status is fault";
          return;
        }
        if (autonomous_mapping_active_) {
          if (!ModeSet("localization")) {
            response->message += "; localization restore failed";
          }
        } else {
          slam_status_ = "idle";
          TimerCallback();
        }
        return;
      }
      std::string pbstream_file = save->staged_stem() + ".pbstream";
      std::string map_file = save->staged_stem();
      if (robot_bringup::PbstreamToRosMap(pbstream_file, map_file, 0.05) == false) {
        response->message = "convert pbstream failed; staging retained: " + save->staged_stem();
        RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager"),
                           response->message);
        if (!StopActiveMappingLaunch()) {
          SetFaultState(
              "map conversion failed and mapping launch stop could not be confirmed");
          response->message += "; mapping shutdown is unconfirmed; status is fault";
          response->success = false;
          return;
        }
        // Mapping done, restore motor to velocity mode
        SetMotorMode("velocity");
        response->success = false;
        if (autonomous_mapping_active_) {
          if (!ModeSet("localization")) {
            response->message += "; localization restore failed";
          }
        } else {
          slam_status_ = "idle";
          TimerCallback();
        }
        return;
      }

      try {
        auto metadata = YAML::LoadFile(map_file + ".yaml");
        metadata["image"] = save->basename() + ".pgm";
        std::ofstream yaml(map_file + ".yaml", std::ios::trunc);
        yaml.exceptions(std::ios::failbit | std::ios::badbit);
        yaml << metadata;
        yaml.close();
        save->Commit();
      } catch (const std::exception &error) {
        SetFaultState("map publication failed; inspect retained map artifacts before recovery");
        response->success = false;
        response->message = std::string(error.what()) + "; staging retained: " + save->staged_stem();
        return;
      }

      if (!StopActiveMappingLaunch()) {
        SetFaultState(
            "map was saved but mapping launch stop could not be confirmed");
        response->success = false;
        response->message =
            "map was saved, but mapping shutdown is unconfirmed; status is fault";
        return;
      }
      // Mapping done, restore motor to velocity mode
      if (SetMotorMode("velocity")) {
        RCLCPP_INFO(node_->get_logger(), "Motor mode restored to velocity after mapping");
      } else {
        RCLCPP_WARN(node_->get_logger(), "Failed to restore motor to velocity mode");
      }

      // Setting the saved map as the current map is handled by the map
      // manager (Python) when the frontend calls add_map after saving.
      // Note: the frontend calls add_map AFTER aid_save_map returns, so
      // GetCurrentMap would still return the old map here. Use the
      // just-saved map file directly instead.
      map_filename_ = save->final_stem();
      // Keep slam_status_ as "mapping" so ModeSet("localization") detects the
      // mapping->localization transition and republishes the saved initial pose.
      // 保存完地图后自动切换到定位模式
      if (ModeSet("localization")) {
        response->success = true;
        response->message = "map saved and localization restored";
        RCLCPP_INFO(node_->get_logger(),
                    "Auto switched to localization after saving map");
      } else {
        response->success = false;
        response->message = "map saved, but localization/navigation restore failed";
        RCLCPP_ERROR(node_->get_logger(),
                     "Failed to auto switch to localization after saving map");
      }
      return;
    }

    response->message = "must change mode to mapping first";
    RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager"),
                       response->message);
    response->success = false;
  }
  bool WaitForNavigationActive() {
    for (int attempt = 0; attempt < 60 && rclcpp::ok(); ++attempt) {
      if (QueryNavigationActivity() == NavigationActivity::kActive) {
        return true;
      }
      rclcpp::sleep_for(std::chrono::seconds(1));
    }
    RCLCPP_ERROR(get_logger(), "Navigation lifecycle did not become active");
    return false;
  }

  bool WaitForNavigationInactive() {
    for (int attempt = 0; attempt < 30 && rclcpp::ok(); ++attempt) {
      if (QueryNavigationActivity() == NavigationActivity::kInactive) {
        return true;
      }
      rclcpp::sleep_for(std::chrono::seconds(1));
    }
    RCLCPP_ERROR(get_logger(), "Navigation lifecycle did not remain inactive");
    return false;
  }

  void SetFaultState(const std::string & reason) {
    RCLCPP_ERROR(get_logger(), "Navigation stack transition fault: %s",
                 reason.c_str());
    slam_status_ = "fault";
    control_model_ = "idle";
    TimerCallback();
  }

  bool StopAutonomousExploration() {
    if (!autonomous_mapping_active_ && !rrt_running_) {
      return true;
    }
    if (rrt_running_) {
      const auto cancel_deadline =
          std::chrono::steady_clock::now() + std::chrono::seconds(10);
      bool cancellation_confirmed = false;
      while (rclcpp::ok() &&
             std::chrono::steady_clock::now() < cancel_deadline) {
        if (!exploration_enable_client_->wait_for_service(
                std::chrono::milliseconds(500))) {
          continue;
        }
        auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
        request->data = false;
        auto future = exploration_enable_client_->async_send_request(request);
        if (callback_group_executor_->spin_until_future_complete(
              future, std::chrono::seconds(2)) ==
            rclcpp::FutureReturnCode::SUCCESS) {
          const auto response = future.get();
          if (response->success) {
            cancellation_confirmed = true;
            break;
          }
          if (response->message.find("Goal cancellation pending") ==
              std::string::npos) {
            RCLCPP_ERROR(get_logger(),
                         "RRT could not confirm goal cancellation: %s",
                         response->message.c_str());
            return false;
          }
          RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
        }
        rclcpp::sleep_for(std::chrono::milliseconds(200));
      }
      if (!cancellation_confirmed) {
        RCLCPP_ERROR(get_logger(),
                     "RRT goal cancellation was not confirmed within 10 seconds; "
                     "leaving the exploration stack running");
        return false;
      }
    }
    if (navigation_exploration_profile_ && !PauseNavigationSafely()) {
      RCLCPP_ERROR(get_logger(), "Could not pause exploration navigation");
      return false;
    }
    if (!rrt_running_) {
      return true;
    }
    if (!StopLaunch(rrt_launch_file_)) {
      RCLCPP_ERROR(get_logger(), "RRT launch could not be stopped cleanly");
      return false;
    }
    rrt_running_ = false;
    return true;
  }

  bool StartAutonomousMapping(bool continue_existing_map,
                              bool single_goal_test = false) {
    if (autonomous_mapping_active_ || slam_status_ != "localization") {
      RCLCPP_ERROR(get_logger(),
                   "Autonomous mapping requires the current localization mode");
      return false;
    }
    try {
      rrt_launch_file_ = ResolveLaunchFile(
          "wheeltec_robot_rrt", "rrt_mapping.launch.py");
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(get_logger(), "RRT overlay is unavailable: %s", ex.what());
      return false;
    }

    std::string test_navigation_params;
    std::string test_rrt_params;
    if (single_goal_test) {
      try {
        test_navigation_params = ResolvePackageFile(
            "aid_navigation2", "param/nav2_params_single_goal_test.yaml");
        test_rrt_params = ResolvePackageFile(
            "wheeltec_robot_rrt", "config/rrt_mapping_single_goal_test.yaml");
      } catch (const std::exception & ex) {
        RCLCPP_ERROR(get_logger(),
                     "Single-goal test profile is unavailable: %s", ex.what());
        return false;
      }
    }

    if (continue_existing_map &&
        (!GetCurrentMap(map_filename_) ||
         !std::filesystem::exists(map_filename_ + ".pbstream"))) {
      RCLCPP_ERROR(get_logger(), "No saved pbstream is available for continued mapping");
      return false;
    }
    if (continue_existing_map && !HasFreshRobotPose()) {
      RCLCPP_ERROR(get_logger(),
                   "Continued autonomous mapping requires a current robot pose");
      return false;
    }

    const auto previous_control_mode = control_model_;
    const auto previous_pose = latest_robot_pose_;
    const bool use_current_pose = continue_existing_map;
    const auto mapping_launch = continue_existing_map ?
        continue_mapping_launch_file : maping_launch_file;
    const auto navigation_activity = QueryNavigationActivity();
    if (navigation_activity == NavigationActivity::kUnknown) {
      RCLCPP_ERROR(get_logger(),
                   "Cannot verify Nav2 state before autonomous mapping transition");
      return false;
    }
    const bool navigation_was_active =
        navigation_activity == NavigationActivity::kActive;
    bool mapping_started = false;
    bool exploration_navigation_started = false;
    bool rrt_started = false;

    auto rollback = [&]() {
      bool cleanup_ok = true;
      if (rrt_started) {
        const bool stopped = StopLaunch(rrt_launch_file_);
        cleanup_ok = stopped && cleanup_ok;
        if (stopped) {
          rrt_started = false;
        }
      }
      if (exploration_navigation_started) {
        const bool stopped = StopLaunch(navigation_launch_file);
        cleanup_ok = stopped && cleanup_ok;
        if (stopped) {
          exploration_navigation_started = false;
        }
      }
      if (mapping_started) {
        const bool stopped = StopLaunch(mapping_launch);
        cleanup_ok = stopped && cleanup_ok;
        if (stopped) {
          mapping_started = false;
        }
      }

      rrt_running_ = rrt_started;
      navigation_exploration_profile_ = exploration_navigation_started;
      active_mapping_launch_running_ = mapping_started;
      autonomous_mapping_launch_running_ = mapping_started;
      autonomous_mapping_active_ =
          rrt_started || exploration_navigation_started || mapping_started;
      if (mapping_started) {
        active_mapping_launch_file_ = mapping_launch;
      }
      if (!cleanup_ok) {
        slam_status_ = mapping_started ? "mapping" : "fault";
        SetFaultState(
            "could not confirm teardown of the partial autonomous stack; "
            "not restarting localization/Nav2 to avoid duplicates");
        return false;
      }

      const bool localization_restored = StartLaunch(
          localization_launch_file, "load_state_filename:=" + map_filename_);
      std::string navigation_arguments = "map:=" + map_filename_ + ".yaml";
      if (!navigation_was_active) {
        // Keep an originally paused Nav2 stack from accepting a goal during
        // rollback by launching its lifecycle nodes without autostart.
        navigation_arguments += " autostart:=false";
      }
      const bool navigation_launched = localization_restored &&
          StartLaunch(navigation_launch_file, navigation_arguments);
      const bool navigation_restored = navigation_launched &&
          (navigation_was_active ? WaitForNavigationActive() :
           WaitForNavigationInactive());
      navigation_launch_autostart_disabled_ =
          navigation_restored && !navigation_was_active;
      const bool rollback_ok = localization_restored && navigation_restored;
      if (!rollback_ok) {
        const bool navigation_stopped = StopLaunch(navigation_launch_file);
        const bool localization_stopped = StopLaunch(localization_launch_file);
        autonomous_mapping_active_ = false;
        active_mapping_launch_running_ = false;
        autonomous_mapping_launch_running_ = false;
        navigation_exploration_profile_ = false;
        rrt_running_ = false;
        navigation_launch_autostart_disabled_ = false;
        SetFaultState(std::string(
            "baseline localization/Nav2 could not be restored; cleanup ") +
            (navigation_stopped && localization_stopped ?
            "was confirmed" : "could not be confirmed"));
        return false;
      }

      slam_status_ = "localization";
      control_model_ = previous_control_mode;
      autonomous_mapping_active_ = false;
      active_mapping_launch_running_ = false;
      autonomous_mapping_launch_running_ = false;
      navigation_exploration_profile_ = false;
      rrt_running_ = false;
      TimerCallback();
      return true;
    };

    if (navigation_was_active && !PauseNavigationSafely()) {
      SetFaultState("could not pause and confirm Nav2 before autonomous mapping");
      return false;
    }
    if (!StopLaunch(navigation_launch_file)) {
      SetFaultState("could not confirm the original Nav2 launch stopped");
      return false;
    }
    if (!StopLaunch(localization_launch_file)) {
      SetFaultState(
          "could not confirm the original localization launch stopped; "
          "Nav2 remains stopped to avoid an unlocalized navigation stack");
      return false;
    }

    std::string mapping_parameters = "occupancy_grid_topic:=/mapping_map";
    if (continue_existing_map) {
      mapping_parameters += " load_state_filename:=" + map_filename_;
    }
    mapping_started = true;  // A timed-out launch response leaves state uncertain.
    if (!StartLaunch(mapping_launch, mapping_parameters)) {
      rollback();
      return false;
    }
    if (continue_existing_map && !WaitForLoadedCartographerState()) {
      rollback();
      return false;
    }
    if (use_current_pose && !PublishInitialPose(previous_pose)) {
      rollback();
      return false;
    }

    exploration_navigation_started = true;
    std::string navigation_parameters =
        "map:=" + map_filename_ + ".yaml mapping_map_topic:=/mapping_map "
        "mapping_map_transient_local:=false";
    if (single_goal_test) {
      navigation_parameters += " params_file:=" + test_navigation_params;
    }
    if (!StartLaunch(navigation_launch_file, navigation_parameters)) {
      rollback();
      return false;
    }
    navigation_launch_autostart_disabled_ = false;
    if (!WaitForNavigationActive()) {
      rollback();
      return false;
    }

    rrt_started = true;
    std::string rrt_parameters =
        "start_grid_renderer:=false navigation_enabled:=false";
    if (single_goal_test) {
      rrt_parameters += " params_file:=" + test_rrt_params;
    }
    if (!StartLaunch(rrt_launch_file_, rrt_parameters)) {
      rollback();
      return false;
    }
    if (!exploration_enable_client_->wait_for_service(std::chrono::seconds(10))) {
      RCLCPP_ERROR(get_logger(), "RRT enable service did not appear");
      rollback();
      return false;
    }

    active_mapping_launch_file_ = mapping_launch;
    has_saved_localization_pose_ = false;
    slam_status_ = "mapping";
    control_model_ = single_goal_test ?
        "autonomous_mapping_single_goal_test" : "autonomous_mapping";
    navigation_state_before_autonomous_mapping_valid_ = true;
    navigation_was_active_before_autonomous_mapping_ = navigation_was_active;
    autonomous_mapping_active_ = true;
    active_mapping_launch_running_ = true;
    autonomous_mapping_launch_running_ = true;
    navigation_exploration_profile_ = true;
    rrt_running_ = true;
    TimerCallback();
    return true;
  }

  /**
   * @brief Set the robot working mode
   *
   * Sets the robot working mode based on the given mode string, and starts or
   * stops the corresponding services.
   *
   * @param status Mode string, one of "mapping", "continue_mapping",
   * "autonomous_mapping", "autonomous_continue_mapping",
   * "autonomous_mapping_single_goal_test", "localization", "patrol",
   * "remote_control", "idle"
   * @return true if the mode was set successfully; false otherwise
   */
  bool ModeSet(std::string status) {
    bool run_status = false;
    if (slam_status_ == "fault") {
      if (status == "clear_fault" || status == "recover" || status == "idle") {
        RCLCPP_WARN(get_logger(),
                    "Explicit recovery from fault state requested (action: %s)",
                    status.c_str());

        // 1. 保留真实进程状态，必须在确认目标取消与进程完全退出后方可切换
        if (rrt_running_) {
          if (!StopAutonomousExploration()) {
            RCLCPP_ERROR(get_logger(),
                         "Fault recovery rejected: could not confirm RRT stopped and exploration disabled; retaining fault state");
            return false;
          }
        }

        if (navigation_exploration_profile_) {
          if (!StopLaunch(navigation_launch_file)) {
            RCLCPP_ERROR(get_logger(),
                         "Fault recovery rejected: could not confirm exploration Nav2 stopped; retaining fault state");
            return false;
          }
          navigation_exploration_profile_ = false;
        }

        if (active_mapping_launch_running_ || autonomous_mapping_launch_running_) {
          if (!StopActiveMappingLaunch()) {
            RCLCPP_ERROR(get_logger(),
                         "Fault recovery rejected: could not confirm mapping launch stopped; retaining fault state");
            return false;
          }
        }

        const auto nav_activity = QueryNavigationActivity();
        if (nav_activity == NavigationActivity::kActive) {
          if (!PauseNavigationSafely()) {
            RCLCPP_ERROR(get_logger(),
                         "Fault recovery rejected: could not pause and confirm Nav2 inactive; retaining fault state");
            return false;
          }
        }

        // 2. 确认全部进程退出后，重置标志并安全置为中立 idle 态
        // 绝对禁止在未运行实际定位启动链的情况下假定 localization 模式
        autonomous_mapping_active_ = false;
        active_mapping_launch_running_ = false;
        autonomous_mapping_launch_running_ = false;
        navigation_exploration_profile_ = false;
        rrt_running_ = false;
        control_model_ = "idle";
        slam_status_ = "idle";

        RCLCPP_INFO(get_logger(),
                    "Fault state safely cleared: all background processes confirmed stopped, entered verified 'idle' mode. "
                    "To enter localization, explicitly trigger the localization launch chain.");
        TimerCallback();
        return true;
      }
      RCLCPP_ERROR(get_logger(),
                   "Mode change rejected while stack state is faulted; "
                   "inspect running processes and recover explicitly first");
      return false;
    }
    set_status_ = status;
    if (set_status_ == "autonomous_mapping" ||
        set_status_ == "autonomous_continue_mapping") {
      return StartAutonomousMapping(
          set_status_ == "autonomous_continue_mapping");
    }
    if (set_status_ == "autonomous_mapping_single_goal_test") {
      return StartAutonomousMapping(false, true);
    }
    if (autonomous_mapping_active_ && set_status_ == "idle") {
      if (!ModeSet("localization")) {
        return false;
      }
      if (!PauseNavigationSafely()) {
        return false;
      }
      set_status_ = "idle";
      control_model_ = "idle";
      TimerCallback();
      return true;
    }
    if (autonomous_mapping_active_ && set_status_ == "remote_control") {
      if (!ModeSet("localization")) {
        return false;
      }
      set_status_ = "remote_control";
      control_model_ = set_status_;
      TimerCallback();
      return true;
    }
    if (autonomous_mapping_active_ && set_status_ != "localization") {
      RCLCPP_ERROR(get_logger(),
                   "Leave autonomous mapping through map save or localization first");
      return false;
    }
    if (set_status_ == "mapping") {
      const auto navigation_activity = QueryNavigationActivity();
      if (navigation_activity == NavigationActivity::kUnknown) {
        RCLCPP_ERROR(get_logger(), "Cannot verify Nav2 state before mapping transition");
        return false;
      }
      if (slam_status_ != "localization" && slam_status_ != "mapping") {
        RCLCPP_ERROR(get_logger(),
                     "Mapping requires localization or mapping mode");
        return false;
      }
      const std::string previous_slam_status = slam_status_;
      const std::string previous_mapping_launch = active_mapping_launch_file_;
      const std::string previous_control_mode = control_model_;
      const geometry_msgs::msg::PoseStamped previous_mapping_pose =
          latest_robot_pose_;
      const bool has_previous_mapping_pose = HasFreshRobotPose();
      if (previous_slam_status == "mapping" &&
          previous_mapping_launch.empty()) {
        SetFaultState("mapping mode has no recorded active launch to restore");
        return false;
      }
      if (navigation_activity == NavigationActivity::kActive &&
          !PauseNavigationSafely()) {
        SetFaultState("could not pause and confirm Nav2 before mapping");
        return false;
      }
      if (slam_status_ == "localization") {
        if (!StopLaunch(localization_launch_file)) {
          SetFaultState("could not confirm localization stopped before mapping");
          return false;
        }
      } else {
        if (!StopActiveMappingLaunch()) {
          SetFaultState("could not confirm prior mapping launch stopped");
          return false;
        }
      }
      
      // When switching to mapping mode, set motor to torque mode with zero torque (hand-push mode); moved to frontend control, can switch between hand-push and remote control modes
      // if (SetMotorMode("torque")) {
      //   RCLCPP_INFO(node_->get_logger(), "Motor set to torque mode (hand-push mode) for mapping");
      // } else {
      //   RCLCPP_WARN(node_->get_logger(), "Failed to set motor to torque mode");
      // }

      run_status = StartLaunch(maping_launch_file);
      if (run_status == true) {
        active_mapping_launch_file_ = maping_launch_file;
        active_mapping_launch_running_ = true;
        has_saved_localization_pose_ = false;
        slam_status_ = set_status_;
      } else {
        // StartLaunch can time out after spawning the process. Stop any partial
        // launch, then restore the exact pre-transition SLAM/Nav2 state.
        const bool partial_mapping_stopped = StopLaunch(maping_launch_file);
        bool previous_slam_restored = false;
        if (partial_mapping_stopped) {
          if (previous_slam_status == "localization") {
            previous_slam_restored = StartLaunch(
                localization_launch_file,
                "load_state_filename:=" + map_filename_);
          } else {
            const std::string restore_arguments =
                previous_mapping_launch == continue_mapping_launch_file ?
                "load_state_filename:=" + map_filename_ : "";
            previous_slam_restored = StartLaunch(
                previous_mapping_launch, restore_arguments);
            if (previous_slam_restored &&
                previous_mapping_launch == continue_mapping_launch_file) {
              previous_slam_restored = has_previous_mapping_pose &&
                  WaitForLoadedCartographerState() &&
                  PublishInitialPose(previous_mapping_pose);
            }
          }
        }
        const bool previous_navigation_restored = previous_slam_restored &&
            (navigation_activity == NavigationActivity::kInactive ||
             (ResumeNavigation() && WaitForNavigationActive()));
        if (!previous_navigation_restored) {
          SetFaultState(std::string(
              "mapping launch failed; previous SLAM/Nav2 state restore ") +
              (partial_mapping_stopped ? "failed" :
               "partial mapping teardown is uncertain"));
        } else {
          slam_status_ = previous_slam_status;
          active_mapping_launch_file_ = previous_mapping_launch;
          active_mapping_launch_running_ = (previous_slam_status == "mapping");
          control_model_ = previous_control_mode;
          TimerCallback();
        }
        return false;
      }

    } else if (set_status_ == "continue_mapping") {
      // Cache current localization pose before stopping localization, used as continue mapping initial pose
      bool use_current_pose = false;
      geometry_msgs::msg::PoseStamped captured_pose;
      const auto navigation_activity = QueryNavigationActivity();
      if (navigation_activity == NavigationActivity::kUnknown) {
        RCLCPP_ERROR(get_logger(),
                     "Cannot verify Nav2 state before continuing mapping");
        return false;
      }
      const bool navigation_was_active =
          navigation_activity == NavigationActivity::kActive;
      const std::string previous_control_mode = control_model_;
      if (HasFreshRobotPose()) {
        captured_pose = latest_robot_pose_;
      }

      if (slam_status_ != "localization" && slam_status_ != "mapping") {
        RCLCPP_ERROR(get_logger(),
                     "Continue mapping requires localization or mapping mode");
        return false;
      }
      if (!HasFreshRobotPose()) {
        RCLCPP_ERROR(get_logger(),
                     "Continue mapping requires a current robot pose");
        return false;
      }
      use_current_pose = true;
      if (navigation_was_active && !PauseNavigationSafely()) {
        SetFaultState("could not pause Nav2 before continuing mapping");
        return false;
      }
      if (slam_status_ == "localization") {
        if (!StopLaunch(localization_launch_file)) {
          SetFaultState("could not confirm localization stopped before continuing mapping");
          return false;
        }
      } else if (slam_status_ == "mapping") {
        if (!StopActiveMappingLaunch()) {
          SetFaultState("could not confirm prior mapping launch stopped");
          return false;
        }
      }

      if (GetCurrentMap(map_filename_) == false) {
        RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager"),
                           "Get current map failed, use default map");
        map_filename_ = map_filepath_ + "/default";
      } else {
        // Continue mapping uses the current map, pass current localization pose as mapping initial pose
        if (HasFreshRobotPose()) {
          use_current_pose = true;
        }
      }

      run_status = StartLaunch(continue_mapping_launch_file,
                               "load_state_filename:=" + map_filename_);
      if (run_status == true) {
        active_mapping_launch_file_ = continue_mapping_launch_file;
        active_mapping_launch_running_ = true;
        has_saved_localization_pose_ = false;
        slam_status_ = "mapping";
        // The launch service confirms process creation, not that Cartographer
        // has finished loading the pbstream. Do not expose continue-mapping as
        // ready or publish /initialpose until the trajectory is present.
        bool mapping_ready = WaitForLoadedCartographerState();
        if (mapping_ready && use_current_pose) {
          mapping_ready = PublishInitialPose(captured_pose);
        }
        if (!mapping_ready) {
          const bool mapping_stopped = StopActiveMappingLaunch();
          const bool localization_started = mapping_stopped && StartLaunch(
              localization_launch_file,
              "load_state_filename:=" + map_filename_);
          const bool navigation_restored = localization_started &&
              (!navigation_was_active ||
               (ResumeNavigation() && WaitForNavigationActive()));
          if (!navigation_restored) {
            SetFaultState("continue-mapping readiness failed and localization/Nav2 "
                          "could not be restored");
          } else {
            slam_status_ = "localization";
            control_model_ = previous_control_mode;
            TimerCallback();
          }
          return false;
        }
      } else {
        const bool mapping_stopped = StopLaunch(continue_mapping_launch_file);
        // A failed continue-mapping launch leaves localization stopped. Restore
        // the previous navigation mode before returning the failed transition.
        const bool localization_started = mapping_stopped && StartLaunch(
            localization_launch_file,
            "load_state_filename:=" + map_filename_);
        const bool navigation_restored = localization_started &&
            (!navigation_was_active ||
             (ResumeNavigation() && WaitForNavigationActive()));
        if (!navigation_restored) {
          SetFaultState(std::string(
              "continue-mapping launch failed; localization/Nav2 restore ") +
              (mapping_stopped ? "failed" : "mapping teardown is uncertain"));
        } else {
          slam_status_ = "localization";
          control_model_ = previous_control_mode;
          TimerCallback();
        }
      }

    } else if (set_status_ == "localization") {
      if (slam_status_ == "fault") {
        RCLCPP_ERROR(get_logger(),
                     "Refusing automatic localization restart from fault state; "
                     "inspect running launch processes first");
        return false;
      }

      const bool was_autonomous = autonomous_mapping_active_;
      bool resume_standard_navigation = false;
      if (!was_autonomous) {
        const auto navigation_activity = QueryNavigationActivity();
        if (navigation_activity == NavigationActivity::kUnknown) {
          RCLCPP_ERROR(get_logger(),
                       "Cannot verify Nav2 state before localization transition");
          return false;
        }
        resume_standard_navigation =
            navigation_activity == NavigationActivity::kActive;
        if (resume_standard_navigation && !PauseNavigationSafely()) {
          SetFaultState("could not pause and confirm Nav2 before localization transition");
          return false;
        }
      }
      if (was_autonomous) {
        if (!StopAutonomousExploration()) {
          return false;
        }
        if (navigation_exploration_profile_) {
          if (!StopLaunch(navigation_launch_file)) {
            SetFaultState("could not confirm exploration Nav2 stopped");
            return false;
          }
          navigation_exploration_profile_ = false;
        }
      }

      const bool was_mapping = (slam_status_ == "mapping");
      if (was_mapping) {
        if (!StopActiveMappingLaunch()) {
          SetFaultState(was_autonomous
                            ? "could not confirm Cartographer mapping launch stopped"
                            : "could not confirm mapping launch stopped");
          return false;
        }
      } else if (slam_status_ == "localization" && !was_autonomous) {
        if (!StopLaunch(localization_launch_file)) {
          SetFaultState("could not confirm existing localization launch stopped");
          return false;
        }
      } else if (slam_status_ != "idle" && !was_autonomous) {
        SetFaultState("unknown SLAM state before localization transition");
        return false;
      }

      // A map saved in this request is already selected in map_filename_; do
      // not query the DB until the frontend's add_map call has completed.
      if (!was_mapping && !was_autonomous) {
        if (!GetCurrentMap(map_filename_)) {
          RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager"),
                             "Get current map failed, use default map");
          map_filename_ = map_filepath_ + "/default";
        }
      }

      run_status = StartLaunch(localization_launch_file,
                                "load_state_filename:=" + map_filename_);
      if (!run_status) {
        const bool partial_launch_stopped = StopLaunch(localization_launch_file);
        autonomous_mapping_active_ = false;
        autonomous_mapping_launch_running_ = false;
        navigation_exploration_profile_ = false;
        rrt_running_ = false;
        SetFaultState(std::string(
            "localization launch failed after stopping the previous SLAM stack; "
            "partial-launch cleanup ") +
            (partial_launch_stopped ? "was confirmed" : "is uncertain"));
        return false;
      }

      if (was_mapping && has_saved_localization_pose_) {
        if (!WaitForLoadedCartographerState() ||
            !PublishInitialPose(saved_localization_pose_)) {
          const bool localization_stopped = StopLaunch(localization_launch_file);
          autonomous_mapping_active_ = false;
          autonomous_mapping_launch_running_ = false;
          navigation_exploration_profile_ = false;
          rrt_running_ = false;
          SetFaultState(std::string(
              "Cartographer localization was not ready for the saved pose; "
              "localization teardown ") +
              (localization_stopped ? "was confirmed" : "is uncertain"));
          return false;
        }
      }

      if (was_autonomous) {
        const bool restore_navigation_active =
            navigation_state_before_autonomous_mapping_valid_ &&
            navigation_was_active_before_autonomous_mapping_;
        if (!navigation_state_before_autonomous_mapping_valid_) {
          RCLCPP_WARN(get_logger(),
                      "Prior Nav2 activity state is unavailable; restoring it inactive");
        }
        std::string navigation_arguments = "map:=" + map_filename_ + ".yaml";
        if (!restore_navigation_active) {
          navigation_arguments += " autostart:=false";
        }
        const bool navigation_started = StartLaunch(
            navigation_launch_file, navigation_arguments);
        if (navigation_started) {
          navigation_launch_autostart_disabled_ = !restore_navigation_active;
        }
        run_status = navigation_started &&
            (restore_navigation_active ?
             WaitForNavigationActive() : WaitForNavigationInactive());
        if (!run_status) {
          const bool navigation_stopped = StopLaunch(navigation_launch_file);
          const bool localization_stopped = StopLaunch(localization_launch_file);
          autonomous_mapping_active_ = false;
          autonomous_mapping_launch_running_ = false;
          navigation_exploration_profile_ = false;
          rrt_running_ = false;
          if (!navigation_stopped || !localization_stopped) {
            SetFaultState("Nav2 restore failed and localization/Nav2 teardown "
                          "could not be confirmed");
          } else {
            SetFaultState("Nav2 restore failed after autonomous mapping; "
                          "localization and Nav2 are stopped");
          }
          return false;
        }
        navigation_state_before_autonomous_mapping_valid_ = false;
        autonomous_mapping_active_ = false;
        autonomous_mapping_launch_running_ = false;
        navigation_exploration_profile_ = false;
        rrt_running_ = false;
      } else if (resume_standard_navigation) {
        if (!WaitForLoadedCartographerState()) {
          RCLCPP_WARN(
              get_logger(),
              "Cartographer state was not ready before resuming standard Nav2; "
              "continuing with ResumeNavigation()");
        }
        run_status = ResumeNavigation() && WaitForNavigationActive();
        if (!run_status) {
          SetFaultState("standard Nav2 failed to resume after localization restart");
          return false;
        }
      }

      slam_status_ = "localization";
      control_model_ = "localization";
      TimerCallback();
    } else if (set_status_ == "patrol") {
      
      if (slam_status_ == "localization") {
        const auto navigation_activity = QueryNavigationActivity();
        if (navigation_activity == NavigationActivity::kUnknown) {
          RCLCPP_ERROR(get_logger(), "Cannot verify Nav2 state before patrol mode");
          return false;
        }
        if (navigation_activity == NavigationActivity::kInactive) {
          bool navigation_resumed = false;
          if (navigation_launch_autostart_disabled_) {
            const bool old_launch_stopped = StopLaunch(navigation_launch_file);
            const bool active_launch_started = old_launch_stopped &&
                StartLaunch(navigation_launch_file,
                            "map:=" + map_filename_ + ".yaml") &&
                WaitForNavigationActive();
            navigation_resumed = active_launch_started;
            navigation_launch_autostart_disabled_ = !active_launch_started;
          } else {
            navigation_resumed = ResumeNavigation() && WaitForNavigationActive();
          }
          if (!navigation_resumed) {
            SetFaultState("Nav2 failed to resume before patrol mode");
            return false;
          }
        }
        // run_status = StartLaunch(navigation_launch_file, "map:=" + map_filename_+".yaml");
        run_status = ChangeMap(map_filename_+".yaml");
        if (run_status == true) {
          control_model_ = set_status_;
        }
      } else {
        RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager"),
                           "can not set to patrol model");
      }
    } else if (set_status_ == "remote_control") {
      // StopLaunch(navigation_launch_file);
      control_model_ = set_status_;
      run_status = true;
    } else if (set_status_ == "idle") {
      
      const auto navigation_activity = QueryNavigationActivity();
      if (navigation_activity == NavigationActivity::kUnknown) {
        RCLCPP_ERROR(get_logger(), "Cannot verify Nav2 state before idle mode");
        return false;
      }
      if (navigation_activity == NavigationActivity::kActive &&
          !PauseNavigationSafely()) {
        SetFaultState("could not pause and confirm Nav2 before idle mode");
        return false;
      }
      StopActiveMappingLaunch();
      control_model_ = set_status_;
      run_status = true;
    }
    if (run_status) {
      TimerCallback();
    }
    return run_status;
  }
  /**
   * @brief Mode set callback
   *
   * Sets the robot running state based on the request, and updates the
   * response message.
   *
   * @param request Mode set request, containing the state to set
   * @param response Mode set response, containing the operation result message
   */
  void ModeSetCallback(
      const std::shared_ptr<aid_robot_msgs::srv::StatusChange::Request> request,
      std::shared_ptr<aid_robot_msgs::srv::StatusChange::Response> response) {
    bool run_status = false;
    std::string set_status = request->action;
    RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager"),
                       "set model to" << set_status);
    run_status = ModeSet(set_status);
    if (run_status)
      response->message = "ok";
    else
      response->message = "err";
    return;
  }

 public:
  StatusManagerNode() : Node("robot_status_manager_node") {
    control_model_ = "idle";
    use_sim_time_ = this->get_parameter("use_sim_time").as_bool();
    node_ = rclcpp::Node::make_shared("robot_status_server_manager_node");
    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive,
      false);
    callback_group_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    callback_group_executor_->add_callback_group(callback_group_, node_->get_node_base_interface());
    nh_ = std::shared_ptr<::rclcpp::Node>(this, [](::rclcpp::Node *) {});
    try {
      maping_launch_file =
          ResolveLaunchFile("aid_cartographer", "cartographer.launch.py");
      continue_mapping_launch_file =
        ResolveLaunchFile("aid_cartographer", "continue_mapping.launch.py");
      localization_launch_file =
          ResolveLaunchFile("aid_cartographer", "localization_2d.launch.py");
      navigation_launch_file =
          ResolveLaunchFile("aid_navigation2", "navigation2.launch.py");
    } catch (const std::exception & ex) {
      RCLCPP_FATAL(this->get_logger(), "Failed to resolve launch files: %s",
                   ex.what());
      throw;
    }

    map_filepath_ = ament_index_cpp::get_package_share_directory("robot_bringup") + "/maps";
  active_mapping_launch_file_ = maping_launch_file;
    RCLCPP_INFO(this->get_logger(), "Mapping launch file: %s",
                maping_launch_file.c_str());
  RCLCPP_INFO(this->get_logger(), "Continue mapping launch file: %s",
        continue_mapping_launch_file.c_str());
    RCLCPP_INFO(this->get_logger(), "Localization launch file: %s",
                localization_launch_file.c_str());
    RCLCPP_INFO(this->get_logger(), "Navigation launch file: %s",
                navigation_launch_file.c_str());
    status_change_server_ =
        nh_->create_service<aid_robot_msgs::srv::StatusChange>(
            "mode_set",
            std::bind(&StatusManagerNode::ModeSetCallback, this, _1, _2));
    ip_server_ = nh_->create_service<aid_robot_msgs::srv::GetString>(
        "get_ip_addresses",
        std::bind(&StatusManagerNode::GetIpHandleRequest, this, _1, _2));
    map_save_server_ = nh_->create_service<aid_robot_msgs::srv::MapOperation>(
        "aid_save_map",
        std::bind(&StatusManagerNode::SaveMapCallback, this, _1, _2));
    // Filesystem/mode evidence only; this callback never writes or switches mode.
    map_save_evidence_server_ = nh_->create_service<aid_robot_msgs::srv::MapOperation>(
        "aid_map_save_evidence",
        std::bind(&StatusManagerNode::MapSaveEvidenceCallback, this, _1, _2));
    timer_ = this->create_wall_timer(
        std::chrono::seconds(1),
        std::bind(&StatusManagerNode::TimerCallback, this));

    init_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "aid_init_pose", 10,
        std::bind(&StatusManagerNode::InitPoseCallback, this,
                  std::placeholders::_1));

    base_link_pose_sub_ =
        this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/base_link_pose", 10,
            std::bind(&StatusManagerNode::BaseLinkPoseCallback, this,
                      std::placeholders::_1));
    initialpose_pub_ =
        nh_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/initialpose", 10);

    status_pub_ =
        nh_->create_publisher<std_msgs::msg::String>("robot_status", 10);

    lifecycle_manager_client_ =
      node_->create_client<nav2_msgs::srv::ManageLifecycleNodes>(
          "/lifecycle_manager_navigation/manage_nodes");
    lifecycle_navigation_is_active_client_ = 
      node_->create_client<std_srvs::srv::Trigger>(
          "/lifecycle_manager_navigation/is_active");
    start_launch_client_ =
        node_->create_client<aid_robot_msgs::srv::ControlLaunch>("start_launch");
    LOG(INFO) << "Creating start_launch_client_";
    start_launch_client_ = node_->create_client<aid_robot_msgs::srv::ControlLaunch>(
      "start_launch",
      rmw_qos_profile_services_default, 
      callback_group_
    );

    stop_launch_client_ =
        node_->create_client<aid_robot_msgs::srv::ControlLaunch>("stop_launch");  
    map_server_client_ =
        node_->create_client<nav2_msgs::srv::LoadMap>("map_server/load_map");
    map_saver_client_ =
        node_->create_client<nav2_msgs::srv::SaveMap>("map_saver/save_map");
    get_current_map_client_ =
        node_->create_client<aid_robot_msgs::srv::GetCurrentMap>("get_current_map_id");
    write_state_client_ =
        node_->create_client<cartographer_ros_msgs::srv::WriteState>("write_state");
    change_map_client_ =
        node_->create_client<nav2_msgs::srv::LoadMap>("/map_server/load_map");
    motor_mode_client_ =
      node_->create_client<aid_robot_msgs::srv::SetString>("set_motor_mode");
    exploration_enable_client_ = node_->create_client<std_srvs::srv::SetBool>(
      "/exploration_enable", rmw_qos_profile_services_default, callback_group_);
    slam_status_ = "idle";
    

    // Retry GetCurrentMap
    int retry = 0;
    while (GetCurrentMap(map_filename_) == false) {
      if (retry >= 6 || !rclcpp::ok()) {
        RCLCPP_WARN(rclcpp::get_logger("robot_status_manager_node"),
                    "GetCurrentMap failed after %d retries, falling back to default map", retry);
        map_filename_ = map_filepath_ + "/default";
        LOG(INFO) << "Use default map: " << map_filename_;
        break;
      }
      RCLCPP_INFO(rclcpp::get_logger("robot_status_manager_node"),
                  "GetCurrentMap failed, retrying (%d/6)...", retry + 1);
      rclcpp::sleep_for(std::chrono::seconds(5));
      retry++;
    }

    auto run_status = StartLaunch(localization_launch_file,
                              "load_state_filename:=" + map_filename_);
    if (run_status == true) {
      slam_status_ = "localization";
    } else {
      RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager_node"),
                         "RUN STATUS: " << run_status << " " << "slam_status_: " << slam_status_
                         << " Start localization false. " << localization_launch_file << " "<<map_filename_);
    }
    
    if(StartLaunch(navigation_launch_file, "map:=" + map_filename_+".yaml")==false){
           RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager_node"),
                       "navigation launch failed");
    }
    if(ModeSet("patrol")==false)
    {
     RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager_node"),
                       "patrol mode set failed");
    }
    RCLCPP_INFO(this->get_logger(), "robot_status init success");

  }

  bool StartLaunch(std::string file, std::string param = "") {
  while (!start_launch_client_->wait_for_service(std::chrono::seconds(5))) {
      if (!rclcpp::ok()) {
        RCLCPP_ERROR(rclcpp::get_logger("robot_status_manager_node"), "Interruped while waiting for the server.");
        return false;
      }
      RCLCPP_INFO(rclcpp::get_logger("robot_status_manager_node"), "Server not available, waiting again...");
    }
    auto request =
        std::make_shared<aid_robot_msgs::srv::ControlLaunch::Request>();
    request->launch_file = file;
    std::string use_sim_time_param = " use_sim_time:=" + std::string(use_sim_time_ ? "true " : "false ");
    request->parameter = use_sim_time_param + param;
    auto future = start_launch_client_->async_send_request(request);
    auto result = callback_group_executor_->spin_until_future_complete(future);
    // Handle the response
    if (result == rclcpp::FutureReturnCode::SUCCESS) {
      auto response = future.get();
      RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager_node"), "Received response from start_launch service. result: "<< response->success
                << ", message: " << response->message);
      if(response->success){
        RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager_node"), "start launch success!:  " << response->message);
      } else {
        RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager_node"), "start launch failed!" << response->message);
        return false;
      }
    } else {
      RCLCPP_INFO(rclcpp::get_logger("robot_status_manager_node"), "start launch time out!");
      return false;
    }
    return true;
  }
  bool StopLaunch(std::string file) {

    auto request =
        std::make_shared<aid_robot_msgs::srv::ControlLaunch::Request>();
    request->launch_file = file;

    if (!stop_launch_client_->wait_for_service(5s)) {
      RCLCPP_INFO(rclcpp::get_logger("stop_launch_client"),
                  "service stop_launch not available");
      return false;
    }

    auto result = stop_launch_client_->async_send_request(request);
    // Nav2 lifecycle shutdown can exceed five seconds. Wait for the launch
    // manager to confirm that its process group has exited.
    if (rclcpp::spin_until_future_complete(node_, result,
                                           std::chrono::seconds(30)) ==
        rclcpp::FutureReturnCode::SUCCESS) {
      const auto response = result.get();
      RCLCPP_INFO_STREAM(rclcpp::get_logger("stop_launch_client"),
                         "message:" << response->message);
      rclcpp::sleep_for(std::chrono::seconds(1));
      return response->success;
    } else {
      RCLCPP_ERROR(rclcpp::get_logger("stop_launch_client"),
                   "Failed to call service stop_launch");
      return false;
    }
    return false;
  }
};

int main(int argc, char **argv) {

  rclcpp::init(argc, argv);
  auto node = std::make_shared<StatusManagerNode>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
