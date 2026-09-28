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
#include <chrono>
#include <cstdlib>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>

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

#include "glog/logging.h"
#include <filesystem>

using namespace std::chrono_literals;
using namespace std::placeholders;

class StatusManagerNode : public rclcpp::Node {
 private:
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
  bool autonomous_mapping_launch_running_ = false;
  bool rrt_running_ = false;
  bool navigation_exploration_profile_ = false;

  rclcpp::executors::SingleThreadedExecutor::SharedPtr callback_group_executor_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;

  rclcpp::Service<aid_robot_msgs::srv::StatusChange>::SharedPtr
      status_change_server_;
  rclcpp::Service<aid_robot_msgs::srv::MapOperation>::SharedPtr
      map_save_server_;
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
    if (rclcpp::spin_until_future_complete(node_, result,
                                           std::chrono::seconds(5)) ==
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_INFO_STREAM(rclcpp::get_logger("write_state_client"),
                         "message:" << result.get()->status.message);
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
  }

  // Publish current localization pose as the initial pose for continue mapping to cartographer_relocalization_bridge
  void PublishInitialPose(const geometry_msgs::msg::PoseStamped &pose) {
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
        RCLCPP_WARN(node_->get_logger(),
                    "No subscriber on /initialpose after 5s, publish anyway");
        break;
      }
      rclcpp::sleep_for(std::chrono::milliseconds(100));
    }
    initialpose_pub_->publish(init_pose);
    RCLCPP_INFO(node_->get_logger(),
                "Publish current localization pose to /initialpose for "
                "continue mapping: x=%.3f y=%.3f",
                pose.pose.position.x, pose.pose.position.y);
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
  bool IsNavigationActive() {
    auto request =
        std::make_shared<std_srvs::srv::Trigger::Request>();

    if (!lifecycle_navigation_is_active_client_->wait_for_service(std::chrono::seconds(2))) {
      RCLCPP_ERROR(node_->get_logger(), "Service not available");
      return false;
    }

    auto result = lifecycle_navigation_is_active_client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, result,
                                          std::chrono::seconds(5)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(node_->get_logger(), "Service call failed");
      return false;
    }
    return result.get()->success;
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
    if (autonomous_mapping_active_ && !autonomous_mapping_launch_running_) {
      return true;
    }
    const bool stopped = StopLaunch(active_mapping_launch_file_);
    if (stopped && autonomous_mapping_active_) {
      autonomous_mapping_launch_running_ = false;
    }
    return stopped;
  }

  void SaveMapCallback(
      const std::shared_ptr<aid_robot_msgs::srv::MapOperation::Request> request,
      std::shared_ptr<aid_robot_msgs::srv::MapOperation::Response> response) {
    if (slam_status_ == "mapping") {

      if (autonomous_mapping_active_ && !StopAutonomousExploration()) {
        response->success = false;
        response->message = "could not stop autonomous exploration safely";
        return;
      }

      // Capture current localization pose before tearing down mapping nodes,
      // so it can be reused as the initial pose when switching to localization.
      if (has_latest_robot_pose_) {
        saved_localization_pose_ = latest_robot_pose_;
        has_saved_localization_pose_ = true;
        RCLCPP_INFO(rclcpp::get_logger("robot_status_manager"),
                    "Recorded localization pose before saving map: x=%.3f y=%.3f",
                    saved_localization_pose_.pose.position.x,
                    saved_localization_pose_.pose.position.y);
      } else {
        RCLCPP_WARN(rclcpp::get_logger("robot_status_manager"),
                    "No latest robot pose available, cannot record "
                    "localization pose for later reuse");
      }

      if (FinishAllActiveTrajectories() == false) {
        response->message = "Finish trajectory failde";
        RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager"),
                           response->message);
        response->success = false;
        StopActiveMappingLaunch();
        if (autonomous_mapping_active_) {
          ModeSet("localization");
        } else {
          slam_status_ = "idle";
        }
        return;
      }

      if (CartographerSaveMap(request->map_file_name) == false) {
        response->message = "cartographer save map file name failed";
        RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager"),
                           response->message);
        StopActiveMappingLaunch();
        response->success = false;
        if (autonomous_mapping_active_) {
          ModeSet("localization");
        } else {
          slam_status_ = "idle";
        }
        return;
      }
      std::string pbstream_file =
          std::getenv("HOME") + request->map_file_name + ".pbstream";
      std::string map_file =
          std::getenv("HOME") + request->map_file_name;
      if (robot_bringup::PbstreamToRosMap(pbstream_file, map_file, 0.05) == false) {
        response->message = "convert pbstream to ros map failed";
        RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager"),
                           response->message);
        //delete  .pbstream file
        if(std::remove(pbstream_file.c_str())!=0){
          RCLCPP_ERROR(rclcpp::get_logger("robot_status_manager"),
                   "delete pbstream file failed");
        }

        StopActiveMappingLaunch();
        // Mapping done, restore motor to velocity mode
        SetMotorMode("velocity");
        response->success = false;
        if (autonomous_mapping_active_) {
          ModeSet("localization");
        } else {
          slam_status_ = "idle";
        }
        return;
      }

      if (!StopActiveMappingLaunch() && autonomous_mapping_active_) {
        response->success = false;
        response->message = "could not stop mapping launch after save";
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
      map_filename_ = std::getenv("HOME") + request->map_file_name;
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
    for (int attempt = 0; attempt < 12 && rclcpp::ok(); ++attempt) {
      if (IsNavigationActive()) {
        return true;
      }
      rclcpp::sleep_for(std::chrono::seconds(1));
    }
    RCLCPP_ERROR(get_logger(), "Navigation lifecycle did not become active");
    return false;
  }

  bool StopAutonomousExploration() {
    if (!autonomous_mapping_active_ && !rrt_running_) {
      return true;
    }
    if (rrt_running_ &&
        exploration_enable_client_->wait_for_service(std::chrono::seconds(2))) {
      auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
      request->data = false;
      auto future = exploration_enable_client_->async_send_request(request);
      if (callback_group_executor_->spin_until_future_complete(
            future, std::chrono::seconds(3)) != rclcpp::FutureReturnCode::SUCCESS ||
          !future.get()->success)
      {
        RCLCPP_WARN(get_logger(), "RRT goal cancellation was not acknowledged");
      }
    }
    if (navigation_exploration_profile_ && IsNavigationActive() &&
        !PauseNavigation()) {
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

  bool StartAutonomousMapping(bool continue_existing_map) {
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

    if (continue_existing_map &&
        (!GetCurrentMap(map_filename_) ||
         !std::filesystem::exists(map_filename_ + ".pbstream"))) {
      RCLCPP_ERROR(get_logger(), "No saved pbstream is available for continued mapping");
      return false;
    }

    const auto previous_control_mode = control_model_;
    const auto previous_pose = latest_robot_pose_;
    const bool use_current_pose = continue_existing_map && has_latest_robot_pose_;
    const auto mapping_launch = continue_existing_map ?
        continue_mapping_launch_file : maping_launch_file;
    bool mapping_started = false;
    bool exploration_navigation_started = false;
    bool rrt_started = false;

    auto rollback = [&]() {
      if (rrt_started) {
        StopLaunch(rrt_launch_file_);
      }
      if (exploration_navigation_started) {
        StopLaunch(navigation_launch_file);
      }
      if (mapping_started) {
        StopLaunch(mapping_launch);
      }
      const bool localization_restored = StartLaunch(
          localization_launch_file, "load_state_filename:=" + map_filename_);
      const bool navigation_restored = StartLaunch(
          navigation_launch_file, "map:=" + map_filename_ + ".yaml");
      const bool rollback_ok = localization_restored && navigation_restored &&
        WaitForNavigationActive();
      if (!rollback_ok) {
        RCLCPP_ERROR(get_logger(),
                     "Autonomous mapping rollback incomplete; robot requires inspection");
      }
      slam_status_ = rollback_ok ? "localization" : "idle";
      control_model_ = rollback_ok ? previous_control_mode : "idle";
      autonomous_mapping_active_ = false;
      autonomous_mapping_launch_running_ = false;
      navigation_exploration_profile_ = false;
      rrt_running_ = false;
    };

    if (IsNavigationActive() && !PauseNavigation()) {
      return false;
    }
    if (!StopLaunch(navigation_launch_file)) {
      RCLCPP_ERROR(get_logger(), "Could not stop the original navigation launch");
      return false;
    }
    if (!StopLaunch(localization_launch_file)) {
      if (!StartLaunch(navigation_launch_file, "map:=" + map_filename_ + ".yaml") ||
          !WaitForNavigationActive()) {
        slam_status_ = "idle";
        control_model_ = "idle";
      }
      return false;
    }

    std::string mapping_parameters = "occupancy_grid_topic:=/mapping_map";
    if (continue_existing_map) {
      mapping_parameters += " load_state_filename:=" + map_filename_;
    }
    if (!StartLaunch(mapping_launch, mapping_parameters)) {
      rollback();
      return false;
    }
    mapping_started = true;
    if (use_current_pose) {
      PublishInitialPose(previous_pose);
    }

    if (!StartLaunch(navigation_launch_file,
        "map:=" + map_filename_ + ".yaml mapping_map_topic:=/mapping_map "
        "mapping_map_transient_local:=false")) {
      rollback();
      return false;
    }
    exploration_navigation_started = true;
    if (!WaitForNavigationActive()) {
      rollback();
      return false;
    }

    if (!StartLaunch(rrt_launch_file_,
        "start_grid_renderer:=false navigation_enabled:=false")) {
      rollback();
      return false;
    }
    rrt_started = true;
    if (!exploration_enable_client_->wait_for_service(std::chrono::seconds(10))) {
      RCLCPP_ERROR(get_logger(), "RRT enable service did not appear");
      rollback();
      return false;
    }

    active_mapping_launch_file_ = mapping_launch;
    slam_status_ = "mapping";
    control_model_ = "autonomous_mapping";
    autonomous_mapping_active_ = true;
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
   * "autonomous_mapping", "autonomous_continue_mapping", "localization",
   * "patrol", "remote_control", "idle"
   * @return true if the mode was set successfully; false otherwise
   */
  bool ModeSet(std::string status) {
    bool run_status = false;
    set_status_ = status;
    if (set_status_ == "autonomous_mapping" ||
        set_status_ == "autonomous_continue_mapping") {
      return StartAutonomousMapping(
          set_status_ == "autonomous_continue_mapping");
    }
    if (autonomous_mapping_active_ && set_status_ == "idle") {
      if (!ModeSet("localization")) {
        return false;
      }
      if (IsNavigationActive() && !PauseNavigation()) {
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
      if (slam_status_ == "localization") {
        StopLaunch(localization_launch_file);
      } else {
        StopLaunch(active_mapping_launch_file_);
      }
      if(IsNavigationActive()==true) {
        PauseNavigation();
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
        slam_status_ = set_status_;
      }

    } else if (set_status_ == "continue_mapping") {
      // Cache current localization pose before stopping localization, used as continue mapping initial pose
      bool use_current_pose = false;
      geometry_msgs::msg::PoseStamped captured_pose;
      if (has_latest_robot_pose_) {
        captured_pose = latest_robot_pose_;
      }

      if (slam_status_ == "localization") {
        StopLaunch(localization_launch_file);
      } else {
        StopLaunch(active_mapping_launch_file_);
      }
      if (IsNavigationActive() == true) {
        PauseNavigation();
      }

      if (GetCurrentMap(map_filename_) == false) {
        RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager"),
                           "Get current map failed, use default map");
        map_filename_ = map_filepath_ + "/default";
      } else {
        // Continue mapping uses the current map, pass current localization pose as mapping initial pose
        if (has_latest_robot_pose_) {
          use_current_pose = true;
        }
      }

      run_status = StartLaunch(continue_mapping_launch_file,
                               "load_state_filename:=" + map_filename_);
      if (run_status == true) {
        active_mapping_launch_file_ = continue_mapping_launch_file;
        slam_status_ = "mapping";
        if (use_current_pose) {
          // Wait for cartographer to fully load the pbstream and for the
          // relocalization_bridge to be ready. Calling PublishInitialPose too
          // early (before pbstream is loaded) corrupts the trajectory state,
          // causing a pbstream trajectory/builder-options count mismatch
          // that crashes ProtoStreamDeserializer on save.
          RCLCPP_INFO(rclcpp::get_logger("robot_status_manager"),
                      "Wait for cartographer to load pbstream before publishing initial pose");
          PublishInitialPose(captured_pose);
        }
      }

    } else if (set_status_ == "localization") {
      const bool was_autonomous = autonomous_mapping_active_;
      const bool resume_standard_navigation = !was_autonomous &&
        control_model_ != "localization" && IsNavigationActive();
      if (resume_standard_navigation && !PauseNavigation()) {
        return false;
      }
      if (was_autonomous) {
        if (!StopAutonomousExploration()) {
          return false;
        }
        if (navigation_exploration_profile_) {
          if (!StopLaunch(navigation_launch_file)) {
            return false;
          }
          navigation_exploration_profile_ = false;
        }
      }
      const bool was_mapping = (slam_status_ == "mapping");
      if (slam_status_ == "mapping") {
        if (was_autonomous) {
          if (!StopActiveMappingLaunch()) {
            return false;
          }
        } else {
          StopLaunch(active_mapping_launch_file_);
        }
      } else {
        StopLaunch(localization_launch_file);
      }

      // When switching from mapping to localization, map_filename_ has
      // already been set to the just-saved map; do not query the DB
      // because the frontend may not have called add_map yet.
      if (!was_mapping && !was_autonomous) {
        if (GetCurrentMap(map_filename_)==false) {
          RCLCPP_INFO_STREAM(rclcpp::get_logger("robot_status_manager"),
                             "Get current map failed, use default map");
          map_filename_ = map_filepath_ + "/default";
        }
      }
      run_status = StartLaunch(localization_launch_file,
                                "load_state_filename:=" + map_filename_);
      if (run_status == true) {
        slam_status_ = set_status_;
        // When switching from mapping to localization, re-apply the pose
        // captured during mapping as the localization initial pose.
        if (was_mapping && has_saved_localization_pose_) {
          PublishInitialPose(saved_localization_pose_);
        }
        if (was_autonomous) {
          run_status = StartLaunch(
              navigation_launch_file, "map:=" + map_filename_ + ".yaml");
          if (run_status) {
            run_status = WaitForNavigationActive();
          }
          if (run_status) {
            autonomous_mapping_active_ = false;
          } else {
            RCLCPP_ERROR(get_logger(),
                         "Localization resumed, but standard navigation did not");
          }
        } else if (resume_standard_navigation) {
          run_status = ResumeNavigation();
          if (run_status) {
            run_status = WaitForNavigationActive();
          }
        }
        if (run_status) {
          control_model_ = "localization";
        }
      }
      
    } else if (set_status_ == "patrol") {
      
      if (slam_status_ == "localization") {
        if(IsNavigationActive()==false) {
          ResumeNavigation();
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
      
      if (IsNavigationActive()==true) {
        PauseNavigation();
      }
      StopLaunch(active_mapping_launch_file_);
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
    // Wait for the result.
    if (rclcpp::spin_until_future_complete(node_, result,
                                           std::chrono::seconds(5)) ==
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_INFO_STREAM(rclcpp::get_logger("stop_launch_client"),
                         "message:" << result.get()->message);
      rclcpp::sleep_for(std::chrono::seconds(1));
      return result.get()->success;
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
