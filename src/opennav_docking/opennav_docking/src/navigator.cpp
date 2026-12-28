// Copyright (c) 2024 Open Navigation LLC
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <chrono>
#include "opennav_docking/navigator.hpp"

namespace opennav_docking
{

using namespace std::chrono_literals;  // NOLINT

Navigator::Navigator(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent)
: node_(parent)
{
  auto node = node_.lock();
  nav2_util::declare_parameter_if_not_declared(
    node, "navigator_bt_xml", rclcpp::ParameterValue(std::string("")));
  node->get_parameter("navigator_bt_xml", navigator_bt_xml_);
}

void Navigator::activate()
{
  // Need separate callback group and executor to call Nav action within docking action
  auto node = node_.lock();
  callback_group_ = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive,
    false);
  executor_.add_callback_group(callback_group_, node->get_node_base_interface());
  nav_to_pose_client_ = rclcpp_action::create_client<Nav2Pose>(
    node->get_node_base_interface(),
    node->get_node_graph_interface(),
    node->get_node_logging_interface(),
    node->get_node_waitables_interface(),
    "navigate_to_pose", callback_group_);
  compute_path_client_ = rclcpp_action::create_client<ComputePath>(
    node->get_node_base_interface(),
    node->get_node_graph_interface(),
    node->get_node_logging_interface(),
    node->get_node_waitables_interface(),
    "compute_path_to_pose", callback_group_);
}

void Navigator::deactivate()
{
  nav_to_pose_client_.reset();
  compute_path_client_.reset();
}

bool Navigator::isPoseReachable(
  const geometry_msgs::msg::PoseStamped & pose,
  double timeout_sec)
{
  auto node = node_.lock();
  if (!compute_path_client_ || !node) {
    return false;
  }

  if (!compute_path_client_->wait_for_action_server(std::chrono::duration<double>(timeout_sec))) {
    RCLCPP_WARN(node->get_logger(), "compute_path_to_pose action server not available for reachability check");
    return false;
  }

  ComputePath::Goal goal;
  goal.goal = pose;
  goal.use_start = false;

  auto future_goal_handle = compute_path_client_->async_send_goal(goal);
  if (executor_.spin_until_future_complete(
      future_goal_handle, std::chrono::duration<double>(timeout_sec)) != rclcpp::FutureReturnCode::SUCCESS)
  {
    return false;
  }

  auto goal_handle = future_goal_handle.get();
  if (!goal_handle) {
    return false;
  }

  auto future_result = compute_path_client_->async_get_result(goal_handle);
  if (executor_.spin_until_future_complete(
      future_result, std::chrono::duration<double>(timeout_sec)) != rclcpp::FutureReturnCode::SUCCESS)
  {
    return false;
  }

  auto result = future_result.get();
  if (result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result) {
    return !result.result->path.poses.empty();
  }
  return false;
}

void Navigator::goToPose(
  const geometry_msgs::msg::PoseStamped & pose,
  rclcpp::Duration remaining_staging_duration,
  std::function<bool()> isPreempted,
  bool recursed)
{
  auto node = node_.lock();
  auto client = nav_to_pose_client_;

  if (!client) {
    throw opennav_docking_core::FailedToStage("Navigation action client is not active.");
  }

  Nav2Pose::Goal goal;
  goal.pose = pose;
  goal.behavior_tree = navigator_bt_xml_;
  const auto start_time = node->now();

  // Wait for server to be active
  client->wait_for_action_server(1s);
  auto future_goal_handle = client->async_send_goal(goal);
  if (executor_.spin_until_future_complete(
      future_goal_handle, 2s) == rclcpp::FutureReturnCode::SUCCESS)
  {
    auto goal_handle = future_goal_handle.get();
    if (!goal_handle) {
      throw opennav_docking_core::FailedToStage("Navigation request to staging pose was rejected.");
    }

    auto future_result = client->async_get_result(goal_handle);

    while (rclcpp::ok()) {
      RCLCPP_INFO_THROTTLE(
        node->get_logger(), *node->get_clock(), 3000,
        "正在全局导航前往充电桩前预设停驻点，请稍候...");

      if (executor_.spin_until_future_complete(
          future_result, 10ms) == rclcpp::FutureReturnCode::SUCCESS)
      {
        auto result = future_result.get();
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          return;  // Success!
        } else {
          RCLCPP_WARN(node->get_logger(), "Navigation request to staging pose failed.");
          break;
        }
      }

      if (isPreempted()) {
        try {
          auto cancel_future = client->async_cancel_goal(goal_handle);
          executor_.spin_until_future_complete(cancel_future, 1s);
        } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
          RCLCPP_WARN(
            node->get_logger(),
            "Navigation goal reached a terminal state before the preemption request was sent.");
        }
        throw opennav_docking_core::FailedToStage("Navigation request to staging pose preempted.");
      }

      if (node->now() - start_time > remaining_staging_duration) {
        try {
          auto cancel_future = client->async_cancel_goal(goal_handle);
          executor_.spin_until_future_complete(cancel_future, 1s);
        } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
          RCLCPP_WARN(
            node->get_logger(),
            "Navigation goal reached a terminal state before the timeout cancellation was sent.");
        }
        throw opennav_docking_core::FailedToStage("Navigation request to staging pose timed out.");
      }
    }
  }

  // Attempt to retry once using single iteration recursion
  if (!recursed) {
    auto elapsed_time = node->now() - start_time;
    remaining_staging_duration = remaining_staging_duration - elapsed_time;
    goToPose(pose, remaining_staging_duration, isPreempted, true);
    return;
  }

  throw opennav_docking_core::FailedToStage("Navigation request to staging pose failed.");
}

}  // namespace opennav_docking
