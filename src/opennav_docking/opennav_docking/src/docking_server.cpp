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

#include "angles/angles.h"
#include <chrono>
#include <cmath>
#include "opennav_docking/charging_hold_policy.hpp"
#include "opennav_docking/charge_confirmation.hpp"
#include "opennav_docking/docking_server.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"


using namespace std::chrono_literals;
using rcl_interfaces::msg::ParameterType;
using std::placeholders::_1;

namespace opennav_docking
{

DockingServer::DockingServer(const rclcpp::NodeOptions & options)
: nav2_util::LifecycleNode("docking_server", "", options)
{
  RCLCPP_INFO(get_logger(), "Creating %s", get_name());

  declare_parameter("controller_frequency", 50.0);
  declare_parameter("initial_perception_timeout", 30.0);
  declare_parameter("wait_charge_timeout", 5.0);
  declare_parameter("dock_approach_timeout", 30.0);
  declare_parameter("rotate_to_dock_timeout", 10.0);
  declare_parameter("undock_linear_tolerance", 0.05);
  declare_parameter("undock_angular_tolerance", 0.05);
  declare_parameter("undock_distance", 0.20);
  declare_parameter("max_retries", 2);
  declare_parameter("total_docking_timeout", 180.0);
  declare_parameter("max_contact_travel", 0.55);
  declare_parameter("base_frame", "base_link");
  declare_parameter("fixed_frame", "odom");
  declare_parameter("dock_backwards", false);
  declare_parameter("odom_topic", "odom");
  declare_parameter("rotation_angular_tolerance", 0.05);
  declare_parameter("rotate_to_dock", false);
  declare_parameter("use_camera_detector", false);
  declare_parameter("enable_pile_control", false);
  declare_parameter("align_distance", 0.45);
  declare_parameter("align_lateral_tolerance", 0.02);
  declare_parameter("align_angular_tolerance", 0.035);
  declare_parameter("dock_reverse_speed_fast", 0.08);
  declare_parameter("dock_reverse_speed_slow", 0.04);
  declare_parameter("dock_reverse_slowdown_dist", 0.20);
  declare_parameter("dock_charging_holding_enable", true);
  declare_parameter("dock_charging_holding_velocity", -0.015);
  declare_parameter("dock_charging_holding_timeout", 180.0);
  declare_parameter("pre_dock_max_angle_deg", 10.0);
  declare_parameter("pre_dock_max_lateral_offset", 0.10);
}

nav2_util::CallbackReturn
DockingServer::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Configuring %s", get_name());
  auto node = shared_from_this();

  get_parameter("controller_frequency", controller_frequency_);
  get_parameter("initial_perception_timeout", initial_perception_timeout_);
  get_parameter("wait_charge_timeout", wait_charge_timeout_);
  get_parameter("dock_approach_timeout", dock_approach_timeout_);
  get_parameter("rotate_to_dock_timeout", rotate_to_dock_timeout_);
  get_parameter("undock_linear_tolerance", undock_linear_tolerance_);
  get_parameter("undock_angular_tolerance", undock_angular_tolerance_);
  get_parameter("undock_distance", undock_distance_);
  get_parameter("max_retries", max_retries_);
  get_parameter("total_docking_timeout", total_docking_timeout_);
  get_parameter("max_contact_travel", max_contact_travel_);
  battery_evidence_.reset();

  battery_sub_ = this->create_subscription<sensor_msgs::msg::BatteryState>(
    "battery_state", 1,
    [this](const sensor_msgs::msg::BatteryState::SharedPtr msg) {
      std::lock_guard<std::mutex> b_lock(battery_mutex_);
      latest_battery_state_ = msg;
      const auto & stamp = msg->header.stamp;
      const double age = BatteryStatePolicy::sourceAge(stamp.sec, stamp.nanosec, now().nanoseconds());
      const std::int64_t source_id = age >= 0.0 ?
        static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec : -1;
      battery_evidence_.update(msg->charge, msg->present, age,
        BatteryStatePolicy::Clock::now(), source_id);
    });

  goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "goal_pose", rclcpp::SystemDefaultsQoS(),
    [this](const geometry_msgs::msg::PoseStamped::SharedPtr /*msg*/) {
      // yieldChargingHolding checks the latch under its mutex; do not read it
      // here concurrently with the timer/action worker.
      yieldChargingHolding();
    });

  {
    std::lock_guard<std::mutex> h_lock(holding_mutex_);
    motion_safety_ = MotionSafety{};
    hold_ownership_ = HoldOwnership{};
  }
  e_stop_sub_ = this->create_subscription<std_msgs::msg::Int32>(
    "/e_stop", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
    std::bind(&DockingServer::eStopCallback, this, _1));

  // Direct Action clients need not publish goal_pose. Observe their actual
  // action status as well as the chassis' real remote-control input.
  std::size_t navigation_index = 0;
  for (const auto * topic : {"navigate_to_pose/_action/status", "navigate_through_poses/_action/status"}) {
    const auto index = navigation_index++;
    navigation_status_subs_.push_back(this->create_subscription<action_msgs::msg::GoalStatusArray>(
      topic, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
      [this, index](const action_msgs::msg::GoalStatusArray::SharedPtr statuses) {
        bool active = false;
        for (const auto & status : statuses->status_list) {
          if (status.status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED ||
            status.status == action_msgs::msg::GoalStatus::STATUS_EXECUTING ||
            status.status == action_msgs::msg::GoalStatus::STATUS_CANCELING)
          {
            active = true;
            break;
          }
        }
        {
          std::lock_guard<std::mutex> h_lock(holding_mutex_);
          hold_ownership_.navigationEvent(index, active);
        }
        if (active) {yieldChargingHolding();}
      }));
  }
  remote_cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel_remote_ctrl_safe", rclcpp::QoS(10),
    [this](const geometry_msgs::msg::Twist::SharedPtr) {
      {
        std::lock_guard<std::mutex> h_lock(holding_mutex_);
        hold_ownership_.remoteEvent();
      }
      yieldChargingHolding();
    });

  get_parameter("base_frame", base_frame_);
  get_parameter("fixed_frame", fixed_frame_);
  get_parameter("dock_backwards", dock_backwards_);
  get_parameter("rotation_angular_tolerance", rotation_angular_tolerance_);
  get_parameter("use_camera_detector", use_camera_detector_);
  get_parameter("enable_pile_control", enable_pile_control_);
  get_parameter("align_distance", align_distance_);
  get_parameter("align_lateral_tolerance", align_lateral_tolerance_);
  get_parameter("align_angular_tolerance", align_angular_tolerance_);
  get_parameter("dock_reverse_speed_fast", dock_reverse_speed_fast_);
  get_parameter("dock_reverse_speed_slow", dock_reverse_speed_slow_);
  get_parameter("dock_reverse_slowdown_dist", dock_reverse_slowdown_dist_);
  get_parameter("dock_charging_holding_enable", dock_charging_holding_enable_);
  get_parameter("dock_charging_holding_velocity", dock_charging_holding_velocity_);
  get_parameter("dock_charging_holding_timeout", dock_charging_holding_timeout_);
  if (!std::isfinite(dock_charging_holding_velocity_) ||
    !std::isfinite(dock_charging_holding_timeout_) || dock_charging_holding_timeout_ <= 0.0)
  {
    RCLCPP_ERROR(get_logger(), "Holding velocity must be finite and timeout must be finite and positive");
    return nav2_util::CallbackReturn::FAILURE;
  }
  get_parameter("pre_dock_max_angle_deg", pre_dock_max_angle_deg_);
  get_parameter("pre_dock_max_lateral_offset", pre_dock_max_lateral_offset_);

  RCLCPP_INFO(
    get_logger(),
    "Pre-dock check thresholds: max_angle=%.1f deg, max_lateral=%.3fm (%.1fcm)",
    pre_dock_max_angle_deg_, pre_dock_max_lateral_offset_, pre_dock_max_lateral_offset_ * 100.0);

  RCLCPP_INFO(
    get_logger(),
    "Charging holding settings: enable=%s, velocity=%.3f m/s, timeout=%.1fs",
    dock_charging_holding_enable_ ? "true" : "false",
    dock_charging_holding_velocity_, dock_charging_holding_timeout_);

  RCLCPP_INFO(get_logger(), "Camera detector enabled: %s", use_camera_detector_ ? "true" : "false");
  RCLCPP_INFO(get_logger(), "Controller frequency set to %.4fHz", controller_frequency_);

  vel_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);
  tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(node->get_clock());

  // Create odom subscriber for backward blind docking
  std::string odom_topic;
  get_parameter("odom_topic", odom_topic);
  odom_sub_ = std::make_unique<nav_2d_utils::OdomSubscriber>(node, odom_topic);

  // Service clients for pile control
  callback_group_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
  callback_group_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  callback_group_executor_->add_callback_group(callback_group_, this->get_node_base_interface());

  open_pile_client_ = this->create_client<std_srvs::srv::Trigger>(
      "open_pile",
      rmw_qos_profile_services_default,
      callback_group_);

  close_pile_client_ = this->create_client<std_srvs::srv::Trigger>(
      "close_pile",
      rmw_qos_profile_services_default,
      callback_group_);

  get_parameter("rotate_to_dock", rotate_to_dock_);
  if (rotate_to_dock_ && !dock_backwards_) {
    throw std::runtime_error{"Parameter rotate_to_dock is enabled but dock_backwards is not set."
            "Please set dock_backwards to true."};
  }

  double action_server_result_timeout;
  nav2_util::declare_parameter_if_not_declared(
    node, "action_server_result_timeout", rclcpp::ParameterValue(10.0));
  get_parameter("action_server_result_timeout", action_server_result_timeout);
  rcl_action_server_options_t server_options = rcl_action_server_get_default_options();
  server_options.result_timeout.nanoseconds = RCL_S_TO_NS(action_server_result_timeout);

  // Create the action servers for dock / undock
  docking_action_server_ = std::make_unique<DockingActionServer>(
    node, "dock_robot",
    std::bind(&DockingServer::dockRobot, this),
    nullptr, std::chrono::milliseconds(500),
    true, server_options);

  undocking_action_server_ = std::make_unique<UndockingActionServer>(
    node, "undock_robot",
    std::bind(&DockingServer::undockRobot, this),
    nullptr, std::chrono::milliseconds(500),
    true, server_options);

  // Create composed utilities
  mutex_ = std::make_shared<std::mutex>();
  controller_ = std::make_unique<Controller>(node, tf2_buffer_, fixed_frame_, base_frame_);
  navigator_ = std::make_unique<Navigator>(node);
  dock_db_ = std::make_unique<DockDatabase>(mutex_);
  if (!dock_db_->initialize(node, tf2_buffer_)) {
    return nav2_util::CallbackReturn::FAILURE;
  }

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
DockingServer::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Activating %s", get_name());

  auto node = shared_from_this();

  tf2_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf2_buffer_);
  dock_db_->activate();
  navigator_->activate();
  vel_publisher_->on_activate();
  docking_action_server_->activate();
  undocking_action_server_->activate();
  curr_dock_type_.clear();

  // Add callback for dynamic parameters
  dyn_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(&DockingServer::dynamicParametersCallback, this, _1));

  charging_holding_timer_ = node->create_wall_timer(
    std::chrono::milliseconds(static_cast<int>(1000.0 / std::max(1.0, controller_frequency_))),
    std::bind(&DockingServer::chargingHoldingLoop, this));

  // Create bond connection
  createBond();

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
DockingServer::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Deactivating %s", get_name());

  stopChargingHolding();
  if (charging_holding_timer_) {
    charging_holding_timer_->cancel();
    charging_holding_timer_.reset();
  }

  docking_action_server_->deactivate();
  undocking_action_server_->deactivate();
  dock_db_->deactivate();
  navigator_->deactivate();
  vel_publisher_->on_deactivate();

  dyn_params_handler_.reset();
  tf2_listener_.reset();

  // Destroy bond connection
  destroyBond();

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
DockingServer::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Cleaning up %s", get_name());
  stopChargingHolding();
  if (charging_holding_timer_) {
    charging_holding_timer_->cancel();
    charging_holding_timer_.reset();
  }
  tf2_buffer_.reset();
  docking_action_server_.reset();
  undocking_action_server_.reset();
  dock_db_.reset();
  navigator_.reset();
  curr_dock_type_.clear();
  controller_.reset();
  vel_publisher_.reset();
  odom_sub_.reset();
  open_pile_client_.reset();
  close_pile_client_.reset();
  callback_group_executor_.reset();
  battery_sub_.reset();
  goal_sub_.reset();
  e_stop_sub_.reset();
  navigation_status_subs_.clear();
  remote_cmd_sub_.reset();
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
DockingServer::on_shutdown(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Shutting down %s", get_name());
  return nav2_util::CallbackReturn::SUCCESS;
}

template<typename ActionT>
void DockingServer::getPreemptedGoalIfRequested(
  typename std::shared_ptr<const typename ActionT::Goal> & goal,
  const std::unique_ptr<nav2_util::SimpleActionServer<ActionT>> & action_server)
{
  if (action_server->is_preempt_requested()) {
    goal = action_server->accept_pending_goal();
  }
}

template<typename ActionT>
bool DockingServer::checkAndWarnIfCancelled(
  std::unique_ptr<nav2_util::SimpleActionServer<ActionT>> & action_server,
  const std::string & name)
{
  if (action_server->is_cancel_requested()) {
    RCLCPP_WARN(get_logger(), "Goal was cancelled. Cancelling %s action", name.c_str());
    return true;
  }
  return false;
}

template<typename ActionT>
bool DockingServer::checkAndWarnIfPreempted(
  std::unique_ptr<nav2_util::SimpleActionServer<ActionT>> & action_server,
  const std::string & name)
{
  if (action_server->is_preempt_requested()) {
    RCLCPP_WARN(get_logger(), "Goal was preempted. Cancelling %s action", name.c_str());
    return true;
  }
  return false;
}

void DockingServer::dockRobot()
{
  std::lock_guard<std::mutex> lock(*mutex_);
  stopChargingHolding();
  action_start_time_ = this->now();
  rclcpp::Rate loop_rate(controller_frequency_);

  auto result = std::make_shared<DockRobot::Result>();
  result->success = false;

  if (!docking_action_server_ || !docking_action_server_->is_server_active()) {
    RCLCPP_DEBUG(get_logger(), "Action server unavailable or inactive. Stopping.");
    return;
  }

  auto goal = docking_action_server_->get_current_goal();
  if (!goal) {
    publishZeroVelocity();
    docking_action_server_->terminate_all(result);
    return;
  }
  {
    std::lock_guard<std::mutex> h_lock(holding_mutex_);
    action_safety_generation_ = motion_safety_.generation();
  }

  if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot")) {
    docking_action_server_->terminate_all();
    return;
  }

  getPreemptedGoalIfRequested(goal, docking_action_server_);
  if (!goal) {
    publishZeroVelocity();
    docking_action_server_->terminate_all(result);
    return;
  }
  Dock * dock{nullptr};
  num_retries_ = 0;
  bool pile_opened = false;

  // Helper lambda for low battery protection check: disabled (docking is meant to recharge low battery)
  auto checkLowBatteryAbort = []() -> bool {
    return false;
  };

  // Helper lambda for total timeout check
  auto checkTotalTimeoutAbort = [this, &result, &pile_opened, &dock, &goal]() -> bool {
    double elapsed = (this->now() - action_start_time_).seconds();
    if (elapsed > total_docking_timeout_) {
      RCLCPP_ERROR(
        get_logger(),
        "Total docking timeout exceeded (%.1fs > %.1fs). Aborting docking. Robot stopped safely.",
        elapsed, total_docking_timeout_);
      if (pile_opened) closePile();
      stashDockData(goal->use_dock_id, dock, false);
      publishZeroVelocity();
      result->error_code = DockRobot::Result::FAILED_TO_CONTROL;
      docking_action_server_->terminate_all(result);
      SetApriltagDetector(false);
      return true;
    }
    return false;
  };

  try {
    requireMotionAllowed();
    // Check low battery right at start
    if (checkLowBatteryAbort()) {
      return;
    }

    // Get dock (instance and plugin information) from request
    if (goal->use_dock_id) {
      RCLCPP_INFO(
        get_logger(),
        "Attempting to dock robot at charger %s.", goal->dock_id.c_str());
      dock = dock_db_->findDock(goal->dock_id);
    } else {
      RCLCPP_INFO(
        get_logger(),
        "Attempting to dock robot at charger at position (%0.2f, %0.2f).",
        goal->dock_pose.pose.position.x, goal->dock_pose.pose.position.y);
      dock = generateGoalDock(goal);
    }

    // Construct initial estimate of where the dock is located in fixed_frame
    auto dock_pose = utils::getDockPoseStamped(dock, rclcpp::Time(0));
    tf2_buffer_->transform(dock_pose, dock_pose, fixed_frame_);

    bool has_navigated_to_staging = false;

    // 1. First, smoothly turn the robot in place to face towards the charging dock
    publishDockingFeedback(DockRobot::Feedback::NAV_TO_STAGING_POSE);
    RCLCPP_INFO(get_logger(), "Executing in-place rotation to face towards dock...");
    rotateFacingDock(dock_pose);

    // Refresh dock_pose from live LiDAR detection if available
    dock->plugin->getRefinedPose(dock_pose);

    // 2. Evaluate robot's position and angular alignment relative to the dock's frontal corridor
    const auto initial_staging_pose = dock->getStagingPose();
    const auto robot_pose = getRobotPoseInFrame(dock_pose.header.frame_id);

    const double dx = robot_pose.pose.position.x - dock_pose.pose.position.x;
    const double dy = robot_pose.pose.position.y - dock_pose.pose.position.y;
    const double dist_to_dock = std::hypot(dx, dy);

    // In fixed_frame, dock orientation vector points INTO the dock.
    // The outward-facing normal axis into the room is dock_yaw + PI
    const double dock_yaw = tf2::getYaw(dock_pose.pose.orientation);
    const double dock_normal_yaw = angles::normalize_angle(dock_yaw + M_PI);

    // Vector from dock to robot
    const double angle_dock_to_robot = std::atan2(dy, dx);
    const double corridor_angle_dev = std::fabs(
      angles::shortest_angular_distance(angle_dock_to_robot, dock_normal_yaw));

    // Heading error of robot relative to facing dock normal (robot should face dock_yaw)
    const double robot_yaw = tf2::getYaw(robot_pose.pose.orientation);
    const double heading_err_to_dock = std::fabs(
      angles::shortest_angular_distance(robot_yaw, dock_yaw));

    const double max_angle_dev_rad = std::max(corridor_angle_dev, heading_err_to_dock);
    const double max_angle_dev_deg = max_angle_dev_rad * 180.0 / M_PI;

    // Calculate lateral distance to dock central axis:
    // dock_yaw points into dock. Lateral offset: y_dock = -dx * sin(dock_yaw) + dy * cos(dock_yaw)
    const double lateral_offset = std::fabs(-dx * std::sin(dock_yaw) + dy * std::cos(dock_yaw));

    RCLCPP_INFO(
      get_logger(),
      "[Pre-Dock Check] Robot at D=%.3fm from dock. Corridor dev=%.2f deg, Heading dev=%.2f deg (Max=%.2f deg, Threshold=%.1f deg), Lateral offset=%.3fm (Threshold=%.2fm / %.0fcm)",
      dist_to_dock, corridor_angle_dev * 180.0 / M_PI, heading_err_to_dock * 180.0 / M_PI, max_angle_dev_deg,
      pre_dock_max_angle_deg_, lateral_offset, pre_dock_max_lateral_offset_, pre_dock_max_lateral_offset_ * 100.0);

    // 门禁阈值：偏角阈值 (默认 10.0°)，横向走廊偏差阈值 (默认 0.10m / 10cm)
    const double angle_threshold_rad = pre_dock_max_angle_deg_ * M_PI / 180.0;
    const bool within_angle = (max_angle_dev_rad <= angle_threshold_rad);
    const bool within_lateral_corridor = (lateral_offset <= pre_dock_max_lateral_offset_);
    const bool within_micro_dock_range = (dist_to_dock >= 0.15 && dist_to_dock <= 1.30);
    const bool deviation_too_large = (!within_angle || !within_lateral_corridor || !within_micro_dock_range);

    if (!goal->navigate_to_staging_pose || !deviation_too_large) {
      RCLCPP_INFO(
        get_logger(),
        "[Pre-Dock Check] 机器人对桩良好 (偏角 %.2f deg <= %.1f deg, 横偏 %.3fm <= %.2fm / %.0fcm, D=%.3fm)，按原逻辑直接执行激光微调！",
        max_angle_dev_deg, pre_dock_max_angle_deg_, lateral_offset, pre_dock_max_lateral_offset_, pre_dock_max_lateral_offset_ * 100.0, dist_to_dock);
      // 如果机器人贴桩过近 (<0.40m)，在保持当前对准朝向下轻微笔直后退以提供 180° 旋转安全半径
      if (dist_to_dock < 0.40) {
        const double gentle_pullback = std::clamp(0.48 - dist_to_dock, 0.10, 0.25);
        RCLCPP_INFO(
          get_logger(),
          "[Pre-Dock Check] 机器人距桩较近 (D=%.3fm < 0.40m)，笔直微退 %.2fm 预留掉头安全半径...",
          dist_to_dock, gentle_pullback);
        backAwayFromDockFacing(gentle_pullback);
        rotateFacingDock(dock_pose);
      }
    } else {
      // 激光检测到偏差过大 (偏角 > 10.0° 或 横差 > 0.10m 或 距离异常)：
      // 首次：先导航至预设点位 (~0.85m 开阔中心线)，而不是后退，然后尝试一次！
      // 后续第 2 次及以后：再执行后退调整
      if (!has_navigated_to_staging) {
        RCLCPP_INFO(
          get_logger(),
          "[Pre-Dock Check] 激光检测到偏差过大 (偏角: %.2f deg %s %.1f deg, 横偏: %.3fm %s %.2fm, 距桩: %.3fm)，首次优先启动全局导航前往预设点位 (0.85m 开阔中心线)...",
          max_angle_dev_deg, (max_angle_dev_deg > pre_dock_max_angle_deg_ ? ">" : "<="), pre_dock_max_angle_deg_,
          lateral_offset, (lateral_offset > pre_dock_max_lateral_offset_ ? ">" : "<="), pre_dock_max_lateral_offset_,
          dist_to_dock);

        std::function<bool()> isPreempted = [this]() {
          return checkAndWarnIfCancelled<DockRobot>(docking_action_server_, "dock_robot") ||
                 checkAndWarnIfPreempted<DockRobot>(docking_action_server_, "dock_robot");
        };

        try {
          navigator_->goToPose(
            initial_staging_pose,
            rclcpp::Duration::from_seconds(goal->max_staging_time),
            isPreempted);
          has_navigated_to_staging = true;
          RCLCPP_INFO(get_logger(), "[Pre-Dock Check] 成功导航至预设点位，重新原地旋转对准充电桩...");
          rotateFacingDock(dock_pose);
        } catch (const opennav_docking_core::FailedToStage & ex) {
          RCLCPP_WARN(get_logger(), "[Pre-Dock Check] 全局导航失败 (%s)，降级为后撤调整...", ex.what());
          const double backup_needed = std::clamp(0.85 - dist_to_dock, 0.35, 0.55);
          backAwayFromDockFacing(backup_needed);
          rotateFacingDock(dock_pose);
        }
      } else {
        // 后续第 2 次及以后：后退调整
        const double backup_needed = std::clamp(0.85 - dist_to_dock, 0.35, 0.55);
        RCLCPP_WARN(
          get_logger(),
          "[Pre-Dock Check] 已尝试过预设点，后续第 2 次及以后执行后退调整: 后撤 %.2fm 拉开视距...",
          backup_needed);
        backAwayFromDockFacing(backup_needed);
        rotateFacingDock(dock_pose);
        RCLCPP_INFO(get_logger(), "[Pre-Dock Check] 后退调整与朝向重对准完成，进入激光微调！");
      }
    }

    if (SetApriltagDetector(true) == false) {
      RCLCPP_ERROR(get_logger(), "Failed enable apriltag detector.");
      stashDockData(goal->use_dock_id, dock, false);
      publishZeroVelocity();
      result->error_code = DockRobot::Result::FAILED_TO_DETECT_DOCK;
      docking_action_server_->terminate_all(result);
      return;
    }

    // Multi-stage Docking Attempt Loop: 1 initial attempt + up to max_retries_ (default 2, total 3)
    const int max_dock_attempts = max_retries_ + 1;
    bool docking_cycle_succeeded = false;

    for (int attempt = 1; attempt <= max_dock_attempts; ++attempt) {
      num_retries_ = attempt - 1;
      RCLCPP_INFO(
        get_logger(),
        "=================== Docking Attempt %d / %d ===================",
        attempt, max_dock_attempts);

      // Check safety limits before each attempt
      if (checkTotalTimeoutAbort() || checkLowBatteryAbort()) {
        return;
      }

      // Step 1: Initial Perception & dynamic target update from pre-dock point (~1.0m)
      doInitialPerception(dock, dock_pose);

      if (checkTotalTimeoutAbort() || checkLowBatteryAbort()) {
        return;
      }

      // Step 2: Adaptive dual-stage forward alignment (1.0m -> 0.38m)
      // Handles up to +-20cm lateral offset: large deviation -> large-angle correction; small deviation -> fine optimization
      bool forward_ok = false;
      try {
        forward_ok = forwdApproachDock(dock, dock_pose);
      } catch (const opennav_docking_core::FailedToControl & e) {
        RCLCPP_WARN(get_logger(), "forwdApproachDock FailedToControl on attempt %d: %s", attempt, e.what());
        forward_ok = false;
      }

      if (!forward_ok) {
        RCLCPP_WARN(
          get_logger(),
          "Forward dock alignment not completed on attempt %d/%d", attempt, max_dock_attempts);

        if (checkTotalTimeoutAbort() || checkLowBatteryAbort()) {
          return;
        }

        if (attempt < max_dock_attempts) {
          if (!has_navigated_to_staging) {
            RCLCPP_INFO(
              get_logger(),
              "[Docking Retry] 前向对准未收敛且未曾导航至预设点，首次触发全局导航前往预设点位 (~0.85m)...");
            std::function<bool()> isPreempted = [this]() {
              return checkAndWarnIfCancelled<DockRobot>(docking_action_server_, "dock_robot") ||
                     checkAndWarnIfPreempted<DockRobot>(docking_action_server_, "dock_robot");
            };
            try {
              navigator_->goToPose(
                initial_staging_pose,
                rclcpp::Duration::from_seconds(goal->max_staging_time),
                isPreempted);
              has_navigated_to_staging = true;
              rotateFacingDock(dock_pose);
            } catch (const opennav_docking_core::FailedToStage & ex) {
              RCLCPP_WARN(get_logger(), "[Docking Retry] 全局导航失败 (%s)，降级为后退调整...", ex.what());
              backAwayFromDockFacing(0.45);
              rotateFacingDock(dock_pose);
            }
          } else {
            RCLCPP_WARN(
              get_logger(),
              "[Docking Retry] 预设点已尝试过，后续第 2 次及以后重试执行后退调整: 后撤 0.45m 并重新对准朝向...");
            backAwayFromDockFacing(0.45);
            rotateFacingDock(dock_pose);
          }
          continue;
        } else {
          // All attempts exhausted
          if (pile_opened) closePile();
          stashDockData(goal->use_dock_id, dock, false);
          publishZeroVelocity();
          docking_action_server_->terminate_all(result);
          SetApriltagDetector(false);
          return;
        }
      }

      if (checkTotalTimeoutAbort() || checkLowBatteryAbort()) {
        return;
      }

      // Step 3: Open external charging pile if configured
      if (enable_pile_control_ && !pile_opened) {
        if (!openPile()) {
          RCLCPP_WARN(get_logger(), "open_pile 失败（未连接CAN桩或响应超时），仍继续尝试对接流程");
        }
        pile_opened = true;
      }

      // Step 4: Perform smooth 180º spin on the spot to face away from dock
      if (rotate_to_dock_) {
        rotateToDock(dock_pose);
      }

      if (checkTotalTimeoutAbort() || checkLowBatteryAbort()) {
        return;
      }

      // Step 5: Gentle backward approach to physical contacts (<3.2 cm/s) with max travel limit
      bool approach_ok = false;
      try {
        approach_ok = approachDock(dock, dock_pose);
      } catch (const opennav_docking_core::DockingException & e) {
        RCLCPP_WARN(get_logger(), "approachDock error: %s", e.what());
        approach_ok = false;
      }

      // Step 6: Wait for verified continuous BMS charging feedback (~1.2s stable)
      bool charge_ok = false;
      if (approach_ok) {
        RCLCPP_INFO(get_logger(), "Contacts reached, waiting for BMS continuous charging feedback...");
        try {
          charge_ok = waitForCharge(dock);
        } catch (const opennav_docking_core::FailedToCharge & e) {
          RCLCPP_WARN(get_logger(), "waitForCharge timeout on attempt %d: %s", attempt, e.what());
          charge_ok = false;
        }
      }

      if (charge_ok) {
        requireMotionAllowed();
        if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
          checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
        {
          stopChargingHolding();
          publishZeroVelocity();
          result->success = false;
          stashDockData(goal->use_dock_id, dock, false);
          if (!goal->use_dock_id) {dock = nullptr;}
          docking_action_server_->terminate_all(result);
          SetApriltagDetector(false);
          return;
        }
        RCLCPP_INFO(get_logger(), "Robot confirmed charging on attempt %d! Docking SUCCEEDED.", attempt);
        result->num_retries = num_retries_;
        if (dock_charging_holding_enable_) {
          startChargingHolding();
        } else {
          publishZeroVelocity();
        }
        stashDockData(goal->use_dock_id, dock, true);
        if (!goal->use_dock_id) {dock = nullptr;}
        result->success = true;
        docking_action_server_->succeeded_current(result);
        SetApriltagDetector(false);
        docking_cycle_succeeded = true;
        return;
      }

      // Step 7: Charging not confirmed - Retry logic:
      if (attempt < max_dock_attempts) {
        RCLCPP_WARN(
          get_logger(),
          "Attempt %d/%d did not achieve verified charging. Checking limits before retry...",
          attempt, max_dock_attempts);

        if (checkTotalTimeoutAbort() || checkLowBatteryAbort()) {
          return;
        }

        // Step 7a: Drive straight forward 0.65m away from charger without rotation
        if (!backOffFromDock(0.65)) {
          RCLCPP_ERROR(get_logger(), "Failed to safely back off from dock contacts during retry");
          break;
        }

        // Step 7b: Rotate 180 degrees in open space to face towards the charger
        rotateFacingDock(dock_pose);

        // Next iteration starts with fresh live LiDAR detection and adaptive alignment
      } else {
        RCLCPP_ERROR(
          get_logger(),
          "All %d docking attempts exhausted without stable charging confirmation. Disengaging safely.",
          max_dock_attempts);
        // Safely drive 0.35m away to not leave robot pushing against dock
        backOffFromDock(0.35);
      }
    }

    if (!docking_cycle_succeeded) {
      if (pile_opened) closePile();
      stashDockData(goal->use_dock_id, dock, false);
      publishZeroVelocity();
      result->error_code = DockRobot::Result::FAILED_TO_CHARGE;
      result->success = false;
      docking_action_server_->terminate_all(result);
      SetApriltagDetector(false);
      RCLCPP_ERROR(
        get_logger(),
        "DOCKING FAILED: All %d attempts exhausted. Robot parked safely. Awaiting manual intervention.",
        max_dock_attempts);
      return;
    }
  } catch (const tf2::TransformException & e) {
    RCLCPP_ERROR(get_logger(), "Transform error: %s", e.what());
    result->error_code = DockRobot::Result::UNKNOWN;
  } catch (opennav_docking_core::DockNotInDB & e) {
    RCLCPP_ERROR(get_logger(), "%s", e.what());
    result->error_code = DockRobot::Result::DOCK_NOT_IN_DB;
  } catch (opennav_docking_core::DockNotValid & e) {
    RCLCPP_ERROR(get_logger(), "%s", e.what());
    result->error_code = DockRobot::Result::DOCK_NOT_VALID;
  } catch (opennav_docking_core::FailedToStage & e) {
    RCLCPP_ERROR(get_logger(), "%s", e.what());
    result->error_code = DockRobot::Result::FAILED_TO_STAGE;
  } catch (opennav_docking_core::FailedToDetectDock & e) {
    RCLCPP_ERROR(get_logger(), "%s", e.what());
    result->error_code = DockRobot::Result::FAILED_TO_DETECT_DOCK;
  } catch (opennav_docking_core::FailedToControl & e) {
    RCLCPP_ERROR(get_logger(), "%s", e.what());
    result->error_code = DockRobot::Result::FAILED_TO_CONTROL;
  } catch (opennav_docking_core::FailedToCharge & e) {
    RCLCPP_ERROR(get_logger(), "%s", e.what());
    result->error_code = DockRobot::Result::FAILED_TO_CHARGE;
  } catch (opennav_docking_core::DockingException & e) {
    RCLCPP_ERROR(get_logger(), "%s", e.what());
    result->error_code = DockRobot::Result::UNKNOWN;
  } catch (std::exception & e) {
    RCLCPP_ERROR(get_logger(), "%s", e.what());
    result->error_code = DockRobot::Result::UNKNOWN;
  }

  // Store dock state for later undocking and delete temp dock, if applicable
  result->success = false;
  stopChargingHolding();
  if (pile_opened) closePile();
  stashDockData(goal->use_dock_id, dock, false);
  result->num_retries = num_retries_;
  publishZeroVelocity();
  docking_action_server_->terminate_current(result);
  SetApriltagDetector(false);
}

void DockingServer::stashDockData(bool use_dock_id, Dock * dock, bool successful)
{
  if (dock && successful) {
    curr_dock_type_ = dock->type;
  }

  if (!use_dock_id && dock) {
    delete dock;
    dock = nullptr;
  }
}

Dock * DockingServer::generateGoalDock(std::shared_ptr<const DockRobot::Goal> goal)
{
  auto dock = new Dock();
  dock->frame = goal->dock_pose.header.frame_id;
  dock->pose = goal->dock_pose.pose;
  dock->type = goal->dock_type;
  dock->plugin = dock_db_->findDockPlugin(dock->type);
  return dock;
}

void DockingServer::doInitialPerception(Dock * dock, geometry_msgs::msg::PoseStamped & dock_pose)
{
  publishDockingFeedback(DockRobot::Feedback::INITIAL_PERCEPTION);
  publishZeroVelocity();
  rclcpp::Rate loop_rate(controller_frequency_);
  auto start = this->now();
  auto timeout = rclcpp::Duration::from_seconds(initial_perception_timeout_);

  RCLCPP_INFO(get_logger(), "Starting closed-loop initial dock search & orientation alignment at pre-dock point");

  geometry_msgs::msg::Twist command;
  bool aligned_facing_dock = false;
  rclcpp::Time aligned_time = this->now();

  while (rclcpp::ok()) {
    if (this->now() - start > timeout) {
      publishZeroVelocity();
      RCLCPP_ERROR(get_logger(), "未检测到充电桩: 超时 (%.1fs) 未能识别到充电桩，终止回充避免盲目直行", initial_perception_timeout_);
      throw opennav_docking_core::FailedToDetectDock("未检测到充电桩");
    }

    // Check if dock is already detected by LiDAR
    if (dock->plugin->getRefinedPose(dock_pose)) {
      publishZeroVelocity();
      // Inspect measured dock pose in base_link frame
      geometry_msgs::msg::PoseStamped dock_in_base = dock_pose;
      dock_in_base.header.stamp = rclcpp::Time(0);
      try {
        tf2_buffer_->transform(dock_in_base, dock_in_base, base_frame_);
        double dy = dock_in_base.pose.position.y;
        double dx = dock_in_base.pose.position.x;
        double dtheta = angles::normalize_angle(tf2::getYaw(dock_in_base.pose.orientation));
        RCLCPP_INFO(
          get_logger(),
          "Initial dock detection SUCCESS: dist=%.3fm, dy=%.3fm (%s), dtheta=%.2f deg",
          dx, dy, (std::fabs(dy) > 0.10 ? "OFFSET >10cm" : "nominal"), dtheta * 180.0 / M_PI);
        if (std::fabs(dy) > 0.10) {
          RCLCPP_WARN(
            get_logger(),
            "充电桩向%s偏移超过10cm (横向偏差 dy=%.3fm)! 触发目标位置动态更新，使用实测桩位重新计算对接目标！",
            (dy > 0 ? "左" : "右"), dy);
        }
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN(get_logger(), "TF error inspecting detected dock in base_link: %s", ex.what());
      }
      return;
    }

    // Dynamic robot pose and dock direction
    const auto robot_pose = getRobotPoseInFrame(dock_pose.header.frame_id);
    const double dock_direction = std::atan2(
      dock_pose.pose.position.y - robot_pose.pose.position.y,
      dock_pose.pose.position.x - robot_pose.pose.position.x);
    const double current_angular_error = angles::shortest_angular_distance(
      tf2::getYaw(robot_pose.pose.orientation), dock_direction);

    // If angular error is more than 0.12 rad (~6.8 deg), rotate smoothly towards dock
    if (std::fabs(current_angular_error) > 0.12) {
      command.linear.x = 0.0;
      // Proportional rotation clamped to gentle 0.22 rad/s to avoid LiDAR point distortion
      command.angular.z = std::clamp(0.8 * current_angular_error, -0.22, 0.22);
      aligned_facing_dock = false;
    } else {
      // Robot is now facing directly towards the dock position
      if (!aligned_facing_dock) {
        aligned_facing_dock = true;
        aligned_time = this->now();
        publishZeroVelocity();
        RCLCPP_INFO(get_logger(), "Faced dock direction (error %.2f deg), holding steady for laser lock",
                    current_angular_error * 180.0 / M_PI);
      }

      double hold_time = (this->now() - aligned_time).seconds();
      if (hold_time < 2.0) {
        // Hold completely still for 2s to let stationary 2D LiDAR obtain crisp point cloud
        command.linear.x = 0.0;
        command.angular.z = 0.0;
      } else {
        // If not locked within 2s, gently oscillate +/- 22 deg around dock direction
        double sweep = 0.15 * std::sin((hold_time - 2.0) * 1.0);
        command.linear.x = 0.0;
        command.angular.z = sweep;
      }
    }

    publishMotionCommand(command);

    if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
      checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
    {
      publishZeroVelocity();
      throw opennav_docking_core::FailedToControl("Action cancelled during initial perception");
    }

    loop_rate.sleep();
  }
  publishZeroVelocity();
}

void DockingServer::rotateToDock(const geometry_msgs::msg::PoseStamped & dock_pose)
{
  const double dt = 1.0 / controller_frequency_;
  auto target_pose = dock_pose;
  target_pose.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(
    tf2::getYaw(target_pose.pose.orientation) + M_PI);

  rclcpp::Rate loop_rate(controller_frequency_);
  auto start = this->now();
  auto timeout = rclcpp::Duration::from_seconds(rotate_to_dock_timeout_);

  while (rclcpp::ok()) {
    auto robot_pose = getRobotPoseInFrame(dock_pose.header.frame_id);
    auto angular_distance_to_heading = angles::shortest_angular_distance(
      tf2::getYaw(robot_pose.pose.orientation), tf2::getYaw(target_pose.pose.orientation));
    if (fabs(angular_distance_to_heading) < rotation_angular_tolerance_) {
      break;
    }

    geometry_msgs::msg::Twist current_vel;
    current_vel.angular.z = odom_sub_->getTwist().theta;

    auto command = controller_->computeRotateToHeadingCommand(
      angular_distance_to_heading, current_vel, dt);

    // Prevent deceleration stall in the mid-spin, but smoothly ramp down near tolerance to prevent overshoot
    const double angle_dist = std::fabs(angular_distance_to_heading);
    if (angle_dist > rotation_angular_tolerance_) {
      double min_spin_speed = 0.08;
      if (angle_dist < 0.12) {
        // Ramp down smoothly from 0.08 rad/s at 0.12 rad (~6.8 deg) to 0.035 rad/s at tolerance (0.05 rad / ~2.86 deg)
        double ratio = (angle_dist - rotation_angular_tolerance_) / (0.12 - rotation_angular_tolerance_);
        min_spin_speed = 0.035 + 0.045 * std::clamp(ratio, 0.0, 1.0);
      }
      if (std::fabs(command.angular.z) < min_spin_speed) {
        command.angular.z = (angular_distance_to_heading > 0.0 ? 1.0 : -1.0) * min_spin_speed;
      }
    }

    publishMotionCommand(command);

    if (this->now() - start > timeout) {
      throw opennav_docking_core::FailedToControl("Timed out rotating to dock");
    }

    if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
      checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
    {
      publishZeroVelocity();
      throw opennav_docking_core::FailedToControl("Action cancelled during rotate to dock");
    }

    loop_rate.sleep();
  }
  publishZeroVelocity();
}

void DockingServer::rotateFacingDock(const geometry_msgs::msg::PoseStamped & dock_pose)
{
  const double dt = 1.0 / controller_frequency_;
  rclcpp::Rate loop_rate(controller_frequency_);
  auto start = this->now();
  auto timeout = rclcpp::Duration::from_seconds(rotate_to_dock_timeout_);

  while (rclcpp::ok()) {
    auto robot_pose = getRobotPoseInFrame(dock_pose.header.frame_id);
    const double dx = dock_pose.pose.position.x - robot_pose.pose.position.x;
    const double dy = dock_pose.pose.position.y - robot_pose.pose.position.y;
    // Calculate angle from current robot position directly towards the dock
    const double target_yaw = std::atan2(dy, dx);

    auto angular_distance_to_heading = angles::shortest_angular_distance(
      tf2::getYaw(robot_pose.pose.orientation), target_yaw);
    if (std::fabs(angular_distance_to_heading) < rotation_angular_tolerance_) {
      break;
    }

    geometry_msgs::msg::Twist current_vel;
    current_vel.angular.z = odom_sub_->getTwist().theta;

    auto command = controller_->computeRotateToHeadingCommand(
      angular_distance_to_heading, current_vel, dt);

    const double angle_dist = std::fabs(angular_distance_to_heading);
    if (angle_dist > rotation_angular_tolerance_) {
      double min_spin_speed = 0.08;
      if (angle_dist < 0.12) {
        // Ramp down smoothly from 0.08 rad/s at 0.12 rad (~6.8 deg) to 0.035 rad/s at tolerance (0.05 rad / ~2.86 deg)
        double ratio = (angle_dist - rotation_angular_tolerance_) / (0.12 - rotation_angular_tolerance_);
        min_spin_speed = 0.035 + 0.045 * std::clamp(ratio, 0.0, 1.0);
      }
      if (std::fabs(command.angular.z) < min_spin_speed) {
        command.angular.z = (angular_distance_to_heading > 0.0 ? 1.0 : -1.0) * min_spin_speed;
      }
    }

    publishMotionCommand(command);

    if (this->now() - start > timeout) {
      RCLCPP_WARN(get_logger(), "Timed out rotating to face dock, continuing with current heading");
      break;
    }

    if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
      checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
    {
      publishZeroVelocity();
      throw opennav_docking_core::FailedToControl("Action cancelled during rotate facing dock");
    }

    loop_rate.sleep();
  }
  publishZeroVelocity();
  rclcpp::sleep_for(std::chrono::milliseconds(100));
}

bool DockingServer::approachDock(Dock * dock, geometry_msgs::msg::PoseStamped & dock_pose)
{
  rclcpp::Rate loop_rate(controller_frequency_);
  auto start = this->now();
  auto timeout = rclcpp::Duration::from_seconds(dock_approach_timeout_);
  rclcpp::Time dock_contact_time(0, 0, this->get_clock()->get_clock_type());
  geometry_msgs::msg::PoseStamped reverse_start_pose = getRobotPoseInFrame(fixed_frame_);

  while (rclcpp::ok()) {
    publishDockingFeedback(DockRobot::Feedback::CONTROLLING);

    // Stop and report success if connected to dock
    if (dock->plugin->isDocked() || dock->plugin->isCharging()) {
      publishZeroVelocity();
      return true;
    }

    // Stop if cancelled/preempted
    if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
      checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
    {
      publishZeroVelocity();
      return false;
    }

    // Check total docking timeout
    if ((this->now() - action_start_time_).seconds() > total_docking_timeout_) {
      publishZeroVelocity();
      RCLCPP_ERROR(get_logger(), "Total docking timeout exceeded in approachDock");
      return false;
    }

    // Maximum contact travel limit (最大接触行程保护)
    geometry_msgs::msg::PoseStamped cur_pose = getRobotPoseInFrame(fixed_frame_);
    double backward_travel = std::hypot(
      cur_pose.pose.position.x - reverse_start_pose.pose.position.x,
      cur_pose.pose.position.y - reverse_start_pose.pose.position.y);
    if (backward_travel > max_contact_travel_) {
      publishZeroVelocity();
      RCLCPP_WARN(
        get_logger(),
        "Exceeded maximum contact travel limit (%.3fm > %.3fm) without electrical contact. Stopping backward approach.",
        backward_travel, max_contact_travel_);
      return false;
    }

    // Update perception only when robot is facing the dock
    if (!rotate_to_dock_) {
      if (!dock->plugin->getRefinedPose(dock_pose)) {
        throw opennav_docking_core::FailedToDetectDock("Failed dock detection");
      }
    }

    // Transform target_pose into base_link frame
    geometry_msgs::msg::PoseStamped target_pose = dock_pose;
    target_pose.header.stamp = rclcpp::Time(0);

    // Compute distance to actual dock pose before projection
    geometry_msgs::msg::PoseStamped raw_dock_in_base = dock_pose;
    raw_dock_in_base.header.stamp = rclcpp::Time(0);
    try {
      tf2_buffer_->transform(raw_dock_in_base, raw_dock_in_base, base_frame_);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "TF error in approachDock: %s", ex.what());
    }
    const double dist_to_dock = std::hypot(raw_dock_in_base.pose.position.x, raw_dock_in_base.pose.position.y);

    // Backward project target pose moderately behind the dock
    const double backward_projection = 0.15;
    const double yaw = tf2::getYaw(target_pose.pose.orientation);
    target_pose.pose.position.x += cos(yaw) * backward_projection;
    target_pose.pose.position.y += sin(yaw) * backward_projection;
    tf2_buffer_->transform(target_pose, target_pose, base_frame_);

    // Make sure that the target pose is pointing at the robot when moving backwards
    if (dock_backwards_) {
      target_pose.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(
        tf2::getYaw(target_pose.pose.orientation) + M_PI);
    }

    // Compute base control command
    geometry_msgs::msg::Twist command;
    if (!controller_->computeVelocityCommand(target_pose.pose, command, true, dock_backwards_)) {
      throw opennav_docking_core::FailedToControl("Failed to get control");
    }

    // 可配置倒车对桩速度策略：
    // 在倒车对接后半程（距离小于 dock_reverse_slowdown_dist_），将线速度平滑过渡至微动爬行，
    // 前半程使用 dock_reverse_speed_fast_ 快速倒退，缩短回充总耗时
    if (dock_backwards_) {
      if (dist_to_dock < dock_reverse_slowdown_dist_) {
        double max_reverse_speed = std::clamp(
          (dock_reverse_speed_slow_ / std::max(dock_reverse_slowdown_dist_, 0.05)) * dist_to_dock,
          0.025, dock_reverse_speed_slow_);
        if (command.linear.x < -max_reverse_speed) {
          command.linear.x = -max_reverse_speed;
        }
        command.angular.z = std::clamp(command.angular.z, -0.06, 0.06);
      } else {
        if (command.linear.x < -dock_reverse_speed_fast_) {
          command.linear.x = -dock_reverse_speed_fast_;
        }
        command.angular.z = std::clamp(command.angular.z, -0.15, 0.15);
      }

      // 接触行程与持续时间限幅：在距离小于 0.06m 持续顶桩超过 4.5s 时主动制动停车，转入充电判定
      if (dist_to_dock < 0.06) {
        if (dock_contact_time.nanoseconds() == 0) {
          dock_contact_time = this->now();
        } else if ((this->now() - dock_contact_time).seconds() > 4.5) {
          RCLCPP_INFO(get_logger(), "Reached physical dock contacts (steady 4.5s contact). Braking to verify charge.");
          publishZeroVelocity();
          return true;
        }
      } else {
        dock_contact_time = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
      }
    }

    publishMotionCommand(command);

    if (this->now() - start > timeout) {
      publishZeroVelocity();
      throw opennav_docking_core::FailedToControl(
              "Timed out approaching dock; dock nor charging detected");
    }

    loop_rate.sleep();
  }
  publishZeroVelocity();
  return false;
}

bool DockingServer::SetApriltagDetector(bool enable) {
  if (!use_camera_detector_) {
    RCLCPP_INFO(get_logger(),
                "Camera detector is disabled (pure LiDAR docking mode), bypassing enable_detection service");
    return true;
  }
  auto node = rclcpp::Node::make_shared("set_apriltag_detector_client");
  auto set_apriltag_detector_client =
      node->create_client<std_srvs::srv::SetBool>(
          "enable_detection");
  auto request =
      std::make_shared<std_srvs::srv::SetBool::Request>();
      request->data = enable;

  if (false == set_apriltag_detector_client->wait_for_service(std::chrono::seconds(5))) {
    RCLCPP_INFO(
        rclcpp::get_logger("set_apriltag_detector_client"),
        "Wait finish_trajectory failed,service not available, return ...");
    return false;
  }
  auto result_future = set_apriltag_detector_client->async_send_request(request);
  if (rclcpp::spin_until_future_complete(node, result_future,
                                          std::chrono::seconds(5)) ==
      rclcpp::FutureReturnCode::SUCCESS) {
    auto result = result_future.get();
    if(result->success == true) {
        RCLCPP_INFO(rclcpp::get_logger("set_apriltag_detector_client"),
                    "message:success");
    } else {
      RCLCPP_INFO(rclcpp::get_logger("set_apriltag_detector_client"),
        "message:false msg:%s", result->message.c_str());
        return false;
    }

  } else {
    RCLCPP_ERROR(rclcpp::get_logger("set_apriltag_detector_client"),
                  "Failed to call service enable_detection");
    return false;
  }
  return true;
}

bool DockingServer::openPile()
{
  if (!enable_pile_control_) {
    RCLCPP_INFO(get_logger(), "External charge pile control disabled, bypassing open_pile");
    return true;
  }
  if (!open_pile_client_->wait_for_service(std::chrono::milliseconds(300))) {
    RCLCPP_WARN(get_logger(), "open_pile service not available, continuing docking");
    return false;
  }

  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto future = open_pile_client_->async_send_request(request);
  auto result = callback_group_executor_->spin_until_future_complete(future, std::chrono::milliseconds(500));
  if (result == rclcpp::FutureReturnCode::SUCCESS) {
    auto response = future.get();
    RCLCPP_INFO(get_logger(), "open_pile success=%s msg=%s",
        response->success ? "true" : "false", response->message.c_str());
    return response->success;
  }
  RCLCPP_WARN(get_logger(), "open_pile 调用超时");
  return false;
}

bool DockingServer::closePile()
{
  if (!enable_pile_control_) {
    return true;
  }
  if (!close_pile_client_->wait_for_service(std::chrono::milliseconds(300))) {
    return false;
  }

  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto future = close_pile_client_->async_send_request(request);
  auto result = callback_group_executor_->spin_until_future_complete(future, std::chrono::milliseconds(500));
  if (result == rclcpp::FutureReturnCode::SUCCESS) {
    auto response = future.get();
    RCLCPP_INFO(get_logger(), "close_pile success=%s msg=%s",
        response->success ? "true" : "false", response->message.c_str());
    return response->success;
  }
  RCLCPP_WARN(get_logger(), "close_pile 调用超时");
  return false;
}
bool DockingServer::forwdApproachDock(Dock * dock, geometry_msgs::msg::PoseStamped & dock_pose)
{
  rclcpp::Rate loop_rate(controller_frequency_);
  auto start = this->now();
  auto timeout = rclcpp::Duration::from_seconds(dock_approach_timeout_);

  RCLCPP_INFO(
    get_logger(),
    "Starting adaptive dual-stage forward dock alignment: align_dist=%.2fm, lat_tol=%.3fm, ang_tol=%.3frad",
    align_distance_, align_lateral_tolerance_, align_angular_tolerance_);

  int stable_aligned_cycles = 0;
  const int required_stable_cycles = 3;  // 3 consecutive cycles (0.3s at 10Hz)
  double last_omega = 0.0;
  int auto_backup_count = 0;
  const int max_auto_backups = 2;
  rclcpp::Time last_detection_time = this->now();

  while (rclcpp::ok()) {
    publishDockingFeedback(DockRobot::Feedback::CONTROLLING);

    // Stop if cancelled/preempted
    if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
      checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
    {
      RCLCPP_INFO(get_logger(), "Forward dock alignment cancelled");
      publishZeroVelocity();
      return false;
    }

    // Check total docking timeout limit
    if ((this->now() - action_start_time_).seconds() > total_docking_timeout_) {
      publishZeroVelocity();
      throw opennav_docking_core::FailedToControl("Total docking timeout exceeded in forwdApproachDock");
    }

    // Refresh live perception from front LiDAR
    if (dock->plugin->getRefinedPose(dock_pose)) {
      last_detection_time = this->now();
    } else {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Dock perception drop in forward alignment, holding last known pose");
      if ((this->now() - last_detection_time).seconds() > 1.0) {
        publishZeroVelocity();
        RCLCPP_ERROR(
          get_logger(),
          "Lost dock perception in forward alignment for >1.0s (stale for %.2fs). Emergency stop.",
          (this->now() - last_detection_time).seconds());
        throw opennav_docking_core::FailedToControl("Lost dock perception in forward alignment for >1.0s");
      }
    }

    // Transform dock_pose to fixed_frame (odom) to evaluate geometry in invariant coordinates
    geometry_msgs::msg::PoseStamped dock_in_fixed = dock_pose;
    try {
      tf2_buffer_->transform(dock_in_fixed, dock_in_fixed, fixed_frame_);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "TF error transforming dock_pose: %s", ex.what());
    }

    geometry_msgs::msg::PoseStamped robot_pose = getRobotPoseInFrame(fixed_frame_);

    // Relative state in dock frame:
    // Origin at dock contact, X_dock points INTO dock, Y_dock points left perpendicular to dock axis
    const double dock_yaw = tf2::getYaw(dock_in_fixed.pose.orientation);
    const double robot_yaw = tf2::getYaw(robot_pose.pose.orientation);

    const double dx_world = robot_pose.pose.position.x - dock_in_fixed.pose.position.x;
    const double dy_world = robot_pose.pose.position.y - dock_in_fixed.pose.position.y;

    const double cos_dock = std::cos(dock_yaw);
    const double sin_dock = std::sin(dock_yaw);

    // x_dock: along dock X axis. Robot is in front, so x_dock < 0.
    const double x_dock = dx_world * cos_dock + dy_world * sin_dock;
    // D: forward distance from robot to dock contact plane (> 0)
    const double D = -x_dock;

    // y_dock: lateral cross-track error to dock symmetry line.
    // > 0 means robot is to the left of dock axis, < 0 means to the right
    const double y_dock = -dx_world * sin_dock + dy_world * cos_dock;

    // e_theta: heading error between robot heading and dock axis (pointing into dock)
    const double e_theta = angles::normalize_angle(robot_yaw - dock_yaw);

    // Remaining longitudinal travel to alignment line
    const double s_remaining = D - align_distance_;

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Forward align status: D=%.3fm, s_rem=%.3fm, e_y=%.3fm (%.1fcm), e_theta=%.2f deg",
      D, s_remaining, y_dock, y_dock * 100.0, e_theta * 180.0 / M_PI);

    // Convergence check:
    const bool lateral_ok = std::fabs(y_dock) <= align_lateral_tolerance_;
    const bool angular_ok = std::fabs(e_theta) <= align_angular_tolerance_;
    const bool dist_reached = (s_remaining <= 0.02);

    if (lateral_ok && angular_ok && dist_reached) {
      stable_aligned_cycles++;
      if (stable_aligned_cycles >= required_stable_cycles) {
        publishZeroVelocity();
        RCLCPP_INFO(
          get_logger(),
          "Forward dock alignment SUCCESS: D=%.3fm, e_y=%.3fm (%.1fcm), e_theta=%.2f deg. Ready for 180 spin.",
          D, y_dock, y_dock * 100.0, e_theta * 180.0 / M_PI);
        rclcpp::sleep_for(std::chrono::milliseconds(100));
        dock->plugin->getRefinedPose(dock_pose);
        return true;
      }
    } else if (dist_reached && angular_ok && std::fabs(y_dock) <= 0.120) {
      // Near-dock fallback: if reached or slightly past target distance line (s_remaining <= 0.02)
      // and parallel to dock (angular_ok <= 4.5 deg):
      // If lateral offset is within physical funnel margin (<= 0.12m / 12cm),
      // allow completing cleanly so the robot can spin 180 and reverse into dock!
      stable_aligned_cycles++;
      if (stable_aligned_cycles >= 2) {
        publishZeroVelocity();
        RCLCPP_INFO(
          get_logger(),
          "Forward dock alignment completed at staging boundary (funnel margin e_y=%.3fm <= 0.12m): D=%.3fm, e_theta=%.2f deg. Ready for 180 spin.",
          y_dock, D, e_theta * 180.0 / M_PI);
        rclcpp::sleep_for(std::chrono::milliseconds(100));
        dock->plugin->getRefinedPose(dock_pose);
        return true;
      }
    } else {
      stable_aligned_cycles = 0;
    }

    // 终点死区检测：到达或轻微超越停靠线 (s_remaining < -0.02m)
    // 若横偏过大 (|y_dock| > 0.12m)，超出物理喇叭口纠偏裕度，杜绝输出零速度死等60秒僵死，立即主动后撤！
    if (s_remaining < -0.02 && std::fabs(y_dock) > 0.120) {
      if (auto_backup_count < max_auto_backups) {
        auto_backup_count++;
        RCLCPP_WARN(
          get_logger(),
          "[forwdApproachDock] 已达停靠线 (s_rem=%.3fm) 且横偏过大 (e_y=%.3fm > 0.12m)，超出导向片物理纠偏范围，立即主动后撤 0.40m 重新切入 (第 %d/%d 次)...",
          s_remaining, y_dock, auto_backup_count, max_auto_backups);
        backAwayFromDockFacing(0.40);
        rotateFacingDock(dock_pose);
        start = this->now();  // 重置对准计时器
        continue;
      } else {
        publishZeroVelocity();
        RCLCPP_WARN(
          get_logger(),
          "[forwdApproachDock] 已达最大近场后撤次数 (%d)，终点横偏 (%.3fm) 超标，退出交由外层重试策略处理",
          max_auto_backups, y_dock);
        return false;
      }
    }

    // 18° 阈值与中心位置校验：
    // 若中心位置偏角 atan2(|y_dock|, D) 或航向偏差 e_theta 超过 18°，且横偏显著超标（|y_dock| > 0.05m），
    // 且距离充电桩过近（D < 0.43m），无法在狭窄近场通过前行完成纠偏（前移将碰撞桩体），才主动后撤拉开距离
    const double center_pos_angle_deg = std::fabs(std::atan2(y_dock, std::max(D, 0.10))) * 180.0 / M_PI;
    const double heading_angle_deg = std::fabs(e_theta) * 180.0 / M_PI;
    const double max_angle_dev = std::max(center_pos_angle_deg, heading_angle_deg);

    if (max_angle_dev > 18.0 && std::fabs(y_dock) > 0.050 && s_remaining < 0.05) {
      if (auto_backup_count < max_auto_backups) {
        auto_backup_count++;
        RCLCPP_WARN(
          get_logger(),
          "[forwdApproachDock] 中心偏角/航向角 (%.2f deg) 且横偏 (%.3fm) 超过安全范围且距桩过近 (D=%.3fm < 0.43m)，主动后撤 0.40m 退出盲区重返对准走廊 (第 %d/%d 次)...",
          max_angle_dev, y_dock, D, auto_backup_count, max_auto_backups);
        backAwayFromDockFacing(0.40);
        rotateFacingDock(dock_pose);
        start = this->now();  // 重置前向对准计时器，避免后撤耗时累加导致超时误判
        continue;
      } else {
        publishZeroVelocity();
        RCLCPP_WARN(
          get_logger(),
          "[forwdApproachDock] 已达最大近场后撤次数 (%d)，前向微调未收敛，退出交由外层重试策略处理",
          max_auto_backups);
        return false;
      }
    }

    geometry_msgs::msg::Twist command;

    if (s_remaining < -0.02) {
      // 距离已达或轻微超越对准线：禁止继续前冲（防止撞桩），但在原地旋转纠正 e_theta 航向偏角！
      command.linear.x = 0.0;
      if (!angular_ok) {
        double rot_speed = std::clamp(-1.2 * e_theta, -0.20, 0.20);
        if (std::fabs(rot_speed) < 0.08) {
          rot_speed = (rot_speed > 0 ? 1.0 : -1.0) * 0.08;
        }
        command.angular.z = rot_speed;
      } else {
        command.angular.z = 0.0;
      }
    } else {
      // Dynamic lookahead distance for cross-track pursuit:
      const double lookahead = std::clamp(0.60 * std::max(s_remaining, 0.10), 0.25, 0.50);

      // Desired intercept heading in dock frame to eliminate lateral offset y_dock
      // If y_dock > 0 (robot on left), psi_desired < 0 (turn right towards dock axis)
      // 开阔区切向角自适应放宽：在远场开阔区（D > 0.60m 且 s_rem > 0.25m）时放宽至 40° (0.70 rad)；
      // 近场（D <= 0.60m 或 s_rem <= 0.25m）严格收紧至 16° (0.28 rad)，杜绝近桩大幅晃动与视野脱落
      const bool in_open_space = (D > 0.60 && s_remaining > 0.25);
      const double max_intercept_upper = in_open_space ? 0.70 : 0.28;
      const double intercept_scale = in_open_space ? 0.75 : 0.40;
      const double max_intercept = std::clamp(0.16 + intercept_scale * s_remaining, 0.10, max_intercept_upper);
      const double psi_desired = std::clamp(-std::atan2(1.2 * y_dock, lookahead), -max_intercept, max_intercept);

      // Heading error: angle between desired intercept heading and current robot heading
      const double psi_err = angles::normalize_angle(psi_desired - e_theta);

      // Dual-stage policy:
      // Stage A (大幅度调整): large lateral error (|y_dock| > 0.04m) or large heading deviation (|psi_err| > 0.14 rad ≈ 8.0 deg)
      // Stage B (小幅度优化): small lateral error and small heading error
      const bool large_deviation = (std::fabs(y_dock) > 0.040) || (std::fabs(psi_err) > 0.14);

      if (large_deviation) {
        // === Stage A: 大幅度调整阶段 ===
        // 1. 远场巡航速度增加且平滑收敛：保证在大视野内能够快速消除大范围位移，越近越平稳收敛
        if (std::fabs(psi_err) > 0.35) {
          // 转向偏角较大时保持自适应转向推进速度（远场 5.5cm/s，近场平缓降至 3.0cm/s）
          command.linear.x = std::clamp(0.08 * s_remaining, 0.030, 0.055);
        } else {
          // 偏向航向已切向对准，远场提速至最高 0.095 m/s (~10 cm/s)，随距离平滑收敛至 0.035 m/s
          double cos_err = std::max(0.0, std::cos(psi_err));
          double v_scale = cos_err * cos_err;
          double v_base = std::clamp(0.16 * s_remaining, 0.035, 0.095);
          command.linear.x = v_base * v_scale;
        }

        // 2. 引入角速度阻尼抑制左右晃动超调；在开阔区角速度上限放宽至 0.28 rad/s 保证快速切向响应
        const double omega_max = in_open_space ? 0.28 : 0.20;
        double cur_omega = odom_sub_->getTwist().theta;
        double target_omega = std::clamp(1.3 * psi_err - 0.25 * cur_omega, -omega_max, omega_max);
        command.angular.z = std::clamp(target_omega, last_omega - 0.040, last_omega + 0.040);
      } else {
        // === Stage B: 小幅度平滑优化阶段 ===
        // 1. 死区滤波：横向 1.2cm 以内、偏角 1.5° 以内滤除传感器毫米级噪声
        double eff_y = 0.0;
        if (std::fabs(y_dock) > 0.012) {
          eff_y = y_dock > 0 ? (y_dock - 0.012) : (y_dock + 0.012);
        }
        double eff_e_theta = 0.0;
        if (std::fabs(e_theta) > 0.025) {
          eff_e_theta = e_theta > 0 ? (e_theta - 0.025) : (e_theta + 0.025);
        }

        // 2. 临近停靠线横向增益平滑衰减：在最后 15cm，横向修正权重平滑归零，确保严格笔直前行
        double lat_gain = std::clamp(s_remaining / 0.15, 0.0, 1.0);
        double fine_steer = lat_gain * std::clamp(-std::atan2(1.2 * eff_y, 0.35), -0.15, 0.15) - 0.70 * eff_e_theta;

        // 3. 稳态巡航线速度：平滑减速至停靠线 (2.5 ~ 5.5 cm/s)
        command.linear.x = std::clamp(0.15 * s_remaining, 0.025, 0.055);

        // 4. 引入角速度阻尼抑制左右晃动，严格限幅 +/- 0.12 rad/s，角加速度限制 0.025
        double cur_omega = odom_sub_->getTwist().theta;
        double target_omega = std::clamp(1.0 * fine_steer - 0.25 * cur_omega, -0.12, 0.12);
        command.angular.z = std::clamp(target_omega, last_omega - 0.025, last_omega + 0.025);
      }
    }

    last_omega = command.angular.z;
    publishMotionCommand(command);

    if (this->now() - start > timeout) {
      publishZeroVelocity();
      RCLCPP_WARN(
        get_logger(),
        "Timed out forward alignment (%.1fs): D=%.3fm, y_dock=%.3fm, e_theta=%.2f deg",
        dock_approach_timeout_, D, y_dock, e_theta * 180.0 / M_PI);
      return false;
    }

    loop_rate.sleep();
  }

  publishZeroVelocity();
  return false;
}

bool DockingServer::waitForCharge(Dock * dock)
{
  requireMotionAllowed();
  if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
    checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
  {
    stopChargingHolding();
    publishZeroVelocity();
    return false;
  }
  if (dock_charging_holding_enable_) {
    startChargingHolding();
  } else {
    publishZeroVelocity();
  }
  rclcpp::WallRate loop_rate(controller_frequency_);
  const auto start = std::chrono::steady_clock::now();
  opennav_docking::ChargeConfirmation confirmation;

  RCLCPP_INFO(get_logger(), "Waiting for confirmed continuous BMS charging feedback (timeout: %.1fs)...", wait_charge_timeout_);

  while (rclcpp::ok()) {
    requireMotionAllowed();
    publishDockingFeedback(DockRobot::Feedback::WAIT_FOR_CHARGE);

    if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
      checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
    {
      stopChargingHolding();
      publishZeroVelocity();
      return false;
    }

    const auto evidence = battery_evidence_.snapshot();
    if (confirmation.observe(dock->plugin->isCharging() && evidence.charging, evidence.generation)) {
      requireMotionAllowed();
      if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
        checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
      {
        stopChargingHolding();
        publishZeroVelocity();
        return false;
      }
      RCLCPP_INFO(get_logger(), "Distinct fresh BMS samples span at least 1.2 seconds");
      return true;
    }

    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() > wait_charge_timeout_) {
      stopChargingHolding();
      publishZeroVelocity();
      RCLCPP_WARN(get_logger(), "Timed out waiting for verified continuous charge after %.1fs", wait_charge_timeout_);
      throw opennav_docking_core::FailedToCharge("Timed out waiting for charge to start");
    }

    loop_rate.sleep();
  }
  stopChargingHolding();
  publishZeroVelocity();
  return false;
}

bool DockingServer::backOffFromDock(double distance)
{
  rclcpp::Rate loop_rate(controller_frequency_);
  geometry_msgs::msg::PoseStamped start_pose = getRobotPoseInFrame(fixed_frame_);
  auto start_time = this->now();
  const double timeout = std::max(8.0, distance / 0.04 + 3.0);

  RCLCPP_INFO(get_logger(), "Safely backing off straight from dock contacts: target distance=%.2fm", distance);

  while (rclcpp::ok()) {
    if (this->now() - start_time > rclcpp::Duration::from_seconds(timeout)) {
      publishZeroVelocity();
      RCLCPP_WARN(get_logger(), "Timed out backing off from dock");
      return false;
    }

    if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
      checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
    {
      publishZeroVelocity();
      return false;
    }

    geometry_msgs::msg::PoseStamped current_pose = getRobotPoseInFrame(fixed_frame_);
    double traveled = std::hypot(
      current_pose.pose.position.x - start_pose.pose.position.x,
      current_pose.pose.position.y - start_pose.pose.position.y);

    if (traveled >= distance) {
      publishZeroVelocity();
      RCLCPP_INFO(get_logger(), "Successfully backed off from dock: traveled=%.3fm", traveled);
      return true;
    }

    // Robot is facing away from dock, positive linear.x moves forward away from contacts
    geometry_msgs::msg::Twist cmd;
    double remaining = distance - traveled;
    cmd.linear.x = std::clamp(0.20 * remaining, 0.035, 0.080);
    cmd.angular.z = 0.0;
    publishMotionCommand(cmd);

    loop_rate.sleep();
  }
  publishZeroVelocity();
  return false;
}

bool DockingServer::backAwayFromDockFacing(double distance)
{
  rclcpp::Rate loop_rate(controller_frequency_);
  geometry_msgs::msg::PoseStamped start_pose = getRobotPoseInFrame(fixed_frame_);
  auto start_time = this->now();
  const double timeout = std::max(8.0, distance / 0.04 + 3.0);

  RCLCPP_INFO(get_logger(), "Backing away from dock while facing it: target distance=%.2fm", distance);

  while (rclcpp::ok()) {
    if (this->now() - start_time > rclcpp::Duration::from_seconds(timeout)) {
      publishZeroVelocity();
      RCLCPP_WARN(get_logger(), "Timed out backing away from dock");
      return false;
    }

    if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
      checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
    {
      publishZeroVelocity();
      return false;
    }

    geometry_msgs::msg::PoseStamped current_pose = getRobotPoseInFrame(fixed_frame_);
    double traveled = std::hypot(
      current_pose.pose.position.x - start_pose.pose.position.x,
      current_pose.pose.position.y - start_pose.pose.position.y);

    if (traveled >= distance) {
      publishZeroVelocity();
      RCLCPP_INFO(get_logger(), "Successfully backed away from dock: traveled=%.3fm", traveled);
      return true;
    }

    // Robot is facing towards dock, negative linear.x moves backwards away from dock
    geometry_msgs::msg::Twist cmd;
    double remaining = distance - traveled;
    cmd.linear.x = -std::clamp(0.20 * remaining, 0.035, 0.080);
    cmd.angular.z = 0.0;
    publishMotionCommand(cmd);

    loop_rate.sleep();
  }
  publishZeroVelocity();
  return false;
}

bool DockingServer::resetApproach(const geometry_msgs::msg::PoseStamped & staging_pose)
{
  rclcpp::Rate loop_rate(controller_frequency_);
  auto start = this->now();
  auto timeout = rclcpp::Duration::from_seconds(dock_approach_timeout_);

  while (rclcpp::ok()) {
    publishDockingFeedback(DockRobot::Feedback::INITIAL_PERCEPTION);

    // Stop if cancelled/preempted
    if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
      checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
    {
      return false;
    }

    // Compute and publish command
    geometry_msgs::msg::Twist command;
    if (getCommandToPose(
        command, staging_pose, undock_linear_tolerance_, undock_angular_tolerance_, false,
        !dock_backwards_))
    {
      return true;
    }

    if (this->now() - start < rclcpp::Duration::from_seconds(1.0)) {
      command.angular.z = 0.0;
    }

    publishMotionCommand(command);

    if (this->now() - start > timeout) {
      throw opennav_docking_core::FailedToControl("Timed out resetting dock approach");
    }

    loop_rate.sleep();
  }
  return false;
}

bool DockingServer::getCommandToPose(
  geometry_msgs::msg::Twist & cmd, const geometry_msgs::msg::PoseStamped & pose,
  double linear_tolerance, double angular_tolerance, bool is_docking, bool backward)
{
  // Reset command to zero velocity
  cmd.linear.x = 0;
  cmd.angular.z = 0;

  // Determine if we have reached pose yet & stop
  geometry_msgs::msg::PoseStamped robot_pose = getRobotPoseInFrame(pose.header.frame_id);
  const double dist = std::hypot(
    robot_pose.pose.position.x - pose.pose.position.x,
    robot_pose.pose.position.y - pose.pose.position.y);
  const double yaw = angles::shortest_angular_distance(
    tf2::getYaw(robot_pose.pose.orientation), tf2::getYaw(pose.pose.orientation));
  if (dist < linear_tolerance && abs(yaw) < angular_tolerance) {
    return true;
  }

  // Transform target_pose into base_link frame
  geometry_msgs::msg::PoseStamped target_pose = pose;
  target_pose.header.stamp = rclcpp::Time(0);
  tf2_buffer_->transform(target_pose, target_pose, base_frame_);

  // Compute velocity command
  if (!controller_->computeVelocityCommand(target_pose.pose, cmd, is_docking, backward)) {
    throw opennav_docking_core::FailedToControl("Failed to get control");
  }

  // Command is valid, but target is not reached
  return false;
}

void DockingServer::undockRobot()
{
  std::lock_guard<std::mutex> lock(*mutex_);
  stopChargingHolding();
  action_start_time_ = this->now();
  rclcpp::WallRate loop_rate(controller_frequency_);

  auto result = std::make_shared<UndockRobot::Result>();
  result->success = false;

  if (!undocking_action_server_ || !undocking_action_server_->is_server_active()) {
    RCLCPP_DEBUG(get_logger(), "Action server unavailable or inactive. Stopping.");
    return;
  }

  auto goal = undocking_action_server_->get_current_goal();
  if (!goal) {
    publishZeroVelocity();
    undocking_action_server_->terminate_all(result);
    return;
  }
  {
    std::lock_guard<std::mutex> h_lock(holding_mutex_);
    action_safety_generation_ = motion_safety_.generation();
  }

  if (checkAndWarnIfCancelled(undocking_action_server_, "undock_robot")) {
    publishZeroVelocity();
    undocking_action_server_->terminate_all(result);
    return;
  }

  getPreemptedGoalIfRequested(goal, undocking_action_server_);
  if (!goal) {
    publishZeroVelocity();
    undocking_action_server_->terminate_all(result);
    return;
  }

  auto cancelled = [this, &result]() {
    requireMotionAllowed();
    if (checkAndWarnIfCancelled(undocking_action_server_, "undock_robot") ||
      checkAndWarnIfPreempted(undocking_action_server_, "undock_robot"))
    {
      publishZeroVelocity();
      undocking_action_server_->terminate_all(result);
      return true;
    }
    return false;
  };

  try {
    if (cancelled()) {return;}
    if (!std::isfinite(goal->max_undocking_time) || goal->max_undocking_time <= 0.0) {
      throw opennav_docking_core::FailedToControl("Invalid max_undocking_time");
    }
    // Get dock plugin information from request or docked state, reset state.
    std::string dock_type = curr_dock_type_;
    if (!goal->dock_type.empty()) {
      dock_type = goal->dock_type;
    }

    ChargingDock::Ptr dock = dock_db_->findDockPlugin(dock_type);
    if (!dock) {
      throw opennav_docking_core::DockNotValid("No dock information to undock from!");
    }
    RCLCPP_INFO(
      get_logger(),
      "Attempting to undock robot from charger of type %s.", dock->getName().c_str());

    // 1. 先关闭充电桩电源 (若启用桩控)
    if (enable_pile_control_) {
      if (!closePile()) {
        throw opennav_docking_core::FailedToControl("Failed to close charge pile before undocking");
      }
    }

    // 2. 禁用充电
    const auto disable_start = std::chrono::steady_clock::now();
    while (rclcpp::ok() && !dock->disableCharging()) {
      if (cancelled()) {return;}
      if (std::chrono::duration<double>(std::chrono::steady_clock::now() - disable_start).count() > 5.0) {
        throw opennav_docking_core::FailedToControl("disableCharging timed out");
      }
      loop_rate.sleep();
    }
    if (!rclcpp::ok()) {
      throw opennav_docking_core::FailedToControl("Shutdown during disableCharging");
    }
    if (cancelled()) {return;}

    // 3. 严格直线纯平稳前进 undock_distance_ (0.20m)，绝不旋转，消灭卡在膨胀层问题
    geometry_msgs::msg::PoseStamped start_pose = getRobotPoseInFrame(fixed_frame_);
    const auto loop_start = std::chrono::steady_clock::now();
    const double timeout = goal->max_undocking_time;

    RCLCPP_INFO(
      get_logger(),
      "Starting straight forward undock: distance=%.2fm, strictly ZERO rotation",
      undock_distance_);

    while (rclcpp::ok()) {
      if (std::chrono::duration<double>(std::chrono::steady_clock::now() - loop_start).count() > timeout) {
        publishZeroVelocity();
        throw opennav_docking_core::FailedToControl("Undocking timed out");
      }

      if (cancelled()) {return;}

      geometry_msgs::msg::PoseStamped current_pose = getRobotPoseInFrame(fixed_frame_);
      double traveled = std::hypot(
        current_pose.pose.position.x - start_pose.pose.position.x,
        current_pose.pose.position.y - start_pose.pose.position.y);

      if (traveled >= undock_distance_) {
        publishZeroVelocity();
        RCLCPP_INFO(
          get_logger(),
          "Robot reached undock distance: traveled=%.3fm (target=%.2fm). Pure straight exit complete, NO rotation.",
          traveled, undock_distance_);

        // 验证停止充电，给 BMS 状态最多 2.0 秒的更新窗口
        const auto stop_wait_start = std::chrono::steady_clock::now();
        bool stopped = dock->hasStoppedCharging();
        while (!stopped && rclcpp::ok() &&
          std::chrono::duration<double>(std::chrono::steady_clock::now() - stop_wait_start).count() < 2.0)
        {
          if (cancelled()) {return;}
          loop_rate.sleep();
          stopped = dock->hasStoppedCharging();
        }
        if (cancelled()) {return;}

        if (!stopped || !rclcpp::ok()) {
          throw opennav_docking_core::FailedToControl("BMS did not verify charging stopped after undocking");
        }
        RCLCPP_INFO(get_logger(), "Robot undocked and verified charging stopped!");

        result->success = true;
        curr_dock_type_.clear();
        publishZeroVelocity();
        undocking_action_server_->succeeded_current(result);
        return;
      }

      // 严格直线前行速度规划：平稳 4~6 cm/s，角速度严格为 0
      geometry_msgs::msg::Twist command;
      double remaining = undock_distance_ - traveled;
      command.linear.x = std::clamp(0.25 * remaining, 0.035, 0.060);
      command.angular.z = 0.0;
      publishMotionCommand(command);

      loop_rate.sleep();
    }
  } catch (const tf2::TransformException & e) {
    RCLCPP_ERROR(get_logger(), "Transform error: %s", e.what());
    result->error_code = DockRobot::Result::UNKNOWN;
  } catch (opennav_docking_core::DockNotValid & e) {
    RCLCPP_ERROR(get_logger(), "%s", e.what());
    result->error_code = DockRobot::Result::DOCK_NOT_VALID;
  } catch (opennav_docking_core::FailedToControl & e) {
    RCLCPP_ERROR(get_logger(), "%s", e.what());
    result->error_code = DockRobot::Result::FAILED_TO_CONTROL;
  } catch (opennav_docking_core::DockingException & e) {
    RCLCPP_ERROR(get_logger(), "%s", e.what());
    result->error_code = DockRobot::Result::UNKNOWN;
  } catch (std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Internal error: %s", e.what());
    result->error_code = DockRobot::Result::UNKNOWN;
  }

  publishZeroVelocity();
  undocking_action_server_->terminate_current(result);
}

geometry_msgs::msg::PoseStamped DockingServer::getRobotPoseInFrame(const std::string & frame)
{
  geometry_msgs::msg::PoseStamped robot_pose;
  robot_pose.header.frame_id = base_frame_;
  robot_pose.header.stamp = rclcpp::Time(0);
  tf2_buffer_->transform(robot_pose, robot_pose, frame);
  return robot_pose;
}

void DockingServer::publishZeroVelocity()
{
  if (vel_publisher_ && vel_publisher_->is_activated()) {
    vel_publisher_->publish(geometry_msgs::msg::Twist());
  }
}

void DockingServer::eStopCallback(const std_msgs::msg::Int32::SharedPtr msg)
{
  std::lock_guard<std::mutex> h_lock(holding_mutex_);
  motion_safety_.event(msg->data);
  if (msg->data != 0) {
    charging_holding_active_ = false;
    publishZeroVelocity();
  }
}

void DockingServer::requireMotionAllowed()
{
  std::lock_guard<std::mutex> h_lock(holding_mutex_);
  if (!motion_safety_.allows(action_safety_generation_)) {
    publishZeroVelocity();
    throw opennav_docking_core::FailedToControl("Emergency stop active, unknown or action interrupted");
  }
}

void DockingServer::publishMotionCommand(const geometry_msgs::msg::Twist & command)
{
  std::lock_guard<std::mutex> h_lock(holding_mutex_);
  if (!motion_safety_.allows(action_safety_generation_) ||
    !std::isfinite(command.linear.x) || !std::isfinite(command.angular.z))
  {
    publishZeroVelocity();
    throw opennav_docking_core::FailedToControl("Emergency stop active, unknown or action interrupted");
  }
  if (vel_publisher_ && vel_publisher_->is_activated()) {
    vel_publisher_->publish(command);
  }
}

void DockingServer::startChargingHolding()
{
  std::lock_guard<std::mutex> h_lock(holding_mutex_);
  if (!dock_charging_holding_enable_) {
    return;
  }
  if (!motion_safety_.allows(action_safety_generation_) || hold_ownership_.blocked()) {
    publishZeroVelocity();
    throw opennav_docking_core::FailedToControl("Cannot start holding after emergency stop");
  }
  charging_holding_active_ = true;
  charging_holding_start_time_ = std::chrono::steady_clock::now();
  RCLCPP_INFO(
    get_logger(),
    "Active dock holding enabled: maintaining continuous contact pressure (vx=%.3f m/s, timeout=%.1fs) to prevent wheel release",
    dock_charging_holding_velocity_, dock_charging_holding_timeout_);
}

void DockingServer::stopChargingHolding()
{
  std::lock_guard<std::mutex> h_lock(holding_mutex_);
  if (charging_holding_active_) {
    charging_holding_active_ = false;
    publishZeroVelocity();
    RCLCPP_INFO(get_logger(), "Active dock holding stopped, published zero velocity");
  }
}

void DockingServer::yieldChargingHolding()
{
  std::lock_guard<std::mutex> h_lock(holding_mutex_);
  if (charging_holding_active_) {
    motion_safety_.revoke();
    charging_holding_active_ = false;
    publishZeroVelocity();
  }
}

void DockingServer::chargingHoldingLoop()
{
  double vx = 0.0;
  {
    std::lock_guard<std::mutex> h_lock(holding_mutex_);

    if (!motion_safety_.allows(action_safety_generation_) || hold_ownership_.blocked()) {
      if (charging_holding_active_) {
        motion_safety_.revoke();  // preserve revocation if timer beats the event callback's yield
        charging_holding_active_ = false;
        publishZeroVelocity();
      }
      return;
    }

    // The whole timer decision - stop/expire/keep pressing and the signed
    // velocity - lives in opennav_docking::hold_policy, so a host test drives
    // this branch (tests/regression/test_dock_outcome_policy.cpp). timeout <= 0.0
    // means "no timeout", never "expired immediately".
    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - charging_holding_start_time_).count();
    const auto tick = opennav_docking::hold_policy::HoldingTick(
      charging_holding_active_, dock_charging_holding_timeout_, elapsed,
      dock_charging_holding_velocity_, dock_backwards_);

    if (!tick.publish_hold) {
      if (tick.publish_zero) {
        RCLCPP_INFO(
          get_logger(),
          "Dock charging holding timeout reached (%.1fs). Stopping holding pressure.",
          dock_charging_holding_timeout_);
        motion_safety_.revoke();
        charging_holding_active_ = false;
        publishZeroVelocity();
      }
      return;
    }
    vx = tick.vx;
    // Serialize the actual publish with stopChargingHolding(): once stop has
    // returned, an older timer tick must not publish a stale nonzero command.
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = vx;
    cmd.angular.z = 0.0;
    if (vel_publisher_ && vel_publisher_->is_activated()) {
      vel_publisher_->publish(cmd);
    }
  }
}

void DockingServer::publishDockingFeedback(uint16_t state)
{
  auto feedback = std::make_shared<DockRobot::Feedback>();
  feedback->state = state;
  feedback->docking_time = this->now() - action_start_time_;
  feedback->num_retries = num_retries_;
  docking_action_server_->publish_feedback(feedback);
}

rcl_interfaces::msg::SetParametersResult
DockingServer::dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  // Actions hold mutex_ while executing. Blocking this default-group callback
  // would also starve e-stop, BMS and ownership subscriptions in that group.
  std::unique_lock<std::mutex> lock(*mutex_, std::try_to_lock);
  if (!lock.owns_lock()) {
    result.successful = false;
    result.reason = "Docking action is active; retry parameter update when idle";
    return result;
  }
  // Validate the whole batch before applying any item, so a rejected update
  // cannot leave a partially changed local parameter cache.
  for (const auto & parameter : parameters) {
    if (parameter.get_type() == ParameterType::PARAMETER_DOUBLE) {
      const auto & name = parameter.get_name();
      const double value = parameter.as_double();
      if (!std::isfinite(value) ||
        ((name == "dock_charging_holding_timeout" || name == "controller_frequency" ||
        name == "undock_distance" || name == "wait_charge_timeout") && value <= 0.0))
      {
        result.successful = false;
        result.reason = "Nonfinite parameter or nonpositive safety timeout/distance/frequency";
        return result;
      }
    }
  }
  for (auto parameter : parameters) {
    const auto & type = parameter.get_type();
    const auto & name = parameter.get_name();

    if (type == ParameterType::PARAMETER_DOUBLE) {
      if (name == "controller_frequency") {
        controller_frequency_ = parameter.as_double();
      } else if (name == "initial_perception_timeout") {
        initial_perception_timeout_ = parameter.as_double();
      } else if (name == "wait_charge_timeout") {
        wait_charge_timeout_ = parameter.as_double();
      } else if (name == "undock_linear_tolerance") {
        undock_linear_tolerance_ = parameter.as_double();
      } else if (name == "undock_angular_tolerance") {
        undock_angular_tolerance_ = parameter.as_double();
      } else if (name == "undock_distance") {
        undock_distance_ = parameter.as_double();
      } else if (name == "total_docking_timeout") {
        total_docking_timeout_ = parameter.as_double();
      } else if (name == "max_contact_travel") {
        max_contact_travel_ = parameter.as_double();
      } else if (name == "rotation_angular_tolerance") {
        rotation_angular_tolerance_ = parameter.as_double();
      } else if (name == "dock_reverse_speed_fast") {
        dock_reverse_speed_fast_ = parameter.as_double();
      } else if (name == "dock_reverse_speed_slow") {
        dock_reverse_speed_slow_ = parameter.as_double();
      } else if (name == "dock_reverse_slowdown_dist") {
        dock_reverse_slowdown_dist_ = parameter.as_double();
      } else if (name == "dock_charging_holding_velocity") {
        std::lock_guard<std::mutex> h_lock(holding_mutex_);
        dock_charging_holding_velocity_ = parameter.as_double();
      } else if (name == "dock_charging_holding_timeout") {
        std::lock_guard<std::mutex> h_lock(holding_mutex_);
        dock_charging_holding_timeout_ = parameter.as_double();
      }
    } else if (type == ParameterType::PARAMETER_BOOL) {
      if (name == "dock_charging_holding_enable") {
        std::lock_guard<std::mutex> h_lock(holding_mutex_);
        dock_charging_holding_enable_ = parameter.as_bool();
        if (!dock_charging_holding_enable_) {
          charging_holding_active_ = false;
          publishZeroVelocity();
        }
      }
    } else if (type == ParameterType::PARAMETER_STRING) {
      if (name == "base_frame") {
        base_frame_ = parameter.as_string();
      } else if (name == "fixed_frame") {
        fixed_frame_ = parameter.as_string();
      }
    } else if (type == ParameterType::PARAMETER_INTEGER) {
      if (name == "max_retries") {
        max_retries_ = parameter.as_int();
      }
    }
  }

  result.successful = true;
  return result;
}

}  // namespace opennav_docking

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(opennav_docking::DockingServer)
