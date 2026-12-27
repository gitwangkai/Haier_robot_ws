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
#include "opennav_docking/near_dock_policy.hpp"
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
  declare_parameter("max_contact_travel", 0.85);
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
  declare_parameter("align_max_intercept_deg", 42.0);
  declare_parameter("align_speed_fast", 0.14);
  declare_parameter("align_speed_slow", 0.04);
  declare_parameter("undock_speed", 0.10);
  declare_parameter("dock_reverse_speed_fast", 0.13);
  declare_parameter("dock_reverse_speed_slow", 0.04);
  declare_parameter("dock_reverse_slowdown_dist", 0.20);
  declare_parameter("dock_charging_holding_enable", true);
  declare_parameter("dock_charging_holding_velocity", -0.015);
  declare_parameter("dock_charging_holding_timeout", 30.0);
  declare_parameter("dock_park_hold_enable", true);
  declare_parameter("motor_mode_service", std::string("set_motor_mode"));
  declare_parameter("estop_topic", std::string("/e_stop"));
  declare_parameter("arbiter_source_topic", std::string("/cmd_vel_arbiter/active_source"));
  declare_parameter("pre_dock_max_angle_deg", 10.0);
  declare_parameter("pre_dock_max_lateral_offset", 0.10);
  declare_parameter("skip_staging_on_live_detection_dist", 2.40);
  declare_parameter("near_dock_escape_trigger_dist", near_dock::kPreRotateMaxD);
  declare_parameter("near_dock_escape_target_dist", near_dock::kPreRotateTargetD);
  declare_parameter("near_dock_no_nav_radius", near_dock::kNearFieldMaxD);
  declare_parameter("near_dock_pullback_target_dist", near_dock::kPullbackTargetD);
  declare_parameter("near_dock_max_lateral_offset", near_dock::kNearCorridorMaxLateral);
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
  get_parameter("estop_topic", estop_topic_);
  get_parameter("arbiter_source_topic", arbiter_source_topic_);
  e_stop_sub_ = this->create_subscription<std_msgs::msg::Int32>(
    estop_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
    std::bind(&DockingServer::eStopCallback, this, _1));
  arbiter_source_sub_ = this->create_subscription<std_msgs::msg::String>(
    arbiter_source_topic_, rclcpp::QoS(10),
    [this](const std_msgs::msg::String::SharedPtr msg) {
      if (!msg->data.empty() && msg->data != "dock" && msg->data != "idle") {
        {
          std::lock_guard<std::mutex> h_lock(holding_mutex_);
          hold_ownership_.remoteEvent();
        }
        yieldChargingHolding();
      }
    });
  get_parameter("dock_backwards", dock_backwards_);
  get_parameter("rotation_angular_tolerance", rotation_angular_tolerance_);
  get_parameter("use_camera_detector", use_camera_detector_);
  get_parameter("enable_pile_control", enable_pile_control_);
  get_parameter("align_distance", align_distance_);
  get_parameter("align_lateral_tolerance", align_lateral_tolerance_);
  get_parameter("align_angular_tolerance", align_angular_tolerance_);
  get_parameter("align_max_intercept_deg", align_max_intercept_deg_);
  get_parameter("align_speed_fast", align_speed_fast_);
  get_parameter("align_speed_slow", align_speed_slow_);
  get_parameter("undock_speed", undock_speed_);
  get_parameter("dock_reverse_speed_fast", dock_reverse_speed_fast_);
  get_parameter("dock_reverse_speed_slow", dock_reverse_speed_slow_);
  get_parameter("dock_reverse_slowdown_dist", dock_reverse_slowdown_dist_);
  get_parameter("dock_charging_holding_enable", dock_charging_holding_enable_);
  get_parameter("dock_charging_holding_velocity", dock_charging_holding_velocity_);
  get_parameter("dock_charging_holding_timeout", dock_charging_holding_timeout_);
  get_parameter("dock_park_hold_enable", dock_park_hold_enable_);
  get_parameter("motor_mode_service", motor_mode_service_);
  if (!std::isfinite(dock_charging_holding_velocity_) ||
    !std::isfinite(dock_charging_holding_timeout_) || dock_charging_holding_timeout_ <= 0.0)
  {
    RCLCPP_ERROR(get_logger(), "Holding velocity must be finite and timeout must be finite and positive");
    return nav2_util::CallbackReturn::FAILURE;
  }
  get_parameter("pre_dock_max_angle_deg", pre_dock_max_angle_deg_);
  get_parameter("pre_dock_max_lateral_offset", pre_dock_max_lateral_offset_);
  get_parameter("skip_staging_on_live_detection_dist", skip_staging_on_live_detection_dist_);

  near_dock::Config loaded_near_dock_cfg;
  get_parameter("near_dock_escape_trigger_dist", loaded_near_dock_cfg.escape_trigger_dist);
  get_parameter("near_dock_escape_target_dist", loaded_near_dock_cfg.escape_target_dist);
  get_parameter("near_dock_no_nav_radius", loaded_near_dock_cfg.no_nav_radius);
  get_parameter("near_dock_pullback_target_dist", loaded_near_dock_cfg.pullback_target_dist);
  get_parameter("near_dock_max_lateral_offset", loaded_near_dock_cfg.max_lateral_offset);
  const char * near_dock_err = nullptr;
  if (near_dock::isValidConfig(loaded_near_dock_cfg, &near_dock_err)) {
    near_dock_cfg_ = loaded_near_dock_cfg;
  } else {
    RCLCPP_WARN(
      get_logger(),
      "Invalid near_dock_* parameters (%s); falling back to safe defaults",
      near_dock_err != nullptr ? near_dock_err : "unknown");
    near_dock_cfg_ = near_dock::Config{};
  }

  RCLCPP_INFO(
    get_logger(),
    "Near-dock escape policy: trigger=%.2fm, target=%.2fm, no_nav_radius=%.2fm, "
    "pullback_target=%.2fm, max_lateral=%.2fm",
    near_dock_cfg_.escape_trigger_dist,
    near_dock_cfg_.escape_target_dist,
    near_dock_cfg_.no_nav_radius,
    near_dock_cfg_.pullback_target_dist,
    near_dock_cfg_.max_lateral_offset);

  RCLCPP_INFO(
    get_logger(),
    "Pre-dock check thresholds: max_angle=%.1f deg, max_lateral=%.3fm (%.1fcm)",
    pre_dock_max_angle_deg_, pre_dock_max_lateral_offset_, pre_dock_max_lateral_offset_ * 100.0);

  RCLCPP_INFO(
    get_logger(),
    "Charging holding settings: enable=%s, velocity=%.3f m/s, timeout=%.1fs, park_hold=%s (service=%s)",
    dock_charging_holding_enable_ ? "true" : "false",
    dock_charging_holding_velocity_, dock_charging_holding_timeout_,
    dock_park_hold_enable_ ? "true" : "false",
    motor_mode_service_.c_str());

  RCLCPP_INFO(get_logger(), "Camera detector enabled: %s", use_camera_detector_ ? "true" : "false");
  RCLCPP_INFO(get_logger(), "Controller frequency set to %.4fHz", controller_frequency_);

  vel_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);
  docking_phase_pub_ = create_publisher<std_msgs::msg::String>("docking_phase_event", 10);
  terminal_mode_pub_ = create_publisher<std_msgs::msg::Bool>("/docking_terminal_mode", 10);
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

  motor_mode_client_ = this->create_client<aid_robot_msgs::srv::SetString>(
      motor_mode_service_);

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
  docking_phase_pub_->on_activate();
  terminal_mode_pub_->on_activate();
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
  publishTerminalMode(false);

  docking_action_server_->deactivate();
  undocking_action_server_->deactivate();
  dock_db_->deactivate();
  navigator_->deactivate();
  vel_publisher_->on_deactivate();
  docking_phase_pub_->on_deactivate();
  terminal_mode_pub_->on_deactivate();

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
  docking_phase_pub_.reset();
  terminal_mode_pub_.reset();
  odom_sub_.reset();
  open_pile_client_.reset();
  close_pile_client_.reset();
  motor_mode_client_.reset();
  callback_group_executor_.reset();
  battery_sub_.reset();
  goal_sub_.reset();
  e_stop_sub_.reset();
  arbiter_source_sub_.reset();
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
    publishZeroVelocity();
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

    // 1. 先检查激光是否已在近场直接锁住双反光条，再按地图/数据库桩位计算粗距离：
    //    - 若实时激光已直接锁住近场反光条 (<= skip_staging_on_live_detection_dist_)，即使全局 map 定位偏差很大也不走 Nav2 预备点，直接进入本地 odom 激光闭环对桩！
    //    - 否则若机器人离桩较远 (>1.35m，例如在大厅远端)，先直接用 Nav2 全局导航开到桩前 0.85m 预备点，绝不在原地干等 30s 激光！
    //    - 若机器人已在桩前 (<=1.35m，例如情况 1 脱桩即充)，原地转向面桩并做短超时 (2.0s) 快速激光锁定。
    const auto initial_staging_pose = dock->getStagingPose();
    {
      const auto init_robot_pose = getRobotPoseInFrame(fixed_frame_);
      const double coarse_dist = std::hypot(
        init_robot_pose.pose.position.x - dock_pose.pose.position.x,
        init_robot_pose.pose.position.y - dock_pose.pose.position.y);

      bool live_dock_visible = false;
      if (skip_staging_on_live_detection_dist_ > 0.0) {
        geometry_msgs::msg::PoseStamped live_probe = dock_pose;
        if (dock->plugin->getRefinedPose(live_probe)) {
          geometry_msgs::msg::PoseStamped live_in_base = live_probe;
          live_in_base.header.stamp = rclcpp::Time(0);
          try {
            tf2_buffer_->transform(live_in_base, live_in_base, base_frame_);
            const double live_dist = std::hypot(
              live_in_base.pose.position.x, live_in_base.pose.position.y);
            if (live_dist <= skip_staging_on_live_detection_dist_) {
              live_dock_visible = true;
              dock_pose = live_probe;
              RCLCPP_INFO(
                get_logger(),
                "[Pre-Dock] 激光已直接锁住近场反光条 (live_dist=%.2fm <= %.2fm, map_coarse=%.2fm)，"
                "跳过依赖 map 的 Nav2 预备点导航，直接进入本地激光闭环对桩！",
                live_dist, skip_staging_on_live_detection_dist_, coarse_dist);
            }
          } catch (const tf2::TransformException & ex) {
            RCLCPP_WARN(get_logger(), "[Pre-Dock] Live dock TF inspect failed: %s", ex.what());
          }
        }
      }

      if (!live_dock_visible && coarse_dist > 1.35 && goal->navigate_to_staging_pose) {
        RCLCPP_INFO(
          get_logger(),
          "[Pre-Dock] 当前距桩较远 (coarse_dist=%.2fm > 1.35m)，优先启动 Nav2 全局导航前往桩前预备点 (~0.85m)...",
          coarse_dist);
        publishDockingFeedback(DockRobot::Feedback::NAV_TO_STAGING_POSE);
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
          RCLCPP_INFO(get_logger(), "[Pre-Dock] 已到达桩前预备点，开始原地转向面桩识别...");
        } catch (const opennav_docking_core::FailedToStage & ex) {
          RCLCPP_WARN(get_logger(), "[Pre-Dock] 全局导航至预备点失败 (%s)，继续尝试本地激光识别...", ex.what());
        }
      }
    }

    if (checkTotalTimeoutAbort() || checkLowBatteryAbort()) {
      return;
    }

    // 近桩防卡膨胀层与防雷达盲区保护：若起始紧贴充电桩 (D < 0.36m, |y| <= 0.35m)
    // - 背对充电桩（例如触片刚微脱桩）：严禁就地 180° 旋转，先直线前移脱离桩体膨胀区再转向识别；
    // - 面向充电桩（例如落入反光条近场盲区）：先直线后撤至安全视距再进行识别与对准。
    if (!has_navigated_to_staging) {
      geometry_msgs::msg::PoseStamped pre_dock_in_fixed = dock_pose;
      pre_dock_in_fixed.header.stamp = rclcpp::Time(0);
      bool pre_tf_ok = true;
      try {
        tf2_buffer_->transform(pre_dock_in_fixed, pre_dock_in_fixed, fixed_frame_);
      } catch (const tf2::TransformException & ex) {
        pre_tf_ok = false;
        RCLCPP_WARN(
          get_logger(),
          "[Pre-Dock Near-Escape] TF error transforming dock_pose: %s", ex.what());
      }

      if (pre_tf_ok) {
        const auto pre_robot_pose = getRobotPoseInFrame(fixed_frame_);
        const auto pre_rel = near_dock::computeDockRelativePose(
          pre_robot_pose.pose.position.x,
          pre_robot_pose.pose.position.y,
          tf2::getYaw(pre_robot_pose.pose.orientation),
          pre_dock_in_fixed.pose.position.x,
          pre_dock_in_fixed.pose.position.y,
          tf2::getYaw(pre_dock_in_fixed.pose.orientation));
        const auto pre_escape = near_dock::planPreRotationEscape(pre_rel, near_dock_cfg_);

        if (pre_escape.action == near_dock::PreRotateAction::DRIVE_FORWARD_AWAY) {
          RCLCPP_INFO(
            get_logger(),
            "[Pre-Dock Near-Escape] 机器人紧贴充电桩且背对桩体 (D=%.3fm, y=%.1fcm, away_err=%.1f deg)，"
            "先严格直线前移 %.2fm 脱离膨胀区后再转向面桩识别...",
            pre_rel.D, pre_rel.y_dock * 100.0, pre_rel.away_err_rad * 180.0 / M_PI,
            pre_escape.distance_m);
          publishDockingFeedback(DockRobot::Feedback::NAV_TO_STAGING_POSE);
          requireMotionAllowed();
          if (!backOffFromDock(pre_escape.distance_m)) {
            if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
              checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
            {
              publishZeroVelocity();
              docking_action_server_->terminate_all(result);
              return;
            }
          }
          if (checkTotalTimeoutAbort() || checkLowBatteryAbort()) {
            return;
          }
        } else if (pre_escape.action == near_dock::PreRotateAction::BACK_AWAY_FACING) {
          RCLCPP_INFO(
            get_logger(),
            "[Pre-Dock Near-Escape] 机器人紧贴充电桩且面向桩体 (D=%.3fm, y=%.1fcm, toward_err=%.1f deg)，"
            "先直线后撤 %.2fm 脱离雷达近场盲区与膨胀区...",
            pre_rel.D, pre_rel.y_dock * 100.0, pre_rel.toward_err_rad * 180.0 / M_PI,
            pre_escape.distance_m);
          publishDockingFeedback(DockRobot::Feedback::NAV_TO_STAGING_POSE);
          requireMotionAllowed();
          if (!backAwayFromDockFacing(pre_escape.distance_m)) {
            if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
              checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
            {
              publishZeroVelocity();
              docking_action_server_->terminate_all(result);
              return;
            }
          }
          if (checkTotalTimeoutAbort() || checkLowBatteryAbort()) {
            return;
          }
        }
      }
    }

    publishDockingFeedback(DockRobot::Feedback::NAV_TO_STAGING_POSE);
    RCLCPP_INFO(get_logger(), "Executing in-place rotation to face towards dock for LiDAR recognition...");
    rotateFacingDock(dock_pose);

    // 短超时 (2.0s) 快速锁定实时激光桩位，并在锁住后静止多采 6 帧 (~0.6s) 洗掉旋转过程中的滤波滞后残留！
    bool quick_lidar_locked = false;
    {
      publishZeroVelocity();
      rclcpp::sleep_for(std::chrono::milliseconds(150));
      rclcpp::Rate wait_rate(10.0);
      auto wait_start = this->now();
      int settled_frames = 0;
      while (rclcpp::ok() && (this->now() - wait_start).seconds() < 2.5) {
        if (dock->plugin->getRefinedPose(dock_pose)) {
          quick_lidar_locked = true;
          settled_frames++;
          if (settled_frames >= 6) {
            break;
          }
        }
        if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
          checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
        {
          publishZeroVelocity();
          docking_action_server_->terminate_all(result);
          return;
        }
        wait_rate.sleep();
      }
      if (!quick_lidar_locked) {
        RCLCPP_WARN(get_logger(), "[Pre-Dock Check] 原地 2.5s 内未扫到双反光板（可能处于侧盲区或距离过远），转入位置调整/全局导航至正前方预备点...");
      } else {
        RCLCPP_INFO(get_logger(), "[Pre-Dock Check] 静止激光稳定采样完成 (%d 帧)，获取纯净充电桩位姿", settled_frames);
        publishDockingPhaseEvent("pre_dock_settled");
      }
    }

    if (checkTotalTimeoutAbort() || checkLowBatteryAbort()) {
      return;
    }

    // 2. Evaluate robot's position and angular alignment relative to the dock's frontal corridor

    // Transform dock_pose to fixed_frame (odom) to evaluate geometry in invariant coordinates
    geometry_msgs::msg::PoseStamped dock_in_fixed = dock_pose;
    dock_in_fixed.header.stamp = rclcpp::Time(0);
    bool dock_tf_ok = quick_lidar_locked;
    try {
      tf2_buffer_->transform(dock_in_fixed, dock_in_fixed, fixed_frame_);
    } catch (const tf2::TransformException & ex) {
      dock_tf_ok = false;
      RCLCPP_WARN(get_logger(), "TF error transforming dock_pose for pre-dock check: %s", ex.what());
    }

    const auto robot_pose = getRobotPoseInFrame(fixed_frame_);

    const double dock_yaw = tf2::getYaw(dock_in_fixed.pose.orientation);
    const double robot_yaw = tf2::getYaw(robot_pose.pose.orientation);

    const double dx_world = robot_pose.pose.position.x - dock_in_fixed.pose.position.x;
    const double dy_world = robot_pose.pose.position.y - dock_in_fixed.pose.position.y;

    const double cos_dock = std::cos(dock_yaw);
    const double sin_dock = std::sin(dock_yaw);

    // x_dock: along dock X axis (pointing into dock). Robot in front -> x_dock < 0.
    const double x_dock = dx_world * cos_dock + dy_world * sin_dock;
    const double D = -x_dock;  // distance to dock contact plane

    // y_dock: lateral cross-track error to dock symmetry line
    const double y_dock = -dx_world * sin_dock + dy_world * cos_dock;

    // e_theta: heading error between robot heading and dock axis (pointing into dock)
    const double e_theta = angles::normalize_angle(robot_yaw - dock_yaw);
    const double heading_err_deg = std::fabs(e_theta) * 180.0 / M_PI;
    const double lateral_err_m = std::fabs(y_dock);

    RCLCPP_INFO(
      get_logger(),
      "[Pre-Dock Check] 转向识别完成：D=%.3fm, 横偏 y_dock=%.3fm (%.1fcm), 航向角偏 e_theta=%.2f deg (tf_ok=%s)",
      D, y_dock, y_dock * 100.0, heading_err_deg, dock_tf_ok ? "true" : "false");

    // Direct docking criteria (情况1：脱桩后在可接受范围内直接 180° 原地转回对桩倒车入库，不调整位置，不向外移动):
    // 1. 横偏在可接受范围内: |y_dock| <= 0.08m (8cm，充电桩喇叭口导向裕度为 ±12cm)
    // 2. 面向桩识别偏角在合理正面视场内: |e_theta| <= 15.0 deg (注意 rotateToDock 会原地 180° 严格对正桩法线清零偏角)
    // 3. 距离在安全原地旋转与倒车范围内: D 处于 [0.36m, 0.70m] (避开 <0.36m 贴桩旋转刮碰区，保留脱桩后 0.635m 直连快通道)
    const double direct_dock_lat_tol = std::max(align_lateral_tolerance_, 0.080);
    const double direct_dock_ang_tol_deg = 15.0;

    const bool direct_dock_lateral_ok = (lateral_err_m <= direct_dock_lat_tol);
    const bool direct_dock_angular_ok = (heading_err_deg <= direct_dock_ang_tol_deg);
    const bool direct_dock_dist_ok =
      (D >= near_dock::kDirectDockMinD && D <= near_dock::kDirectDockMaxD);

    const bool can_direct_dock =
      (dock_tf_ok && direct_dock_lateral_ok && direct_dock_angular_ok && direct_dock_dist_ok);

    if (can_direct_dock) {
      RCLCPP_INFO(
        get_logger(),
        "[Direct Dock] 转向识别误差在可接受范围内 (D=%.3fm, e_y=%.3fm (%.1fcm) <= %.1fcm, e_theta=%.2f deg <= %.1f deg)！无需调整机器人当前位置，不要再移动出去，直接 180° 原地转回去倒车对桩！",
        D, y_dock, y_dock * 100.0, direct_dock_lat_tol * 100.0, heading_err_deg, direct_dock_ang_tol_deg);

      requireMotionAllowed();
      if (enable_pile_control_ && !pile_opened) {
        if (!openPile()) {
          RCLCPP_WARN(get_logger(), "open_pile 失败，仍继续回充");
        }
        pile_opened = true;
      }

      // Step: 180° 原地自转，严格背对充电桩法线
      if (rotate_to_dock_) {
        rotateToDock(dock_pose);
      }

      if (checkTotalTimeoutAbort() || checkLowBatteryAbort()) {
        return;
      }
      if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
        checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
      {
        if (pile_opened) closePile();
        publishZeroVelocity();
        docking_action_server_->terminate_all(result);
        return;
      }

      // 临时覆盖倒车行程上限以覆盖当前直连距离，结束后必须恢复原值避免污染成员变量
      const double saved_max_contact_travel = max_contact_travel_;
      max_contact_travel_ = std::max(saved_max_contact_travel, D + 0.35);

      bool approach_ok = false;
      try {
        approach_ok = approachDock(dock, dock_pose);
      } catch (const opennav_docking_core::DockingException & e) {
        RCLCPP_WARN(get_logger(), "[Direct Dock] approachDock 异常: %s", e.what());
        approach_ok = false;
      }
      max_contact_travel_ = saved_max_contact_travel;

      if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
        checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
      {
        if (pile_opened) closePile();
        publishZeroVelocity();
        docking_action_server_->terminate_all(result);
        return;
      }

      bool charge_ok = false;
      if (approach_ok) {
        RCLCPP_INFO(get_logger(), "[Direct Dock] 接触到达，等待 BMS 充电确认...");
        try {
          charge_ok = waitForCharge(dock);
        } catch (const opennav_docking_core::FailedToCharge & e) {
          RCLCPP_WARN(get_logger(), "[Direct Dock] waitForCharge 超时: %s", e.what());
          charge_ok = false;
        }
      }

      if (charge_ok) {
        RCLCPP_INFO(get_logger(), "Robot confirmed charging via Direct Dock! Docking SUCCEEDED.");
        result->success = true;
        result->num_retries = 0;
        stashDockData(goal->use_dock_id, dock, true);
        if (dock_charging_holding_enable_) {
          startChargingHolding();
        } else {
          publishZeroVelocity();
        }
        docking_action_server_->succeeded_current(result);
        SetApriltagDetector(false);
        return;
      }

      if (checkTotalTimeoutAbort() || checkLowBatteryAbort()) {
        return;
      }
      if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
        checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
      {
        if (pile_opened) closePile();
        publishZeroVelocity();
        docking_action_server_->terminate_all(result);
        return;
      }

      RCLCPP_WARN(
        get_logger(),
        "[Direct Dock] 直接倒车未成功确认充电，主动后撤拉开视距转入重试与位置调整流程...");
      backOffFromDock(0.55);
      rotateFacingDock(dock_pose);
    } else {
      RCLCPP_INFO(
        get_logger(),
        "[Position Adjust] 转向识别检测到位姿相差较大 (D=%.3fm, e_y=%.3fm (%.1fcm), e_theta=%.2f deg)，先调整机器人位置...",
        D, y_dock, y_dock * 100.0, heading_err_deg);

      const auto adjust_plan = near_dock::planPositionAdjust(
        D, lateral_err_m, dock_tf_ok, has_navigated_to_staging,
        goal->navigate_to_staging_pose, near_dock_cfg_);

      if (adjust_plan.action == near_dock::PositionAdjustAction::BACK_AWAY_NEAR_DOCK) {
        // 无论 dock_tf_ok 真假，处于近桩膨胀区 (< near_dock_no_nav_radius) 内严禁调用 Nav2 原地掉头，
        // 改为保持面桩朝向直线后撤至安全视距后重新面向充电桩识别！
        RCLCPP_INFO(
          get_logger(),
          "[Position Adjust] 机器人处于近桩膨胀区 (D=%.3fm < %.2fm, e_y=%.3fm, tf_ok=%s)，"
          "跳过 Nav2 预备点导航，面桩直线后撤 %.2fm 拉开安全视距...",
          D, near_dock_cfg_.no_nav_radius, y_dock, dock_tf_ok ? "true" : "false",
          adjust_plan.pullback_m);
        if (!backAwayFromDockFacing(adjust_plan.pullback_m)) {
          if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
            checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
          {
            publishZeroVelocity();
            docking_action_server_->terminate_all(result);
            return;
          }
        }
        if (checkTotalTimeoutAbort() || checkLowBatteryAbort()) {
          return;
        }
        rotateFacingDock(dock_pose);
      } else if (
        adjust_plan.action == near_dock::PositionAdjustAction::NAV_TO_STAGING ||
        adjust_plan.action == near_dock::PositionAdjustAction::BACK_AWAY_THEN_NAV_TO_STAGING)
      {
        if (adjust_plan.action == near_dock::PositionAdjustAction::BACK_AWAY_THEN_NAV_TO_STAGING) {
          RCLCPP_INFO(
            get_logger(),
            "[Position Adjust] 机器人贴近墙/桩膨胀区且横偏较大 (D=%.3fm, e_y=%.3fm)，"
            "先面桩直线后撤 %.2fm 脱离膨胀区，再启动全局导航前往预设点位 (~0.85m)...",
            D, y_dock, adjust_plan.pullback_m);
          if (!backAwayFromDockFacing(adjust_plan.pullback_m)) {
            if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
              checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
            {
              publishZeroVelocity();
              docking_action_server_->terminate_all(result);
              return;
            }
          }
          if (checkTotalTimeoutAbort() || checkLowBatteryAbort()) {
            return;
          }
        } else {
          RCLCPP_INFO(
            get_logger(),
            "[Position Adjust] 距离或横偏过大 (D=%.3fm, e_y=%.3fm)，启动全局导航前往预设点位 (~0.85m)...",
            D, y_dock);
        }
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
          RCLCPP_WARN(get_logger(), "[Position Adjust] 全局导航失败 (%s)，降级为后撤调整...", ex.what());
          const double backup_needed = std::clamp(0.85 - std::max(D, 0.0), 0.35, 0.55);
          backAwayFromDockFacing(backup_needed);
          rotateFacingDock(dock_pose);
        }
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
          bool retry_pose_valid = true;
          double retry_D = 0.0;
          double retry_lateral = 0.0;
          try {
            geometry_msgs::msg::PoseStamped retry_dock_in_fixed = dock_pose;
            retry_dock_in_fixed.header.stamp = rclcpp::Time(0);
            tf2_buffer_->transform(retry_dock_in_fixed, retry_dock_in_fixed, fixed_frame_);
            const auto retry_robot_pose = getRobotPoseInFrame(fixed_frame_);
            const auto retry_rel = near_dock::computeDockRelativePose(
              retry_robot_pose.pose.position.x,
              retry_robot_pose.pose.position.y,
              tf2::getYaw(retry_robot_pose.pose.orientation),
              retry_dock_in_fixed.pose.position.x,
              retry_dock_in_fixed.pose.position.y,
              tf2::getYaw(retry_dock_in_fixed.pose.orientation));
            retry_D = retry_rel.D;
            retry_lateral = std::fabs(retry_rel.y_dock);
          } catch (const tf2::TransformException & ex) {
            retry_pose_valid = false;
            RCLCPP_WARN(get_logger(), "[Docking Retry] TF error evaluating retry pose: %s", ex.what());
          }

          const auto retry_plan = near_dock::planRetryRecovery(
            retry_pose_valid, retry_D, retry_lateral,
            has_navigated_to_staging, goal->navigate_to_staging_pose, near_dock_cfg_);

          if (retry_plan.action == near_dock::RetryRecoveryAction::NAV_TO_STAGING) {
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
              "[Docking Retry] %s (D=%.3fm, |e_y|=%.3fm)，执行面桩直线后撤 %.2fm 并重新对准朝向...",
              (retry_pose_valid && retry_D < near_dock_cfg_.no_nav_radius)
                ? "当前处于近桩膨胀区，跳过 Nav2 预备点导航避免原地旋转卡死"
                : "预设点已尝试过或未启用，执行后退调整",
              retry_D, retry_lateral, retry_plan.pullback_m);
            if (!backAwayFromDockFacing(retry_plan.pullback_m)) {
              if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
                checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
              {
                if (pile_opened) closePile();
                publishZeroVelocity();
                docking_action_server_->terminate_all(result);
                return;
              }
            }
            if (checkTotalTimeoutAbort() || checkLowBatteryAbort()) {
              return;
            }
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
      publishDockingPhaseEvent("initial_perception_locked");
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
  double last_omega = 0.0;
  // 收紧 180° 背对充电桩最终对准容差至 <= 0.025 rad (~1.4 deg)，防止转完本身偏 3° 导致倒车压偏
  const double fine_rot_tol = std::min(rotation_angular_tolerance_, 0.025);

  while (rclcpp::ok()) {
    auto robot_pose = getRobotPoseInFrame(dock_pose.header.frame_id);
    auto angular_distance_to_heading = angles::shortest_angular_distance(
      tf2::getYaw(robot_pose.pose.orientation), tf2::getYaw(target_pose.pose.orientation));
    if (fabs(angular_distance_to_heading) < fine_rot_tol) {
      break;
    }

    geometry_msgs::msg::Twist current_vel;
    current_vel.angular.z = odom_sub_->getTwist().theta;

    auto command = controller_->computeRotateToHeadingCommand(
      angular_distance_to_heading, current_vel, dt);

    // 平滑减速与防急刹抖动：近目标 (<0.30 rad) 按比例平滑降速，配合角加速度斜坡限幅消除停转晃动与过冲
    const double angle_dist = std::fabs(angular_distance_to_heading);
    const double sign = angular_distance_to_heading > 0.0 ? 1.0 : -1.0;
    if (angle_dist < 0.30) {
      const double smooth_cap = std::clamp(0.85 * angle_dist, 0.032, 0.25);
      if (std::fabs(command.angular.z) > smooth_cap) {
        command.angular.z = sign * smooth_cap;
      }
    }
    if (angle_dist > fine_rot_tol) {
      double min_spin_speed = 0.06;
      if (angle_dist < 0.14) {
        double ratio = (angle_dist - fine_rot_tol) / (0.14 - fine_rot_tol);
        min_spin_speed = 0.030 + 0.030 * std::clamp(ratio, 0.0, 1.0);
      }
      if (std::fabs(command.angular.z) < min_spin_speed) {
        command.angular.z = sign * min_spin_speed;
      }
    }
    command.angular.z = std::clamp(command.angular.z, last_omega - 0.06, last_omega + 0.06);
    last_omega = command.angular.z;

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
  double last_omega = 0.0;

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
    const double sign = angular_distance_to_heading > 0.0 ? 1.0 : -1.0;
    if (angle_dist < 0.30) {
      const double smooth_cap = std::clamp(0.85 * angle_dist, 0.040, 0.25);
      if (std::fabs(command.angular.z) > smooth_cap) {
        command.angular.z = sign * smooth_cap;
      }
    }
    if (angle_dist > rotation_angular_tolerance_) {
      double min_spin_speed = 0.06;
      if (angle_dist < 0.14) {
        double ratio = (angle_dist - rotation_angular_tolerance_) / (0.14 - rotation_angular_tolerance_);
        min_spin_speed = 0.035 + 0.025 * std::clamp(ratio, 0.0, 1.0);
      }
      if (std::fabs(command.angular.z) < min_spin_speed) {
        command.angular.z = sign * min_spin_speed;
      }
    }
    command.angular.z = std::clamp(command.angular.z, last_omega - 0.06, last_omega + 0.06);
    last_omega = command.angular.z;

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
  rclcpp::Time last_tf_ok_time = this->now();
  rclcpp::Time dock_contact_time(0, 0, this->get_clock()->get_clock_type());
  geometry_msgs::msg::PoseStamped reverse_start_pose = getRobotPoseInFrame(fixed_frame_);
  double last_vx = 0.0;
  double last_omega = 0.0;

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
    double dist_to_dock = 0.0;
    try {
      tf2_buffer_->transform(raw_dock_in_base, raw_dock_in_base, base_frame_);
      dist_to_dock = std::hypot(raw_dock_in_base.pose.position.x, raw_dock_in_base.pose.position.y);

      // Backward project target pose moderately behind the dock
      const double backward_projection = 0.15;
      const double yaw = tf2::getYaw(target_pose.pose.orientation);
      target_pose.pose.position.x += cos(yaw) * backward_projection;
      target_pose.pose.position.y += sin(yaw) * backward_projection;
      tf2_buffer_->transform(target_pose, target_pose, base_frame_);
      last_tf_ok_time = this->now();
    } catch (const tf2::TransformException & ex) {
      const double tf_fail_sec = (this->now() - last_tf_ok_time).seconds();
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "TF error in approachDock (failed %.2fs): %s", tf_fail_sec, ex.what());
      publishZeroVelocity();
      if (tf_fail_sec > 1.0) {
        throw opennav_docking_core::FailedToControl("Lost TF in approachDock for >1.0s");
      }
      loop_rate.sleep();
      continue;
    }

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

    // 可配置倒车对桩速度策略（防甩尾笔直入库 + 连续平滑插值 + 线/角加速度斜坡限幅）：
    // 特别保护：最后 0.15m 压桩段严格锁定 angular.z = 0 笔直顶入，中段严格收紧角速度 <= 0.06 rad/s 防止 SmoothControlLaw 短距扭屁股偏离电极！
    if (dock_backwards_) {
      const double slowdown_dist = std::max(dock_reverse_slowdown_dist_, 0.05);
      const double blend = std::clamp((dist_to_dock - slowdown_dist) / 0.15, 0.0, 1.0);
      const double slow_speed = std::clamp(
        (dock_reverse_speed_slow_ / slowdown_dist) * dist_to_dock,
        0.025, dock_reverse_speed_slow_);
      const double max_reverse_speed = slow_speed + blend * (dock_reverse_speed_fast_ - slow_speed);

      double max_reverse_omega = 0.0;
      if (dist_to_dock > 0.15) {
        max_reverse_omega = 0.025 + blend * (0.06 - 0.025);
      } else {
        // 最后 15cm 压桩触点段：严格禁止转向甩尾，笔直压紧充电电极
        max_reverse_omega = 0.0;
      }

      if (command.linear.x < -max_reverse_speed) {
        command.linear.x = -max_reverse_speed;
      }
      command.angular.z = std::clamp(command.angular.z, -max_reverse_omega, max_reverse_omega);

      // 线速度与角速度斜坡平滑，防止底盘顿挫抖动
      command.linear.x = std::clamp(command.linear.x, last_vx - 0.015, last_vx + 0.015);
      command.angular.z = std::clamp(command.angular.z, last_omega - 0.020, last_omega + 0.020);
      last_vx = command.linear.x;
      last_omega = command.angular.z;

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

    publishTerminalMode(true);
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
  double last_vx = 0.0;
  double last_omega = 0.0;
  bool in_large_deviation_stage = false;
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
    dock_in_fixed.header.stamp = rclcpp::Time(0);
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
    // 若横偏过大 (|y_dock| > 0.12m)，超出物理喇叭口纠偏裕度，使用纠偏式后撤同时将横偏拉回中心线！
    if (s_remaining < -0.02 && std::fabs(y_dock) > 0.120) {
      if (auto_backup_count < max_auto_backups) {
        auto_backup_count++;
        RCLCPP_WARN(
          get_logger(),
          "[forwdApproachDock] 已达停靠线 (s_rem=%.3fm) 且横偏过大 (e_y=%.3fm > 0.12m)，执行纠偏式后撤 0.42m 同步拉回中心线 (第 %d/%d 次)...",
          s_remaining, y_dock, auto_backup_count, max_auto_backups);
        smartBackAwayToCenter(dock_pose, 0.42);
        rotateFacingDock(dock_pose);
        last_vx = 0.0;
        last_omega = 0.0;
        start = this->now();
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

    // 航向与横偏严重超标校验：
    // 只有当航向角确实偏斜 (|e_theta| > 22.0 deg) 且横偏超过 10cm，并在临近终点 (s_remaining < 0.04) 无法前向修正时才执行纠偏式后撤
    const double heading_angle_deg = std::fabs(e_theta) * 180.0 / M_PI;

    if (heading_angle_deg > 22.0 && std::fabs(y_dock) > 0.100 && s_remaining < 0.04) {
      if (auto_backup_count < max_auto_backups) {
        auto_backup_count++;
        RCLCPP_WARN(
          get_logger(),
          "[forwdApproachDock] 近线偏角 (%.2f deg > 22 deg) 且横偏 (%.3fm > 0.10m)，执行纠偏式后撤 0.42m 同步拉回中心线 (第 %d/%d 次)...",
          heading_angle_deg, y_dock, auto_backup_count, max_auto_backups);
        smartBackAwayToCenter(dock_pose, 0.42);
        rotateFacingDock(dock_pose);
        last_vx = 0.0;
        last_omega = 0.0;
        start = this->now();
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
    double target_vx = 0.0;
    double target_omega = 0.0;
    double max_omega_step = 0.035;

    if (s_remaining < -0.02 || (s_remaining <= 0.02 && lateral_ok && !angular_ok)) {
      // 距离已达停靠线（或横偏已合格仅剩偏角未摆正）：停止前冲，在原地柔和旋转把车头摆正到 0°！
      target_vx = 0.0;
      if (!angular_ok) {
        double cur_omega = odom_sub_->getTwist().theta;
        double rot_speed = std::clamp(-1.1 * e_theta - 0.20 * cur_omega, -0.22, 0.22);
        if (std::fabs(rot_speed) < 0.040) {
          rot_speed = (e_theta < 0 ? 1.0 : -1.0) * 0.040;
        }
        target_omega = rot_speed;
      } else {
        target_omega = 0.0;
      }
      max_omega_step = 0.035;
    } else {
      // === 直瞄桩中心线目标点 (D_target = align_distance_, y = 0) ===
      // 核心理念：直接计算当前机器人中心指向桩中心线目标点 (align_distance_, 0) 的真实几何切入角，
      // 不再人为按 s_remaining 掐死切入角，确保横偏 15~30cm 也能在单次前进中直接压回 y = 0！
      const double max_intercept_rad = std::clamp(align_max_intercept_deg_, 15.0, 55.0) * M_PI / 180.0;
      const double eff_s = std::max(s_remaining, 0.08);

      double psi_desired = 0.0;
      if (std::fabs(y_dock) > 0.025) {
        // 横偏 > 2.5cm：全力直瞄中心线目标点 (align_distance_, 0)
        const double raw_aim = -std::atan2(y_dock, eff_s);
        psi_desired = std::clamp(raw_aim, -max_intercept_rad, max_intercept_rad);
      } else {
        // 横偏已压进 2.5cm 以内：平滑归零切入角，引导车身笔直对正桩法线
        const double gentle_aim = -std::atan2(y_dock, std::max(eff_s, 0.25));
        psi_desired = std::clamp(gentle_aim, -0.12, 0.12);
      }

      // Heading error: angle between desired center-aiming heading and current robot heading
      const double psi_err = angles::normalize_angle(psi_desired - e_theta);

      // 施密特触发滞回（Hysteresis）：防止 Stage A/B 在边界高频横跳引起抖动
      if (!in_large_deviation_stage) {
        if (std::fabs(y_dock) > 0.045 || std::fabs(psi_err) > 0.16) {
          in_large_deviation_stage = true;
        }
      } else {
        if (std::fabs(y_dock) < 0.025 && std::fabs(psi_err) < 0.10) {
          in_large_deviation_stage = false;
        }
      }

      const double v_fast = std::clamp(align_speed_fast_, 0.05, 0.30);
      const double v_slow = std::clamp(align_speed_slow_, 0.025, v_fast);

      if (in_large_deviation_stage) {
        // === Stage A: 大幅度切入中心线阶段 ===
        if (std::fabs(psi_err) > 0.30) {
          // 偏角还没转到目标切入角：先原地/微速把车头转向中心线方向，避免白白往前冲浪费纵距！
          target_vx = (std::fabs(psi_err) > 0.45) ? 0.0 : v_slow * 0.6;
        } else {
          // 车头已瞄准中心线目标点：按可调巡航速度直接斜切回中心线
          double cos_err = std::max(0.0, std::cos(psi_err));
          double v_base = std::clamp(0.32 * s_remaining, v_slow, v_fast);
          target_vx = v_base * cos_err;
        }

        double cur_omega = odom_sub_->getTwist().theta;
        target_omega = std::clamp(1.3 * psi_err - 0.25 * cur_omega, -0.32, 0.32);
        max_omega_step = 0.045;
      } else {
        // === Stage B: 已回中心线，小幅度平滑收尾阶段 ===
        double eff_y = 0.0;
        if (std::fabs(y_dock) > 0.010) {
          eff_y = y_dock > 0 ? (y_dock - 0.010) : (y_dock + 0.010);
        }
        double eff_e_theta = 0.0;
        if (std::fabs(e_theta) > 0.020) {
          eff_e_theta = e_theta > 0 ? (e_theta - 0.020) : (e_theta + 0.020);
        }

        double lat_gain = std::clamp(s_remaining / 0.12, 0.0, 1.0);
        double fine_steer = lat_gain * std::clamp(-std::atan2(1.2 * eff_y, 0.30), -0.15, 0.15) - 0.80 * eff_e_theta;

        target_vx = std::clamp(0.25 * s_remaining, v_slow, std::min(v_fast, 0.10));

        double cur_omega = odom_sub_->getTwist().theta;
        target_omega = std::clamp(1.0 * fine_steer - 0.25 * cur_omega, -0.16, 0.16);
        max_omega_step = 0.025;
      }
    }

    // 统一线速度与角速度斜坡限幅，消除启停/切档/传感器毛刺带来的底盘抖动
    command.linear.x = std::clamp(target_vx, last_vx - 0.020, last_vx + 0.020);
    command.angular.z = std::clamp(target_omega, last_omega - max_omega_step, last_omega + max_omega_step);

    last_vx = command.linear.x;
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
    publishTerminalMode(true);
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
    cmd.linear.x = -std::clamp(0.28 * remaining, 0.045, 0.110);
    cmd.angular.z = 0.0;
    publishTerminalMode(true);
    publishMotionCommand(cmd);

    loop_rate.sleep();
  }
  publishZeroVelocity();
  return false;
}

bool DockingServer::smartBackAwayToCenter(const geometry_msgs::msg::PoseStamped & dock_pose, double distance)
{
  // 纠偏式后撤：先原地把车头转到“倒退时正好把横偏拉回 y=0 中心线”的最优角度，再笔直倒退！
  // 彻底根治带着偏角直退导致“越退越偏”的死循环。
  geometry_msgs::msg::PoseStamped dock_in_fixed = dock_pose;
  dock_in_fixed.header.stamp = rclcpp::Time(0);
  try {
    tf2_buffer_->transform(dock_in_fixed, dock_in_fixed, fixed_frame_);
    const auto robot_pose = getRobotPoseInFrame(fixed_frame_);
    const double dock_yaw = tf2::getYaw(dock_in_fixed.pose.orientation);
    const double dx = robot_pose.pose.position.x - dock_in_fixed.pose.position.x;
    const double dy = robot_pose.pose.position.y - dock_in_fixed.pose.position.y;
    const double y_dock = -dx * std::sin(dock_yaw) + dy * std::cos(dock_yaw);

    // 面桩倒退 distance 时，若车头相对桩法线偏角为 alpha，则横向位移 delta_y = -distance * sin(alpha)。
    // 令 delta_y = -y_dock => sin(alpha) = y_dock / distance（限幅 ±22° 保障安全与雷达视野）
    const double sin_val = std::clamp(y_dock / std::max(distance, 0.25), -0.38, 0.38);
    const double desired_alpha = std::asin(sin_val);
    const double target_yaw = angles::normalize_angle(dock_yaw + desired_alpha);

    RCLCPP_INFO(
      get_logger(),
      "[SmartBackAway] 当前横偏 y_dock=%.3fm (%.1fcm)，先原地转向纠偏角 %.1f deg 再倒退 %.2fm 以拉回中心线...",
      y_dock, y_dock * 100.0, desired_alpha * 180.0 / M_PI, distance);

    rclcpp::Rate loop_rate(controller_frequency_);
    auto start = this->now();
    auto timeout = rclcpp::Duration::from_seconds(8.0);
    double last_omega = 0.0;

    while (rclcpp::ok()) {
      if (this->now() - start > timeout) {
        break;
      }
      if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
        checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
      {
        publishZeroVelocity();
        return false;
      }
      auto cur_pose = getRobotPoseInFrame(fixed_frame_);
      double err = angles::shortest_angular_distance(tf2::getYaw(cur_pose.pose.orientation), target_yaw);
      if (std::fabs(err) < 0.06) {
        break;
      }
      geometry_msgs::msg::Twist cmd;
      double cur_omega = odom_sub_->getTwist().theta;
      double target_w = std::clamp(1.2 * err - 0.20 * cur_omega, -0.35, 0.35);
      if (std::fabs(target_w) < 0.05) {
        target_w = (err > 0 ? 1.0 : -1.0) * 0.05;
      }
      cmd.angular.z = std::clamp(target_w, last_omega - 0.06, last_omega + 0.06);
      last_omega = cmd.angular.z;
      publishTerminalMode(true);
      publishMotionCommand(cmd);
      loop_rate.sleep();
    }
    publishZeroVelocity();
    rclcpp::sleep_for(std::chrono::milliseconds(80));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(get_logger(), "[SmartBackAway] TF error (%s), fallback to direct backAway", ex.what());
  }

  return backAwayFromDockFacing(distance);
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

      // 严格直线前行速度规划：可调参数 undock_speed_，角速度严格为 0
      geometry_msgs::msg::Twist command;
      double remaining = undock_distance_ - traveled;
      const double u_max = std::clamp(undock_speed_, 0.04, 0.25);
      command.linear.x = std::clamp(0.40 * remaining, 0.040, u_max);
      command.angular.z = 0.0;
      publishTerminalMode(true);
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
  publishTerminalMode(false);
}

void DockingServer::eStopCallback(const std_msgs::msg::Int32::SharedPtr msg)
{
  std::lock_guard<std::mutex> h_lock(holding_mutex_);
  motion_safety_.event(msg->data);
  if (msg->data != 0) {
    ++park_hold_epoch_;
    if (park_hold_retry_timer_) {
      park_hold_retry_timer_->cancel();
      park_hold_retry_timer_.reset();
    }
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
  ++park_hold_epoch_;
  if (park_hold_retry_timer_) {
    park_hold_retry_timer_->cancel();
    park_hold_retry_timer_.reset();
  }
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
  ++park_hold_epoch_;
  if (park_hold_retry_timer_) {
    park_hold_retry_timer_->cancel();
    park_hold_retry_timer_.reset();
  }
  if (charging_holding_active_) {
    charging_holding_active_ = false;
    publishZeroVelocity();
    RCLCPP_INFO(get_logger(), "Active dock holding stopped, published zero velocity");
  } else {
    publishTerminalMode(false);
  }
}

void DockingServer::yieldChargingHolding()
{
  std::lock_guard<std::mutex> h_lock(holding_mutex_);
  ++park_hold_epoch_;
  if (park_hold_retry_timer_) {
    park_hold_retry_timer_->cancel();
    park_hold_retry_timer_.reset();
  }
  if (charging_holding_active_) {
    motion_safety_.revoke();
    charging_holding_active_ = false;
    publishZeroVelocity();
  } else {
    publishTerminalMode(false);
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
        const uint64_t epoch = ++park_hold_epoch_;
        if (park_hold_retry_timer_) {
          park_hold_retry_timer_->cancel();
          park_hold_retry_timer_.reset();
        }
        if (dock_park_hold_enable_) {
          requestParkHoldLocked(0, epoch);
        }
      }
      return;
    }
    vx = tick.vx;
    // Serialize the actual publish with stopChargingHolding(): once stop has
    // returned, an older timer tick must not publish a stale nonzero command.
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = vx;
    cmd.angular.z = 0.0;
    publishTerminalMode(true);
    if (vel_publisher_ && vel_publisher_->is_activated()) {
      vel_publisher_->publish(cmd);
    }
  }
}

void DockingServer::scheduleParkHoldRetryLocked(int attempt, uint64_t expected_epoch)
{
  if (park_hold_retry_timer_) {
    park_hold_retry_timer_->cancel();
    park_hold_retry_timer_.reset();
  }
  if (attempt >= 3) {
    RCLCPP_ERROR(
      get_logger(),
      "Failed to engage software park_hold after %d retries via '%s'",
      attempt, motor_mode_service_.c_str());
    publishDockingPhaseEvent("park_hold_failed");
    return;
  }
  const int next_attempt = attempt + 1;
  park_hold_retry_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(200),
    [this, next_attempt, expected_epoch]() {
      std::lock_guard<std::mutex> h_lock(holding_mutex_);
      if (park_hold_retry_timer_) {
        park_hold_retry_timer_->cancel();
        park_hold_retry_timer_.reset();
      }
      if (expected_epoch != park_hold_epoch_.load()) {
        return;
      }
      requestParkHoldLocked(next_attempt, expected_epoch);
    });
}

void DockingServer::requestParkHoldLocked(int attempt, uint64_t expected_epoch)
{
  if (expected_epoch != park_hold_epoch_.load() || !dock_park_hold_enable_) {
    return;
  }
  if (hold_ownership_.blocked() ||
    !motion_safety_.allows(motion_safety_.generation()) ||
    get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
  {
    RCLCPP_WARN(
      get_logger(),
      "Aborting park_hold request due to ownership/estop/lifecycle guard");
    publishDockingPhaseEvent("park_hold_failed");
    return;
  }
  if (!motor_mode_client_) {
    publishDockingPhaseEvent("park_hold_failed");
    return;
  }
  if (!motor_mode_client_->service_is_ready()) {
    RCLCPP_WARN(
      get_logger(),
      "Park hold service '%s' not ready (attempt %d/3); retrying in 200ms",
      motor_mode_service_.c_str(), attempt);
    scheduleParkHoldRetryLocked(attempt, expected_epoch);
    return;
  }
  auto req = std::make_shared<aid_robot_msgs::srv::SetString::Request>();
  req->data = "park_hold";
  RCLCPP_INFO(
    get_logger(),
    "Requesting software wheel park_hold via '%s' (attempt %d)",
    motor_mode_service_.c_str(), attempt);
  motor_mode_client_->async_send_request(
    req,
    [this, attempt, expected_epoch](
      rclcpp::Client<aid_robot_msgs::srv::SetString>::SharedFuture future) {
      std::lock_guard<std::mutex> h_lock(holding_mutex_);
      if (expected_epoch != park_hold_epoch_.load() ||
        hold_ownership_.blocked() ||
        !motion_safety_.allows(motion_safety_.generation()) ||
        get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
      {
        RCLCPP_INFO(
          get_logger(),
          "Ignoring stale park_hold response (epoch=%lu vs %lu)",
          static_cast<unsigned long>(expected_epoch),
          static_cast<unsigned long>(park_hold_epoch_.load()));
        return;
      }
      try {
        const auto resp = future.get();
        if (resp && resp->success) {
          RCLCPP_INFO(get_logger(), "Park hold engaged: %s", resp->message.c_str());
          publishDockingPhaseEvent("park_hold_engaged");
          return;
        }
        RCLCPP_WARN(
          get_logger(), "Park hold request rejected (attempt %d): %s",
          attempt, resp ? resp->message.c_str() : "null response");
      } catch (const std::exception & e) {
        RCLCPP_WARN(get_logger(), "Park hold service call failed (attempt %d): %s", attempt, e.what());
      }
      scheduleParkHoldRetryLocked(attempt, expected_epoch);
    });
}

void DockingServer::requestParkHold(int attempt)
{
  std::lock_guard<std::mutex> h_lock(holding_mutex_);
  requestParkHoldLocked(attempt, park_hold_epoch_.load());
}

void DockingServer::publishTerminalMode(bool active)
{
  if (!terminal_mode_pub_ || !terminal_mode_pub_->is_activated()) {
    return;
  }
  const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  if (active) {
    const int64_t prev_ns = last_terminal_true_ns_.load();
    if (prev_ns > 0 && (now_ns - prev_ns) < 90000000LL) {
      return;
    }
    last_terminal_true_ns_.store(now_ns);
  } else {
    last_terminal_true_ns_.store(0);
  }
  std_msgs::msg::Bool msg;
  msg.data = active;
  terminal_mode_pub_->publish(msg);
}

void DockingServer::publishDockingFeedback(uint16_t state)
{
  auto feedback = std::make_shared<DockRobot::Feedback>();
  feedback->state = state;
  feedback->docking_time = this->now() - action_start_time_;
  feedback->num_retries = num_retries_;
  docking_action_server_->publish_feedback(feedback);
}

void DockingServer::publishDockingPhaseEvent(const std::string & event)
{
  if (docking_phase_pub_ && docking_phase_pub_->is_activated()) {
    std_msgs::msg::String msg;
    msg.data = event;
    docking_phase_pub_->publish(msg);
  }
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
  near_dock::Config candidate_near_dock_cfg = near_dock_cfg_;
  bool near_dock_cfg_touched = false;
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
      if (name == "near_dock_escape_trigger_dist") {
        candidate_near_dock_cfg.escape_trigger_dist = value;
        near_dock_cfg_touched = true;
      } else if (name == "near_dock_escape_target_dist") {
        candidate_near_dock_cfg.escape_target_dist = value;
        near_dock_cfg_touched = true;
      } else if (name == "near_dock_no_nav_radius") {
        candidate_near_dock_cfg.no_nav_radius = value;
        near_dock_cfg_touched = true;
      } else if (name == "near_dock_pullback_target_dist") {
        candidate_near_dock_cfg.pullback_target_dist = value;
        near_dock_cfg_touched = true;
      } else if (name == "near_dock_max_lateral_offset") {
        candidate_near_dock_cfg.max_lateral_offset = value;
        near_dock_cfg_touched = true;
      }
    }
  }
  if (near_dock_cfg_touched) {
    const char * near_dock_reason = nullptr;
    if (!near_dock::isValidConfig(candidate_near_dock_cfg, &near_dock_reason)) {
      result.successful = false;
      result.reason = near_dock_reason != nullptr ? near_dock_reason : "Invalid near_dock_* parameters";
      return result;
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
      } else if (name == "align_max_intercept_deg") {
        align_max_intercept_deg_ = parameter.as_double();
      } else if (name == "align_speed_fast") {
        align_speed_fast_ = parameter.as_double();
      } else if (name == "align_speed_slow") {
        align_speed_slow_ = parameter.as_double();
      } else if (name == "undock_speed") {
        undock_speed_ = parameter.as_double();
      } else if (name == "align_lateral_tolerance") {
        align_lateral_tolerance_ = parameter.as_double();
      } else if (name == "align_angular_tolerance") {
        align_angular_tolerance_ = parameter.as_double();
      } else if (name == "dock_charging_holding_velocity") {
        std::lock_guard<std::mutex> h_lock(holding_mutex_);
        dock_charging_holding_velocity_ = parameter.as_double();
      } else if (name == "dock_charging_holding_timeout") {
        std::lock_guard<std::mutex> h_lock(holding_mutex_);
        dock_charging_holding_timeout_ = parameter.as_double();
      } else if (name == "skip_staging_on_live_detection_dist") {
        skip_staging_on_live_detection_dist_ = std::max(0.0, parameter.as_double());
      } else if (name == "near_dock_escape_trigger_dist" ||
        name == "near_dock_escape_target_dist" ||
        name == "near_dock_no_nav_radius" ||
        name == "near_dock_pullback_target_dist" ||
        name == "near_dock_max_lateral_offset")
      {
        near_dock_cfg_ = candidate_near_dock_cfg;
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
