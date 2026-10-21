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
#include "opennav_docking/docking_server.hpp"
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
  declare_parameter("max_retries", 3);
  declare_parameter("base_frame", "base_link");
  declare_parameter("fixed_frame", "odom");
  declare_parameter("dock_backwards", false);
  declare_parameter("dock_prestaging_tolerance", 0.5);
  declare_parameter("odom_topic", "odom");
  declare_parameter("rotation_angular_tolerance", 0.05);
  declare_parameter("rotate_to_dock", false);
  declare_parameter("use_camera_detector", false);
  declare_parameter("enable_pile_control", false);
  declare_parameter("align_distance", 0.45);
  declare_parameter("align_linear_tolerance", 0.04);
  declare_parameter("align_lateral_tolerance", 0.02);
  declare_parameter("align_angular_tolerance", 0.035);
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
  get_parameter("max_retries", max_retries_);
  get_parameter("base_frame", base_frame_);
  get_parameter("fixed_frame", fixed_frame_);
  get_parameter("dock_backwards", dock_backwards_);
  get_parameter("dock_prestaging_tolerance", dock_prestaging_tolerance_);
  get_parameter("rotation_angular_tolerance", rotation_angular_tolerance_);
  get_parameter("use_camera_detector", use_camera_detector_);
  get_parameter("enable_pile_control", enable_pile_control_);
  get_parameter("align_distance", align_distance_);
  get_parameter("align_linear_tolerance", align_linear_tolerance_);
  get_parameter("align_lateral_tolerance", align_lateral_tolerance_);
  get_parameter("align_angular_tolerance", align_angular_tolerance_);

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

  // Create bond connection
  createBond();

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
DockingServer::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Deactivating %s", get_name());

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
  typename std::shared_ptr<const typename ActionT::Goal> goal,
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
  action_start_time_ = this->now();
  rclcpp::Rate loop_rate(controller_frequency_);

  auto goal = docking_action_server_->get_current_goal();
  auto result = std::make_shared<DockRobot::Result>();
  result->success = false;

  if (!docking_action_server_ || !docking_action_server_->is_server_active()) {
    RCLCPP_DEBUG(get_logger(), "Action server unavailable or inactive. Stopping.");
    return;
  }

  if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot")) {
    docking_action_server_->terminate_all();
    return;
  }

  getPreemptedGoalIfRequested(goal, docking_action_server_);
  Dock * dock{nullptr};
  num_retries_ = 0;
  bool pile_opened = false;


  try {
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

    // Send robot to its staging pose
    publishDockingFeedback(DockRobot::Feedback::NAV_TO_STAGING_POSE);
    const auto initial_staging_pose = dock->getStagingPose();
    const auto robot_pose = getRobotPoseInFrame(initial_staging_pose.header.frame_id);
    RCLCPP_INFO(
      get_logger(),
      "Staging pose: (%0.3f, %0.3f, yaw=%0.3f), Robot pose: (%0.3f, %0.3f, yaw=%0.3f), dist=%0.3f, tolerance=%0.3f",
      initial_staging_pose.pose.position.x, initial_staging_pose.pose.position.y,
      tf2::getYaw(initial_staging_pose.pose.orientation),
      robot_pose.pose.position.x, robot_pose.pose.position.y,
      tf2::getYaw(robot_pose.pose.orientation),
      utils::l2Norm(robot_pose.pose, initial_staging_pose.pose),
      dock_prestaging_tolerance_);
    if (!goal->navigate_to_staging_pose ||
      utils::l2Norm(robot_pose.pose, initial_staging_pose.pose) < dock_prestaging_tolerance_)
    {
      RCLCPP_INFO(get_logger(), "Robot already within pre-staging pose tolerance for dock");
    } else {
      std::function<bool()> isPreempted = [this]() {
          return checkAndWarnIfCancelled<DockRobot>(docking_action_server_, "dock_robot") ||
                 checkAndWarnIfPreempted<DockRobot>(docking_action_server_, "dock_robot");
        };

      navigator_->goToPose(
        initial_staging_pose,
        rclcpp::Duration::from_seconds(goal->max_staging_time),
        isPreempted);
      RCLCPP_INFO(get_logger(), "Successful navigation to staging pose");
    }
    if(SetApriltagDetector(true) == false){
      RCLCPP_ERROR(get_logger(), "Failed enable apriltag detector.");
      return;
    }

    // Construct initial estimate of where the dock is located in fixed_frame
    auto dock_pose = utils::getDockPoseStamped(dock, rclcpp::Time(0));
    tf2_buffer_->transform(dock_pose, dock_pose, fixed_frame_);

    // Get initial detection of dock before proceeding to move
    doInitialPerception(dock, dock_pose);
    RCLCPP_INFO(get_logger(), "Successful initial dock detection");

    // Perform active forward alignment using live LiDAR perception to center the robot
    // on the dock's symmetry axis before the 180-degree spin
    if (!forwdApproachDock(dock, dock_pose)) {
      RCLCPP_WARN(get_logger(), "Forward dock alignment failed or was cancelled");
      if (pile_opened) closePile();
      stashDockData(goal->use_dock_id, dock, false);
      publishZeroVelocity();
      docking_action_server_->terminate_all(result);
      SetApriltagDetector(false);
      return;
    }

    // Keep a fixed retry target. Recomputing it from the current robot pose after
    // every failure makes consecutive retries move the robot progressively farther
    // away from the dock.
    auto retry_staging_pose = getRobotPoseInFrame(fixed_frame_);
    if (rotate_to_dock_) {
      retry_staging_pose.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(
        tf2::getYaw(retry_staging_pose.pose.orientation) + M_PI);
    }

    // 若配置开启充电桩控制，则请求开启充电桩
    if (enable_pile_control_) {
      if (!openPile()) {
        RCLCPP_WARN(get_logger(), "open_pile 失败（未连接CAN桩或响应超时），仍继续尝试对接流程");
      }
      pile_opened = true;
    }

    // If we performed a rotation before docking backward, we must rotate the staging pose
    // to match the robot orientation
    auto staging_pose = dock->getStagingPose();
    if (rotate_to_dock_) {
      staging_pose.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(
        tf2::getYaw(staging_pose.pose.orientation) + M_PI);
    }

    // Docking control loop: while not docked, run controller
    rclcpp::Time dock_contact_time;
    while (rclcpp::ok()) {
      try {
        // Perform a 180º to face away from the dock if needed
        if (rotate_to_dock_) {
          rotateToDock(dock_pose);
        }
        // Approach the dock using control law
        if (approachDock(dock, dock_pose)) {
          // We are docked, wait for charging to begin
          RCLCPP_INFO(get_logger(), "Made contact with dock, waiting for charge to start");
          if (waitForCharge(dock)) {
            RCLCPP_INFO(get_logger(), "Robot is charging!");
            result->success = true;
            result->num_retries = num_retries_;
            stashDockData(goal->use_dock_id, dock, true);
            publishZeroVelocity();
            docking_action_server_->succeeded_current(result);
            SetApriltagDetector(false);
            return;
          }
        }

        // Cancelled, preempted, or shutting down (recoverable errors throw DockingException)
        if (pile_opened) closePile();
        stashDockData(goal->use_dock_id, dock, false);
        publishZeroVelocity();
        docking_action_server_->terminate_all(result);
        SetApriltagDetector(false);
        return;
      } catch (opennav_docking_core::DockingException & e) {
        if (++num_retries_ > max_retries_) {
          RCLCPP_ERROR(get_logger(), "Failed to dock, all retries have been used");
          throw;
        }
        RCLCPP_WARN(get_logger(), "Docking failed, will retry: %s", e.what());
      }

      // Reset to staging pose to try again
      if (!resetApproach(retry_staging_pose)) {
        // Cancelled, preempted, or shutting down
        if (pile_opened) closePile();
        stashDockData(goal->use_dock_id, dock, false);
        publishZeroVelocity();
        docking_action_server_->terminate_all(result);
        SetApriltagDetector(false);
        return;
      }
      RCLCPP_INFO(get_logger(), "Returned to staging pose, attempting docking again");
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
  rclcpp::Rate loop_rate(controller_frequency_);
  auto start = this->now();
  auto timeout = rclcpp::Duration::from_seconds(initial_perception_timeout_);
  const auto robot_pose = getRobotPoseInFrame(dock_pose.header.frame_id);
  const double dock_direction = std::atan2(
    dock_pose.pose.position.y - robot_pose.pose.position.y,
    dock_pose.pose.position.x - robot_pose.pose.position.x);
  const double angular_error = angles::shortest_angular_distance(
    tf2::getYaw(robot_pose.pose.orientation), dock_direction);
  const double search_direction = angular_error < 0.0 ? -1.0 : 1.0;

  RCLCPP_INFO(
    get_logger(), "Initial dock search angular error: %.3f rad, rotating %s",
    angular_error, search_direction < 0.0 ? "clockwise" : "counterclockwise");

  geometry_msgs::msg::Twist command;
  while (!dock->plugin->getRefinedPose(dock_pose)) {
    if (this->now() - start > timeout) {
      throw opennav_docking_core::FailedToDetectDock("Failed initial dock detection");
    }

    int sec = this->now().seconds();
    command.linear.x = 0;
    command.angular.z = 0.5 * search_direction * (sec % 2 == 0 ? 0.0 : 1.0);

    vel_publisher_->publish(command);

    if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
      checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
    {
      return;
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

    vel_publisher_->publish(command);

    if (this->now() - start > timeout) {
      throw opennav_docking_core::FailedToControl("Timed out rotating to dock");
    }

    loop_rate.sleep();
  }
  publishZeroVelocity();
  rclcpp::sleep_for(std::chrono::milliseconds(50));
}

bool DockingServer::approachDock(Dock * dock, geometry_msgs::msg::PoseStamped & dock_pose)
{
  rclcpp::Rate loop_rate(controller_frequency_);
  auto start = this->now();
  auto timeout = rclcpp::Duration::from_seconds(dock_approach_timeout_);
  while (rclcpp::ok()) {
    publishDockingFeedback(DockRobot::Feedback::CONTROLLING);

    // Stop and report success if connected to dock
    if (dock->plugin->isDocked() || dock->plugin->isCharging()) {
      return true;
    }

    // Stop if cancelled/preempted
    if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
      checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
    {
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
    // This is to ensure that the robot doesn't try to dock from the wrong side
    if (dock_backwards_) {
      target_pose.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(
        tf2::getYaw(target_pose.pose.orientation) + M_PI);
    }

    // Compute base control command
    geometry_msgs::msg::Twist command;
    if (!controller_->computeVelocityCommand(target_pose.pose, command, true, dock_backwards_)) {
      throw opennav_docking_core::FailedToControl("Failed to get control");
    }

    // 缓慢对桩策略（参考视觉高精对接柔和压紧控制）：
    // 在倒车对接后半程（距离小于 0.25m），将线速度平滑压低至 2.0 ~ 3.5 cm/s 微动爬行，
    // 并严格约束角速度，确保底盘以极其柔和、平稳的姿态切入并压紧充电极板，消灭撞击与过大顶撞力
    if (dock_backwards_) {
      if (dist_to_dock < 0.25) {
        double max_reverse_speed = std::clamp(0.12 * dist_to_dock, 0.020, 0.035);
        if (command.linear.x < -max_reverse_speed) {
          command.linear.x = -max_reverse_speed;
        }
        command.angular.z = std::clamp(command.angular.z, -0.06, 0.06);
      } else {
        if (command.linear.x < -0.045) {
          command.linear.x = -0.045;
        }
        command.angular.z = std::clamp(command.angular.z, -0.15, 0.15);
      }
    }

    vel_publisher_->publish(command);

    if (this->now() - start > timeout) {
      throw opennav_docking_core::FailedToControl(
              "Timed out approaching dock; dock nor charging detected");
    }

    loop_rate.sleep();
  }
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
    "Starting smooth continuous forward dock alignment: target dist=%.2fm, lin_tol=%.3fm, lat_tol=%.3fm, ang_tol=%.3frad",
    align_distance_, align_linear_tolerance_, align_lateral_tolerance_, align_angular_tolerance_);

  int stable_aligned_cycles = 0;
  const int required_stable_cycles = 4;  // 4 consecutive cycles (0.4s at 10Hz)
  double last_omega = 0.0;
  const double max_delta_omega = 0.035;   // Slew rate limit: max 0.35 rad/s^2 to eliminate snappy oscillations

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

    // Update perception continuously from front LiDAR
    if (!dock->plugin->getRefinedPose(dock_pose)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Dock perception drop in forward alignment, holding last known pose");
    }

    // Compute target alignment pose in fixed_frame (odom) at align_distance_ in front of dock
    // OpenNav docking convention: dock X-axis points into the dock (towards wall).
    // Staging / alignment in front of the dock is at -align_distance_ along dock X-axis.
    geometry_msgs::msg::PoseStamped target_pose = dock_pose;
    target_pose.header.stamp = rclcpp::Time(0);
    const double dock_yaw = tf2::getYaw(target_pose.pose.orientation);
    target_pose.pose.position.x += cos(dock_yaw) * (-align_distance_);
    target_pose.pose.position.y += sin(dock_yaw) * (-align_distance_);

    // Transform target_pose into base_link frame
    geometry_msgs::msg::PoseStamped target_in_base;
    try {
      tf2_buffer_->transform(target_pose, target_in_base, base_frame_);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(get_logger(), "TF transform error in forward alignment: %s", ex.what());
      loop_rate.sleep();
      continue;
    }

    const double dx = target_in_base.pose.position.x;
    const double dy = target_in_base.pose.position.y;
    const double dtheta = angles::normalize_angle(tf2::getYaw(target_in_base.pose.orientation));

    // Check convergence:
    const bool lateral_ok = std::fabs(dy) <= align_lateral_tolerance_;
    const bool angular_ok = std::fabs(dtheta) <= align_angular_tolerance_;
    const bool linear_ok = std::fabs(dx) <= align_linear_tolerance_;

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Forward align status: dx=%.3fm, dy=%.3fm, dtheta=%.3frad (ok: lin=%d, lat=%d, ang=%d)",
      dx, dy, dtheta, linear_ok, lateral_ok, angular_ok);

    // If fully within stopping tolerances at or past the target distance line:
    if (lateral_ok && angular_ok && (linear_ok || dx <= 0.0)) {
      stable_aligned_cycles++;
      if (stable_aligned_cycles >= required_stable_cycles) {
        publishZeroVelocity();
        RCLCPP_INFO(
          get_logger(),
          "Forward dock alignment SUCCESS: dx=%.3fm, dy=%.3fm, dtheta=%.3frad (%.2f deg)",
          dx, dy, dtheta, dtheta * 180.0 / M_PI);
        rclcpp::sleep_for(std::chrono::milliseconds(100));
        dock->plugin->getRefinedPose(dock_pose);
        return true;
      }
    } else {
      stable_aligned_cycles = 0;
    }

    geometry_msgs::msg::Twist command;

    if (dx < -0.06) {
      // Over-run protection: gently back up along heading
      command.linear.x = -0.030;
      double steer_heading = 0.7 * dtheta;
      double target_omega = std::clamp(1.0 * steer_heading, -0.15, 0.15);
      command.angular.z = std::clamp(target_omega, last_omega - max_delta_omega, last_omega + max_delta_omega);
    } else {
      // 1. 横向偏差死区过滤（充电桩铜片宽达 50mm，横偏在 2cm 以内即为完全对中，消除传感器毫米级噪点诱发的微幅摇摆）
      double effective_dy = 0.0;
      if (std::fabs(dy) > 0.020) {
        effective_dy = dy > 0 ? (dy - 0.020) : (dy + 0.020);
      }

      // 2. 朝向角度死区过滤（< 1.7° 视为完全平行）
      double effective_dtheta = 0.0;
      if (std::fabs(dtheta) > 0.030) {
        effective_dtheta = dtheta > 0 ? (dtheta - 0.030) : (dtheta + 0.030);
      }

      // 3. 临近停靠线横向导引衰减（Near-goal lateral gain tapering）：
      // 当 dx <= 0.15m 时，差速底盘在此短距离内已无法侧移，将横偏导引权重平滑衰减至 0，
      // 促使机器人在最后 15cm 严格沿笔直轨道平稳滑行，彻底消灭 180° 自转前的左右摆动！
      double lat_gain = std::clamp(dx / 0.15, 0.0, 1.0);

      const double lookahead = 0.32;
      double steer_heading = lat_gain * std::atan2(effective_dy, lookahead) + 0.70 * effective_dtheta;

      // 4. 平滑线速度：临近目标线降为 3.0 cm/s 平稳微动
      double base_v = std::clamp(0.20 * (dx + 0.03), 0.030, 0.060);
      double heading_factor = std::max(0.40, std::cos(steer_heading));
      command.linear.x = base_v * heading_factor;

      // 5. 角速度阻尼（引入底盘当前真实自旋速度作为 D 项抑制超调振荡）
      double current_omega = odom_sub_->getTwist().theta;
      double target_omega = std::clamp(1.2 * steer_heading - 0.20 * current_omega, -0.18, 0.18);
      command.angular.z = std::clamp(target_omega, last_omega - max_delta_omega, last_omega + max_delta_omega);
    }

    last_omega = command.angular.z;
    vel_publisher_->publish(command);

    if (this->now() - start > timeout) {
      publishZeroVelocity();
      throw opennav_docking_core::FailedToControl(
        "Timed out forward alignment: dx=" + std::to_string(dx) +
        ", dy=" + std::to_string(dy) + ", dtheta=" + std::to_string(dtheta));
    }

    loop_rate.sleep();
  }

  publishZeroVelocity();
  return false;
}
bool DockingServer::waitForCharge(Dock * dock)
{
  rclcpp::Rate loop_rate(controller_frequency_);
  auto start = this->now();
  auto timeout = rclcpp::Duration::from_seconds(wait_charge_timeout_);
  while (rclcpp::ok()) {
    publishDockingFeedback(DockRobot::Feedback::WAIT_FOR_CHARGE);

    if (dock->plugin->isCharging()) {
      return true;
    }

    if (checkAndWarnIfCancelled(docking_action_server_, "dock_robot") ||
      checkAndWarnIfPreempted(docking_action_server_, "dock_robot"))
    {
      return false;
    }

    if (this->now() - start > timeout) {
      throw opennav_docking_core::FailedToCharge("Timed out waiting for charge to start");
    }

    loop_rate.sleep();
  }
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

    vel_publisher_->publish(command);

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
  action_start_time_ = this->now();
  rclcpp::Rate loop_rate(controller_frequency_);

  auto goal = undocking_action_server_->get_current_goal();
  auto result = std::make_shared<UndockRobot::Result>();
  result->success = false;

  if (!undocking_action_server_ || !undocking_action_server_->is_server_active()) {
    RCLCPP_DEBUG(get_logger(), "Action server unavailable or inactive. Stopping.");
    return;
  }

  if (checkAndWarnIfCancelled(undocking_action_server_, "undock_robot")) {
    undocking_action_server_->terminate_all(result);
    return;
  }

  getPreemptedGoalIfRequested(goal, undocking_action_server_);
  auto max_duration = rclcpp::Duration::from_seconds(goal->max_undocking_time);

  try {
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

    // Get "dock pose" by finding the robot pose
    geometry_msgs::msg::PoseStamped dock_pose = getRobotPoseInFrame(fixed_frame_);

    // Make sure that the staging pose is pointing in the same direction when moving backwards
    if (dock_backwards_) {
      dock_pose.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(
        tf2::getYaw(dock_pose.pose.orientation) + M_PI);
    }

    // Get staging pose (in fixed frame)
    geometry_msgs::msg::PoseStamped staging_pose =
      dock->getStagingPose(dock_pose.pose, dock_pose.header.frame_id);

    // If we performed a rotation before docking backward, we must rotate the staging pose
    // to match the robot orientation
    //if (rotate_to_dock_) 
    {
      staging_pose.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(
        tf2::getYaw(staging_pose.pose.orientation) + M_PI);
    }

    // Control robot to staging pose
    // 先关闭充电桩，再让机器人开始后退
    if (!closePile()) {
      RCLCPP_WARN(get_logger(), "close_pile 失败，仍继续离开");
    }
    rclcpp::Time loop_start = this->now();
    while (rclcpp::ok()) {
      // Stop if we exceed max duration
      auto timeout = rclcpp::Duration::from_seconds(goal->max_undocking_time);
      if (this->now() - loop_start > timeout) {
        throw opennav_docking_core::FailedToControl("Undocking timed out");
      }

      // Stop if cancelled/preempted
      if (checkAndWarnIfCancelled(undocking_action_server_, "undock_robot") ||
        checkAndWarnIfPreempted(undocking_action_server_, "undock_robot"))
      {
        publishZeroVelocity();
        undocking_action_server_->terminate_all(result);
        return;
      }

      // Don't control the robot until charging is disabled
      if (!dock->disableCharging()) {
        loop_rate.sleep();
        continue;
      }

      // Get command to approach staging pose
      geometry_msgs::msg::Twist command;
      if (getCommandToPose(
          command, staging_pose, undock_linear_tolerance_, undock_angular_tolerance_, false,
          !dock_backwards_))
      {
        // Perform a 180º to the original staging pose
        if (rotate_to_dock_) {
          rotateToDock(staging_pose);
        }

        // Have reached staging_pose
        RCLCPP_INFO(get_logger(), "Robot has reached staging pose");
        vel_publisher_->publish(command);
        if (dock->hasStoppedCharging()) {
          RCLCPP_INFO(get_logger(), "Robot has undocked!");
          result->success = true;
          curr_dock_type_.clear();
          publishZeroVelocity();
          undocking_action_server_->succeeded_current(result);
          return;
        }
        // Haven't stopped charging?
        throw opennav_docking_core::FailedToControl("Failed to control off dock, still charging");
      }

      // Publish command and sleep
      vel_publisher_->publish(command);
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
  vel_publisher_->publish(geometry_msgs::msg::Twist());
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
  std::lock_guard<std::mutex> lock(*mutex_);

  rcl_interfaces::msg::SetParametersResult result;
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
      } else if (name == "rotation_angular_tolerance") {
        rotation_angular_tolerance_ = parameter.as_double();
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
