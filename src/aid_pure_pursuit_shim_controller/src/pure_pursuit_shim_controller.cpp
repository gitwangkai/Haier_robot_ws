// Copyright (c) 2026 aidrobo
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

#include "aid_pure_pursuit_shim_controller/pure_pursuit_shim_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>

#include "angles/angles.h"
#include "nav2_core/exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"

namespace aid_pure_pursuit_shim_controller
{

PurePursuitShimController::PurePursuitShimController()
: lp_loader_("nav2_core", "nav2_core::Controller"),
  in_pursuit_(false),
  in_final_rotation_(false),
  aligning_to_target_(false),
  last_linear_vel_(0.0),
  last_angular_vel_(0.0),
  control_duration_(0.05),
  approach_speed_(0.0)
{
}

void PurePursuitShimController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  speed_scale_ = 1.0;
  estop_subscription_.reset();
  plugin_name_ = name;
  node_ = parent;
  tf_ = tf;
  costmap_ros_ = costmap_ros;

  auto node = parent.lock();
  if (!node) {
    throw nav2_core::PlannerException("Failed to lock node in PurePursuitShimController");
  }

  logger_ = node->get_logger();
  clock_ = node->get_clock();

  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".primary_controller",
    rclcpp::ParameterValue(std::string("nav2_mppi_controller::MPPIController")));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".goal_distance_threshold",
    rclcpp::ParameterValue(0.6));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_desired_linear_vel",
    rclcpp::ParameterValue(0.35));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_min_approach_linear_vel",
    rclcpp::ParameterValue(0.05));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_min_lookahead_dist",
    rclcpp::ParameterValue(0.35));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_lookahead_gain",
    rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_max_angular_vel",
    rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_max_linear_accel",
    rclcpp::ParameterValue(0.5));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_max_angular_accel",
    rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_deceleration",
    rclcpp::ParameterValue(0.5));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_rotate_to_goal_angular_vel",
    rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_simulate_ahead_time",
    rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_max_cost_threshold",
    rclcpp::ParameterValue(254.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_collision_margin",
    rclcpp::ParameterValue(0.05));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_obstacle_slowdown_enabled",
    rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_obstacle_slowdown_distance",
    rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_obstacle_stop_distance",
    rclcpp::ParameterValue(0.05));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_align_angle_threshold",
    rclcpp::ParameterValue(1.5708));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".pp_align_angle_exit_threshold",
    rclcpp::ParameterValue(0.7854));

  node->get_parameter(plugin_name_ + ".primary_controller", primary_controller_type_);
  node->get_parameter(plugin_name_ + ".goal_distance_threshold", goal_distance_threshold_);
  node->get_parameter(plugin_name_ + ".pp_desired_linear_vel", desired_linear_vel_);
  base_desired_linear_vel_ = desired_linear_vel_;
  node->get_parameter(plugin_name_ + ".pp_min_approach_linear_vel", min_approach_linear_vel_);
  node->get_parameter(plugin_name_ + ".pp_min_lookahead_dist", min_lookahead_dist_);
  node->get_parameter(plugin_name_ + ".pp_lookahead_gain", lookahead_gain_);
  node->get_parameter(plugin_name_ + ".pp_max_angular_vel", max_angular_vel_);
  node->get_parameter(plugin_name_ + ".pp_max_linear_accel", max_linear_accel_);
  node->get_parameter(plugin_name_ + ".pp_max_angular_accel", max_angular_accel_);
  node->get_parameter(plugin_name_ + ".pp_deceleration", deceleration_);
  node->get_parameter(plugin_name_ + ".pp_rotate_to_goal_angular_vel", rotate_to_goal_angular_vel_);
  node->get_parameter(plugin_name_ + ".pp_simulate_ahead_time", simulate_ahead_time_);
  node->get_parameter(plugin_name_ + ".pp_max_cost_threshold", max_cost_threshold_);
  node->get_parameter(plugin_name_ + ".pp_collision_margin", collision_margin_);
  node->get_parameter(plugin_name_ + ".pp_obstacle_slowdown_enabled", obstacle_slowdown_enabled_);
  node->get_parameter(plugin_name_ + ".pp_obstacle_slowdown_distance", obstacle_slowdown_distance_);
  node->get_parameter(plugin_name_ + ".pp_obstacle_stop_distance", obstacle_stop_distance_);
  node->get_parameter(plugin_name_ + ".pp_align_angle_threshold", align_angle_threshold_);
  node->get_parameter_or(plugin_name_ + ".pp_align_angle_exit_threshold", align_angle_exit_threshold_, 0.7854);

  if (obstacle_slowdown_distance_ <= obstacle_stop_distance_ || obstacle_stop_distance_ < 0.0) {
    RCLCPP_WARN(logger_, "pp_obstacle_slowdown_distance must be greater than pp_obstacle_stop_distance >= 0");
  }

  controller_frequency_ = 20.0;
  node->get_parameter_or("controller_frequency", controller_frequency_, 20.0);
  control_duration_ = 1.0 / controller_frequency_;

  nav2_util::declare_parameter_if_not_declared(node, plugin_name_ + ".goal_distance_hysteresis", rclcpp::ParameterValue(0.10));
  nav2_util::declare_parameter_if_not_declared(node, plugin_name_ + ".pp_final_rotation_exit_hysteresis", rclcpp::ParameterValue(0.04));
  nav2_util::declare_parameter_if_not_declared(node, plugin_name_ + ".estop_enabled", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(node, plugin_name_ + ".estop_topic", rclcpp::ParameterValue(std::string("e_stop")));
  nav2_util::declare_parameter_if_not_declared(node, plugin_name_ + ".estop_transient_local", rclcpp::ParameterValue(true));
  // MPPI vx limits are also enforced on shim/fallback outputs.
  nav2_util::declare_parameter_if_not_declared(node, plugin_name_ + ".vx_max", rclcpp::ParameterValue(desired_linear_vel_));
  nav2_util::declare_parameter_if_not_declared(node, plugin_name_ + ".vx_min", rclcpp::ParameterValue(-desired_linear_vel_));
  node->get_parameter(plugin_name_ + ".goal_distance_hysteresis", hysteresis_);
  node->get_parameter(plugin_name_ + ".pp_final_rotation_exit_hysteresis", final_rotation_exit_hysteresis_);
  node->get_parameter(plugin_name_ + ".estop_enabled", estop_enabled_);
  node->get_parameter(plugin_name_ + ".vx_max", forward_limit_);
  double vx_min;
  node->get_parameter(plugin_name_ + ".vx_min", vx_min);
  reverse_limit_ = -vx_min;
  const double positives[] = {desired_linear_vel_, min_lookahead_dist_, max_angular_vel_,
    max_linear_accel_, max_angular_accel_, deceleration_, simulate_ahead_time_,
    controller_frequency_, goal_distance_threshold_, rotate_to_goal_angular_vel_};
  for (double value : positives) {
    if (!std::isfinite(value) || value <= 0) {
      throw nav2_core::PlannerException("shim positive parameter invalid");
    }
  }
  const double nonnegatives[] = {hysteresis_, final_rotation_exit_hysteresis_, forward_limit_, reverse_limit_, collision_margin_,
    min_approach_linear_vel_, lookahead_gain_, obstacle_stop_distance_};
  for (double value : nonnegatives) {
    if (!std::isfinite(value) || value < 0) {
      throw nav2_core::PlannerException("shim nonnegative parameter invalid");
    }
  }
  if (!std::isfinite(max_cost_threshold_) || max_cost_threshold_ <= 0 || max_cost_threshold_ > 254 ||
    !std::isfinite(align_angle_threshold_) || align_angle_threshold_ <= 0 ||
    !std::isfinite(align_angle_exit_threshold_) || align_angle_exit_threshold_ <= 0 ||
    align_angle_exit_threshold_ >= align_angle_threshold_ ||
    !std::isfinite(obstacle_slowdown_distance_) || obstacle_slowdown_distance_ <= obstacle_stop_distance_) {
    throw nav2_core::PlannerException("shim collision/slowdown parameter invalid");
  }
  policy_.forget();
  observed_estop_epoch_ = estop_epoch_.load();
  policy_.reset();
  if (estop_enabled_) {
    std::string topic;
    bool latched;
    node->get_parameter(plugin_name_ + ".estop_topic", topic);
    node->get_parameter(plugin_name_ + ".estop_transient_local", latched);
    auto qos = rclcpp::QoS(1).reliable();
    if (latched) {qos.transient_local();}
    estop_subscription_ = node->create_subscription<std_msgs::msg::Int32>(topic, qos,
      [this](const std_msgs::msg::Int32::SharedPtr msg) {
        // Do not wait for computation/costmap locks to latch an emergency event.
        if (policy_.event(msg->data)) {estop_epoch_.fetch_add(1);}
      });
  }

  collision_checker_ = std::make_unique<nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>>(
    costmap_ros_->getCostmap());

  if (primary_controller_type_ == "aid_pure_pursuit_shim_controller::PurePursuitShimController") {
    throw nav2_core::PlannerException("primary controller must not load this shim recursively");
  }
  try {
    primary_controller_ = lp_loader_.createUniqueInstance(primary_controller_type_);
    primary_controller_->configure(parent, name, tf, costmap_ros);
    RCLCPP_INFO(
      logger_, "Created internal primary controller: %s of type %s",
      name.c_str(), primary_controller_type_.c_str());
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(logger_, "Failed to create internal primary controller: %s", ex.what());
    throw;
  }

  RCLCPP_INFO(
    logger_,
    "Configured PurePursuitShimController '%s': takeover within %.2f m of goal, primary controller '%s', obstacle slowdown %s (%.2f -> %.2f m)",
    plugin_name_.c_str(), goal_distance_threshold_, primary_controller_type_.c_str(),
    obstacle_slowdown_enabled_ ? "enabled" : "disabled",
    obstacle_slowdown_distance_, obstacle_stop_distance_);
}

void PurePursuitShimController::cleanup()
{
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  policy_.reset();
  estop_subscription_.reset();
  policy_.forget();
  if (primary_controller_) {
    primary_controller_->cleanup();
  }
  in_pursuit_ = false;
  in_final_rotation_ = false;
  aligning_to_target_ = false;
  last_linear_vel_ = 0.0;
  last_angular_vel_ = 0.0;
}

void PurePursuitShimController::activate()
{
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  policy_.reset();
  if (primary_controller_) {
    primary_controller_->activate();
  }
  in_pursuit_ = false;
  in_final_rotation_ = false;
  aligning_to_target_ = false;
  last_linear_vel_ = 0.0;
  last_angular_vel_ = 0.0;
}

void PurePursuitShimController::deactivate()
{
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  policy_.reset();
  in_pursuit_ = false;
  in_final_rotation_ = false;
  aligning_to_target_ = false;
  allow_final_rotation_nudge_ = false;
  in_escape_ = false;
  consecutive_collision_blocks_ = 0;
  if (primary_controller_) {
    primary_controller_->deactivate();
  }
}

void PurePursuitShimController::setPlan(const nav_msgs::msg::Path & path)
{
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  if (path.poses.empty() || path.header.frame_id.empty()) {
    throw nav2_core::PlannerException("empty path or path frame");
  }
  for (const auto & pt : path.poses) {
    const auto & pos = pt.pose.position;
    const auto & q = pt.pose.orientation;
    const double values[] = {pos.x, pos.y, pos.z, q.x, q.y, q.z, q.w};
    for (double value : values) {
      if (!std::isfinite(value)) {throw nav2_core::PlannerException("nonfinite path pose");}
    }
    if (q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w < 1e-12) {
      throw nav2_core::PlannerException("invalid path orientation");
    }
  }
  const bool same_goal = !current_path_.poses.empty() &&
    current_path_.header.frame_id == path.header.frame_id &&
    std::hypot(current_path_.poses.back().pose.position.x - path.poses.back().pose.position.x,
      current_path_.poses.back().pose.position.y - path.poses.back().pose.position.y) < 1e-3;
  if (!same_goal) {
    policy_.reset();
    in_escape_ = false;
    in_pursuit_ = false;
    in_final_rotation_ = false;
    aligning_to_target_ = false;
  }
  current_path_ = path;
  for (auto & pt : current_path_.poses) {
    if (pt.header.frame_id.empty()) {pt.header.frame_id = path.header.frame_id;}
    // Use latest TF for a persistent plan, not the old planning timestamp.
    pt.header.stamp = rclcpp::Time(0);
  }
  if (primary_controller_) {
    primary_controller_->setPlan(current_path_);
  }
}

geometry_msgs::msg::PoseStamped PurePursuitShimController::transformToFrame(
  const geometry_msgs::msg::PoseStamped & pt, const std::string & frame)
{
  if (pt.header.frame_id.empty()) {
    throw nav2_core::PlannerException("path pose has empty frame_id, cannot transform");
  }
  if (pt.header.frame_id == frame) {
    return pt;
  }
  geometry_msgs::msg::PoseStamped out;
  try {
    tf_->transform(pt, out, frame, tf2::durationFromSec(0.1));
  } catch (const tf2::TransformException & ex) {
    throw nav2_core::PlannerException(std::string("Transform error: ") + ex.what());
  }
  return out;
}

double PurePursuitShimController::distanceToGoal(const geometry_msgs::msg::PoseStamped & pose)
{
  if (current_path_.poses.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  auto goal_in_robot_frame = transformToFrame(current_path_.poses.back(), pose.header.frame_id);
  return std::hypot(
    goal_in_robot_frame.pose.position.x - pose.pose.position.x,
    goal_in_robot_frame.pose.position.y - pose.pose.position.y);
}

double PurePursuitShimController::getGoalXYTolerance(nav2_core::GoalChecker * goal_checker)
{
  if (!goal_checker) {
    return 0.10;
  }
  geometry_msgs::msg::Pose pose_tol;
  geometry_msgs::msg::Twist vel_tol;
  if (goal_checker->getTolerances(pose_tol, vel_tol)) {
    if (!std::isfinite(pose_tol.position.x) || pose_tol.position.x < 0) {
      throw nav2_core::PlannerException("invalid goal checker XY tolerance");
    }
    return pose_tol.position.x;
  }
  return 0.10;
}

double PurePursuitShimController::getGoalYawTolerance(nav2_core::GoalChecker * goal_checker)
{
  if (!goal_checker) {
    return 0.18;
  }
  geometry_msgs::msg::Pose pose_tol;
  geometry_msgs::msg::Twist vel_tol;
  if (goal_checker->getTolerances(pose_tol, vel_tol)) {
    const double yaw_tol = std::abs(tf2::getYaw(pose_tol.orientation));
    if (!std::isfinite(yaw_tol) || yaw_tol < 0) {
      throw nav2_core::PlannerException("invalid goal checker yaw tolerance");
    }
    return yaw_tol;
  }
  return 0.18;
}

geometry_msgs::msg::TwistStamped PurePursuitShimController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  allow_final_rotation_nudge_ = false;
  const auto & position = pose.pose.position;
  const auto & orientation = pose.pose.orientation;
  const double inputs[] = {position.x, position.y, position.z, orientation.x,
    orientation.y, orientation.z, orientation.w, velocity.linear.x, velocity.linear.y,
    velocity.angular.z};
  for (double value : inputs) {
    if (!std::isfinite(value)) {throw nav2_core::PlannerException("nonfinite controller input");}
  }
  if (orientation.x*orientation.x + orientation.y*orientation.y +
    orientation.z*orientation.z + orientation.w*orientation.w < 1e-12) {
    throw nav2_core::PlannerException("invalid robot orientation");
  }
  const auto epoch = estop_epoch_.load();
  if (epoch != observed_estop_epoch_) {
    observed_estop_epoch_ = epoch;
    policy_.reset();
    in_pursuit_ = false;
    in_final_rotation_ = false;
    aligning_to_target_ = false;
    in_escape_ = false;
    last_linear_vel_ = 0;
    last_angular_vel_ = 0;
  }
  if (policy_.blocked(estop_enabled_) || !costmap_ros_->isCurrent()) {return zeroCommand();}
  if (current_path_.poses.empty()) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000, "PurePursuitShim: no plan set yet, delegating to primary controller");
    return boundedCommand(primary_controller_->computeVelocityCommands(pose, velocity, goal_checker), pose);
  }

  double dist_to_goal = 0.0;
  try {
    dist_to_goal = distanceToGoal(pose);
  } catch (const std::exception & ex) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 1000,
      "PurePursuitShim: could not transform goal (frame '%s') into robot frame '%s' (%s), using primary controller",
      current_path_.header.frame_id.c_str(), pose.header.frame_id.c_str(), ex.what());
    return boundedCommand(primary_controller_->computeVelocityCommands(pose, velocity, goal_checker), pose);
  }

  if (!policy_.pursuit(dist_to_goal, goal_distance_threshold_, hysteresis_)) {
    if (in_pursuit_) {
      in_pursuit_ = false;
    }
    in_final_rotation_ = false;
    aligning_to_target_ = false;
    RCLCPP_DEBUG(
      logger_,
      "PurePursuitShim: dist to goal %.2f m >= %.2f m threshold (plan: %zu pts in frame '%s'), using primary '%s'",
      dist_to_goal, goal_distance_threshold_, current_path_.poses.size(),
      current_path_.header.frame_id.c_str(), primary_controller_type_.c_str());
    try {
      auto primary_cmd = primary_controller_->computeVelocityCommands(pose, velocity, goal_checker);
      in_escape_ = false;
      return boundedCommand(primary_cmd, pose);
    } catch (const nav2_core::PlannerException & ex) {
      if (escape_enabled_) {
        const auto now = clock_->now();
        if (!in_escape_) {
          in_escape_ = true;
          escape_start_time_ = now;
          RCLCPP_WARN(
            logger_,
            "PurePursuitShim: primary controller failed (%s), activating inflation-zone gradient escape",
            ex.what());
        }
        if ((now - escape_start_time_).seconds() <= escape_max_duration_) {
          geometry_msgs::msg::TwistStamped escape_cmd;
          if (computeInflationEscapeCommand(pose, escape_cmd)) {
            return escape_cmd;
          }
        } else {
          RCLCPP_WARN(
            logger_,
            "PurePursuitShim: gradient escape exceeded %.1fs, handing back to BT recovery",
            escape_max_duration_);
          in_escape_ = false;
        }
      }
      throw;
    }
  }

  if (!in_pursuit_) {
    in_pursuit_ = true;
    approach_speed_ = std::max(min_approach_linear_vel_, std::min(desired_linear_vel_, std::hypot(velocity.linear.x, velocity.linear.y)));
    RCLCPP_INFO(
      logger_,
      "Goal within %.2f m, switching from '%s' to internal pure pursuit (approach speed %.2f m/s)",
      goal_distance_threshold_, primary_controller_type_.c_str(), approach_speed_);
  }

  double xy_tol = getGoalXYTolerance(goal_checker);
  double yaw_tol = getGoalYawTolerance(goal_checker);
  xy_tolerance_ = xy_tol;
  yaw_tolerance_ = yaw_tol;

  const bool was_in_final_rotation = in_final_rotation_;
  FinalRotationMode rot_mode = FinalRotationMode::kPursuit;
  if (dist_to_goal <= xy_tol) {
    rot_mode = FinalRotationMode::kRotateInPlace;
  } else if (in_final_rotation_ && dist_to_goal <= xy_tol + final_rotation_exit_hysteresis_) {
    try {
      const auto goal_in_pose_frame = transformToFrame(current_path_.poses.back(), pose.header.frame_id);
      const double diff_yaw = angles::shortest_angular_distance(
        tf2::getYaw(pose.pose.orientation), tf2::getYaw(goal_in_pose_frame.pose.orientation));
      const auto goal_in_base = transformToFrame(current_path_.poses.back(), costmap_ros_->getBaseFrameID());
      rot_mode = evaluateFinalRotation(
        in_final_rotation_, dist_to_goal, xy_tol, final_rotation_exit_hysteresis_,
        std::abs(diff_yaw), yaw_tol, goal_in_base.pose.position.x);
    } catch (const std::exception & ex) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 1000,
        "PurePursuitShim: final rotation latch transform failed (%s), resuming pure pursuit",
        ex.what());
      rot_mode = FinalRotationMode::kPursuit;
    }
  }

  if (rot_mode == FinalRotationMode::kRotateInPlace) {
    in_final_rotation_ = true;
    if (!was_in_final_rotation) {
      aligning_to_target_ = false;
      RCLCPP_INFO(
        logger_,
        "PurePursuitShim: entered final rotation latch (dist=%.3f m <= %.3f m, exit > %.3f m)",
        dist_to_goal, xy_tol, xy_tol + final_rotation_exit_hysteresis_);
    }
    RCLCPP_DEBUG(logger_, "PurePursuitShim: within final rotation latch (%.2f m), rotating to goal heading", dist_to_goal);
    auto cmd = computeRotateToGoalHeadingCommand(pose, velocity);
    RCLCPP_DEBUG(logger_, "PurePursuitShim: rotating to goal heading, dist %.2f m, w=%.2f", dist_to_goal, cmd.twist.angular.z);
    return boundedCommand(cmd, pose);
  }

  if (rot_mode == FinalRotationMode::kNudgeForward || rot_mode == FinalRotationMode::kNudgeReverse) {
    in_final_rotation_ = true;
    allow_final_rotation_nudge_ = true;
    aligning_to_target_ = false;
    auto cmd = computeRotateToGoalHeadingCommand(pose, velocity);
    const double nudge_speed = std::max(0.0, min_approach_linear_vel_);
    cmd.twist.linear.x = (rot_mode == FinalRotationMode::kNudgeForward) ? nudge_speed : -nudge_speed;
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 1000,
      "PurePursuitShim: yaw aligned at %.3f m (tol %.3f m), nudging %.3f m/s along heading into goal circle",
      dist_to_goal, xy_tol, cmd.twist.linear.x);
    return boundedCommand(cmd, pose);
  }

  if (was_in_final_rotation) {
    in_final_rotation_ = false;
    aligning_to_target_ = false;
    RCLCPP_INFO(
      logger_,
      "PurePursuitShim: exited final rotation latch (dist=%.3f m > %.3f m or lateral), resuming pure pursuit",
      dist_to_goal, xy_tol + final_rotation_exit_hysteresis_);
  }

  try {
    auto cmd = computePurePursuitCommand(pose, velocity, dist_to_goal);
    RCLCPP_DEBUG(
      logger_,
      "PurePursuitShim: pursuit active, dist %.2f m, v=%.2f, w=%.2f",
      dist_to_goal, cmd.twist.linear.x, cmd.twist.angular.z);
    return boundedCommand(cmd, pose);
  } catch (const std::exception & ex) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 1000,
      "PurePursuitShim: pursuit failed (%s), falling back to primary controller this cycle",
      ex.what());
    return boundedCommand(primary_controller_->computeVelocityCommands(pose, velocity, goal_checker), pose);
  }
}

geometry_msgs::msg::TwistStamped PurePursuitShimController::computePurePursuitCommand(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  const double & dist_to_goal)
{
  double current_v = std::max(velocity.linear.x, 0.0);
  double lookahead_dist = std::clamp(
    lookahead_gain_ * current_v, min_lookahead_dist_, std::max(dist_to_goal, min_lookahead_dist_));

  // Find lookahead target pose on path
  geometry_msgs::msg::PoseStamped target_pose = current_path_.poses.back();
  auto nearest = current_path_.poses.begin();
  double nearest_distance = std::numeric_limits<double>::infinity();
  for (auto it = current_path_.poses.begin(); it != current_path_.poses.end(); ++it) {
    auto transformed = transformToFrame(*it, pose.header.frame_id);
    double d = std::hypot(transformed.pose.position.x - pose.pose.position.x,
      transformed.pose.position.y - pose.pose.position.y);
    if (d < nearest_distance) {nearest_distance = d; nearest = it;}
  }
  for (auto it = nearest; it != current_path_.poses.end(); ++it) {
    const auto & p = *it;
    auto p_robot = transformToFrame(p, pose.header.frame_id);
    double d = std::hypot(p_robot.pose.position.x - pose.pose.position.x, p_robot.pose.position.y - pose.pose.position.y);
    if (d >= lookahead_dist) {
      target_pose = p_robot;
      break;
    }
  }

  // Transform target pose into robot base frame
  geometry_msgs::msg::PoseStamped target_in_base = transformToFrame(target_pose, costmap_ros_->getBaseFrameID());
  double target_x = target_in_base.pose.position.x;
  double target_y = target_in_base.pose.position.y;
  double bearing = std::atan2(target_y, target_x);

  // Close-range overshoot smooth settle: when within 0.28m of the goal and target slipped
  // behind the robot (|bearing| > 95 deg), gently back into the goal circle (-0.06 m/s)
  // instead of executing a full 180-deg forward spin + 180-deg return spin.
  if (dist_to_goal <= 0.28 && std::abs(bearing) > 1.658) {
    aligning_to_target_ = false;
    const double L_back = std::max(std::hypot(target_x, target_y), 0.05);
    const double curv_back = 2.0 * target_y / (L_back * L_back);
    const double v_back = -std::min(0.06, reverse_limit_);
    if (v_back < -1e-3) {
      geometry_msgs::msg::TwistStamped back_cmd;
      back_cmd.header.stamp = clock_->now();
      back_cmd.header.frame_id = costmap_ros_->getBaseFrameID();
      back_cmd.twist.linear.x = v_back;
      back_cmd.twist.angular.z = std::clamp(v_back * curv_back, -0.45, 0.45);
      if (isCollisionFree(back_cmd, pose)) {
        last_linear_vel_ = back_cmd.twist.linear.x;
        last_angular_vel_ = back_cmd.twist.angular.z;
        return back_cmd;
      }
    }
    if (dist_to_goal <= 0.22) {
      return computeRotateToGoalHeadingCommand(pose, velocity);
    }
  }

  // In-place alignment with hysteresis: enter if > align_angle_threshold_ (e.g. 90 deg),
  // exit only when bearing < align_angle_exit_threshold_ (e.g. 45 deg) to prevent chatter
  if (aligning_to_target_) {
    if (std::abs(bearing) < align_angle_exit_threshold_) {
      aligning_to_target_ = false;
      RCLCPP_INFO(
        logger_,
        "PurePursuitShim: target heading aligned (bearing %.1f deg < %.1f deg), starting pure pursuit driving",
        angles::to_degrees(std::abs(bearing)), angles::to_degrees(align_angle_exit_threshold_));
    }
  } else {
    if (std::abs(bearing) > align_angle_threshold_) {
      aligning_to_target_ = true;
    }
  }

  if (aligning_to_target_) {
    double deg = angles::to_degrees(bearing);
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 1000,
      "PurePursuitShim: target %.0f deg off heading, rotating to face it before driving (exit threshold: %.0f deg)",
      deg, angles::to_degrees(align_angle_exit_threshold_));
    return computeAlignToTargetCommand(bearing, pose, velocity);
  }

  double L = std::max(std::hypot(target_x, target_y), 0.05);
  double curvature = 2.0 * target_y / (L * L);

  double target_linear_vel = std::min(
    desired_linear_vel_,
    std::sqrt(2.0 * deceleration_ * std::max(dist_to_goal - xy_tolerance_, 0.0)));
  // A crawling-speed floor must never override the braking envelope or desired cap.
  const double braking_cap = std::sqrt(2.0 * deceleration_ *
    std::max(dist_to_goal - xy_tolerance_, 0.0));
  target_linear_vel = std::min({std::max(target_linear_vel, min_approach_linear_vel_),
    desired_linear_vel_, braking_cap});

  const double abs_curv = std::abs(curvature);
  if (abs_curv > 1e-6 && target_linear_vel * abs_curv > max_angular_vel_) {
    target_linear_vel = std::max(min_approach_linear_vel_, max_angular_vel_ / abs_curv);
  }

  // Linear acceleration limiting
  double max_v_step = max_linear_accel_ * control_duration_;
  double v_cmd = std::clamp(target_linear_vel, last_linear_vel_ - max_v_step, last_linear_vel_ + max_v_step);

  // Angular velocity calculation and acceleration limiting
  double target_angular_vel = std::clamp(v_cmd * curvature, -max_angular_vel_, max_angular_vel_);
  double max_w_step = max_angular_accel_ * control_duration_;
  double w_cmd = std::clamp(target_angular_vel, last_angular_vel_ - max_w_step, last_angular_vel_ + max_w_step);

  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header.stamp = clock_->now();
  cmd_vel.header.frame_id = costmap_ros_->getBaseFrameID();
  cmd_vel.twist.linear.x = v_cmd;
  cmd_vel.twist.angular.z = w_cmd;

  if (!isCollisionFree(cmd_vel, pose)) {
    throw nav2_core::PlannerException("projected collision along pure pursuit arc");
  }

  last_linear_vel_ = cmd_vel.twist.linear.x;
  last_angular_vel_ = cmd_vel.twist.angular.z;
  return cmd_vel;
}

geometry_msgs::msg::TwistStamped PurePursuitShimController::computeAlignToTargetCommand(
  const double & bearing,
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity)
{
  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header.stamp = clock_->now();
  cmd_vel.header.frame_id = costmap_ros_->getBaseFrameID();
  cmd_vel.twist.linear.x = 0.0;

  double target_w = std::clamp(bearing * rotate_to_goal_angular_vel_, -max_angular_vel_, max_angular_vel_);
  // In-place alignment near exit threshold: smooth deceleration to prevent overshooting
  if (std::abs(bearing) < align_angle_exit_threshold_ * 1.5) {
    double scale = std::clamp(std::abs(bearing) / (align_angle_exit_threshold_ * 1.5), 0.35, 1.0);
    target_w *= scale;
  }
  double max_w_step = max_angular_accel_ * control_duration_;
  cmd_vel.twist.angular.z = std::clamp(target_w, last_angular_vel_ - max_w_step, last_angular_vel_ + max_w_step);

  RCLCPP_DEBUG(logger_, "PurePursuitShim: aligning to target, bearing %.2f rad, w=%.2f", bearing, cmd_vel.twist.angular.z);

  if (!isCollisionFree(cmd_vel, pose)) {
    throw nav2_core::PlannerException("projected collision while rotating to face target");
  }

  last_linear_vel_ = 0.0;
  last_angular_vel_ = cmd_vel.twist.angular.z;
  return cmd_vel;
}

geometry_msgs::msg::TwistStamped PurePursuitShimController::computeRotateToGoalHeadingCommand(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity)
{
  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header.stamp = clock_->now();
  cmd_vel.header.frame_id = costmap_ros_->getBaseFrameID();
  cmd_vel.twist.linear.x = 0.0;

  auto goal_in_pose_frame = transformToFrame(current_path_.poses.back(), pose.header.frame_id);
  double current_yaw = tf2::getYaw(pose.pose.orientation);
  double goal_yaw = tf2::getYaw(goal_in_pose_frame.pose.orientation);
  double diff_yaw = angles::shortest_angular_distance(current_yaw, goal_yaw);

  double target_w = std::clamp(diff_yaw * rotate_to_goal_angular_vel_, -max_angular_vel_, max_angular_vel_);
  double max_w_step = max_angular_accel_ * control_duration_;
  cmd_vel.twist.angular.z = std::clamp(target_w, last_angular_vel_ - max_w_step, last_angular_vel_ + max_w_step);

  if (!isCollisionFree(cmd_vel, pose)) {
    throw nav2_core::PlannerException("projected collision while rotating to goal heading");
  }

  last_linear_vel_ = 0.0;
  last_angular_vel_ = cmd_vel.twist.angular.z;
  return cmd_vel;
}

bool PurePursuitShimController::isCollisionFree(
  const geometry_msgs::msg::TwistStamped & cmd_vel,
  const geometry_msgs::msg::PoseStamped & pose)
{
  double sim_time = simulate_ahead_time_;
  const double resolution = costmap_ros_->getCostmap()->getResolution();
  if (!std::isfinite(resolution) || resolution <= 0) {
    throw nav2_core::PlannerException("invalid costmap resolution");
  }
  const double sample_period = std::min({control_duration_,
    resolution / (2.0 * std::max(std::abs(cmd_vel.twist.linear.x), 1e-6)),
    0.05 / std::max(std::abs(cmd_vel.twist.angular.z), 1e-6)});
  const double requested_steps = std::ceil(sim_time / sample_period);
  if (!std::isfinite(requested_steps) || requested_steps > 10000) {
    throw nav2_core::PlannerException("collision prediction budget exceeded");
  }
  int steps = std::max(static_cast<int>(requested_steps), 1);
  double dt = sim_time / steps;

  auto global_pose = transformToFrame(pose, costmap_ros_->getGlobalFrameID());
  double x = global_pose.pose.position.x;
  double y = global_pose.pose.position.y;
  double yaw = tf2::getYaw(global_pose.pose.orientation);

  double v = cmd_vel.twist.linear.x;
  double w = cmd_vel.twist.angular.z;

  auto footprint = getCollisionFootprint();

  auto * map = costmap_ros_->getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*map->getMutex());
  for (int i = 0; i <= steps; ++i) {
    if (i > 0) {
      x += v * std::cos(yaw) * dt;
      y += v * std::sin(yaw) * dt;
      yaw += w * dt;
    }

    unsigned int mx, my;
    if (!map->worldToMap(x, y, mx, my)) {return false;}
    for (const auto & point : footprint) {
      const double wx = x + point.x * std::cos(yaw) - point.y * std::sin(yaw);
      const double wy = y + point.x * std::sin(yaw) + point.y * std::cos(yaw);
      unsigned int fx, fy;
      if (!map->worldToMap(wx, wy, fx, fy)) {return false;}
    }
    const double footprint_cost = collision_checker_->footprintCostAtPose(x, y, yaw, footprint);
    if (!std::isfinite(footprint_cost) || footprint_cost < 0) {return false;}
    double cost = std::max(static_cast<double>(map->getCost(mx, my)), footprint_cost);
    if (!std::isfinite(cost) || cost < 0 || cost >= max_cost_threshold_) {
      return false;
    }
  }
  return true;
}

nav2_costmap_2d::Footprint PurePursuitShimController::getCollisionFootprint() const
{
  auto footprint = costmap_ros_->getRobotFootprint();
  if (collision_margin_ > 0.0) {
    for (auto & pt : footprint) {
      double angle = std::atan2(pt.y, pt.x);
      pt.x += collision_margin_ * std::cos(angle);
      pt.y += collision_margin_ * std::sin(angle);
    }
  }
  return footprint;
}

double PurePursuitShimController::distanceToCollision(
  const geometry_msgs::msg::TwistStamped & cmd_vel,
  const geometry_msgs::msg::PoseStamped & pose)
{
  double sim_time = simulate_ahead_time_;
  const double resolution = costmap_ros_->getCostmap()->getResolution();
  if (!std::isfinite(resolution) || resolution <= 0) {
    throw nav2_core::PlannerException("invalid costmap resolution");
  }
  const double sample_period = std::min({control_duration_,
    resolution / (2.0 * std::max(std::abs(cmd_vel.twist.linear.x), 1e-6)),
    0.05 / std::max(std::abs(cmd_vel.twist.angular.z), 1e-6)});
  const double requested_steps = std::ceil(sim_time / sample_period);
  if (!std::isfinite(requested_steps) || requested_steps > 10000) {
    throw nav2_core::PlannerException("collision prediction budget exceeded");
  }
  int steps = std::max(static_cast<int>(requested_steps), 1);
  double dt = sim_time / steps;

  auto global_pose = transformToFrame(pose, costmap_ros_->getGlobalFrameID());
  double x = global_pose.pose.position.x;
  double y = global_pose.pose.position.y;
  double yaw = tf2::getYaw(global_pose.pose.orientation);

  double v = cmd_vel.twist.linear.x;
  double w = cmd_vel.twist.angular.z;
  auto footprint = getCollisionFootprint();

  double traveled = 0.0;
  auto * map = costmap_ros_->getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*map->getMutex());
  for (int i = 0; i <= steps; ++i) {
    if (i > 0) {
      x += v * std::cos(yaw) * dt;
      y += v * std::sin(yaw) * dt;
      yaw += w * dt;
    }
    if (i > 0) {traveled += std::abs(v) * dt;}

    unsigned int mx, my;
    if (!map->worldToMap(x, y, mx, my)) {return traveled;}
    for (const auto & point : footprint) {
      const double wx = x + point.x * std::cos(yaw) - point.y * std::sin(yaw);
      const double wy = y + point.x * std::sin(yaw) + point.y * std::cos(yaw);
      unsigned int fx, fy;
      if (!map->worldToMap(wx, wy, fx, fy)) {return traveled;}
    }
    const double footprint_cost = collision_checker_->footprintCostAtPose(x, y, yaw, footprint);
    if (!std::isfinite(footprint_cost) || footprint_cost < 0) {return traveled;}
    double cost = std::max(static_cast<double>(map->getCost(mx, my)), footprint_cost);
    if (!std::isfinite(cost) || cost < 0 || cost >= max_cost_threshold_) {
      return traveled;
    }
  }
  return std::numeric_limits<double>::infinity();
}

void PurePursuitShimController::applyObstacleSlowdown(
  geometry_msgs::msg::TwistStamped & cmd_vel,
  const geometry_msgs::msg::PoseStamped & pose)
{
  double dist = distanceToCollision(cmd_vel, pose);
  if (dist < obstacle_slowdown_distance_) {
    double ratio = (dist - obstacle_stop_distance_) / (obstacle_slowdown_distance_ - obstacle_stop_distance_);
    ratio = std::clamp(ratio, 0.0, 1.0);
    cmd_vel.twist.linear.x *= ratio;
    RCLCPP_DEBUG(
      logger_, "PurePursuitShim: obstacle %.2f m ahead, max speed ratio %.2f, v=%.2f",
      dist, ratio, cmd_vel.twist.linear.x);
  }
}

geometry_msgs::msg::TwistStamped PurePursuitShimController::zeroCommand()
{
  policy_.reset();
  in_escape_ = false;
  last_linear_vel_ = 0;
  last_angular_vel_ = 0;
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = clock_->now();
  cmd.header.frame_id = costmap_ros_->getBaseFrameID();
  return cmd;
}

bool PurePursuitShimController::computeInflationEscapeCommand(
  const geometry_msgs::msg::PoseStamped & pose,
  geometry_msgs::msg::TwistStamped & escape_cmd)
{
  if (policy_.blocked(estop_enabled_) || estop_epoch_.load() != observed_estop_epoch_ ||
    !costmap_ros_->isCurrent())
  {
    return false;
  }

  geometry_msgs::msg::PoseStamped global_pose;
  try {
    global_pose = transformToFrame(pose, costmap_ros_->getGlobalFrameID());
  } catch (const std::exception &) {
    return false;
  }

  const double x0 = global_pose.pose.position.x;
  const double y0 = global_pose.pose.position.y;
  const double yaw0 = tf2::getYaw(global_pose.pose.orientation);

  auto * map = costmap_ros_->getCostmap();
  if (!map) {
    return false;
  }
  const auto footprint = costmap_ros_->getRobotFootprint();

  const double v_fwd = std::min(escape_linear_vel_, forward_limit_ * speed_scale_);
  const double v_rev = std::min(escape_linear_vel_, std::max(reverse_limit_ * speed_scale_, 0.08));
  const double w_esc = std::min(escape_angular_vel_, max_angular_vel_);

  struct Candidate {
    double v;
    double w;
    double tie_bias;
  };
  const std::vector<Candidate> candidates = {
    {-v_rev, 0.0, 0.0},
    {-v_rev, +w_esc, 0.5},
    {-v_rev, -w_esc, 0.5},
    {+v_fwd, 0.0, 0.2},
    {+v_fwd, +w_esc, 0.7},
    {+v_fwd, -w_esc, 0.7},
    {0.0, +w_esc, 2.0},
    {0.0, -w_esc, 2.0},
  };

  constexpr int kSteps = 4;
  const double dt = escape_sim_time_ / static_cast<double>(kSteps);
  constexpr double kLethalThreshold = 254.0;

  double best_score = std::numeric_limits<double>::infinity();
  double best_v = 0.0;
  double best_w = 0.0;
  bool found = false;

  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*map->getMutex());
    unsigned int mx0 = 0, my0 = 0;
    if (!map->worldToMap(x0, y0, mx0, my0)) {
      return false;
    }
    const double cur_center_cost = static_cast<double>(map->getCost(mx0, my0));

    for (const auto & cand : candidates) {
      if (std::abs(cand.v) < 1e-4 && std::abs(cand.w) < 1e-4) {
        continue;
      }
      double x = x0;
      double y = y0;
      double yaw = yaw0;
      bool lethal_hit = false;
      double end_center_cost = cur_center_cost;
      double end_fp_cost = cur_center_cost;

      for (int i = 1; i <= kSteps; ++i) {
        x += cand.v * std::cos(yaw) * dt;
        y += cand.v * std::sin(yaw) * dt;
        yaw += cand.w * dt;

        unsigned int mx = 0, my = 0;
        if (!map->worldToMap(x, y, mx, my)) {
          lethal_hit = true;
          break;
        }
        const double cell_cost = static_cast<double>(map->getCost(mx, my));
        const double fp_cost = collision_checker_->footprintCostAtPose(x, y, yaw, footprint);
        if (!std::isfinite(fp_cost) || fp_cost < 0.0 ||
          cell_cost >= kLethalThreshold || fp_cost >= kLethalThreshold)
        {
          lethal_hit = true;
          break;
        }
        end_center_cost = cell_cost;
        end_fp_cost = fp_cost;
      }

      if (lethal_hit) {
        continue;
      }
      // Require either strictly lower center cost or clearly safe free-space exit
      if (end_center_cost > cur_center_cost + 5.0 && cur_center_cost > 10.0) {
        continue;
      }

      const double score = end_center_cost + 0.5 * end_fp_cost + cand.tie_bias;
      if (score < best_score) {
        best_score = score;
        best_v = cand.v;
        best_w = cand.w;
        found = true;
      }
    }
  }

  if (!found) {
    return false;
  }

  const double forward_cap = forward_limit_ * speed_scale_;
  const double reverse_cap = std::max(reverse_limit_ * speed_scale_, 0.08);
  escape_cmd.twist.linear.x = policy_.linear(
    best_v, forward_cap, reverse_cap, max_linear_accel_, control_duration_);
  escape_cmd.twist.linear.y = 0.0;
  escape_cmd.twist.linear.z = 0.0;
  escape_cmd.twist.angular.x = 0.0;
  escape_cmd.twist.angular.y = 0.0;
  escape_cmd.twist.angular.z = policy_.angular(
    best_w, max_angular_vel_, max_angular_accel_, control_duration_);
  escape_cmd.header.stamp = clock_->now();
  escape_cmd.header.frame_id = costmap_ros_->getBaseFrameID();
  last_linear_vel_ = escape_cmd.twist.linear.x;
  last_angular_vel_ = escape_cmd.twist.angular.z;

  RCLCPP_INFO_THROTTLE(
    logger_, *clock_, 500,
    "PurePursuitShim: gradient escape cmd v=%.3f w=%.3f (score=%.1f)",
    escape_cmd.twist.linear.x, escape_cmd.twist.angular.z, best_score);
  return true;
}

geometry_msgs::msg::TwistStamped PurePursuitShimController::boundedCommand(
  geometry_msgs::msg::TwistStamped cmd,
  const geometry_msgs::msg::PoseStamped & pose)
{
  if (policy_.blocked(estop_enabled_) || estop_epoch_.load() != observed_estop_epoch_ ||
    !costmap_ros_->isCurrent()) {return zeroCommand();}
  if (!std::isfinite(cmd.twist.linear.x) || !std::isfinite(cmd.twist.angular.z)) {
    throw nav2_core::PlannerException("nonfinite controller output");
  }
  cmd.twist.linear.y = 0;
  cmd.twist.linear.z = 0;
  cmd.twist.angular.x = 0;
  cmd.twist.angular.y = 0;
  double forward_cap = forward_limit_ * speed_scale_;
  double reverse_cap = reverse_limit_ * speed_scale_;
  if (in_pursuit_) {
    const double braking_cap = std::sqrt(2.0 * deceleration_ *
      std::max(distanceToGoal(pose) - xy_tolerance_, 0.0));
    forward_cap = std::min(forward_cap, braking_cap);
    reverse_cap = std::min(reverse_cap, braking_cap);
    if (in_final_rotation_) {
      if (allow_final_rotation_nudge_) {
        const double nudge_cap = std::max(0.0, min_approach_linear_vel_);
        forward_cap = std::min(forward_cap, nudge_cap);
        reverse_cap = std::min(reverse_cap, nudge_cap);
      } else {
        forward_cap = 0.0;
        reverse_cap = 0.0;
      }
    }
  }
  cmd.twist.linear.x = policy_.linear(cmd.twist.linear.x,
    forward_cap, reverse_cap, max_linear_accel_, control_duration_);
  cmd.twist.angular.z = policy_.angular(cmd.twist.angular.z, max_angular_vel_,
    max_angular_accel_, control_duration_);
  if (obstacle_slowdown_enabled_) {applyObstacleSlowdown(cmd, pose);}
  if (!isCollisionFree(cmd, pose)) {
    ++consecutive_collision_blocks_;
    if (escape_enabled_ && consecutive_collision_blocks_ >= 5) {
      geometry_msgs::msg::TwistStamped escape_cmd;
      if (computeInflationEscapeCommand(pose, escape_cmd)) {
        return escape_cmd;
      }
      if (consecutive_collision_blocks_ >= 15) {
        consecutive_collision_blocks_ = 0;
        throw nav2_core::PlannerException(
          "PurePursuitShim: collision-blocked >1.5s without safe escape");
      }
    }
    return zeroCommand();
  }
  consecutive_collision_blocks_ = 0;
  if (policy_.blocked(estop_enabled_) || estop_epoch_.load() != observed_estop_epoch_ ||
    !costmap_ros_->isCurrent()) {return zeroCommand();}
  cmd.header.stamp = clock_->now();
  cmd.header.frame_id = costmap_ros_->getBaseFrameID();
  last_linear_vel_ = cmd.twist.linear.x;
  last_angular_vel_ = cmd.twist.angular.z;
  return cmd;
}

void PurePursuitShimController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  if (!std::isfinite(speed_limit) || speed_limit < 0) {
    throw nav2_core::PlannerException("invalid speed limit");
  }
  // Nav2's zero sentinel removes the external speed restriction.
  if (speed_limit == 0) {speed_scale_ = 1; desired_linear_vel_ = base_desired_linear_vel_;}
  else if (percentage) {
    speed_scale_ = std::clamp(speed_limit / 100.0, 0.0, 1.0);
    desired_linear_vel_ = base_desired_linear_vel_ * speed_scale_;
  } else {
    const double largest = std::max(forward_limit_, reverse_limit_);
    speed_scale_ = largest > 0 ? std::min(1.0, speed_limit / largest) : 0;
    desired_linear_vel_ = std::min(speed_limit, base_desired_linear_vel_);
  }
  if (primary_controller_) {primary_controller_->setSpeedLimit(speed_limit, percentage);}
}

}  // namespace aid_pure_pursuit_shim_controller

PLUGINLIB_EXPORT_CLASS(
  aid_pure_pursuit_shim_controller::PurePursuitShimController,
  nav2_core::Controller)
