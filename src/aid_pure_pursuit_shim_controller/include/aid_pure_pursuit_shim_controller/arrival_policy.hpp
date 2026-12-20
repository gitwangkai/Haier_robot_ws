#ifndef AID_PURE_PURSUIT_SHIM_CONTROLLER__ARRIVAL_POLICY_HPP_
#define AID_PURE_PURSUIT_SHIM_CONTROLLER__ARRIVAL_POLICY_HPP_

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace aid_pure_pursuit_shim_controller
{

// Update in-place final rotation state with inner-circle entry and outer hysteresis exit.
// - Enters rotation when dist_to_goal <= min(xy_stop_margin, xy_tol).
// - Exits rotation back to pure pursuit only when dist_to_goal > xy_tol + xy_rotate_exit_margin.
inline bool updateFinalRotationState(
  bool in_final_rotation,
  double dist_to_goal,
  double xy_tol,
  double xy_stop_margin,
  double xy_rotate_exit_margin)
{
  if (!std::isfinite(dist_to_goal) || !std::isfinite(xy_tol) ||
    !std::isfinite(xy_stop_margin) || !std::isfinite(xy_rotate_exit_margin))
  {
    throw std::invalid_argument("nonfinite final rotation parameter");
  }
  const double stop_dist = std::min(xy_stop_margin, xy_tol);
  if (in_final_rotation) {
    return dist_to_goal <= xy_tol + xy_rotate_exit_margin;
  }
  return dist_to_goal <= stop_dist;
}

// Compute linear braking speed cap aligned to the inner stop circle (with 0.5x soft-landing
// offset) while keeping a minimum crawling speed floor until entering brake_target.
inline double computeLinearBrakingCap(
  double dist_to_goal,
  double xy_tol,
  double xy_stop_margin,
  double deceleration,
  double min_approach_linear_vel)
{
  if (!std::isfinite(dist_to_goal) || !std::isfinite(xy_tol) ||
    !std::isfinite(xy_stop_margin) || !std::isfinite(deceleration) ||
    !std::isfinite(min_approach_linear_vel))
  {
    throw std::invalid_argument("nonfinite linear braking parameter");
  }
  const double brake_target = std::min(xy_stop_margin, xy_tol);
  const double rem_dist = std::max(dist_to_goal - brake_target * 0.5, 0.0);
  double braking_cap = std::sqrt(2.0 * deceleration * rem_dist);
  if (dist_to_goal > brake_target) {
    braking_cap = std::max(braking_cap, min_approach_linear_vel);
  }
  return braking_cap;
}

// Compute non-negative angular speed magnitude for in-place goal heading alignment:
// min(proportional, kinematic braking envelope, max_angular_vel), floored by
// min_rotate_angular_vel outside the fine deadband (default 0.015 rad ~= 0.86 deg).
inline double computeRotateToGoalAngularMag(
  double diff_yaw,
  double rotate_gain,
  double angular_deceleration,
  double max_angular_vel,
  double min_rotate_angular_vel,
  double rotate_deadband_rad = 0.015)
{
  if (!std::isfinite(diff_yaw) || !std::isfinite(rotate_gain) ||
    !std::isfinite(angular_deceleration) || !std::isfinite(max_angular_vel) ||
    !std::isfinite(min_rotate_angular_vel) || !std::isfinite(rotate_deadband_rad))
  {
    throw std::invalid_argument("nonfinite rotate angular parameter");
  }
  const double abs_yaw = std::abs(diff_yaw);
  if (abs_yaw <= rotate_deadband_rad) {
    return 0.0;
  }
  const double p_w = abs_yaw * rotate_gain;
  const double brake_w = std::sqrt(2.0 * angular_deceleration * abs_yaw);
  double mag_w = std::min({p_w, brake_w, max_angular_vel});
  mag_w = std::min(std::max(mag_w, min_rotate_angular_vel), max_angular_vel);
  return mag_w;
}

// Compute single-step signed angular velocity command for in-place heading alignment.
// Accelerating or reversing direction respects max_angular_accel * control_duration;
// decelerating in the same direction directly follows the braking envelope so acceleration
// limits never lag braking and cause overshoot.
inline double computeRotateToGoalAngularStep(
  double diff_yaw,
  double last_angular_vel,
  double rotate_gain,
  double angular_deceleration,
  double max_angular_vel,
  double min_rotate_angular_vel,
  double max_angular_accel,
  double control_duration,
  double rotate_deadband_rad = 0.015)
{
  const double mag_w = computeRotateToGoalAngularMag(
    diff_yaw, rotate_gain, angular_deceleration, max_angular_vel,
    min_rotate_angular_vel, rotate_deadband_rad);
  const double target_w = (mag_w > 0.0) ? std::copysign(mag_w, diff_yaw) : 0.0;
  const double max_w_step = max_angular_accel * control_duration;
  if (std::abs(target_w) < std::abs(last_angular_vel) &&
    target_w * last_angular_vel >= 0.0)
  {
    return target_w;
  }
  return std::clamp(
    target_w, last_angular_vel - max_w_step, last_angular_vel + max_w_step);
}

}  // namespace aid_pure_pursuit_shim_controller

#endif  // AID_PURE_PURSUIT_SHIM_CONTROLLER__ARRIVAL_POLICY_HPP_
