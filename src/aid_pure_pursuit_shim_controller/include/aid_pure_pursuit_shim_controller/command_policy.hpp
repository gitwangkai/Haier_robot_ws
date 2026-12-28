#pragma once
#include <algorithm>
#include <atomic>
#include <cmath>
#include <stdexcept>
namespace aid_pure_pursuit_shim_controller {
// Independent policy used on EVERY output branch. E-stop is an event latch.
class CommandPolicy {
public:
  bool blocked(bool enabled) const {return enabled && estop_state_.load() > 0;}
  bool event(int value) {return estop_state_.exchange(value) != value;}
  void forget() {estop_state_.store(0);}
  bool pursuit(double distance, double enter, double hysteresis) {
    if (!std::isfinite(distance)) {throw std::invalid_argument("nonfinite goal distance");}
    if (pursuit_) {if (distance > enter + hysteresis) {pursuit_ = false;}}
    else if (distance <= enter) {pursuit_ = true;}
    return pursuit_;
  }
  void reset() {pursuit_ = false; linear_ = 0; angular_ = 0;}
  double linear(double target, double forward, double reverse, double accel, double dt) {
    const double bounded = std::clamp(target, -reverse, forward);
    // Final hard cap wins when a new limit is below the previous command.
    linear_ = std::clamp(std::clamp(bounded, linear_ - accel * dt,
      linear_ + accel * dt), -reverse, forward);
    return linear_;
  }
  double angular(double target, double cap, double accel, double dt) {
    angular_ = std::clamp(std::clamp(target, angular_ - accel * dt,
      angular_ + accel * dt), -cap, cap);
    return angular_;
  }
private:
  std::atomic<int> estop_state_{0};
  bool pursuit_{false};
  double linear_{0}, angular_{0};
};

enum class FinalRotationMode {
  kPursuit,
  kRotateInPlace,
  kNudgeForward,
  kNudgeReverse
};

// Hysteresis helper for goal-circle rotation so minor rotation wobble past
// xy_tolerance does not ping-pong between rotating to goal_yaw and aligning
// to the goal position (>90 deg bearing chatter).
inline FinalRotationMode evaluateFinalRotation(
  bool currently_in_final_rotation,
  double dist_to_goal,
  double xy_tolerance,
  double exit_hysteresis,
  double abs_yaw_error,
  double yaw_tolerance,
  double goal_x_in_base,
  double min_nudge_dx = 0.01)
{
  if (!std::isfinite(dist_to_goal) || !std::isfinite(xy_tolerance) ||
    !std::isfinite(exit_hysteresis) || !std::isfinite(abs_yaw_error) ||
    !std::isfinite(yaw_tolerance) || !std::isfinite(goal_x_in_base) ||
    xy_tolerance < 0.0 || exit_hysteresis < 0.0 || yaw_tolerance < 0.0)
  {
    throw std::invalid_argument("invalid final rotation hysteresis inputs");
  }
  if (dist_to_goal <= xy_tolerance) {
    return FinalRotationMode::kRotateInPlace;
  }
  if (!currently_in_final_rotation || dist_to_goal > xy_tolerance + exit_hysteresis) {
    return FinalRotationMode::kPursuit;
  }
  if (abs_yaw_error > yaw_tolerance) {
    return FinalRotationMode::kRotateInPlace;
  }
  if (goal_x_in_base > min_nudge_dx) {
    return FinalRotationMode::kNudgeForward;
  }
  if (goal_x_in_base < -min_nudge_dx) {
    return FinalRotationMode::kNudgeReverse;
  }
  // Goal is strictly lateral outside xy_tolerance even when aligned to goal_yaw;
  // fall back to pursuit instead of deadlocking at zero velocity.
  return FinalRotationMode::kPursuit;
}
}  // namespace aid_pure_pursuit_shim_controller
