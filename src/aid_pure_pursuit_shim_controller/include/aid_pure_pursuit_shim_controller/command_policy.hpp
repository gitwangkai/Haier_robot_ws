#pragma once
#include <algorithm>
#include <atomic>
#include <cmath>
#include <stdexcept>
namespace aid_pure_pursuit_shim_controller {
// Independent policy used on EVERY output branch. E-stop is an event latch.
class CommandPolicy {
public:
  bool blocked(bool enabled) const {return enabled && estop_state_.load() != 0;}
  bool event(int value) {return estop_state_.exchange(value) != value;}
  void forget() {estop_state_.store(-1);}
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
  std::atomic<int> estop_state_{-1};
  bool pursuit_{false};
  double linear_{0}, angular_{0};
};
}  // namespace aid_pure_pursuit_shim_controller
