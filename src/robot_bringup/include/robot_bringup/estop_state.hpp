// Copyright 2026 Sflare. All rights reserved.
//
// Single source of truth for the /chassis_stop safety value.
//
// Wire encoding (std_msgs/Int32), shared by can_sensor_node (producer) and
// the chassis driver (consumer):
//
//   -1  unknown   no trustworthy MCU report yet  -> motion MUST stay blocked
//    0  released  safe to move
//    1  pressed   emergency stop active
//
// The chassis driver treats every non-zero value as "pressed" (fail-safe), so
// -1 needs no special handling there; it is kept distinct so that the state can
// be diagnosed from the topic alone.

#ifndef ROBOT_BRINGUP__ESTOP_STATE_HPP_
#define ROBOT_BRINGUP__ESTOP_STATE_HPP_

#include <cstdint>

namespace robot_bringup
{

enum EstopCode : int32_t
{
  kEstopUnknown = -1,
  kEstopReleased = 0,
  kEstopPressed = 1,
};

/// Combines the two real safety inputs into the value the chassis consumes.
///
/// Rules, in priority order:
///   1. no MCU report yet (unknown)  -> unknown   (blocks motion)
///   2. MCU reports pressed         -> pressed
///   3. MCU released + wired charge -> pressed   (do not drive off the cable)
///   4. otherwise                   -> released
///
/// The output is edge triggered: `take_change()` returns true once per distinct
/// value, so repeated identical reports never re-publish. Wired charging can
/// only escalate to pressed; it can never clear an MCU press.
class EstopAggregator
{
public:
  void set_mcu_report(int32_t raw)
  {
    if (raw == kEstopUnknown) {
      mcu_ = kEstopUnknown;
    } else if (raw == 0) {
      mcu_ = kEstopReleased;
    } else {
      // Any non-zero value, including out-of-range garbage, is a press.
      mcu_ = kEstopPressed;
    }
    recompute();
  }

  void set_wired_charging(bool charging)
  {
    charging_ = charging;
    recompute();
  }

  int32_t value() const {return output_;}
  int32_t mcu_report() const {return mcu_;}
  bool wired_charging() const {return charging_;}
  bool known() const {return output_ != kEstopUnknown;}

  /// True exactly once per distinct output value.
  bool take_change()
  {
    if (output_ == published_) {
      return false;
    }
    published_ = output_;
    return true;
  }

  /// Forces the next take_change() to report, used at start-up so that a
  /// late-joining transient_local subscriber still receives the fail-safe
  /// value instead of nothing at all.
  void force_next_publish() {published_ = kNotPublished;}

private:
  static constexpr int32_t kNotPublished = 0x7fffffff;

  void recompute()
  {
    if (mcu_ == kEstopUnknown) {
      output_ = kEstopUnknown;
    } else if (mcu_ == kEstopPressed) {
      output_ = kEstopPressed;
    } else {
      output_ = charging_ ? kEstopPressed : kEstopReleased;
    }
  }

  int32_t mcu_{kEstopUnknown};
  bool charging_{false};
  int32_t output_{kEstopUnknown};
  int32_t published_{kNotPublished};
};

}  // namespace robot_bringup

#endif  // ROBOT_BRINGUP__ESTOP_STATE_HPP_
