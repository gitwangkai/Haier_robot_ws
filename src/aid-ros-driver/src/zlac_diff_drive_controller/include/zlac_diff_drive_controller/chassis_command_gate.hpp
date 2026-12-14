// Copyright 2026 Sflare. All rights reserved.
//
// Chassis command gate: the emergency-stop state machine and the motion
// interlock, separated from the ROS node so that it can be exercised against a
// simulated motor without a CAN bus and without commanding a real robot.
//
// The behaviour here is a line-by-line extraction of what
// differential_drive_node.cpp used to do inline. Three contract points matter:
//   * "unknown" (-1) blocks motion but does NOT release the motor -- releasing
//     the shaft is a reaction to a confirmed press, not to a missing report
//   * a release never replays the pre-stop command: the caller resets its
//     command state, and nothing in this class re-issues a non-zero velocity
//   * the shaft freed by the e-stop braking window is re-armed on release.
//     A shaft freed deliberately by the operator's release service stays free.
//     Without this distinction a press longer than brake_duration_s_ leaves
//     the robot free-rolling forever, because no set_motor_mode call follows
//     an ordinary button press in the field.

#ifndef ZLAC_DIFF_DRIVE_CONTROLLER__CHASSIS_COMMAND_GATE_HPP_
#define ZLAC_DIFF_DRIVE_CONTROLLER__CHASSIS_COMMAND_GATE_HPP_

#include <cstdint>

namespace zlac_diff_drive
{

constexpr uint8_t kModePosition = 0x01;
constexpr uint8_t kModeVelocity = 0x03;
constexpr uint8_t kModeTorque = 0x04;

/// The only motor capabilities the gate needs. The real implementation wraps
/// ZLAC8015D; tests supply a recording mock.
class MotorPort
{
public:
  virtual ~MotorPort() = default;
  virtual bool set_mode(uint8_t mode) = 0;
  virtual bool enable() = 0;
  virtual bool disable() = 0;
  virtual bool set_velocity(int16_t left, int16_t right) = 0;
};

enum class GateEvent
{
  kNone = 0,
  kPressIgnoredAlreadyActive,
  kPressWhileReleased,
  kBrakingStarted,
  kModeSwitchFailed,
  kBrakingTick,
  kMotorReleasedByTimeout,
  kReleaseWhileMotorReleased,
  kReleased,
  kRestoreModeFailed,
  kRestoreEnableFailed,
};

const char * to_string(GateEvent event);

class CommandGate
{
public:
  CommandGate(MotorPort & motor, double brake_duration_s);

  /// Feed one /chassis_stop value. -1 (unknown) and every non-zero value are
  /// treated as a press; only an exact 0 may release.
  GateEvent on_report(int32_t value, double now_s);

  /// Control-loop tick. Drives the zero-velocity braking window and the final
  /// disable.
  GateEvent tick(double now_s);

  /// The single predicate every command path must consult.
  bool motion_allowed() const {return !estop_active_ && !motor_released_;}

  bool estop_active() const {return estop_active_;}
  bool motor_released() const {return motor_released_;}
  bool braking() const {return estop_braking_;}
  bool release_from_estop() const {return release_from_estop_;}
  uint8_t mode_before_estop() const {return mode_before_estop_;}

  /// The node owns the actual mode (it also resets its control timer when the
  /// mode changes), so it reports the current one here instead of the gate
  /// poking at the driver.
  void note_current_mode(uint8_t mode) {current_mode_ = mode;}

  /// A successful mode switch re-enables the drive, so the "shaft is free"
  /// state no longer holds. Mirrors the old inline `motor_released_ = false`.
  void clear_motor_released() {motor_released_ = false; release_from_estop_ = false;}

  /// The release service disables the drive on purpose; the gate has to know
  /// so it will not re-enable the shaft behind the operator's back. Marking the
  /// origin as "operator" is what keeps a later 0 report from re-arming it.
  void force_motor_released()
  {
    motor_released_ = true;
    estop_braking_ = false;
    release_from_estop_ = false;
  }

private:
  MotorPort & motor_;
  double brake_duration_s_;

  bool estop_active_{true};
  bool estop_braking_{false};
  bool motor_released_{false};
  /// True only when the braking window (an e-stop / lost-release fail-safe)
  /// disabled the drive. A deliberate operator release sets it false.
  bool release_from_estop_{false};
  uint8_t current_mode_{kModeVelocity};
  uint8_t mode_before_estop_{kModeVelocity};
  double brake_start_s_{0.0};
};

}  // namespace zlac_diff_drive

#endif  // ZLAC_DIFF_DRIVE_CONTROLLER__CHASSIS_COMMAND_GATE_HPP_
