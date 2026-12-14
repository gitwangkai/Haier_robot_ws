// Copyright 2026 Sflare. All rights reserved.

#include "zlac_diff_drive_controller/chassis_command_gate.hpp"

namespace zlac_diff_drive
{

const char * to_string(GateEvent event)
{
  switch (event) {
    case GateEvent::kNone:
      return "none";
    case GateEvent::kPressIgnoredAlreadyActive:
      return "press ignored (already active)";
    case GateEvent::kPressWhileReleased:
      return "press while motor already released";
    case GateEvent::kBrakingStarted:
      return "braking started";
    case GateEvent::kModeSwitchFailed:
      return "velocity-mode switch failed during press";
    case GateEvent::kBrakingTick:
      return "braking";
    case GateEvent::kMotorReleasedByTimeout:
      return "braking complete, motor released";
    case GateEvent::kReleaseWhileMotorReleased:
      return "released while motor stays released";
    case GateEvent::kReleased:
      return "released, mode restored";
    case GateEvent::kRestoreModeFailed:
      return "restore mode failed";
    case GateEvent::kRestoreEnableFailed:
      return "restore enable failed";
  }
  return "unknown";
}

CommandGate::CommandGate(MotorPort & motor, double brake_duration_s)
: motor_(motor), brake_duration_s_(brake_duration_s)
{
}

GateEvent CommandGate::on_report(int32_t value, double now_s)
{
  if (value != 0) {
    // -1 (unknown) and any non-zero report mean "do not move". The driver
    // already starts in this state, so a press before the first release is a
    // no-op rather than a second braking cycle.
    if (estop_active_) {
      return GateEvent::kPressIgnoredAlreadyActive;
    }

    mode_before_estop_ = current_mode_;
    estop_active_ = true;

    if (motor_released_) {
      estop_braking_ = false;
      return GateEvent::kPressWhileReleased;
    }

    estop_braking_ = true;
    brake_start_s_ = now_s;

    if (!motor_.set_mode(kModeVelocity)) {
      estop_braking_ = false;
      motor_.disable();
      return GateEvent::kModeSwitchFailed;
    }

    motor_.set_velocity(0, 0);
    return GateEvent::kBrakingStarted;
  }

  // value == 0: the only path that may clear the block.
  if (!estop_active_) {
    return GateEvent::kNone;
  }

  estop_braking_ = false;

  if (motor_released_) {
    if (!release_from_estop_) {
      // The operator parked the shaft deliberately (set_motor_mode "release").
      // A raw /chassis_stop 0 is not an instruction to re-arm it.
      estop_active_ = false;
      return GateEvent::kReleaseWhileMotorReleased;
    }

    // The braking window disabled the drive. Restore the pre-stop mode and
    // re-enable it, otherwise a press longer than brake_duration_s_ leaves the
    // robot free-rolling after the button is released: there is no automatic
    // set_motor_mode call in the field, so the only observed behaviour is
    // "e-stop does not work, the robot can still be pushed forever".
    // Re-arming only restores holding torque; no velocity is replayed here and
    // the node resets its command state in the kReleased branch.
    if (!motor_.set_mode(mode_before_estop_)) {
      return GateEvent::kRestoreModeFailed;
    }
    if (!motor_.enable()) {
      return GateEvent::kRestoreEnableFailed;
    }
    motor_released_ = false;
    release_from_estop_ = false;
    current_mode_ = mode_before_estop_;
    estop_active_ = false;
    return GateEvent::kReleased;
  }

  if (!motor_.set_mode(mode_before_estop_)) {
    return GateEvent::kRestoreModeFailed;
  }
  // set_mode is a no-op when the mode is unchanged, so velocity mode has to be
  // enabled explicitly before the gate opens.
  if (mode_before_estop_ == kModeVelocity && !motor_.enable()) {
    return GateEvent::kRestoreEnableFailed;
  }

  current_mode_ = mode_before_estop_;
  estop_active_ = false;
  return GateEvent::kReleased;
}

GateEvent CommandGate::tick(double now_s)
{
  if (estop_active_) {
    if (!estop_braking_) {
      return GateEvent::kNone;
    }

    if ((now_s - brake_start_s_) < brake_duration_s_) {
      // Keep commanding zero during the braking window; never re-issue a
      // non-zero target here.
      motor_.set_velocity(0, 0);
      return GateEvent::kBrakingTick;
    }

    if (!motor_.disable()) {
      return GateEvent::kNone;
    }

    estop_braking_ = false;
    motor_released_ = true;
    release_from_estop_ = true;
    return GateEvent::kMotorReleasedByTimeout;
  }

  return GateEvent::kNone;
}

}  // namespace zlac_diff_drive
