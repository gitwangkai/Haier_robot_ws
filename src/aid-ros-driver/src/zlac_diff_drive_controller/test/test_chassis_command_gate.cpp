// Copyright 2026 Sflare. All rights reserved.
//
// Offline contract test for the chassis emergency-stop gate. The gate is the
// exact state machine differential_drive_node delegates to; the motor here is
// a recording mock, so no CAN bus and no robot are involved.
//
// What is pinned:
//   * startup unknown blocks motion without releasing the shaft
//   * loss of known release (0 -> -1) follows the fail-safe braking path
//   * a confirmed press runs zero-velocity braking and then disables the drive
//   * a release re-enables, and never replays the pre-stop velocity
//   * repeated reports do not re-trigger a braking cycle
//   * a press while already released does not re-enable anything

#include <cstdio>
#include <string>
#include <vector>

#include "zlac_diff_drive_controller/chassis_command_gate.hpp"

namespace
{

int g_failures = 0;

void check(bool cond, const std::string & what)
{
  if (!cond) {
    std::printf("FAIL: %s\n", what.c_str());
    ++g_failures;
  } else {
    std::printf("ok  : %s\n", what.c_str());
  }
}

struct Call
{
  std::string op;
  int a{0};
  int b{0};
};

class MockMotor : public zlac_diff_drive::MotorPort
{
public:
  bool set_mode(uint8_t mode) override
  {
    calls.push_back({"set_mode", mode, 0});
    return mode_ok;
  }
  bool enable() override
  {
    calls.push_back({"enable", 0, 0});
    return enable_ok;
  }
  bool disable() override
  {
    calls.push_back({"disable", 0, 0});
    return disable_ok;
  }
  bool set_velocity(int16_t left, int16_t right) override
  {
    calls.push_back({"set_velocity", left, right});
    return velocity_ok;
  }

  int count(const std::string & op) const
  {
    int n = 0;
    for (const auto & c : calls) {
      if (c.op == op) {++n;}
    }
    return n;
  }

  bool any_nonzero_velocity_since(std::size_t from) const
  {
    for (std::size_t i = from; i < calls.size(); ++i) {
      if (calls[i].op == "set_velocity" && (calls[i].a != 0 || calls[i].b != 0)) {
        return true;
      }
    }
    return false;
  }

  void clear() {calls.clear();}

  std::vector<Call> calls;
  bool mode_ok{true};
  bool enable_ok{true};
  bool disable_ok{true};
  bool velocity_ok{true};
};

using zlac_diff_drive::CommandGate;
using zlac_diff_drive::GateEvent;

// A fresh gate starts blocked (the driver does too) and must not touch the
// motor just because a report arrived.
void test_start_blocked_and_unknown_does_not_release_shaft()
{
  MockMotor motor;
  CommandGate gate(motor, 1.0);

  check(!gate.motion_allowed(), "gate starts blocked");
  check(gate.estop_active(), "gate starts in emergency state");
  check(!gate.motor_released(), "shaft is not released at start-up");

  const auto event = gate.on_report(-1, 0.0);
  check(event == GateEvent::kPressIgnoredAlreadyActive, "unknown while already active is a no-op");
  check(motor.calls.empty(), "unknown produces no motor traffic");
  check(!gate.motor_released(), "unknown never releases the shaft");
}

// Press: zero-velocity braking for the configured window, then disable.
void test_press_brakes_then_disables()
{
  MockMotor motor;
  CommandGate gate(motor, 1.0);

  gate.on_report(0, 0.0);           // release first so a press is a transition
  motor.clear();

  const auto press = gate.on_report(1, 10.0);
  check(press == GateEvent::kBrakingStarted, "press starts braking");
  check(gate.estop_active(), "press blocks motion");
  check(!gate.motion_allowed(), "motion not allowed while pressed");
  check(motor.count("set_velocity") == 1, "press commands exactly one zero velocity");
  check(!motor.any_nonzero_velocity_since(0), "press never commands a non-zero velocity");

  check(gate.tick(10.3) == GateEvent::kBrakingTick, "mid-window tick keeps braking");
  check(!motor.any_nonzero_velocity_since(0), "braking tick is zero velocity");

  check(gate.tick(11.1) == GateEvent::kMotorReleasedByTimeout, "window expiry disables the drive");
  check(motor.count("disable") == 1, "exactly one disable");
  check(gate.motor_released(), "shaft is released after braking");
  check(!gate.motion_allowed(), "released shaft still blocks motion");

  const std::size_t mark = motor.calls.size();
  check(gate.tick(12.0) == GateEvent::kNone, "later ticks are quiet");
  check(motor.calls.size() == mark, "no further motor traffic");
}

// Release after a press: mode restored, re-enabled, and no velocity replay.
void test_release_restores_without_replaying_velocity()
{
  MockMotor motor;
  CommandGate gate(motor, 1.0);

  gate.on_report(0, 0.0);
  gate.on_report(1, 5.0);
  gate.tick(6.5);                    // completes braking, shaft released

  check(gate.motor_released(), "shaft released after the braking window");
  const std::size_t mark = motor.calls.size();

  const auto release = gate.on_report(0, 7.0);
  check(release == GateEvent::kReleaseWhileMotorReleased,
    "release while the shaft is free does not re-enable it");
  check(!gate.estop_active(), "gate opens");
  check(!gate.motion_allowed(), "a released shaft still blocks motion until a mode switch");
  check(!motor.any_nonzero_velocity_since(mark), "release never replays the old velocity");
}

// Release from the braking phase (not yet disabled): restore mode + enable.
void test_release_during_braking_restores_mode()
{
  MockMotor motor;
  CommandGate gate(motor, 5.0);

  gate.on_report(0, 0.0);
  gate.on_report(1, 10.0);           // braking starts, window is 5 s
  check(gate.braking(), "braking phase active");

  const std::size_t mark = motor.calls.size();
  const auto release = gate.on_report(0, 11.0);
  check(release == GateEvent::kReleased, "release during braking restores the mode");
  check(gate.motion_allowed(), "motion allowed after a clean release");
  check(!gate.estop_active(), "gate no longer blocks");
  check(motor.count("enable") >= 1, "drive re-enabled");
  check(!motor.any_nonzero_velocity_since(mark), "release did not command any velocity");
}

// Repeated identical reports must not restart the braking cycle.
void test_duplicate_press_is_idempotent()
{
  MockMotor motor;
  CommandGate gate(motor, 1.0);

  gate.on_report(0, 0.0);
  gate.on_report(1, 10.0);
  const int set_mode_after_press = motor.count("set_mode");
  const int velocity_after_press = motor.count("set_velocity");

  for (int i = 0; i < 20; ++i) {
    check(gate.on_report(1, 10.0 + i * 0.01) == GateEvent::kPressIgnoredAlreadyActive,
      "duplicate press #" + std::to_string(i) + " ignored");
  }
  check(motor.count("set_mode") == set_mode_after_press, "no repeated mode switch");
  check(motor.count("set_velocity") == velocity_after_press, "no repeated spill of zero velocity");
}

// A press while the shaft is already free must not try to brake a free shaft.
void test_press_while_released()
{
  MockMotor motor;
  CommandGate gate(motor, 1.0);

  gate.on_report(0, 0.0);              // stop cleared, drive enabled
  gate.force_motor_released();         // operator parks via the release service
  check(gate.motor_released(), "shaft released by the service");

  motor.clear();
  const auto event = gate.on_report(1, 3.0);
  check(event == GateEvent::kPressWhileReleased, "press while released is recognised");
  check(motor.count("set_velocity") == 0, "no braking attempted on a free shaft");
  check(motor.count("disable") == 0, "no second disable");
  check(!gate.motion_allowed(), "still blocked");
}

// A failed mode switch must fail closed: disable and stay blocked.
void test_failed_mode_switch_fails_closed()
{
  MockMotor motor;
  CommandGate gate(motor, 1.0);

  gate.on_report(0, 0.0);              // clean start: stop cleared
  motor.mode_ok = false;               // the drive now refuses mode switches
  motor.clear();

  const auto event = gate.on_report(1, 1.0);
  check(event == GateEvent::kModeSwitchFailed, "mode switch failure reported");
  check(gate.estop_active(), "still blocked after a failure");
  check(motor.count("disable") == 1, "drive disabled as a fallback");
  check(!motor.any_nonzero_velocity_since(0), "nothing was commanded");
}

// The release service disables the drive behind the gate's back; the gate has
// to honour that and not re-enable on the next report.
void test_forced_release_is_respected()
{
  MockMotor motor;
  CommandGate gate(motor, 1.0);
  gate.on_report(0, 0.0);
  gate.on_report(1, 1.0);        // emergency stop active
  check(gate.estop_active(), "stop is active");

  // The "release" service disables the drive while the stop is still latched.
  gate.force_motor_released();
  check(gate.motor_released(), "forced release recorded");
  check(!gate.motion_allowed(), "forced release blocks motion");

  motor.clear();
  check(gate.on_report(0, 2.0) == GateEvent::kReleaseWhileMotorReleased,
    "release report does not re-enable a deliberately freed shaft");
  check(gate.motor_released(), "shaft stays free");
  check(!gate.motion_allowed(), "still no motion: shaft is free");
  check(motor.count("enable") == 0, "no enable after a forced release");
}

// A successful mode switch clears the released state (mirrors setMotorMode).
void test_clear_released_after_mode_switch()
{
  MockMotor motor;
  CommandGate gate(motor, 1.0);
  gate.on_report(0, 0.0);
  gate.on_report(1, 1.0);        // stop active
  gate.force_motor_released();   // release service
  check(gate.motor_released(), "released flag set");
  gate.on_report(0, 2.0);        // operator clears the stop
  gate.clear_motor_released();   // then a mode switch re-enables the drive
  check(!gate.motor_released(), "released flag cleared");
  check(gate.motion_allowed(), "motion allowed again");
}

}  // namespace

int main()
{
  {
    MockMotor motor;
    zlac_diff_drive::CommandGate gate(motor, 1.0);
    gate.on_report(0, 0.0);
    gate.on_report(-1, 1.0);
    check(!gate.motion_allowed(), "loss of known release blocks motion");
    check(!motor.any_nonzero_velocity_since(0), "unknown transition never commands motion");
    gate.tick(2.1);
    check(motor.count("disable") == 1, "unknown after release disables after braking");
  }
  test_start_blocked_and_unknown_does_not_release_shaft();
  test_press_brakes_then_disables();
  test_release_restores_without_replaying_velocity();
  test_release_during_braking_restores_mode();
  test_duplicate_press_is_idempotent();
  test_press_while_released();
  test_failed_mode_switch_fails_closed();
  test_forced_release_is_respected();
  test_clear_released_after_mode_switch();

  if (g_failures != 0) {
    std::printf("\n%d assertion(s) FAILED\n", g_failures);
    return 1;
  }
  std::printf("\nall chassis_command_gate assertions passed\n");
  return 0;
}
