// Copyright 2026 Sflare. All rights reserved.
//
// Offline contract test for the /chassis_stop aggregator. No ROS runtime, no
// hardware, no CAN bus: it pins the state machine that the chassis driver
// relies on. Build: colcon build --packages-select robot_bringup (BUILD_TESTING
// defaults to on for plain colcon builds). Run: ./estop_state_test.

#include <cstdio>
#include <cstdlib>
#include <string>

#include "robot_bringup/can_frame_guard.hpp"
#include "robot_bringup/estop_state.hpp"

namespace
{

int g_failures = 0;

void check(bool cond, const std::string &what)
{
  if (!cond) {
    std::printf("FAIL: %s\n", what.c_str());
    ++g_failures;
  } else {
    std::printf("ok  : %s\n", what.c_str());
  }
}

void check_eq(int32_t actual, int32_t expected, const std::string &what)
{
  if (actual != expected) {
    std::printf("FAIL: %s (expected %d, got %d)\n", what.c_str(),
      static_cast<int>(expected), static_cast<int>(actual));
    ++g_failures;
  } else {
    std::printf("ok  : %s == %d\n", what.c_str(), static_cast<int>(expected));
  }
}

using robot_bringup::EstopAggregator;
using robot_bringup::kEstopPressed;
using robot_bringup::kEstopReleased;
using robot_bringup::kEstopUnknown;

// 1. Fresh node must publish unknown, and must do so exactly once.
void test_initial_state_is_unknown()
{
  EstopAggregator agg;
  check_eq(agg.value(), kEstopUnknown, "fresh aggregator is unknown");
  check(!agg.known(), "fresh aggregator reports !known");
  agg.force_next_publish();
  check(agg.take_change(), "start-up forces one publish");
  check(!agg.take_change(), "start-up publish is not repeated");
}

// 2. Pressed.
void test_pressed()
{
  EstopAggregator agg;
  agg.force_next_publish();
  agg.take_change();
  agg.set_mcu_report(1);
  check_eq(agg.value(), kEstopPressed, "mcu=1 -> pressed");
  check(agg.take_change(), "pressed is published once");
  check(!agg.take_change(), "pressed is edge triggered");
}

// 3. Release must be published (so the chassis can re-enable), and must carry
//    a cleared command state on the driver side.
void test_release()
{
  EstopAggregator agg;
  agg.force_next_publish();
  agg.set_mcu_report(1);
  agg.take_change();
  agg.set_mcu_report(0);
  check_eq(agg.value(), kEstopReleased, "mcu=0 -> released");
  check(agg.take_change(), "release is published");
}

// 4. Repeated identical reports never re-publish.
void test_repeated_state()
{
  EstopAggregator agg;
  agg.force_next_publish();
  agg.set_mcu_report(0);
  check(agg.take_change(), "first released is published");
  for (int i = 0; i < 100; ++i) {
    agg.set_mcu_report(0);
    check(!agg.take_change(), "duplicate released #" + std::to_string(i) + " suppressed");
  }
  agg.set_mcu_report(1);
  check(agg.take_change(), "press after duplicates is published");
  agg.set_mcu_report(1);
  agg.set_mcu_report(1);
  check(!agg.take_change(), "duplicate pressed suppressed");
}

// 5. Cancel: press then release in the same cycle ordering.
void test_cancel()
{
  EstopAggregator agg;
  agg.force_next_publish();
  agg.set_mcu_report(1);
  check(agg.take_change(), "press published");
  agg.set_mcu_report(0);
  check_eq(agg.value(), kEstopReleased, "cancel returns to released");
  check(agg.take_change(), "cancel published");
  // A stale press must not be able to re-block motion without a new event.
  check(!agg.take_change(), "no phantom re-publish");
}

// 6. Garbage values are treated as a press, never as release.
void test_out_of_range_is_press()
{
  const int32_t garbage[] = {2, -2, 37, 127, 255};
  for (int32_t raw : garbage) {
    EstopAggregator agg;
    agg.force_next_publish();
    agg.set_mcu_report(raw);
    check_eq(agg.value(), kEstopPressed,
      "raw=" + std::to_string(raw) + " treated as pressed");
  }
}

// 7. Unknown poisons the output even while wired charging is false.
void test_unknown_blocks()
{
  EstopAggregator agg;
  agg.force_next_publish();
  agg.set_mcu_report(0);
  agg.take_change();
  agg.set_mcu_report(kEstopUnknown);
  check_eq(agg.value(), kEstopUnknown, "unknown after known -> unknown");
  check(agg.take_change(), "unknown escalation is published");
}

// 8. Wired charging escalates a released MCU report to pressed.
void test_wired_charging_escalates()
{
  EstopAggregator agg;
  agg.force_next_publish();
  agg.set_mcu_report(0);
  agg.take_change();
  agg.set_wired_charging(true);
  check_eq(agg.value(), kEstopPressed, "released + charging -> pressed");
  check(agg.take_change(), "charging escalation published");
  agg.set_wired_charging(false);
  check_eq(agg.value(), kEstopReleased, "charging removed -> released");
  check(agg.take_change(), "charging removal published");
}

// 9. Wired charging can never clear an MCU press.
void test_wired_charging_cannot_clear_press()
{
  EstopAggregator agg;
  agg.force_next_publish();
  agg.set_wired_charging(true);
  agg.set_mcu_report(1);
  agg.take_change();
  agg.set_wired_charging(false);
  check_eq(agg.value(), kEstopPressed, "charging off does not clear a press");
  check(!agg.take_change(), "no spurious publish");
}

// 10. Unknown dominates wired charging in both directions.
void test_unknown_dominates_charging()
{
  EstopAggregator agg;
  agg.force_next_publish();
  agg.set_wired_charging(true);
  check_eq(agg.value(), kEstopUnknown, "unknown + charging -> unknown");
  agg.set_mcu_report(0);
  check_eq(agg.value(), kEstopPressed, "known released + charging -> pressed");
}


// ---------------------------------------------------------------------------
// Frame admission. These mirror the wiring in can_sensor_node: a rejected
// frame must leave the aggregated state exactly as it was.
// ---------------------------------------------------------------------------

struct FakeFrame
{
  uint32_t id{0x104};
  bool is_rtr{false};
  bool is_error{false};
  bool is_extended{false};
  uint8_t dlc{8};
  uint8_t data[8]{0, 0, 0, 0, 0, 0, 0, 0};
};

// Exactly what can_sensor_node does for 0x104: validate first, only then touch
// the state. Returns false when the frame was rejected.
bool apply_estop_frame(EstopAggregator & agg, const FakeFrame & frame)
{
  const robot_bringup::FrameVerdict verdict = robot_bringup::accept_data_frame(
    frame.id, 0x104, frame.is_rtr, frame.is_error, frame.is_extended,
    frame.dlc, 4);
  if (!verdict.accepted) {
    return false;
  }
  agg.set_mcu_report(static_cast<int32_t>(frame.data[3]));
  return true;
}

void test_well_formed_frame_is_accepted()
{
  const auto verdict = robot_bringup::accept_data_frame(0x104, 0x104, false, false, false, 8, 4);
  check(verdict.accepted, "standard 8-byte data frame for 0x104 is accepted");
  check(verdict.reason == robot_bringup::FrameReject::kAccepted, "verdict reason is accepted");
}

void test_reject_matrix()
{
  using robot_bringup::FrameReject;
  struct Case
  {
    const char *name;
    uint32_t id;
    bool rtr;
    bool error;
    bool extended;
    uint8_t dlc;
    FrameReject expected;
  };
  const Case cases[] = {
    {"wrong id", 0x105, false, false, false, 8, FrameReject::kIdMismatch},
    {"error frame", 0x104, false, true, false, 8, FrameReject::kErrorFrame},
    {"rtr frame", 0x104, true, false, false, 8, FrameReject::kRemoteRequest},
    {"extended id", 0x104, false, false, true, 8, FrameReject::kExtendedId},
    {"short payload (3)", 0x104, false, false, false, 3, FrameReject::kDlcTooShort},
    {"empty payload", 0x104, false, false, false, 0, FrameReject::kDlcTooShort},
    {"oversize dlc (9)", 0x104, false, false, false, 9, FrameReject::kDlcTooLong},
  };
  for (const auto &c : cases) {
    const auto verdict = robot_bringup::accept_data_frame(
      c.id, 0x104, c.rtr, c.error, c.extended, c.dlc, 4);
    check(!verdict.accepted, std::string("rejects ") + c.name);
    check(verdict.reason == c.expected, std::string("reason for ") + c.name);
  }
}

// A pressed chassis must stay pressed no matter what garbage arrives.
void test_bad_frames_cannot_clear_press()
{
  EstopAggregator agg;
  agg.force_next_publish();
  FakeFrame good;
  good.data[3] = 1;
  check(apply_estop_frame(agg, good), "valid press accepted");
  check(agg.take_change(), "press published");
  check_eq(agg.value(), kEstopPressed, "state is pressed");

  FakeFrame rtr;              // a remote request carries no payload at all
  rtr.is_rtr = true;
  rtr.dlc = 4;
  rtr.data[3] = 0;            // would read as released if it were trusted

  FakeFrame err;
  err.is_error = true;
  err.data[3] = 0;

  FakeFrame ext;
  ext.is_extended = true;
  ext.data[3] = 0;

  FakeFrame shortf;
  shortf.dlc = 3;
  shortf.data[3] = 0;

  FakeFrame oversize;
  oversize.dlc = 9;
  oversize.data[3] = 0;

  FakeFrame wrong_id;
  wrong_id.id = 0x105;
  wrong_id.data[3] = 0;

  const FakeFrame bad[] = {rtr, err, ext, shortf, oversize, wrong_id};
  const char *names[] = {"rtr", "error", "extended", "short", "oversize", "wrong id"};
  for (int i = 0; i < 6; ++i) {
    check(!apply_estop_frame(agg, bad[i]), std::string(names[i]) + " frame is rejected");
    check_eq(agg.value(), kEstopPressed, std::string(names[i]) + " leaves state pressed");
    check(!agg.take_change(), std::string(names[i]) + " produces no publish");
  }
}

// The same for unknown: a bad frame must not fabricate a release either.
void test_bad_frames_cannot_fabricate_release_from_unknown()
{
  EstopAggregator agg;
  agg.force_next_publish();
  check(agg.take_change(), "unknown published at start-up");
  check_eq(agg.value(), kEstopUnknown, "state is unknown");

  FakeFrame rtr;
  rtr.is_rtr = true;
  rtr.dlc = 4;
  check(!apply_estop_frame(agg, rtr), "rtr rejected while unknown");
  check_eq(agg.value(), kEstopUnknown, "unknown survives a rtr frame");
  check(!agg.take_change(), "no publish on a rejected frame");
}

// And a real frame still works in both directions after all that.
void test_real_press_and_release_still_work()
{
  EstopAggregator agg;
  agg.force_next_publish();
  FakeFrame released;
  released.data[3] = 0;
  check(apply_estop_frame(agg, released), "released frame accepted");
  check_eq(agg.value(), kEstopReleased, "state released");

  FakeFrame pressed;
  pressed.data[3] = 1;
  check(apply_estop_frame(agg, pressed), "pressed frame accepted");
  check_eq(agg.value(), kEstopPressed, "state pressed");

  check(apply_estop_frame(agg, released), "second released frame accepted");
  check_eq(agg.value(), kEstopReleased, "state released again");
}

// Wired charging escalates but never clears; a rejected charging frame must
// not drop the interlock either.
void test_wired_frame_guard_keeps_interlock()
{
  EstopAggregator agg;
  agg.force_next_publish();
  FakeFrame mcu;
  mcu.id = 0x104;
  mcu.data[3] = 0;
  apply_estop_frame(agg, mcu);
  agg.set_wired_charging(true);
  check_eq(agg.value(), kEstopPressed, "charging blocks a released MCU report");

  // 0x109 with an rtr flag must not be able to clear the interlock.
  const auto verdict = robot_bringup::accept_data_frame(0x109, 0x109, true, false, false, 8, 2);
  check(!verdict.accepted, "rtr 0x109 rejected, interlock cannot be cleared by it");
  check_eq(agg.value(), kEstopPressed, "state stays pressed");
}

}  // namespace

int main()
{
  test_initial_state_is_unknown();
  test_pressed();
  test_release();
  test_repeated_state();
  test_cancel();
  test_out_of_range_is_press();
  test_unknown_blocks();
  test_wired_charging_escalates();
  test_wired_charging_cannot_clear_press();
  test_unknown_dominates_charging();

  test_well_formed_frame_is_accepted();
  test_reject_matrix();
  test_bad_frames_cannot_clear_press();
  test_bad_frames_cannot_fabricate_release_from_unknown();
  test_real_press_and_release_still_work();
  test_wired_frame_guard_keeps_interlock();

  if (g_failures != 0) {
    std::printf("\n%d assertion(s) FAILED\n", g_failures);
    return 1;
  }
  std::printf("\nall estop_state assertions passed\n");
  return 0;
}
