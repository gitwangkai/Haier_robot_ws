// Copyright 2026 Sflare. All rights reserved.
//
// Offline contract test for the /chassis_stop aggregator. No ROS runtime, no
// hardware, no CAN bus: it pins the state machine that the chassis driver
// relies on. Build: colcon build --packages-select robot_bringup (BUILD_TESTING
// defaults to on for plain colcon builds). Run: ./estop_state_test.

#include <cstdio>
#include <cstdlib>
#include <string>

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

  if (g_failures != 0) {
    std::printf("\n%d assertion(s) FAILED\n", g_failures);
    return 1;
  }
  std::printf("\nall estop_state assertions passed\n");
  return 0;
}
