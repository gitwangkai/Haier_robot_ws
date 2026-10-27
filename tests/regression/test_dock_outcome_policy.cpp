// Behavioural regression for the two docking decisions Codex flagged as
// "static only" in G2 rework_v1/v2:
//
//   * undock result handling  (auto_docking.cpp: does the robot treat this as a
//     completed undock?)
//   * charging-hold yield     (docking_server.cpp: does holding stop when a new
//     navigation goal arrives, and does a finite timeout end it?)
//
// This is a BEHAVIOURAL test of the decision functions, not a grep. It compiles
// the same headers the production sources include, so the logic under test is the
// logic that ships. What it does NOT cover - and the evidence says so - is the ROS
// glue around them: creating the action client, spinning futures, receiving
// goal_pose, the timer and the velocity publisher. Those still need a live graph.
//
// Build/run: tests/regression/run_tests.sh
#include <cstdio>
#include <string>

#include "robot_bringup/undock_result_policy.hpp"
#include "opennav_docking/charging_hold_policy.hpp"

namespace udp = robot_bringup::dock_policy;
namespace hlp = opennav_docking::hold_policy;

static int failures = 0;

static void check(bool condition, const std::string & label)
{
  if (condition) {
    std::printf("  PASS  %s\n", label.c_str());
  } else {
    std::printf("  FAIL  %s\n", label.c_str());
    ++failures;
  }
}

static bool undock_ok(bool code, bool has_result, bool success)
{
  return udp::UndockResultIsSuccess(udp::UndockResultView{code, has_result, success});
}

int main()
{
  std::printf("dock outcome policy (behavioural, headers compiled directly)\n");

  // ---------------------------------------------------------------- undock
  check(undock_ok(true, true, true), "U1 succeeded + result + success -> success");
  check(!undock_ok(true, true, false), "U2 succeeded + result + success=false -> failure");
  check(!undock_ok(true, false, false), "U3 succeeded + null result -> failure");
  check(!undock_ok(true, false, true), "U4 succeeded + null result (bogus success) -> failure");
  check(!undock_ok(false, true, true), "U5 aborted/cancelled + result + success -> failure");
  check(!undock_ok(false, true, false), "U6 aborted/cancelled + result + !success -> failure");
  check(!undock_ok(false, false, false), "U7 aborted/cancelled + null result -> failure");
  check(!undock_ok(false, false, true), "U8 aborted/cancelled + null result (bogus) -> failure");

  // Exhaustive: exactly one of the eight combinations may be a success.
  int successes = 0;
  for (int code = 0; code < 2; ++code) {
    for (int has = 0; has < 2; ++has) {
      for (int ok = 0; ok < 2; ++ok) {
        if (undock_ok(code != 0, has != 0, ok != 0)) {
          ++successes;
        }
      }
    }
  }
  check(successes == 1, "U9 exactly one of the 8 combinations is a success");

  // A null result must never be dereferenced by the caller: the view is built
  // with `has_result && result->success`, so U3/U4/U8 encode that contract.
  check(!undock_ok(true, false, false), "U10 null result can never pass (no deref path)");

  // ------------------------------------------------------- hold: yield
  check(hlp::ShouldYieldOnNewGoal(true), "Y1 holding active -> yield");
  check(!hlp::ShouldYieldOnNewGoal(false), "Y2 not holding -> nothing to yield");

  // ----------------------------------------------------- hold: timeout
  check(!hlp::HoldingHasExpired(false, 180.0, 1000.0), "T1 not holding -> never expired");
  check(hlp::HoldingHasExpired(true, 180.0, 180.5), "T2 holding + elapsed > timeout -> expired");
  check(!hlp::HoldingHasExpired(true, 180.0, 180.0), "T3 elapsed == timeout -> not yet (strict >)");
  check(!hlp::HoldingHasExpired(true, 180.0, 179.9), "T4 elapsed < timeout -> not expired");
  // The factory value 0.0 meant "press indefinitely"; it must never be read as
  // "expired immediately", which would drop the hold on the first tick.
  check(!hlp::HoldingHasExpired(true, 0.0, 1e9), "T5 timeout 0.0 means no timeout, not immediate expiry");
  check(!hlp::HoldingHasExpired(true, -1.0, 1e9), "T6 negative timeout is treated as no timeout");
  // A finite timeout must actually fire, otherwise the hold would press forever.
  check(hlp::HoldingHasExpired(true, 0.1, 0.2), "T7 short finite timeout fires");
  // Yield and expiry are independent: yielding on a new goal must not depend on
  // the timeout expiring first.
  check(
    hlp::ShouldYieldOnNewGoal(true) && !hlp::HoldingHasExpired(true, 180.0, 1.0),
    "T8 yield happens before the timeout can expire");

  std::printf("dock outcome policy: %s (%d failure(s))\n",
    failures == 0 ? "PASS" : "FAIL", failures);
  return failures == 0 ? 0 : 1;
}
