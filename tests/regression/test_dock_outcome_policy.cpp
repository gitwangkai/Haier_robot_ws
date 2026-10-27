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

  // ============================================ undock action cancel / timeout
  // These drive ClassifyUndockCall(), the function Undock() now delegates to.
  // The point of interest: "we stopped waiting" must not silently mean "the
  // robot stopped undocking" - a live goal has to be cancelled explicitly.
  {
    const auto call = [](bool srv, bool sent, bool acc, bool got, bool code, bool has,
                         bool ok) {
        return udp::ClassifyUndockCall(udp::UndockCallView{
          srv, sent, acc, got, udp::UndockResultView{code, has, ok}});
      };

    auto d = call(false, false, false, false, false, false, false);
    check(d.stage == udp::UndockWaitStage::kServerUnavailable && !d.success && !d.cancel_goal,
      "AC1 no action server -> unavailable, nothing to cancel");

    d = call(true, false, false, false, false, false, false);
    check(d.stage == udp::UndockWaitStage::kGoalSendUnanswered && !d.success && !d.cancel_goal,
      "AC2 goal send unanswered -> failure, no goal handle to cancel");

    d = call(true, true, false, false, false, false, false);
    check(d.stage == udp::UndockWaitStage::kGoalRejected && !d.success && !d.cancel_goal,
      "AC3 goal rejected (null handle) -> failure, nothing to cancel");

    d = call(true, true, true, false, false, false, false);
    check(d.stage == udp::UndockWaitStage::kResultUnanswered && !d.success && d.cancel_goal,
      "AC4 result timeout with a live goal -> failure AND cancel the goal");

    d = call(true, true, true, true, true, true, true);
    check(d.stage == udp::UndockWaitStage::kResultReceived && d.success && !d.cancel_goal,
      "AC5 result received + success -> success, no cancel");

    d = call(true, true, true, true, true, true, false);
    check(d.stage == udp::UndockWaitStage::kResultReceived && !d.success && !d.cancel_goal,
      "AC6 result received + success=false -> failure, no cancel");

    d = call(true, true, true, true, false, true, true);
    check(!d.success, "AC7 aborted result code cannot succeed even with success=true");

    d = call(true, true, true, true, true, false, false);
    check(!d.success, "AC8 null result cannot succeed");

    // Exhaustive over the five booleans that reach the classifier: cancel must
    // be true exactly when a goal is live and we stopped waiting for its result,
    // and success must be impossible outside kResultReceived.
    int cancel_cases = 0, success_cases = 0, bad_success = 0, bad_cancel = 0;
    for (int srv = 0; srv < 2; ++srv) {
      for (int sent = 0; sent < 2; ++sent) {
        for (int acc = 0; acc < 2; ++acc) {
          for (int got = 0; got < 2; ++got) {
            for (int ok = 0; ok < 2; ++ok) {
              const auto r = call(srv != 0, sent != 0, acc != 0, got != 0,
                  true, true, ok != 0);
              const bool live_goal = srv && sent && acc;
              if (r.cancel_goal) {
                ++cancel_cases;
              }
              if (r.cancel_goal != (live_goal && !got)) {
                ++bad_cancel;
              }
              if (r.success) {
                ++success_cases;
                if (r.stage != udp::UndockWaitStage::kResultReceived) {
                  ++bad_success;
                }
              }
            }
          }
        }
      }
    }
    check(bad_cancel == 0, "AC9 cancel is requested exactly when a live goal is abandoned");
    // Of the 32 combinations exactly two have a live goal and no result
    // (server ok + send answered + accepted + result not answered) x 2 result flags.
    check(cancel_cases == 2, "AC10 exactly 2 of 32 combinations ask for a cancel");
    check(bad_success == 0 && success_cases == 1,
      "AC11 exactly 1 of 32 combinations succeeds, and only from kResultReceived");

    // Labels must be distinct and non-null: they go straight into the logs that
    // an operator reads during a failed undock.
    const udp::UndockWaitStage stages[] = {
      udp::UndockWaitStage::kServerUnavailable,
      udp::UndockWaitStage::kGoalSendUnanswered,
      udp::UndockWaitStage::kGoalRejected,
      udp::UndockWaitStage::kResultUnanswered,
      udp::UndockWaitStage::kResultReceived};
    bool labels_ok = true;
    for (int i = 0; i < 5; ++i) {
      if (udp::UndockStageLabel(stages[i]) == nullptr ||
        udp::UndockStageLabel(stages[i])[0] == '\0')
      {
        labels_ok = false;
      }
      for (int j = i + 1; j < 5; ++j) {
        if (std::string(udp::UndockStageLabel(stages[i])) ==
          std::string(udp::UndockStageLabel(stages[j])))
        {
          labels_ok = false;
        }
      }
    }
    check(labels_ok, "AC12 the five stage labels are non-empty and distinct");
  }

  // ============================================ hold timer tick / zero velocity
  // These drive HoldingTick(), the function chargingHoldingLoop() now delegates to.
  {
    const auto tick = [](bool act, double to, double el, double v, bool back) {
        return hlp::HoldingTick(act, to, el, v, back);
      };

    auto t = tick(false, 180.0, 1000.0, 0.05, false);
    check(!t.publish_hold && !t.publish_zero && t.vx == 0.0,
      "H1 not holding -> neither publish nor stop");

    t = tick(true, 180.0, 180.5, 0.05, false);
    check(t.publish_zero && !t.publish_hold && t.vx == 0.0,
      "H2 expired -> publish one zero velocity, drop the hold");

    t = tick(true, 180.0, 10.0, 0.05, false);
    check(t.publish_hold && !t.publish_zero && t.vx == 0.05,
      "H3 active forward -> holding velocity as configured");

    t = tick(true, 180.0, 10.0, 0.05, true);
    check(t.publish_hold && t.vx == -0.05, "H4 backwards dock -> negative holding velocity");

    t = tick(true, 180.0, 10.0, -0.05, false);
    check(t.publish_hold && t.vx == 0.05,
      "H5 a negative configured magnitude still presses forward (abs, as before)");

    t = tick(true, 180.0, 10.0, 0.0, false);
    check(t.publish_hold && t.vx == 0.0,
      "H6 configured velocity 0.0 publishes 0.0 and keeps the latch (unchanged behaviour)");

    t = tick(true, 0.0, 1e9, 0.05, false);
    check(t.publish_hold && !t.publish_zero,
      "H7 timeout 0.0 -> still holding after any elapsed time (no timeout)");

    t = tick(true, 0.0, 1e9, 0.05, true);
    check(t.publish_hold && t.vx == -0.05, "H8 no-timeout hold still respects the direction");

    // The two outputs are mutually exclusive by construction; a branch that set
    // both would publish a zero and a press in the same tick.
    bool both = false, neither_when_active = false;
    const double timeouts[] = {-1.0, 0.0, 0.1, 180.0};
    const double elapsed[] = {0.0, 0.05, 0.1, 0.15, 179.9, 180.0, 180.1, 1e6};
    const double vels[] = {-0.1, 0.0, 0.05};
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < 8; ++j) {
        for (int k = 0; k < 3; ++k) {
          const auto r = hlp::HoldingTick(true, timeouts[i], elapsed[j], vels[k], false);
          if (r.publish_zero && r.publish_hold) {
            both = true;
          }
          if (!r.publish_zero && !r.publish_hold) {
            neither_when_active = true;
          }
        }
      }
    }
    check(!both, "H9 zero and hold are never published in the same tick");
    check(!neither_when_active, "H10 an active hold always produces exactly one command");
  }

  // ====================================== goal_pose yield: repeated new goals
  {
    // A burst of navigation goals must all be answered the same way; the policy
    // is pure, so this only proves idempotence - the subscription itself is ROS
    // glue and stays UNTESTED.
    bool stable = true;
    for (int i = 0; i < 1000; ++i) {
      if (!hlp::ShouldYieldOnNewGoal(true)) {
        stable = false;
      }
    }
    check(stable, "Y3 repeated goals while holding always yield");

    // After the first goal, holding_active is false, so later goals are no-ops
    // instead of repeatedly calling stopChargingHolding().
    check(!hlp::ShouldYieldOnNewGoal(false), "Y4 goals after the yield are no-ops");

    // A new goal must not be able to re-arm the latch: startChargingHolding() is
    // the only writer that sets it true, and only the docking action calls it.
    const auto after_yield = hlp::HoldingTick(false, 180.0, 0.0, 0.05, false);
    check(!after_yield.publish_hold && !after_yield.publish_zero,
      "Y5 after yielding, the timer publishes nothing (no zero-velocity flood)");
  }

  std::printf("dock outcome policy: %s (%d failure(s))\n",
    failures == 0 ? "PASS" : "FAIL", failures);
  return failures == 0 ? 0 : 1;
}
