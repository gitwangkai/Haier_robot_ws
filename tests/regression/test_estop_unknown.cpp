// Isolated regression test: the E-stop event latch must BLOCK servo output while the
// latch state is unknown (never observed), and must only release after an explicit
// "released" event.
//
// Policy under test (src/aid_pure_pursuit_shim_controller/include/.../command_policy.hpp):
//     bool blocked(bool enabled) const { return enabled && estop_state_.load() != 0; }
//     void forget() { estop_state_.store(-1); }
//   initial state -1  -> blocked(true) == true   (unknown blocks)
//   state 0           -> blocked(true) == false  (released)
//   state > 0         -> blocked(true) == true   (engaged)
//
// The robot's own (rejected) variant used `estop_state_{0}` + `> 0`, which lets an
// unknown state drive. That difference is exactly what this test pins down.
//
// Runs without ROS.
// Build & run:  tests/regression/run_tests.sh
#include "aid_pure_pursuit_shim_controller/command_policy.hpp"

#include <cstdio>
#include <string>

namespace {

int g_failures = 0;

void Check(bool condition, const std::string &what) {
  if (condition) {
    std::printf("  PASS  %s\n", what.c_str());
  } else {
    std::printf("  FAIL  %s\n", what.c_str());
    ++g_failures;
  }
}

}  // namespace

int main() {
  using aid_pure_pursuit_shim_controller::CommandPolicy;

  std::printf("estop unknown-state policy\n");

  // 1. A freshly constructed policy has never seen an E-stop message: unknown.
  {
    CommandPolicy policy;
    Check(policy.blocked(true), "fresh policy blocks output (state unknown)");
  }

  // 2. Unknown state survives an explicit forget(), which is what a controller does
  //    when it loses track of the E-stop topic.
  {
    CommandPolicy policy;
    policy.event(0);  // released
    Check(!policy.blocked(true), "released state allows output");
    policy.forget();
    Check(policy.blocked(true), "forget() returns to blocking (unknown)");
  }

  // 3. Engaged state always blocks.
  {
    CommandPolicy policy;
    policy.event(1);
    Check(policy.blocked(true), "engaged state blocks output");
    Check(policy.blocked(true), "engaged state keeps blocking on re-evaluation");
  }

  // 4. Releasing requires an explicit release event.
  {
    CommandPolicy policy;
    policy.event(1);
    Check(policy.blocked(true), "engaged blocks");
    policy.event(0);
    Check(!policy.blocked(true), "release event clears the latch");
  }

  // 5. Repeated identical events must stay latched (idempotent, no flapping).
  {
    CommandPolicy policy;
    for (int i = 0; i < 1000; ++i) {
      policy.event(1);
    }
    Check(policy.blocked(true), "1000 engage events keep the latch engaged");
    Check(policy.event(1) == false, "duplicate engage event reports no transition");
    Check(policy.event(0) == true, "release event reports a transition");
    Check(!policy.blocked(true), "release after duplicate engages works");
  }

  // 6. When the controller has E-stop handling disabled the latch is inert.
  {
    CommandPolicy policy;
    Check(!policy.blocked(false), "blocked(false) never blocks, even when unknown");
    policy.event(1);
    Check(!policy.blocked(false), "blocked(false) never blocks, even when engaged");
  }

  // 7. Motion envelopes must not be able to override a block: caps are independent
  //    of the latch, so a caller that skips blocked() still gets a bounded command,
  //    and a caller that honours blocked() gets zero.
  {
    CommandPolicy policy;
    policy.event(1);
    Check(policy.linear(1.0, 0.5, 0.5, 5.0, 0.1) <= 0.5,
          "linear() stays within its forward cap");
    const bool blocked = policy.blocked(true);
    const double emitted = blocked ? 0.0 : policy.linear(1.0, 0.5, 0.5, 5.0, 0.1);
    Check(blocked && emitted == 0.0,
          "caller honouring blocked() emits zero while engaged");
  }

  std::printf("estop unknown-state policy: %s (%d failure(s))\n",
              g_failures == 0 ? "PASS" : "FAIL", g_failures);
  return g_failures == 0 ? 0 : 1;
}
