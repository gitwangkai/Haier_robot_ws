#include "aid_pure_pursuit_shim_controller/command_policy.hpp"
#include <stdexcept>
#define CHECK(condition) do {if (!(condition)) {throw std::runtime_error(#condition);}} while (false)
#include <iostream>
using aid_pure_pursuit_shim_controller::CommandPolicy;
int main() {
  CommandPolicy p;
  CHECK(!p.blocked(true)); CHECK(!p.blocked(false));
  p.event(0); CHECK(!p.blocked(true));
  for(int i=0;i<1000;++i) {CHECK(!p.blocked(true));}
  p.event(1); CHECK(p.blocked(true)); p.reset();
  p.event(0); CHECK(!p.blocked(true));
  CHECK(p.pursuit(.59,.6,.1)); CHECK(p.pursuit(.65,.6,.1));
  CHECK(!p.pursuit(.71,.6,.1)); CHECK(!p.pursuit(.61,.6,.1));
  p.reset();
  for(int i=0;i<1000;++i) {CHECK(p.linear(9,.1,.08,.5,.1)<=.1);}
  CHECK(p.linear(9,.03,.02,.5,.1)<=.03);
  for(int i=0;i<1000;++i) {CHECK(p.linear(-9,.1,.08,.5,.1)>=-.08);}
  // A suddenly reduced braking envelope takes precedence over gradual deceleration.
  CHECK(p.linear(.05,.005,.005,.5,.1) <= .005);
  CHECK(p.linear(.05,0,0,.5,.1) == 0);
  p.reset(); CHECK(p.linear(1,.1,.08,.5,.1)<=.05);
  CHECK(p.angular(10,1,1,.1)<=.1);
  p.forget(); CHECK(!p.blocked(true));

  using aid_pure_pursuit_shim_controller::evaluateFinalRotation;
  using aid_pure_pursuit_shim_controller::FinalRotationMode;
  // Enter rotation when inside xy_tolerance (0.10m).
  CHECK(evaluateFinalRotation(false, 0.09, 0.10, 0.04, 0.80, 0.18, 0.00) == FinalRotationMode::kRotateInPlace);
  // Outside xy_tolerance without latch stays in pursuit.
  CHECK(evaluateFinalRotation(false, 0.105, 0.10, 0.04, 0.80, 0.18, 0.00) == FinalRotationMode::kPursuit);
  // With latch active, drifting slightly outside (0.105..0.14m) while still rotating keeps rotating.
  CHECK(evaluateFinalRotation(true, 0.105, 0.10, 0.04, 0.25, 0.18, 0.00) == FinalRotationMode::kRotateInPlace);
  CHECK(evaluateFinalRotation(true, 0.14, 0.10, 0.04, 0.50, 0.18, 0.00) == FinalRotationMode::kRotateInPlace);
  // Beyond exit hysteresis (> 0.14m) releases latch back to pursuit.
  CHECK(evaluateFinalRotation(true, 0.141, 0.10, 0.04, 0.50, 0.18, 0.05) == FinalRotationMode::kPursuit);
  // Once yaw is aligned inside the hysteresis band, nudge gently along heading instead of deadlocking.
  CHECK(evaluateFinalRotation(true, 0.12, 0.10, 0.04, 0.10, 0.18, 0.05) == FinalRotationMode::kNudgeForward);
  CHECK(evaluateFinalRotation(true, 0.12, 0.10, 0.04, 0.10, 0.18, -0.05) == FinalRotationMode::kNudgeReverse);
  // Pure lateral offset after yaw alignment falls back to pursuit instead of freezing.
  CHECK(evaluateFinalRotation(true, 0.12, 0.10, 0.04, 0.10, 0.18, 0.005) == FinalRotationMode::kPursuit);
  // Inside xy_tolerance keeps rotating even after yaw error drops.
  CHECK(evaluateFinalRotation(true, 0.08, 0.10, 0.04, 0.05, 0.18, 0.05) == FinalRotationMode::kRotateInPlace);

  std::cout << "command policy: event latch, hysteresis, final rotation latch, reverse/forward caps, reset PASS\n";
}
