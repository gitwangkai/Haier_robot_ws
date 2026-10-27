// Copyright 2026. Behavioural policy for dock charging-hold.
//
// Why this file exists
// --------------------
// `docking_server.cpp` decides two things inside ROS callbacks:
//
//   1. on a new `goal_pose` while holding: stop holding so cmd_vel is not fought
//      over ("Stopping dock holding to yield cmd_vel");
//   2. in the holding timer: a finite timeout ends the holding and publishes a
//      zero velocity, so the robot never presses indefinitely.
//
// Both decisions are pure arithmetic/boolean, but they sat inside callbacks, so
// G2 could only offer a grep as evidence. They are extracted here so a host test
// can drive them for every combination. The ROS glue (subscription, timer,
// publishing) stays in the node and remains untested outside a live graph - the
// evidence says so explicitly.

#ifndef OPENNAV_DOCKING__CHARGING_HOLD_POLICY_HPP_
#define OPENNAV_DOCKING__CHARGING_HOLD_POLICY_HPP_

namespace opennav_docking
{
namespace hold_policy
{

// A new cmd_vel source (navigation goal) always wins over holding pressure.
// Only an *active* hold needs to be stopped; otherwise there is nothing to yield.
inline bool ShouldYieldOnNewGoal(bool holding_active)
{
  return holding_active;
}

// Holding must end when a finite timeout is configured and has elapsed.
// timeout_s <= 0.0 means "no timeout" and must NOT be interpreted as "expired
// immediately" - the parameter is validated elsewhere, and 0.0 was the factory
// value that means indefinite pressure.
inline bool HoldingHasExpired(bool holding_active, double timeout_s, double elapsed_s)
{
  if (!holding_active) {
    return false;
  }
  if (!(timeout_s > 0.0)) {
    return false;
  }
  return elapsed_s > timeout_s;
}

}  // namespace hold_policy
}  // namespace opennav_docking

#endif  // OPENNAV_DOCKING__CHARGING_HOLD_POLICY_HPP_
