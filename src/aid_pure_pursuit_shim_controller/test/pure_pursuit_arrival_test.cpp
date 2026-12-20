#include "aid_pure_pursuit_shim_controller/arrival_policy.hpp"
#include "aid_pure_pursuit_shim_controller/command_policy.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#define CHECK(condition) \
  do { \
    if (!(condition)) { \
      throw std::runtime_error(std::string("CHECK failed: ") + #condition); \
    } \
  } while (false)

#define CHECK_NEAR(actual, expected, tol) \
  do { \
    const double a__ = (actual); \
    const double e__ = (expected); \
    if (std::abs(a__ - e__) > (tol)) { \
      throw std::runtime_error( \
        std::string("CHECK_NEAR failed: ") + #actual + "=" + std::to_string(a__) + \
        " expected=" + std::to_string(e__)); \
    } \
  } while (false)

#define CHECK_THROWS(expr) \
  do { \
    bool threw__ = false; \
    try { \
      (void)(expr); \
    } catch (const std::invalid_argument &) { \
      threw__ = true; \
    } \
    if (!threw__) { \
      throw std::runtime_error(std::string("CHECK_THROWS failed: ") + #expr); \
    } \
  } while (false)

using aid_pure_pursuit_shim_controller::CommandPolicy;
using aid_pure_pursuit_shim_controller::computeLinearBrakingCap;
using aid_pure_pursuit_shim_controller::computeRotateToGoalAngularMag;
using aid_pure_pursuit_shim_controller::computeRotateToGoalAngularStep;
using aid_pure_pursuit_shim_controller::updateFinalRotationState;

int main()
{
  // 1) Inner-circle entry & outer-rim non-early-stop (xy_tol=0.07, stop_margin=0.03, exit=0.02)
  {
    const double xy_tol = 0.07;
    const double stop_margin = 0.03;
    const double exit_margin = 0.02;

    bool in_rot = false;
    // Outside xy_tol: must keep pursuing
    in_rot = updateFinalRotationState(in_rot, 0.08, xy_tol, stop_margin, exit_margin);
    CHECK(!in_rot);
    // Inside xy_tol (0.06m, 0.04m) but outside inner stop circle (0.03m): must NOT stop early
    in_rot = updateFinalRotationState(in_rot, 0.06, xy_tol, stop_margin, exit_margin);
    CHECK(!in_rot);
    in_rot = updateFinalRotationState(in_rot, 0.035, xy_tol, stop_margin, exit_margin);
    CHECK(!in_rot);
    // Enter inner circle <= 0.03m: latch final rotation
    in_rot = updateFinalRotationState(in_rot, 0.03, xy_tol, stop_margin, exit_margin);
    CHECK(in_rot);

    // 2) Hysteresis: dist=0.05m and dist=0.09m stay in rotation; dist=0.10m (> 0.07+0.02) exits
    in_rot = updateFinalRotationState(in_rot, 0.05, xy_tol, stop_margin, exit_margin);
    CHECK(in_rot);
    in_rot = updateFinalRotationState(in_rot, 0.09, xy_tol, stop_margin, exit_margin);
    CHECK(in_rot);
    in_rot = updateFinalRotationState(in_rot, 0.10, xy_tol, stop_margin, exit_margin);
    CHECK(!in_rot);

    // After exiting, dist=0.05m remains in pursuit until re-entering <= 0.03m
    in_rot = updateFinalRotationState(in_rot, 0.05, xy_tol, stop_margin, exit_margin);
    CHECK(!in_rot);
    in_rot = updateFinalRotationState(in_rot, 0.025, xy_tol, stop_margin, exit_margin);
    CHECK(in_rot);

    // Stop distance is clamped by xy_tol when xy_stop_margin > xy_tol
    CHECK(!updateFinalRotationState(false, 0.06, 0.05, 0.10, 0.02));
    CHECK(updateFinalRotationState(false, 0.05, 0.05, 0.10, 0.02));

    // Nonfinite guard
    CHECK_THROWS(updateFinalRotationState(false, std::numeric_limits<double>::quiet_NaN(), 0.07, 0.03, 0.02));
  }

  // 3) Linear braking cap aligned to inner stop circle (no stall at outer xy_tol rim)
  {
    const double xy_tol = 0.07;
    const double stop_margin = 0.03;
    const double decel = 0.5;
    const double min_v = 0.05;

    // At 0.07m (old rim where speed previously dropped to 0): still has smooth positive cap
    const double cap_at_rim = computeLinearBrakingCap(0.07, xy_tol, stop_margin, decel, min_v);
    CHECK(cap_at_rim > 0.20);
    // At 0.04m (approaching inner circle): still above min crawling floor
    const double cap_at_4cm = computeLinearBrakingCap(0.04, xy_tol, stop_margin, decel, min_v);
    CHECK(cap_at_4cm > min_v);
    CHECK(cap_at_4cm < cap_at_rim);
    // With stop_margin=0, very close outside brake_target keeps min_approach_linear_vel floor
    const double cap_crawl = computeLinearBrakingCap(0.001, xy_tol, 0.0, decel, min_v);
    CHECK_NEAR(cap_crawl, min_v, 1e-9);
    // Inside brake_target with zero remaining distance: floor does not force motion
    const double cap_zero = computeLinearBrakingCap(0.0, xy_tol, 0.0, decel, min_v);
    CHECK_NEAR(cap_zero, 0.0, 1e-9);
  }

  // 4) Angular braking envelope static checks (1.57 -> 0.20 -> 0.07 -> 0.03 -> 0.01 rad)
  {
    const double gain = 1.0;
    const double ang_decel = 0.6;
    const double max_w = 1.0;
    const double min_w = 0.05;

    const double w_157 = computeRotateToGoalAngularMag(1.57, gain, ang_decel, max_w, min_w);
    const double w_020 = computeRotateToGoalAngularMag(0.20, gain, ang_decel, max_w, min_w);
    const double w_007 = computeRotateToGoalAngularMag(0.07, gain, ang_decel, max_w, min_w);
    const double w_003 = computeRotateToGoalAngularMag(0.03, gain, ang_decel, max_w, min_w);
    const double w_001 = computeRotateToGoalAngularMag(0.01, gain, ang_decel, max_w, min_w);

    CHECK_NEAR(w_157, 1.0, 1e-9);
    CHECK(w_020 <= 0.25 && w_020 >= min_w);
    CHECK(w_007 <= 0.25 && w_007 >= min_w);
    CHECK(w_007 < w_020 && w_020 < w_157);
    CHECK_NEAR(w_003, min_w, 1e-9);
    CHECK_NEAR(w_001, 0.0, 1e-9);

    // Negative yaw symmetry
    CHECK_NEAR(
      computeRotateToGoalAngularMag(-0.20, gain, ang_decel, max_w, min_w), w_020, 1e-9);
    CHECK_NEAR(
      computeRotateToGoalAngularMag(-0.07, gain, ang_decel, max_w, min_w), w_007, 1e-9);

    // High proportional gain is still bounded by kinematic braking curve sqrt(2*a*|diff_yaw|)
    const double w_high_gain = computeRotateToGoalAngularMag(0.20, 4.0, ang_decel, max_w, min_w);
    CHECK_NEAR(w_high_gain, std::sqrt(2.0 * ang_decel * 0.20), 1e-9);
  }

  // 5) Closed-loop rotation trajectory (1.57 rad -> 0) + CommandPolicy boundedCommand synergy
  for (double sign : {1.0, -1.0}) {
    CommandPolicy policy;
    policy.reset();
    const double dt = 1.0 / 15.0;
    const double gain = 1.0;
    const double ang_decel = 0.6;
    const double max_w = 1.0;
    const double min_w = 0.05;
    const double max_accel = 1.0;

    double diff_yaw = sign * 1.57;
    double last_w = 0.0;
    double w_near_020 = -1.0;
    double w_near_007 = -1.0;
    int sign_flips = 0;
    double prev_nonzero_w = 0.0;

    for (int step = 0; step < 300; ++step) {
      const double step_w = computeRotateToGoalAngularStep(
        diff_yaw, last_w, gain, ang_decel, max_w, min_w, max_accel, dt);
      const double cap = computeRotateToGoalAngularMag(
        diff_yaw, gain, ang_decel, max_w, min_w);
      const double bounded_w = policy.angular(step_w, cap, max_accel, dt);

      if (std::abs(diff_yaw) <= 0.21 && w_near_020 < 0.0) {
        w_near_020 = std::abs(bounded_w);
      }
      if (std::abs(diff_yaw) <= 0.075 && w_near_007 < 0.0) {
        w_near_007 = std::abs(bounded_w);
      }
      if (std::abs(bounded_w) > 1e-6) {
        if (prev_nonzero_w != 0.0 && prev_nonzero_w * bounded_w < 0.0) {
          ++sign_flips;
        }
        prev_nonzero_w = bounded_w;
      }

      diff_yaw -= bounded_w * dt;
      last_w = bounded_w;
      if (std::abs(diff_yaw) <= 0.015 && std::abs(bounded_w) == 0.0) {
        break;
      }
    }

    CHECK(w_near_020 >= min_w && w_near_020 <= 0.25);
    CHECK(w_near_007 >= min_w && w_near_007 <= 0.25);
    CHECK(w_near_007 <= w_near_020 + 1e-9);
    CHECK(sign_flips == 0);
    CHECK(std::abs(diff_yaw) <= 0.015);
    CHECK_NEAR(last_w, 0.0, 1e-9);
  }

  // 6) Hot-entry braking bypass: entering rotation at high angular velocity must drop
  //    immediately to the braking envelope both in step calculation and CommandPolicy::angular.
  {
    CommandPolicy policy;
    policy.reset();
    const double dt = 1.0 / 15.0;
    // Ramp policy angular state up to +0.8 rad/s
    for (int i = 0; i < 20; ++i) {
      policy.angular(0.8, 1.0, 1.0, dt);
    }
    const double step_w = computeRotateToGoalAngularStep(
      0.07, 0.8, 1.0, 0.6, 1.0, 0.05, 1.0, dt);
    const double cap = computeRotateToGoalAngularMag(0.07, 1.0, 0.6, 1.0, 0.05);
    const double bounded_w = policy.angular(step_w, cap, 1.0, dt);
    CHECK_NEAR(step_w, 0.07, 1e-9);
    CHECK_NEAR(bounded_w, 0.07, 1e-9);

    // Direction reversal still obeys max_angular_accel * dt (no instantaneous jump)
    const double rev_w = computeRotateToGoalAngularStep(
      -0.5, 0.3, 1.0, 0.6, 1.0, 0.05, 1.0, dt);
    CHECK_NEAR(rev_w, 0.3 - 1.0 * dt, 1e-9);
  }

  std::cout << "pure pursuit arrival policy: inner-circle stop, hysteresis, linear/angular braking envelope PASS\n";
  return 0;
}
