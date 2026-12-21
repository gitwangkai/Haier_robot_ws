#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include "opennav_docking/near_dock_policy.hpp"

namespace
{

constexpr double kDeg = opennav_docking::near_dock::kPi / 180.0;

bool approx(double a, double b, double tol = 1e-3)
{
  return std::fabs(a - b) <= tol;
}

}  // namespace

int main()
{
  using namespace opennav_docking::near_dock;

  // 0. Default config validity & parameter conflict guards:
  {
    const char * reason = nullptr;
    Config def;
    assert(isValidConfig(def, &reason));

    // Trigger disabled (0.0) is valid even if target_dist is small
    Config disabled = def;
    disabled.escape_trigger_dist = 0.0;
    disabled.escape_target_dist = 0.0;
    assert(isValidConfig(disabled, &reason));

    // Conflict guard 1: escape_target_dist < escape_trigger_dist + 0.05
    Config bad_sep = def;
    bad_sep.escape_trigger_dist = 0.45;
    bad_sep.escape_target_dist = 0.48;
    assert(!isValidConfig(bad_sep, &reason));

    // Conflict guard 2: escape_target_dist < kDirectDockMinD (0.36) while trigger enabled
    Config bad_min = def;
    bad_min.escape_trigger_dist = 0.28;
    bad_min.escape_target_dist = 0.34;
    assert(!isValidConfig(bad_min, &reason));

    // Conflict guard 3: pullback_target_dist < no_nav_radius
    Config bad_pull = def;
    bad_pull.no_nav_radius = 0.70;
    bad_pull.pullback_target_dist = 0.65;
    assert(!isValidConfig(bad_pull, &reason));

    // Conflict guard 4: nonfinite / negative / non-positive lateral
    Config bad_nan = def;
    bad_nan.escape_target_dist = std::numeric_limits<double>::quiet_NaN();
    assert(!isValidConfig(bad_nan, &reason));

    Config bad_lat = def;
    bad_lat.max_lateral_offset = 0.0;
    assert(!isValidConfig(bad_lat, &reason));
  }

  // 1. Exact 2026-12-21 09:37:31 incident on robot 146:
  //    dock at (0.77, 0.74, 0 deg), robot contacts just separated at (0.52, 0.708, 178.5 deg).
  //    Default escape_target_dist=0.50m -> drives straight forward 0.25m to D=0.50m!
  {
    const auto rel = computeDockRelativePose(0.52, 0.708, 178.5 * kDeg, 0.77, 0.74, 0.0);
    assert(approx(rel.D, 0.250, 1e-3));
    assert(approx(rel.y_dock, -0.032, 1e-3));
    assert(rel.away_err_rad < 2.0 * kDeg);

    const auto pre = planPreRotationEscape(rel);
    assert(pre.action == PreRotateAction::DRIVE_FORWARD_AWAY);
    assert(approx(pre.distance_m, 0.250, 1e-3));  // 0.50 - 0.25 = 0.25m
  }

  // 2. Rotated dock frame (dock_yaw = +90 deg pointing +Y into dock):
  //    robot in front at y = dock_y - 0.28, facing away (-85 deg).
  {
    const auto rel = computeDockRelativePose(1.04, 1.72, -85.0 * kDeg, 1.0, 2.0, 90.0 * kDeg);
    assert(approx(rel.D, 0.280, 1e-3));
    assert(approx(rel.y_dock, -0.040, 1e-3));
    assert(approx(rel.away_err_rad, 5.0 * kDeg, 1e-3));

    const auto pre = planPreRotationEscape(rel);
    assert(pre.action == PreRotateAction::DRIVE_FORWARD_AWAY);
    assert(approx(pre.distance_m, 0.220, 1e-3));  // 0.50 - 0.28 = 0.22m
  }

  // 3. Robot nose-in close to dock (D=0.28m, facing TOWARD dock):
  //    Must back straight away BEFORE rotateFacingDock / LiDAR settle.
  {
    const auto rel = computeDockRelativePose(0.49, 0.74, 4.0 * kDeg, 0.77, 0.74, 0.0);
    assert(approx(rel.D, 0.280, 1e-3));
    assert(rel.toward_err_rad < 5.0 * kDeg);

    const auto pre = planPreRotationEscape(rel);
    assert(pre.action == PreRotateAction::BACK_AWAY_FACING);
    assert(approx(pre.distance_m, 0.220, 1e-3));
  }

  // 4. Robot close to dock but SIDEWAYS (~90 deg to dock):
  //    Pre-rotate must NOT blindly drive parallel to wall; Position Adjust handles pullback.
  {
    const auto rel = computeDockRelativePose(0.47, 0.74, 90.0 * kDeg, 0.77, 0.74, 0.0);
    const auto pre = planPreRotationEscape(rel);
    assert(pre.action == PreRotateAction::NONE);
  }

  // 5. Boundary around escape_trigger_dist = 0.36m:
  //    D = 0.35m triggers 0.15m pullout -> 0.50m; D = 0.42m skips pre-rotate pullout.
  {
    const auto rel_in = computeDockRelativePose(0.42, 0.74, 180.0 * kDeg, 0.77, 0.74, 0.0);
    assert(approx(rel_in.D, 0.350, 1e-3));
    const auto pre_in = planPreRotationEscape(rel_in);
    assert(pre_in.action == PreRotateAction::DRIVE_FORWARD_AWAY);
    assert(approx(pre_in.distance_m, 0.150, 1e-3));

    const auto rel_out = computeDockRelativePose(0.35, 0.74, 180.0 * kDeg, 0.77, 0.74, 0.0);
    assert(approx(rel_out.D, 0.420, 1e-3));
    const auto pre_out = planPreRotationEscape(rel_out);
    assert(pre_out.action == PreRotateAction::NONE);
  }

  // 6. Normal post-undock pose (undock_distance=0.40m -> D≈0.635m, facing away):
  //    Must NOT trigger pre-rotation escape, preserving fast Direct Dock path.
  {
    const auto rel = computeDockRelativePose(0.135, 0.74, 180.0 * kDeg, 0.77, 0.74, 0.0);
    assert(approx(rel.D, 0.635, 1e-3));
    const auto pre = planPreRotationEscape(rel);
    assert(pre.action == PreRotateAction::NONE);
  }

  // 7. Slight map drift when physically on contacts (D = -0.05m, facing away):
  //    Still triggers forward pullout (0.50m).
  {
    const auto rel = computeDockRelativePose(0.82, 0.74, 179.0 * kDeg, 0.77, 0.74, 0.0);
    assert(approx(rel.D, -0.050, 1e-3));
    const auto pre = planPreRotationEscape(rel);
    assert(pre.action == PreRotateAction::DRIVE_FORWARD_AWAY);
    assert(approx(pre.distance_m, 0.500, 1e-3));
  }

  // 8. Custom hot-tuned Config: large escape_target_dist (0.85m) must NOT be clipped at 0.50m;
  //    escape_trigger_dist = 0.0 cleanly disables pre-rotate escape.
  {
    const auto rel = computeDockRelativePose(0.52, 0.74, 180.0 * kDeg, 0.77, 0.74, 0.0);
    Config wide;
    wide.escape_target_dist = 0.85;
    assert(isValidConfig(wide));
    const auto pre_wide = planPreRotationEscape(rel, wide);
    assert(pre_wide.action == PreRotateAction::DRIVE_FORWARD_AWAY);
    assert(approx(pre_wide.distance_m, 0.600, 1e-3));  // 0.85 - 0.25 = 0.60m

    Config disabled;
    disabled.escape_trigger_dist = 0.0;
    assert(planPreRotationEscape(rel, disabled).action == PreRotateAction::NONE);
  }

  // 9. Position Adjust at exact 09:37:41 failure point (D=0.250m, |y|=0.032m, dock_tf_ok=false):
  //    MUST back away straight to ~0.80m, NEVER call Nav2 goToPose inside inflation zone!
  {
    const auto adj = planPositionAdjust(0.250, 0.032, false, false, true);
    assert(adj.action == PositionAdjustAction::BACK_AWAY_NEAR_DOCK);
    assert(approx(adj.pullback_m, 0.550, 1e-3));
  }

  // 10. Position Adjust at D=0.50m with medium offset (|y|=0.18m <= 0.35m):
  //     Pulls straight back 0.30m to 0.80m instead of Nav2.
  {
    const auto adj = planPositionAdjust(0.500, 0.180, true, false, true);
    assert(adj.action == PositionAdjustAction::BACK_AWAY_NEAR_DOCK);
    assert(approx(adj.pullback_m, 0.300, 1e-3));
  }

  // 11. Position Adjust at D=0.58m with LARGE lateral offset (|y|=0.40m > 0.35m):
  //     Verifies the 0.55~0.65m inflation gap is eliminated: backs out 0.35m FIRST, then Nav2!
  {
    const auto adj = planPositionAdjust(0.580, 0.400, true, false, true);
    assert(adj.action == PositionAdjustAction::BACK_AWAY_THEN_NAV_TO_STAGING);
    assert(approx(adj.pullback_m, 0.350, 1e-3));
  }

  // 12. Position Adjust in open space with large lateral offset (D=0.90m, |y|=0.50m):
  //     Uses normal Nav2 staging directly.
  {
    const auto adj = planPositionAdjust(0.900, 0.500, true, false, true);
    assert(adj.action == PositionAdjustAction::NAV_TO_STAGING);
  }

  // 13. Position Adjust already in ideal pre-dock window (D=0.72m, |y|=0.05m, tf_ok=true):
  //     Does nothing, enters Attempt 1 immediately.
  {
    const auto adj = planPositionAdjust(0.720, 0.050, true, false, true);
    assert(adj.action == PositionAdjustAction::NONE);
  }

  // 14. Docking Retry while still near dock (D=0.38m, |y|=0.08m, has_navigated=false):
  //     Must NOT call Nav2 inside inflation; backs away 0.42m directly.
  {
    const auto retry = planRetryRecovery(true, 0.380, 0.080, false, true);
    assert(retry.action == RetryRecoveryAction::BACK_AWAY_NEAR_DOCK);
    assert(approx(retry.pullback_m, 0.420, 1e-3));
  }

  // 15. Docking Retry in open space (D=1.05m, has_navigated=false, navigate_to_staging=true):
  //     Allowed to use Nav2 staging once.
  {
    const auto retry = planRetryRecovery(true, 1.050, 0.120, false, true);
    assert(retry.action == RetryRecoveryAction::NAV_TO_STAGING);
  }

  // 16. Docking Retry after staging already attempted (has_navigated=true):
  //     Falls back to 0.45m straight pullback.
  {
    const auto retry = planRetryRecovery(true, 1.050, 0.120, true, true);
    assert(retry.action == RetryRecoveryAction::BACK_AWAY_NEAR_DOCK);
    assert(approx(retry.pullback_m, 0.450, 1e-3));
  }

  std::cout << "test_near_dock_policy: PASS (17 suites)\n";
  return 0;
}
