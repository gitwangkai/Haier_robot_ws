// Copyright 2026. Pure C++17 near-dock escape and staging decision policy.
//
// Prevents the robot from spinning in place inside the charger / wall inflation
// layer (or inside the front LiDAR blind spot < 0.15m) when docking is invoked
// right after charging contacts slightly separate from the dock.

#ifndef OPENNAV_DOCKING__NEAR_DOCK_POLICY_HPP_
#define OPENNAV_DOCKING__NEAR_DOCK_POLICY_HPP_

#include <algorithm>
#include <cmath>

namespace opennav_docking
{
namespace near_dock
{

constexpr double kPi = 3.14159265358979323846;

// Geometry defaults tuned to S01 chassis (radius=0.225m, front LiDAR x=+0.113m,
// local_costmap inflation_radius=0.60m, dock contact D≈0.235m, undock D≈0.635m).
constexpr double kPreRotateMinD = -0.15;
constexpr double kPreRotateMaxD = 0.36;
constexpr double kPreRotateTargetD = 0.50;
constexpr double kPreRotateMinMove = 0.15;
constexpr double kPreRotateMaxMove = 0.50;
constexpr double kHeadingConeRad = 50.0 * kPi / 180.0;

constexpr double kNearFieldMinD = -0.15;
constexpr double kNearFieldMaxD = 0.65;
constexpr double kNearCorridorMaxLateral = 0.35;
constexpr double kPullbackTargetD = 0.80;
constexpr double kPositionAdjustMinPullback = 0.25;
constexpr double kPositionAdjustMaxPullback = 0.55;
constexpr double kRetryMinPullback = 0.30;
constexpr double kRetryMaxPullback = 0.55;
constexpr double kRetryDefaultPullback = 0.45;
constexpr double kFarDockDist = 1.30;
constexpr double kSideWallEscapeMinD = 0.05;
constexpr double kSideWallEscapePullback = 0.35;
constexpr double kDirectDockMinD = 0.36;
constexpr double kDirectDockMaxD = 0.70;
constexpr double kMinEscapeSeparation = 0.05;

struct Config
{
  double escape_trigger_dist{kPreRotateMaxD};         // D < this triggers pre-rotate escape (0 = off)
  double escape_target_dist{kPreRotateTargetD};       // Target D after pre-rotate straight escape
  double no_nav_radius{kNearFieldMaxD};               // Near-dock radius forbidding direct Nav2 staging
  double pullback_target_dist{kPullbackTargetD};      // Target D after straight pullback in near-dock zone
  double max_lateral_offset{kNearCorridorMaxLateral}; // Max |y_dock| considered inside frontal corridor
};

inline bool isValidConfig(const Config & cfg, const char ** reason = nullptr)
{
  auto reject = [reason](const char * msg) {
    if (reason != nullptr) {
      *reason = msg;
    }
    return false;
  };

  if (!std::isfinite(cfg.escape_trigger_dist) ||
    !std::isfinite(cfg.escape_target_dist) ||
    !std::isfinite(cfg.no_nav_radius) ||
    !std::isfinite(cfg.pullback_target_dist) ||
    !std::isfinite(cfg.max_lateral_offset))
  {
    return reject("Near-dock parameters must all be finite");
  }
  if (cfg.escape_trigger_dist < 0.0 || cfg.escape_target_dist < 0.0 || cfg.no_nav_radius < 0.0) {
    return reject("Near-dock distance parameters must be non-negative");
  }
  if (cfg.pullback_target_dist <= 0.0 || cfg.max_lateral_offset <= 0.0) {
    return reject("near_dock_pullback_target_dist and near_dock_max_lateral_offset must be > 0");
  }
  if (cfg.escape_trigger_dist > 0.0) {
    const double min_target = std::max(kDirectDockMinD, cfg.escape_trigger_dist + kMinEscapeSeparation);
    if (cfg.escape_target_dist + 1e-9 < min_target) {
      return reject(
        "near_dock_escape_target_dist must be >= max(0.36, near_dock_escape_trigger_dist + 0.05)");
    }
  }
  if (cfg.pullback_target_dist + 1e-9 < cfg.no_nav_radius) {
    return reject("near_dock_pullback_target_dist must be >= near_dock_no_nav_radius");
  }
  return true;
}

struct DockRelativePose
{
  double D{0.0};               // Forward distance in front of dock contact plane (> 0 in front)
  double y_dock{0.0};          // Signed lateral offset from dock centerline
  double e_theta{0.0};         // normalize(robot_yaw - dock_yaw); 0 = facing into dock
  double away_err_rad{0.0};    // |normalize(robot_yaw - (dock_yaw + pi))|
  double toward_err_rad{0.0};  // |normalize(robot_yaw - dock_yaw)|
};

enum class PreRotateAction
{
  NONE,
  DRIVE_FORWARD_AWAY,
  BACK_AWAY_FACING
};

struct PreRotateDecision
{
  PreRotateAction action{PreRotateAction::NONE};
  double distance_m{0.0};
};

enum class PositionAdjustAction
{
  NONE,
  BACK_AWAY_NEAR_DOCK,
  NAV_TO_STAGING,
  BACK_AWAY_THEN_NAV_TO_STAGING
};

struct PositionAdjustDecision
{
  PositionAdjustAction action{PositionAdjustAction::NONE};
  double pullback_m{0.0};
};

enum class RetryRecoveryAction
{
  BACK_AWAY_NEAR_DOCK,
  NAV_TO_STAGING
};

struct RetryRecoveryDecision
{
  RetryRecoveryAction action{RetryRecoveryAction::BACK_AWAY_NEAR_DOCK};
  double pullback_m{kRetryDefaultPullback};
};

inline double normalizeAngle(double angle)
{
  double wrapped = std::fmod(angle + kPi, 2.0 * kPi);
  if (wrapped < 0.0) {
    wrapped += 2.0 * kPi;
  }
  return wrapped - kPi;
}

inline DockRelativePose computeDockRelativePose(
  double robot_x,
  double robot_y,
  double robot_yaw,
  double dock_x,
  double dock_y,
  double dock_yaw)
{
  const double dx = robot_x - dock_x;
  const double dy = robot_y - dock_y;
  const double cos_dock = std::cos(dock_yaw);
  const double sin_dock = std::sin(dock_yaw);

  // Dock +X points INTO the dock; robot in front has x_dock < 0 -> D = -x_dock > 0.
  const double x_dock = dx * cos_dock + dy * sin_dock;
  const double y_dock = -dx * sin_dock + dy * cos_dock;
  const double e_theta = normalizeAngle(robot_yaw - dock_yaw);
  const double away_err = std::fabs(normalizeAngle(robot_yaw - (dock_yaw + kPi)));

  DockRelativePose rel;
  rel.D = -x_dock;
  rel.y_dock = y_dock;
  rel.e_theta = e_theta;
  rel.away_err_rad = away_err;
  rel.toward_err_rad = std::fabs(e_theta);
  return rel;
}

inline PreRotateDecision planPreRotationEscape(
  const DockRelativePose & rel,
  const Config & cfg = Config{})
{
  if (cfg.escape_trigger_dist <= 0.0 ||
    rel.D < kPreRotateMinD ||
    rel.D >= cfg.escape_trigger_dist ||
    std::fabs(rel.y_dock) > cfg.max_lateral_offset)
  {
    return PreRotateDecision{PreRotateAction::NONE, 0.0};
  }

  const double max_move = std::max(kPreRotateMaxMove, cfg.escape_target_dist);
  const double move_dist = std::clamp(
    cfg.escape_target_dist - std::max(rel.D, 0.0),
    kPreRotateMinMove,
    max_move);

  if (rel.away_err_rad <= kHeadingConeRad) {
    return PreRotateDecision{PreRotateAction::DRIVE_FORWARD_AWAY, move_dist};
  }
  if (rel.toward_err_rad <= kHeadingConeRad) {
    return PreRotateDecision{PreRotateAction::BACK_AWAY_FACING, move_dist};
  }

  // Robot is nearly sideways to the dock/wall: do not blindly translate along the wall.
  // Let rotateFacingDock orient toward the dock, then planPositionAdjust pulls straight back.
  return PreRotateDecision{PreRotateAction::NONE, 0.0};
}

inline PositionAdjustDecision planPositionAdjust(
  double D,
  double lateral_err_m,
  bool dock_tf_ok,
  bool has_navigated_to_staging,
  bool navigate_to_staging_pose,
  const Config & cfg = Config{})
{
  // Inside the dock frontal corridor and inflation zone: NEVER call Nav2 staging
  // regardless of dock_tf_ok (front LiDAR is blind when D <= 0.26m!).
  if (cfg.no_nav_radius > 0.0 &&
    D >= kNearFieldMinD &&
    D < cfg.no_nav_radius &&
    lateral_err_m <= cfg.max_lateral_offset)
  {
    const double max_pullback = std::max(kPositionAdjustMaxPullback, cfg.pullback_target_dist);
    const double pullback = std::clamp(
      cfg.pullback_target_dist - std::max(D, 0.0),
      kPositionAdjustMinPullback,
      max_pullback);
    return PositionAdjustDecision{PositionAdjustAction::BACK_AWAY_NEAR_DOCK, pullback};
  }

  if (!dock_tf_ok || D > kFarDockDist || lateral_err_m > cfg.max_lateral_offset) {
    if (!has_navigated_to_staging && navigate_to_staging_pose) {
      // Bound side-wall pre-escape to the same no_nav_radius so there is no inflation gap.
      if (cfg.no_nav_radius > 0.0 && D >= kSideWallEscapeMinD && D < cfg.no_nav_radius) {
        return PositionAdjustDecision{
          PositionAdjustAction::BACK_AWAY_THEN_NAV_TO_STAGING,
          kSideWallEscapePullback};
      }
      return PositionAdjustDecision{PositionAdjustAction::NAV_TO_STAGING, 0.0};
    }
  }

  return PositionAdjustDecision{PositionAdjustAction::NONE, 0.0};
}

inline RetryRecoveryDecision planRetryRecovery(
  bool pose_valid,
  double D,
  double lateral_err_m,
  bool has_navigated_to_staging,
  bool navigate_to_staging_pose,
  const Config & cfg = Config{})
{
  if (pose_valid &&
    cfg.no_nav_radius > 0.0 &&
    D >= kNearFieldMinD &&
    D < cfg.no_nav_radius &&
    lateral_err_m <= cfg.max_lateral_offset)
  {
    const double max_pullback = std::max(kRetryMaxPullback, cfg.pullback_target_dist);
    const double pullback = std::clamp(
      cfg.pullback_target_dist - std::max(D, 0.0),
      kRetryMinPullback,
      max_pullback);
    return RetryRecoveryDecision{RetryRecoveryAction::BACK_AWAY_NEAR_DOCK, pullback};
  }

  if (!has_navigated_to_staging && navigate_to_staging_pose) {
    return RetryRecoveryDecision{RetryRecoveryAction::NAV_TO_STAGING, 0.0};
  }

  return RetryRecoveryDecision{RetryRecoveryAction::BACK_AWAY_NEAR_DOCK, kRetryDefaultPullback};
}

}  // namespace near_dock
}  // namespace opennav_docking

#endif  // OPENNAV_DOCKING__NEAR_DOCK_POLICY_HPP_
