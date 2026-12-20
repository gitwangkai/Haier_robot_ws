// Copyright (c) 2026 Haier Robotics. All rights reserved.
// Description: Pure C++17 Dock-Based Auto-Relocalization Core (SE2 inversion,
// stationary sample stability gate, multi-frame dual-pose scan-to-map verification,
// and conservative drift-vs-moved-dock decision policy).

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace robot_bringup {
namespace dock_reloc {

struct Pose2D {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

inline double NormalizeAngle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

inline Pose2D Compose(const Pose2D& a, const Pose2D& b) {
  const double c = std::cos(a.yaw);
  const double s = std::sin(a.yaw);
  Pose2D out;
  out.x = a.x + c * b.x - s * b.y;
  out.y = a.y + s * b.x + c * b.y;
  out.yaw = NormalizeAngle(a.yaw + b.yaw);
  return out;
}

inline Pose2D Invert(const Pose2D& a) {
  const double c = std::cos(a.yaw);
  const double s = std::sin(a.yaw);
  Pose2D out;
  out.x = -(c * a.x + s * a.y);
  out.y = -(-s * a.x + c * a.y);
  out.yaw = NormalizeAngle(-a.yaw);
  return out;
}

struct PoseDelta {
  double xy{0.0};       // Euclidean position difference (m)
  double yaw_rad{0.0};  // Absolute yaw difference (rad)
  double yaw_deg{0.0};  // Absolute yaw difference (deg)
};

inline PoseDelta ComputePoseDelta(const Pose2D& a, const Pose2D& b) {
  PoseDelta d;
  d.xy = std::hypot(b.x - a.x, b.y - a.y);
  d.yaw_rad = std::fabs(NormalizeAngle(b.yaw - a.yaw));
  d.yaw_deg = d.yaw_rad * 180.0 / M_PI;
  return d;
}

// Model A: Invert LiDAR reflector observation (T_base_dock) against known DB dock pose (T_map_dock_db).
// Convention: both DB dock pose and detected_dock_pose have +X pointing INTO the dock surface.
//   T_map_base = T_map_dock_db * inv(T_base_dock)
inline Pose2D ComputeRobotPoseFromLidarDock(const Pose2D& db_dock_in_map,
                                            const Pose2D& dock_in_base) {
  return Compose(db_dock_in_map, Invert(dock_in_base));
}

// Model B: Rigid mechanical contact pose when robot is physically docked & charging backwards.
// Convention: robot faces outward away from charger (yaw_r = yaw_dock + pi),
// and base_link sits rear_charging_contact_offset meters in front of the dock plane (-X_dock).
inline Pose2D ComputeRobotPoseWhenDocked(const Pose2D& db_dock_in_map,
                                         double rear_charging_contact_offset) {
  Pose2D robot;
  robot.yaw = NormalizeAngle(db_dock_in_map.yaw + M_PI);
  robot.x = db_dock_in_map.x - rear_charging_contact_offset * std::cos(db_dock_in_map.yaw);
  robot.y = db_dock_in_map.y - rear_charging_contact_offset * std::sin(db_dock_in_map.yaw);
  return robot;
}

// Compute incidence/obliqueness angle between line-of-sight (robot->dock) and dock inward normal.
// 0 rad means robot is directly on the dock centerline perpendicular to the reflector plane.
inline double ComputeDockViewAngleDeg(const Pose2D& dock_in_base) {
  const double los_angle = std::atan2(dock_in_base.y, dock_in_base.x);
  const double diff = std::fabs(NormalizeAngle(dock_in_base.yaw - los_angle));
  return diff * 180.0 / M_PI;
}

struct StabilityResult {
  bool stable{false};
  Pose2D mean_pose;
  double max_xy_spread{0.0};
  double max_yaw_spread_deg{0.0};
  double range{0.0};
  double view_angle_deg{0.0};
};

// Average stationary dock_in_base samples and verify tight spread + valid range/view-angle gate.
inline StabilityResult EvaluateDockSamples(const std::vector<Pose2D>& samples,
                                           int min_frames,
                                           double valid_dist_min,
                                           double valid_dist_max,
                                           double max_view_angle_deg,
                                           double max_xy_spread_m = 0.030,
                                           double max_yaw_spread_deg = 3.0) {
  StabilityResult res;
  if (static_cast<int>(samples.size()) < std::max(1, min_frames)) {
    return res;
  }

  double sum_x = 0.0, sum_y = 0.0, sum_sin = 0.0, sum_cos = 0.0;
  for (const auto& p : samples) {
    sum_x += p.x;
    sum_y += p.y;
    sum_sin += std::sin(p.yaw);
    sum_cos += std::cos(p.yaw);
  }
  const double n = static_cast<double>(samples.size());
  res.mean_pose.x = sum_x / n;
  res.mean_pose.y = sum_y / n;
  res.mean_pose.yaw = std::atan2(sum_sin, sum_cos);

  for (const auto& p : samples) {
    const double dxy = std::hypot(p.x - res.mean_pose.x, p.y - res.mean_pose.y);
    const double dyaw = std::fabs(NormalizeAngle(p.yaw - res.mean_pose.yaw)) * 180.0 / M_PI;
    if (dxy > res.max_xy_spread) res.max_xy_spread = dxy;
    if (dyaw > res.max_yaw_spread_deg) res.max_yaw_spread_deg = dyaw;
  }

  res.range = std::hypot(res.mean_pose.x, res.mean_pose.y);
  res.view_angle_deg = ComputeDockViewAngleDeg(res.mean_pose);

  res.stable = (res.range >= valid_dist_min &&
                res.range <= valid_dist_max &&
                res.view_angle_deg <= max_view_angle_deg &&
                res.max_xy_spread <= max_xy_spread_m &&
                res.max_yaw_spread_deg <= max_yaw_spread_deg);
  return res;
}

// Zero-copy view over nav_msgs::msg::OccupancyGrid
struct MapGridView {
  uint32_t width{0};
  uint32_t height{0};
  double resolution{0.05};
  double origin_x{0.0};
  double origin_y{0.0};
  double origin_yaw{0.0};
  const int8_t* data{nullptr};

  bool valid() const {
    return data != nullptr && width > 0 && height > 0 && resolution > 1e-6;
  }

  inline int getCell(int col, int row) const {
    if (col < 0 || col >= static_cast<int>(width) ||
        row < 0 || row >= static_cast<int>(height)) {
      return -1;
    }
    return static_cast<int>(data[static_cast<size_t>(row) * width + static_cast<size_t>(col)]);
  }
};

// Zero-copy view over sensor_msgs::msg::LaserScan
struct ScanFrameView {
  double angle_min{0.0};
  double angle_increment{0.0};
  const float* ranges{nullptr};
  size_t count{0};

  bool valid() const {
    return ranges != nullptr && count > 0 && std::isfinite(angle_increment);
  }
};

struct ScanEvalConfig {
  int angular_step{3};
  double min_range{0.20};
  double max_range{12.0};
  int occupied_threshold{65};
  double neighbor_weight{0.60};       // 1.0 for exact 1x1 cell hit, 0.60 for 3x3 ring (+-5cm)
  double outer_neighbor_weight{0.25}; // 0.25 for 5x5 ring (+-10cm, absorbs dock contact/calib play)
  double cand_micro_yaw_deg{4.0};     // Evaluate cand at {yaw - 4deg, yaw, yaw + 4deg}, keep best
  double dock_exclusion_radius{0.55}; // Ignore points within 0.55m of charger body
  int min_valid_points{25};
};

struct SingleScanPairScore {
  bool valid{false};
  double curr_score{0.0};
  double cand_score{0.0};
  double gain{0.0};
  int valid_points{0};
};

// Score a single laser scan simultaneously at curr_robot_in_map vs cand_robot_in_map.
// Uses a smooth 1x1 (1.0) / 3x3 (0.60) / 5x5 (0.25) distance kernel plus a +-4 deg micro-yaw
// window around cand to absorb normal dock contact/calibration tolerance (+-10cm / +-4deg),
// while still strictly rejecting 30~40cm moved docks, and masks out points near the charger body.
inline SingleScanPairScore EvaluateScanPairOnMap(const MapGridView& map,
                                                 const ScanFrameView& scan,
                                                 const Pose2D& laser_in_base,
                                                 const Pose2D& curr_robot_in_map,
                                                 const Pose2D& cand_robot_in_map,
                                                 const Pose2D& db_dock_in_map,
                                                 const ScanEvalConfig& cfg = ScanEvalConfig()) {
  SingleScanPairScore out;
  if (!map.valid() || !scan.valid()) {
    return out;
  }

  const Pose2D curr_laser = Compose(curr_robot_in_map, laser_in_base);
  const double c_curr = std::cos(curr_laser.yaw);
  const double s_curr = std::sin(curr_laser.yaw);

  // Build 3 micro-yaw hypotheses for candidate pose: {0, -dyaw, +dyaw}
  const double micro_rad = cfg.cand_micro_yaw_deg * M_PI / 180.0;
  double cand_yaws[3] = {
      cand_robot_in_map.yaw,
      NormalizeAngle(cand_robot_in_map.yaw - micro_rad),
      NormalizeAngle(cand_robot_in_map.yaw + micro_rad)};
  const int num_cand_hyps = (cfg.cand_micro_yaw_deg > 0.1) ? 3 : 1;
  Pose2D cand_lasers[3];
  double c_cand[3], s_cand[3];
  for (int h = 0; h < num_cand_hyps; ++h) {
    Pose2D hyp = cand_robot_in_map;
    hyp.yaw = cand_yaws[h];
    cand_lasers[h] = Compose(hyp, laser_in_base);
    c_cand[h] = std::cos(cand_lasers[h].yaw);
    s_cand[h] = std::sin(cand_lasers[h].yaw);
  }

  const bool has_origin_rot = std::fabs(map.origin_yaw) > 1e-6;
  const double c_orig = has_origin_rot ? std::cos(-map.origin_yaw) : 1.0;
  const double s_orig = has_origin_rot ? std::sin(-map.origin_yaw) : 0.0;
  const double inv_res = 1.0 / map.resolution;
  const double excl_r2 = cfg.dock_exclusion_radius * cfg.dock_exclusion_radius;
  const int step = std::max(1, cfg.angular_step);

  auto evalPointOnMap = [&](double mx, double my) -> double {
    double dx = mx - map.origin_x;
    double dy = my - map.origin_y;
    if (has_origin_rot) {
      const double rx = c_orig * dx - s_orig * dy;
      const double ry = s_orig * dx + c_orig * dy;
      dx = rx;
      dy = ry;
    }
    const int col = static_cast<int>(std::floor(dx * inv_res));
    const int row = static_cast<int>(std::floor(dy * inv_res));
    const int center_val = map.getCell(col, row);
    if (center_val < 0) {
      return 0.0;
    }
    if (center_val > cfg.occupied_threshold) {
      return 1.0;
    }
    if (cfg.neighbor_weight > 0.0) {
      for (int dr = -1; dr <= 1; ++dr) {
        for (int dc = -1; dc <= 1; ++dc) {
          if (dr == 0 && dc == 0) continue;
          if (map.getCell(col + dc, row + dr) > cfg.occupied_threshold) {
            return cfg.neighbor_weight;
          }
        }
      }
    }
    if (cfg.outer_neighbor_weight > 0.0) {
      for (int dr = -2; dr <= 2; ++dr) {
        for (int dc = -2; dc <= 2; ++dc) {
          if (std::abs(dr) <= 1 && std::abs(dc) <= 1) continue;
          if (map.getCell(col + dc, row + dr) > cfg.occupied_threshold) {
            return cfg.outer_neighbor_weight;
          }
        }
      }
    }
    return 0.0;
  };

  double sum_curr = 0.0;
  double sum_cand[3] = {0.0, 0.0, 0.0};
  int valid_pts = 0;

  for (size_t i = 0; i < scan.count; i += static_cast<size_t>(step)) {
    const float r = scan.ranges[i];
    if (!std::isfinite(r) || r < static_cast<float>(cfg.min_range) ||
        r > static_cast<float>(cfg.max_range)) {
      continue;
    }

    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const double lx = static_cast<double>(r) * std::cos(angle);
    const double ly = static_cast<double>(r) * std::sin(angle);

    // Project beam into map under nominal candidate pose first to check charger exclusion zone.
    const double cand0_mx = c_cand[0] * lx - s_cand[0] * ly + cand_lasers[0].x;
    const double cand0_my = s_cand[0] * lx + c_cand[0] * ly + cand_lasers[0].y;
    if (excl_r2 > 0.0) {
      const double ddx = cand0_mx - db_dock_in_map.x;
      const double ddy = cand0_my - db_dock_in_map.y;
      if ((ddx * ddx + ddy * ddy) < excl_r2) {
        continue;
      }
    }

    const double curr_mx = c_curr * lx - s_curr * ly + curr_laser.x;
    const double curr_my = s_curr * lx + c_curr * ly + curr_laser.y;
    sum_curr += evalPointOnMap(curr_mx, curr_my);

    sum_cand[0] += evalPointOnMap(cand0_mx, cand0_my);
    for (int h = 1; h < num_cand_hyps; ++h) {
      const double h_mx = c_cand[h] * lx - s_cand[h] * ly + cand_lasers[h].x;
      const double h_my = s_cand[h] * lx + c_cand[h] * ly + cand_lasers[h].y;
      sum_cand[h] += evalPointOnMap(h_mx, h_my);
    }
    valid_pts++;
  }

  out.valid_points = valid_pts;
  if (valid_pts < cfg.min_valid_points) {
    out.valid = false;
    return out;
  }

  double best_cand_sum = sum_cand[0];
  for (int h = 1; h < num_cand_hyps; ++h) {
    if (sum_cand[h] > best_cand_sum) {
      best_cand_sum = sum_cand[h];
    }
  }

  out.curr_score = sum_curr / static_cast<double>(valid_pts);
  out.cand_score = best_cand_sum / static_cast<double>(valid_pts);
  out.gain = out.cand_score - out.curr_score;
  out.valid = true;
  return out;
}

inline double ComputeMedian(std::vector<double> vals) {
  if (vals.empty()) return 0.0;
  std::sort(vals.begin(), vals.end());
  const size_t mid = vals.size() / 2;
  if (vals.size() % 2 == 1) {
    return vals[mid];
  }
  return 0.5 * (vals[mid - 1] + vals[mid]);
}

enum class RelocDecisionCode {
  kAcceptLostRecovery = 0,
  kAcceptDriftConfirmed = 1,
  kAcceptWithoutVerify = 2,
  kRejectBelowThreshold = 3,
  kRejectInsufficientData = 4,
  kRejectLowCandidateScore = 5,
  kRejectLikelyDockMoved = 6,
  kRejectInsufficientGain = 7
};

inline const char* DecisionCodeToString(RelocDecisionCode code) {
  switch (code) {
    case RelocDecisionCode::kAcceptLostRecovery: return "ACCEPT_LOST_RECOVERY";
    case RelocDecisionCode::kAcceptDriftConfirmed: return "ACCEPT_DRIFT_CONFIRMED";
    case RelocDecisionCode::kAcceptWithoutVerify: return "ACCEPT_WITHOUT_VERIFY";
    case RelocDecisionCode::kRejectBelowThreshold: return "REJECT_BELOW_THRESHOLD";
    case RelocDecisionCode::kRejectInsufficientData: return "REJECT_INSUFFICIENT_DATA";
    case RelocDecisionCode::kRejectLowCandidateScore: return "REJECT_LOW_CANDIDATE_SCORE";
    case RelocDecisionCode::kRejectLikelyDockMoved: return "REJECT_LIKELY_DOCK_MOVED";
    case RelocDecisionCode::kRejectInsufficientGain: return "REJECT_INSUFFICIENT_GAIN";
  }
  return "UNKNOWN";
}

struct RelocDecisionPolicy {
  bool verify_with_scan_map{true};
  double xy_threshold{0.10};
  double yaw_threshold_deg{3.5};
  double lost_score_threshold{0.15};
  double min_candidate_score{0.14};
  double min_score_gain{0.08};
  int min_required_frames{1};
};

struct RelocDecisionResult {
  bool should_relocalize{false};
  RelocDecisionCode code{RelocDecisionCode::kRejectBelowThreshold};
  double delta_xy{0.0};
  double delta_yaw_deg{0.0};
  double median_curr_score{0.0};
  double median_cand_score{0.0};
  double median_gain{0.0};
  int valid_frames{0};
  int passed_frames{0};
};

// Conservative multi-frame decision ("宁可漏修、绝不改错"):
// 1. Checks pose delta against stage threshold first.
// 2. Uses median across K frames + majority per-frame pass requirement so a single-frame
//    pedestrian or LiDAR glitch cannot trigger a false relocalization.
inline RelocDecisionResult DecideRelocalization(
    const Pose2D& curr_robot_in_map,
    const Pose2D& cand_robot_in_map,
    const MapGridView& map,
    const std::vector<ScanFrameView>& scans,
    const Pose2D& laser_in_base,
    const Pose2D& db_dock_in_map,
    const RelocDecisionPolicy& policy,
    const ScanEvalConfig& scan_cfg = ScanEvalConfig()) {
  RelocDecisionResult res;
  const PoseDelta delta = ComputePoseDelta(curr_robot_in_map, cand_robot_in_map);
  res.delta_xy = delta.xy;
  res.delta_yaw_deg = delta.yaw_deg;

  // Step 1: Zero-cost geometric gate
  if (delta.xy < policy.xy_threshold && delta.yaw_deg < policy.yaw_threshold_deg) {
    res.should_relocalize = false;
    res.code = RelocDecisionCode::kRejectBelowThreshold;
    return res;
  }

  // Step 2: Optional bypass when user explicitly disables scan-map verification
  if (!policy.verify_with_scan_map) {
    res.should_relocalize = true;
    res.code = RelocDecisionCode::kAcceptWithoutVerify;
    return res;
  }

  // Step 3: Multi-frame dual-pose scan-to-map evaluation
  std::vector<double> curr_scores;
  std::vector<double> cand_scores;
  std::vector<double> gains;
  curr_scores.reserve(scans.size());
  cand_scores.reserve(scans.size());
  gains.reserve(scans.size());

  int frame_pass_lost = 0;
  int frame_pass_drift = 0;

  for (const auto& s : scans) {
    const auto pair = EvaluateScanPairOnMap(
        map, s, laser_in_base, curr_robot_in_map, cand_robot_in_map, db_dock_in_map, scan_cfg);
    if (!pair.valid) {
      continue;
    }
    curr_scores.push_back(pair.curr_score);
    cand_scores.push_back(pair.cand_score);
    gains.push_back(pair.gain);

    if (pair.cand_score >= policy.min_candidate_score) {
      if (pair.curr_score < policy.lost_score_threshold &&
          pair.cand_score > pair.curr_score + 0.01) {
        frame_pass_lost++;
      }
      if (pair.gain >= policy.min_score_gain) {
        frame_pass_drift++;
      }
    }
  }

  res.valid_frames = static_cast<int>(curr_scores.size());
  const int required_valid = std::max(1, policy.min_required_frames);
  if (res.valid_frames < required_valid) {
    res.should_relocalize = false;
    res.code = RelocDecisionCode::kRejectInsufficientData;
    return res;
  }

  res.median_curr_score = ComputeMedian(curr_scores);
  res.median_cand_score = ComputeMedian(cand_scores);
  res.median_gain = ComputeMedian(gains);

  // Strict majority requirement: e.g. >= 2 of 3 frames, >= 2 of 2 frames, >= 1 of 1 frame.
  const int majority_needed = (res.valid_frames / 2) + 1;

  // Hard candidate quality floor: reject if walls do not align at candidate pose.
  if (res.median_cand_score < policy.min_candidate_score) {
    res.should_relocalize = false;
    res.code = RelocDecisionCode::kRejectLowCandidateScore;
    return res;
  }

  // Path A: Robot is currently lost (low wall match) while candidate matches map strictly better.
  if (res.median_curr_score < policy.lost_score_threshold &&
      res.median_cand_score > res.median_curr_score + 0.01 &&
      frame_pass_lost >= majority_needed) {
    res.should_relocalize = true;
    res.passed_frames = frame_pass_lost;
    res.code = RelocDecisionCode::kAcceptLostRecovery;
    return res;
  }

  // Path B: Robot is not totally lost, require clear conservative score gain on majority of frames.
  if (res.median_gain >= policy.min_score_gain &&
      frame_pass_drift >= majority_needed) {
    res.should_relocalize = true;
    res.passed_frames = frame_pass_drift;
    res.code = RelocDecisionCode::kAcceptDriftConfirmed;
    return res;
  }

  // Conservative rejection ("宁可漏修、绝不改错")
  res.should_relocalize = false;
  res.passed_frames = std::max(frame_pass_lost, frame_pass_drift);
  if (res.median_gain < -0.05) {
    res.code = RelocDecisionCode::kRejectLikelyDockMoved;
  } else {
    res.code = RelocDecisionCode::kRejectInsufficientGain;
  }
  return res;
}

}  // namespace dock_reloc
}  // namespace robot_bringup
