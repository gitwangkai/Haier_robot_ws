// Isolated regression test: P1-1 lidar_dock_detector_core.hpp hardening
// - V-groove strict rejection when evaluated == false within strict range
// - ±pi wrap-around beam clustering & modular shortest-arc gap in VerifyValley/EvaluateVGroove
// - Disjoint runner-up ambiguity margin (pair_min_score_margin) without clutter veto
//
// Build & run: tests/regression/run_tests.sh
#include "robot_bringup/lidar_dock_detector_core.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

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

double WrapAngle(double a) {
  while (a >= M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

robot_bringup::LaserScanInput MakeScan(int n, float bg_range = 5.0f, float bg_intensity = 20.0f) {
  robot_bringup::LaserScanInput scan;
  scan.angle_min = -M_PI;
  scan.angle_increment = (2.0 * M_PI) / static_cast<double>(n);
  scan.angle_max = scan.angle_min + scan.angle_increment * static_cast<double>(n - 1);
  scan.range_min = 0.05;
  scan.range_max = 20.0;
  scan.ranges.assign(static_cast<size_t>(n), bg_range);
  scan.intensities.assign(static_cast<size_t>(n), bg_intensity);
  return scan;
}

// Paint a dual-stripe dock (with optional V-groove) centered at `center_angle` and `range_m`.
// Stripes are placed around |s| in [stripe_inner_s, stripe_outer_s] so their centroids sit
// ~0.158 m apart by default (center_dist = 2 * 0.079 = 0.158 m).
void PaintDock(robot_bringup::LaserScanInput &scan,
               double center_angle,
               double range_m,
               bool with_v_groove,
               double v_depth = 0.052,
               double valley_intensity = 40.0,
               double stripe_intensity = 180.0,
               double half_span = 0.079,
               double stripe_half_width = 0.010) {
  const int n = static_cast<int>(scan.ranges.size());
  const double inner_limit = half_span - stripe_half_width;
  const double outer_limit = half_span + stripe_half_width;

  for (int i = 0; i < n; ++i) {
    const double ang = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const double da = WrapAngle(ang - center_angle);
    if (std::abs(da) > 0.35) {
      continue;
    }
    const double cos_da = std::cos(da);
    if (cos_da <= 0.5) {
      continue;
    }
    const double s = range_m * std::tan(da);
    const double abs_s = std::abs(s);

    if (abs_s >= inner_limit && abs_s <= outer_limit) {
      scan.ranges[static_cast<size_t>(i)] = static_cast<float>(range_m / cos_da);
      scan.intensities[static_cast<size_t>(i)] = static_cast<float>(stripe_intensity);
    } else if (abs_s < inner_limit) {
      double depth = 0.0;
      if (with_v_groove) {
        depth = v_depth * (1.0 - abs_s / inner_limit);
      }
      scan.ranges[static_cast<size_t>(i)] = static_cast<float>((range_m + depth) / cos_da);
      scan.intensities[static_cast<size_t>(i)] = static_cast<float>(valley_intensity);
    }
  }
}

robot_bringup::DetectorConfig BaseVGrooveConfig() {
  robot_bringup::DetectorConfig cfg;
  cfg.enable_v_groove_check = true;
  cfg.v_groove_strict_max_range = 1.80;
  cfg.v_groove_min_points = 6;
  cfg.v_groove_edge_margin_beams = 2;
  cfg.v_groove_min_depth = 0.030;
  cfg.v_groove_max_depth = 0.075;
  cfg.v_groove_apex_max_offset_ratio = 0.35;
  cfg.v_groove_min_wing_drop = 0.012;
  cfg.check_valley = true;
  cfg.valley_max_intensity = 95.0;
  cfg.ema_alpha = 1.0;  // Disable smoothing across test cases using fresh detectors
  return cfg;
}

}  // namespace

int main() {
  using robot_bringup::DetectedDockPose;
  using robot_bringup::DetectorConfig;
  using robot_bringup::LidarDockDetectorCore;

  std::printf("lidar dock detector hardening\n");

  // 1. Strict V-groove rejection when evaluated == false within strict max range.
  {
    DetectorConfig cfg = BaseVGrooveConfig();
    cfg.v_groove_min_points = 6;

    // Sparse scan (240 beams) at 0.80 m has fewer than 6 interior points -> evaluated == false.
    LidarDockDetectorCore detector(cfg);
    auto sparse_scan = MakeScan(240);
    PaintDock(sparse_scan, 0.0, 0.80, /*with_v_groove=*/true);
    DetectedDockPose pose;
    Check(!detector.ProcessScan(sparse_scan, pose),
          "strict zone rejects candidate when V-groove evaluated == false (too few interior beams)");

    // Dense scan (1440 beams) at 0.80 m with flat wall (no V-groove) -> evaluated == true, valid == false.
    detector.Reset();
    auto flat_scan = MakeScan(1440);
    PaintDock(flat_scan, 0.0, 0.80, /*with_v_groove=*/false);
    Check(!detector.ProcessScan(flat_scan, pose),
          "strict zone rejects flat-wall candidate (V-groove valid == false)");

    // Dense scan (1440 beams) at 0.80 m with valid V-groove -> accepted.
    detector.Reset();
    auto v_scan = MakeScan(1440);
    PaintDock(v_scan, 0.0, 0.80, /*with_v_groove=*/true);
    Check(detector.ProcessScan(v_scan, pose) && pose.v_groove_valid,
          "strict zone accepts valid V-groove candidate");

    // Beyond strict max range (2.20 m), evaluated == false must still allow dual-stripe pairing.
    detector.Reset();
    cfg.v_groove_min_points = 40;  // Force evaluated == false at 2.20 m
    LidarDockDetectorCore far_detector(cfg);
    auto far_scan = MakeScan(1440);
    PaintDock(far_scan, 0.0, 2.20, /*with_v_groove=*/false);
    Check(far_detector.ProcessScan(far_scan, pose) && !pose.v_groove_valid,
          "far range (> v_groove_strict_max_range) allows dual-stripe fallback when V-groove not evaluated");
  }

  // 2. ±pi wrap-around beam clustering merges a single stripe split across n-1 -> 0.
  {
    DetectorConfig cfg;
    cfg.cluster_min_points = 1;
    cfg.cluster_max_points = 15;
    cfg.cluster_max_width = 0.09;
    cfg.cluster_max_index_diff = 2;
    cfg.enable_single_fallback = false;

    auto scan = MakeScan(720);
    // Paint beams {718, 719, 0, 1} across the -pi/+pi boundary at 1.0 m.
    for (int idx : {0, 1, 718, 719}) {
      scan.ranges[static_cast<size_t>(idx)] = 1.0f;
      scan.intensities[static_cast<size_t>(idx)] = 200.0f;
    }

    LidarDockDetectorCore detector(cfg);
    DetectedDockPose pose;
    const bool ok = detector.ProcessScan(scan, pose);
    const auto &clusters = detector.GetLastClusters();
    Check(!ok, "single wrap-around stripe does not self-pair");
    Check(clusters.size() == 1,
          "wrap-around beam clustering merges n-1..0 stripe into 1 cluster");
    if (clusters.size() == 1) {
      Check(clusters[0].points.size() == 4 &&
                clusters[0].min_index == 718 && clusters[0].max_index == 1,
            "wrap-merged cluster preserves 4 points and wrap min/max indices");
    }
  }

  // 3. ±pi wrap-around modular shortest-arc gap in VerifyValley() and EvaluateVGroove().
  {
    DetectorConfig cfg = BaseVGrooveConfig();
    LidarDockDetectorCore detector(cfg);

    auto wrap_dock = MakeScan(1440);
    PaintDock(wrap_dock, M_PI, 0.80, /*with_v_groove=*/true);
    DetectedDockPose pose;
    const bool ok = detector.ProcessScan(wrap_dock, pose);
    Check(ok && pose.v_groove_valid,
          "wrap-around dock centered at +-pi passes VerifyValley and EvaluateVGroove");
    Check(std::abs(std::abs(pose.angle) - M_PI) < 0.05,
          "wrap-around dock azimuth stays near +-pi");

    // Corrupt the wrap-around valley across n-1 -> 0 with high intensity -> VerifyValley must reject.
    detector.Reset();
    auto bad_valley = MakeScan(1440);
    PaintDock(bad_valley, M_PI, 0.80, /*with_v_groove=*/true, 0.052, /*valley_intensity=*/140.0);
    Check(!detector.ProcessScan(bad_valley, pose),
          "wrap-around VerifyValley rejects high-intensity inter-stripe gap");
  }

  // 4. Disjoint runner-up ambiguity margin (pair_min_score_margin) without clutter veto.
  {
    DetectorConfig cfg = BaseVGrooveConfig();
    cfg.pair_min_score_margin = 0.005;

    // 4a. Two disjoint competing V-groove docks with identical error -> rejected as ambiguous.
    {
      LidarDockDetectorCore detector(cfg);
      auto scan = MakeScan(1440);
      PaintDock(scan, 0.60, 0.80, /*with_v_groove=*/true);
      PaintDock(scan, -0.60, 0.80, /*with_v_groove=*/true);
      DetectedDockPose pose;
      Check(!detector.ProcessScan(scan, pose),
            "two disjoint competing V-groove docks within margin rejected as ambiguous");
    }

    // 4b. One V-groove dock (0.0 rad, 0.80 m) + one disjoint non-V-groove clutter pair (2.0 rad, 2.20 m):
    // clutter (v_groove_valid == false) must NOT veto the V-groove-verified dock.
    {
      LidarDockDetectorCore detector(cfg);
      auto scan = MakeScan(1440);
      PaintDock(scan, 0.0, 0.80, /*with_v_groove=*/true);
      PaintDock(scan, 2.0, 2.20, /*with_v_groove=*/false);
      DetectedDockPose pose;
      const bool ok = detector.ProcessScan(scan, pose);
      Check(ok && pose.v_groove_valid && std::abs(pose.angle) < 0.05,
            "disjoint non-V-groove far clutter does not veto V-groove-verified dock");
    }

    // 4c. Two disjoint V-groove docks with score gap >= pair_min_score_margin -> best accepted.
    {
      LidarDockDetectorCore detector(cfg);
      auto scan = MakeScan(1440);
      // Dock A: exact 0.158 m spacing at +0.60 rad (error ~ 0)
      PaintDock(scan, 0.60, 0.80, /*with_v_groove=*/true, 0.052, 40.0, 180.0, 0.079);
      // Dock B: skewed 0.178 m spacing at -0.60 rad (error ~ 0.020 * 0.7 = 0.014 >= 0.005)
      PaintDock(scan, -0.60, 0.80, /*with_v_groove=*/true, 0.052, 40.0, 180.0, 0.089);
      DetectedDockPose pose;
      const bool ok = detector.ProcessScan(scan, pose);
      Check(ok && std::abs(pose.angle - 0.60) < 0.05,
            "disjoint docks with score gap >= pair_min_score_margin select the better dock");
    }
  }

  std::printf("lidar dock detector hardening: %s (%d failure(s))\n",
              g_failures == 0 ? "PASS" : "FAIL", g_failures);
  return g_failures == 0 ? 0 : 1;
}
