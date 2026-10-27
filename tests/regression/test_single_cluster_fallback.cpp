// Isolated regression test: single-cluster fallback is OFF by default and only
// produces a dock pose when explicitly enabled.
//
// Runs without ROS. The detection core is pure STL, so this compiles with a plain
// host compiler and executes the real production header, not a re-implementation.
//
// Build & run:  tests/regression/run_tests.sh
#include "robot_bringup/lidar_dock_detector_core.hpp"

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

// A 360-degree-ish scan with no reflectors at all.
robot_bringup::LaserScanInput EmptyScan(int n = 720) {
  robot_bringup::LaserScanInput scan;
  scan.angle_min = -M_PI;
  scan.angle_increment = (2.0 * M_PI) / static_cast<double>(n);
  scan.angle_max = scan.angle_min + scan.angle_increment * static_cast<double>(n - 1);
  scan.range_min = 0.05;
  scan.range_max = 20.0;
  scan.ranges.assign(static_cast<size_t>(n), 5.0f);
  scan.intensities.assign(static_cast<size_t>(n), 20.0f);  // low: no reflectors
  return scan;
}

// Paint one reflector stripe: `count` adjacent beams at `range` and `angle`.
void PaintStripe(robot_bringup::LaserScanInput &scan, double angle, double range,
                 int count, double intensity) {
  const int n = static_cast<int>(scan.ranges.size());
  int center = static_cast<int>((angle - scan.angle_min) / scan.angle_increment + 0.5);
  for (int k = 0; k < count; ++k) {
    const int idx = center + k;
    if (idx < 0 || idx >= n) continue;
    scan.ranges[static_cast<size_t>(idx)] = static_cast<float>(range);
    scan.intensities[static_cast<size_t>(idx)] = static_cast<float>(intensity);
  }
}

}  // namespace

int main() {
  using robot_bringup::DetectedDockPose;
  using robot_bringup::DetectorConfig;
  using robot_bringup::LidarDockDetectorCore;

  std::printf("single-cluster fallback\n");

  // 1. The default must keep the degradation path disabled.
  {
    DetectorConfig defaults;
    Check(defaults.enable_single_fallback == false,
          "DetectorConfig::enable_single_fallback defaults to false");
    Check(defaults.single_cluster_min_points >= 3,
          "single_cluster_min_points stays >= 3");
  }

  // 2. A single reflector with the default config must NOT be accepted as a dock.
  {
    LidarDockDetectorCore detector;
    auto scan = EmptyScan();
    PaintStripe(scan, 0.0, 1.0, 4, 250.0);  // one stripe, high reflectivity
    DetectedDockPose pose;
    const bool ok = detector.ProcessScan(scan, pose);
    Check(!ok, "single reflector rejected while fallback disabled");
    Check(!pose.valid, "pose not marked valid while fallback disabled");
    Check(detector.GetLastClusters().size() == 1,
          "exactly one reflector cluster was extracted");
  }

  // 3. The same scan IS accepted once the degradation path is explicitly enabled.
  {
    DetectorConfig config;
    config.enable_single_fallback = true;
    LidarDockDetectorCore detector(config);
    auto scan = EmptyScan();
    PaintStripe(scan, 0.0, 1.0, 4, 250.0);
    DetectedDockPose pose;
    const bool ok = detector.ProcessScan(scan, pose);
    Check(ok, "single reflector accepted once fallback enabled");
    Check(pose.valid, "pose marked valid once fallback enabled");
    Check(std::abs(pose.range - 1.0) < 0.15,
          "fallback range is close to the painted 1.0 m");
  }

  // 4. An empty scene never reports a dock, fallback on or off.
  {
    for (int enabled = 0; enabled <= 1; ++enabled) {
      DetectorConfig config;
      config.enable_single_fallback = (enabled == 1);
      LidarDockDetectorCore detector(config);
      auto scan = EmptyScan();
      DetectedDockPose pose;
      const bool ok = detector.ProcessScan(scan, pose);
      Check(!ok, enabled ? "no reflectors -> no dock (fallback on)"
                         : "no reflectors -> no dock (fallback off)");
    }
  }

  // 5. Malformed input is rejected rather than crashing.
  {
    LidarDockDetectorCore detector;
    DetectedDockPose pose;
    robot_bringup::LaserScanInput bad;
    bad.ranges = {1.0f, 2.0f};
    bad.intensities = {1.0f};  // size mismatch
    Check(!detector.ProcessScan(bad, pose), "mismatched ranges/intensities rejected");
  }

  std::printf("single-cluster fallback: %s (%d failure(s))\n",
              g_failures == 0 ? "PASS" : "FAIL", g_failures);
  return g_failures == 0 ? 0 : 1;
}
