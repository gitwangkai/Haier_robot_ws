// Unit tests for robot_bringup::dock_reloc (pure C++17, no ROS runtime required).

#include "robot_bringup/dock_relocalization_core.hpp"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <vector>

using namespace robot_bringup::dock_reloc;

#define CHECK(cond)                                                          \
  do {                                                                       \
    if (!(cond)) {                                                           \
      std::cerr << "FAILED: " #cond " at line " << __LINE__ << std::endl;   \
      std::exit(1);                                                          \
    }                                                                        \
  } while (0)

namespace {

bool Near(double a, double b, double eps = 1e-4) {
  return std::fabs(a - b) <= eps;
}

// Build a 10m x 10m synthetic room occupancy grid (resolution 0.05m, 200x200 cells)
// centered at (0,0), with walls at x=+-3.0m, y=+-2.5m and an interior pillar at (1.0, 1.2).
struct SyntheticRoom {
  uint32_t width{200};
  uint32_t height{200};
  double res{0.05};
  double origin_x{-5.0};
  double origin_y{-5.0};
  std::vector<int8_t> data;

  SyntheticRoom() : data(200 * 200, 0) {
    auto markCell = [&](double wx, double wy) {
      int c = static_cast<int>(std::floor((wx - origin_x) / res));
      int r = static_cast<int>(std::floor((wy - origin_y) / res));
      if (c >= 0 && c < static_cast<int>(width) && r >= 0 && r < static_cast<int>(height)) {
        data[static_cast<size_t>(r) * width + static_cast<size_t>(c)] = 100;
      }
    };
    // Room perimeter walls: x = +-3.0, y = +-2.5
    for (double x = -3.0; x <= 3.0; x += 0.02) {
      markCell(x, -2.5);
      markCell(x, 2.5);
    }
    for (double y = -2.5; y <= 2.5; y += 0.02) {
      markCell(-3.0, y);
      markCell(3.0, y);
    }
    // Interior pillar around (0.8, 1.2)
    for (double x = 0.6; x <= 1.0; x += 0.02) {
      markCell(x, 1.0);
      markCell(x, 1.4);
    }
    for (double y = 1.0; y <= 1.4; y += 0.02) {
      markCell(0.6, y);
      markCell(1.0, y);
    }
  }

  MapGridView view() const {
    MapGridView v;
    v.width = width;
    v.height = height;
    v.resolution = res;
    v.origin_x = origin_x;
    v.origin_y = origin_y;
    v.origin_yaw = 0.0;
    v.data = data.data();
    return v;
  }

  // Raycast 360 beams (1 deg step) from true_laser_pose on the synthetic room
  std::vector<float> raycast(const Pose2D& true_laser_pose, bool occlude_sector = false) const {
    const int n = 360;
    std::vector<float> ranges(n, 15.0f);
    for (int i = 0; i < n; ++i) {
      const double a_local = -M_PI + i * (2.0 * M_PI / n);
      if (occlude_sector && i >= 60 && i <= 260) {
        // Simulate temporary close dynamic obstacle (e.g. pedestrian / cart)
        ranges[i] = 0.70f;
        continue;
      }
      const double a_world = true_laser_pose.yaw + a_local;
      const double ca = std::cos(a_world);
      const double sa = std::sin(a_world);
      for (double r = 0.20; r <= 10.0; r += 0.025) {
        const double wx = true_laser_pose.x + r * ca;
        const double wy = true_laser_pose.y + r * sa;
        int c = static_cast<int>(std::floor((wx - origin_x) / res));
        int rw = static_cast<int>(std::floor((wy - origin_y) / res));
        if (c >= 0 && c < static_cast<int>(width) && rw >= 0 && rw < static_cast<int>(height)) {
          if (data[static_cast<size_t>(rw) * width + static_cast<size_t>(c)] > 65) {
            ranges[i] = static_cast<float>(r);
            break;
          }
        }
      }
    }
    return ranges;
  }
};

ScanFrameView MakeScanView(const std::vector<float>& ranges) {
  ScanFrameView v;
  v.angle_min = -M_PI;
  v.angle_increment = 2.0 * M_PI / static_cast<double>(ranges.size());
  v.ranges = ranges.data();
  v.count = ranges.size();
  return v;
}

void TestModelAInversion() {
  // Dock against wall at (3.0, 0.5), normal pointing into wall yaw = 0
  const Pose2D db_dock{3.0, 0.5, 0.0};
  // Robot at (2.1, 0.7), yaw = -0.2 rad
  const Pose2D true_robot{2.1, 0.7, -0.2};
  // Forward observation: dock_in_base = inv(true_robot) * db_dock
  const Pose2D dock_in_base = Compose(Invert(true_robot), db_dock);
  const Pose2D est_robot = ComputeRobotPoseFromLidarDock(db_dock, dock_in_base);
  CHECK(Near(est_robot.x, true_robot.x));
  CHECK(Near(est_robot.y, true_robot.y));
  CHECK(Near(est_robot.yaw, true_robot.yaw));

  // Arbitrary rotated dock (-135 deg)
  const Pose2D db_dock2{-1.2, 2.3, -2.35619449};
  const Pose2D true_robot2{-0.5, 2.9, 1.1};
  const Pose2D dock_in_base2 = Compose(Invert(true_robot2), db_dock2);
  const Pose2D est_robot2 = ComputeRobotPoseFromLidarDock(db_dock2, dock_in_base2);
  CHECK(Near(est_robot2.x, true_robot2.x));
  CHECK(Near(est_robot2.y, true_robot2.y));
  CHECK(Near(est_robot2.yaw, true_robot2.yaw));
}

void TestModelBChargingContact() {
  // Matches auto_docking.cpp set_dock_pose_charging convention:
  // robot docked at (2.8, 0.5, yaw=pi), L_rear=0.20 -> dock at (3.0, 0.5, yaw=0)
  const Pose2D db_dock{3.0, 0.5, 0.0};
  const Pose2D est_robot = ComputeRobotPoseWhenDocked(db_dock, 0.20);
  CHECK(Near(est_robot.x, 2.80));
  CHECK(Near(est_robot.y, 0.50));
  CHECK(Near(std::fabs(est_robot.yaw), M_PI, 1e-4));

  // Dock rotated +90 deg (wall at +Y, robot faces -Y = -90 deg)
  const Pose2D db_dock_y{1.0, 2.5, M_PI_2};
  const Pose2D est_robot_y = ComputeRobotPoseWhenDocked(db_dock_y, 0.20);
  CHECK(Near(est_robot_y.x, 1.0));
  CHECK(Near(est_robot_y.y, 2.30));
  CHECK(Near(est_robot_y.yaw, -M_PI_2));
}

void TestStationarySampleGate() {
  std::vector<Pose2D> good_samples(6, Pose2D{0.85, 0.02, 0.03});
  auto r1 = EvaluateDockSamples(good_samples, 6, 0.25, 2.00, 40.0);
  CHECK(r1.stable);
  CHECK(Near(r1.range, std::hypot(0.85, 0.02)));

  // Too far (> 2.0m) -> rejected
  std::vector<Pose2D> far_samples(6, Pose2D{2.30, 0.0, 0.0});
  CHECK(!EvaluateDockSamples(far_samples, 6, 0.25, 2.00, 40.0).stable);

  // Too oblique (55 deg) -> rejected
  std::vector<Pose2D> oblique_samples(6, Pose2D{0.80, 0.0, 55.0 * M_PI / 180.0});
  CHECK(!EvaluateDockSamples(oblique_samples, 6, 0.25, 2.00, 40.0).stable);

  // Jittery batch (>3cm spread) -> rejected
  auto noisy = good_samples;
  noisy[0].x += 0.08;
  CHECK(!EvaluateDockSamples(noisy, 6, 0.25, 2.00, 40.0).stable);
}

void TestDriftConfirmedVsMovedDockVsLost() {
  SyntheticRoom room;
  const Pose2D db_dock{2.95, 0.0, 0.0};
  const Pose2D laser_in_base{0.15, 0.0, 0.0};
  const Pose2D true_robot{2.0, 0.0, 0.0};
  const Pose2D true_laser = Compose(true_robot, laser_in_base);

  const auto scan_good = room.raycast(true_laser, false);
  const std::vector<ScanFrameView> scans3{
      MakeScanView(scan_good), MakeScanView(scan_good), MakeScanView(scan_good)};

  RelocDecisionPolicy policy;
  policy.verify_with_scan_map = true;
  policy.xy_threshold = 0.08;
  policy.yaw_threshold_deg = 3.5;
  policy.lost_score_threshold = 0.15;
  policy.min_candidate_score = 0.25;
  policy.min_score_gain = 0.10;
  policy.min_required_frames = 2;

  ScanEvalConfig scfg;
  scfg.angular_step = 2;

  // Case A: Robot actually drifted by 30cm + 6 deg, charger did NOT move
  {
    const Pose2D drifted_curr{1.70, 0.12, 0.105};
    const auto dec = DecideRelocalization(
        drifted_curr, true_robot, room.view(), scans3, laser_in_base, db_dock, policy, scfg);
    CHECK(dec.should_relocalize);
    CHECK(dec.code == RelocDecisionCode::kAcceptDriftConfirmed ||
          dec.code == RelocDecisionCode::kAcceptLostRecovery);
    CHECK(dec.median_cand_score > 0.70);
    CHECK(dec.median_gain >= 0.08);
  }

  // Case B: Robot localization is ACCURATE, but charger was physically moved by 35cm!
  {
    // Observed dock shifted, so naive inversion proposes a false robot pose 35cm away
    const Pose2D false_cand{2.0, -0.35, 0.08};
    const auto dec = DecideRelocalization(
        true_robot, false_cand, room.view(), scans3, laser_in_base, db_dock, policy, scfg);
    CHECK(!dec.should_relocalize);
    CHECK(dec.code == RelocDecisionCode::kRejectLikelyDockMoved ||
          dec.code == RelocDecisionCode::kRejectLowCandidateScore);
    CHECK(dec.median_gain < -0.10);
  }

  // Case C: Robot completely lost (1.8m / 45 deg wrong) -> lost recovery accepted
  {
    const Pose2D lost_curr{0.2, -1.5, 0.8};
    const auto dec = DecideRelocalization(
        lost_curr, true_robot, room.view(), scans3, laser_in_base, db_dock, policy, scfg);
    CHECK(dec.should_relocalize);
    CHECK(dec.code == RelocDecisionCode::kAcceptLostRecovery);
    CHECK(dec.median_curr_score < 0.15);
    CHECK(dec.median_cand_score > 0.70);
  }

  // Case D: Small error below threshold -> immediate zero-cost exit without evaluating scans
  {
    const Pose2D tiny_err{2.03, 0.02, 0.01};
    const auto dec = DecideRelocalization(
        tiny_err, true_robot, room.view(), scans3, laser_in_base, db_dock, policy, scfg);
    CHECK(!dec.should_relocalize);
    CHECK(dec.code == RelocDecisionCode::kRejectBelowThreshold);
    CHECK(dec.valid_frames == 0);
  }

  // Case E: Multi-frame median resilience (1 of 3 frames heavily occluded by pedestrian)
  {
    const auto scan_occluded = room.raycast(true_laser, true);
    const std::vector<ScanFrameView> mixed_scans{
        MakeScanView(scan_good), MakeScanView(scan_occluded), MakeScanView(scan_good)};
    const Pose2D drifted_curr{1.70, 0.12, 0.105};
    const auto dec = DecideRelocalization(
        drifted_curr, true_robot, room.view(), mixed_scans, laser_in_base, db_dock, policy, scfg);
    CHECK(dec.should_relocalize);
    CHECK(dec.valid_frames == 3);
    CHECK(dec.passed_frames >= 2);
  }

  // Case F: Realistic dock calibration / contact play (+8cm, +3.5deg) while robot is 180deg flipped
  {
    const Pose2D flipped_curr{1.0, -0.3, M_PI};
    const Pose2D noisy_cand{true_robot.x + 0.08, true_robot.y - 0.04, true_robot.yaw + 3.5 * M_PI / 180.0};
    const auto dec = DecideRelocalization(
        flipped_curr, noisy_cand, room.view(), scans3, laser_in_base, db_dock, policy, scfg);
    CHECK(dec.should_relocalize);
    CHECK(dec.median_cand_score >= 0.25);
  }
}

void TestConservativeInfiniteWallReject() {
  // Featureless parallel walls at y = +-2.5m ONLY (no x walls in range),
  // robot shifts strictly parallel along X -> scores tie -> must conservatively reject!
  SyntheticRoom corridor;
  std::fill(corridor.data.begin(), corridor.data.end(), static_cast<int8_t>(0));
  for (double x = -4.8; x <= 4.8; x += 0.02) {
    int c = static_cast<int>(std::floor((x - corridor.origin_x) / corridor.res));
    int r1 = static_cast<int>(std::floor((-2.5 - corridor.origin_y) / corridor.res));
    int r2 = static_cast<int>(std::floor((2.5 - corridor.origin_y) / corridor.res));
    corridor.data[static_cast<size_t>(r1) * corridor.width + static_cast<size_t>(c)] = 100;
    corridor.data[static_cast<size_t>(r2) * corridor.width + static_cast<size_t>(c)] = 100;
  }

  const Pose2D db_dock{0.0, 2.45, M_PI_2};
  const Pose2D laser_in_base{0.0, 0.0, 0.0};
  const Pose2D curr{0.0, 1.5, M_PI_2};
  const Pose2D cand{0.35, 1.5, M_PI_2};  // Pure parallel shift along featureless wall

  const auto scan = corridor.raycast(curr, false);
  const std::vector<ScanFrameView> scans3{
      MakeScanView(scan), MakeScanView(scan), MakeScanView(scan)};

  RelocDecisionPolicy policy;
  policy.verify_with_scan_map = true;
  policy.xy_threshold = 0.10;
  policy.min_candidate_score = 0.14;
  policy.min_score_gain = 0.08;

  const auto dec = DecideRelocalization(
      curr, cand, corridor.view(), scans3, laser_in_base, db_dock, policy);
  CHECK(!dec.should_relocalize);
  CHECK(dec.code == RelocDecisionCode::kRejectInsufficientGain);
}

}  // namespace

int main() {
  TestModelAInversion();
  TestModelBChargingContact();
  TestStationarySampleGate();
  TestDriftConfirmedVsMovedDockVsLost();
  TestConservativeInfiniteWallReject();
  std::cout << "ALL dock_relocalization_core_test CASES PASSED!" << std::endl;
  return 0;
}
