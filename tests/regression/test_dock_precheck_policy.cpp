#include <cassert>
#include <iostream>
#include <string>

#include "robot_bringup/dock_precheck_policy.hpp"

using namespace robot_bringup::dock_precheck;

static void testNoMapAndNoDockPoseRejected() {
  Config cfg;
  Input no_map;
  no_map.has_map = false;
  no_map.has_dock_pose = false;
  no_map.lidar_dock_visible = true;
  no_map.lidar_dock_dist = 0.8;
  auto d1 = evaluateDockPrecheck(no_map, cfg);
  assert(d1.action == Action::REJECT_NO_MAP);
  assert(!d1.service_success);
  assert(d1.code == "NO_MAP");

  Input no_pose;
  no_pose.has_map = true;
  no_pose.has_dock_pose = false;
  no_pose.lidar_dock_visible = true;
  no_pose.lidar_dock_dist = 0.8;
  auto d2 = evaluateDockPrecheck(no_pose, cfg);
  assert(d2.action == Action::REJECT_NO_DOCK_POSE);
  assert(!d2.service_success);
  assert(d2.code == "NO_DOCK_POSE");

  Input busy;
  busy.is_busy = true;
  auto d3 = evaluateDockPrecheck(busy, cfg);
  assert(d3.action == Action::REJECT_BUSY);
  assert(!d3.service_success);
  assert(d3.code == "DOCK_BUSY");
}

static void testHealthyLocalizationStartsNormally() {
  Config cfg;
  Input in;
  in.has_map = true;
  in.has_dock_pose = true;
  in.quality_valid = true;
  in.quality_score = 0.78;
  in.lidar_dock_visible = false;
  auto d = evaluateDockPrecheck(in, cfg);
  assert(d.action == Action::START_DOCK_NORMAL);
  assert(d.service_success);
  assert(d.code == "DOCK_INITIATED");
  assert(d.state == "goto_dock_pose");
}

static void testMismatchWithVisibleDockTriggersStrategyBFallback() {
  Config cfg;
  Input in;
  in.has_map = true;
  in.has_dock_pose = true;
  in.quality_valid = true;
  in.quality_score = 0.08;
  in.lidar_dock_visible = true;
  in.lidar_dock_dist = 1.12;
  auto d = evaluateDockPrecheck(in, cfg);
  assert(d.action == Action::START_DOCK_FALLBACK_LIDAR);
  assert(d.service_success);
  assert(d.code == "DOCK_FALLBACK_LIDAR_ONLY");
  assert(d.message.find("0.08") != std::string::npos);
  assert(d.message.find("1.12") != std::string::npos);
}

static void testMismatchWithoutDockStartsRelocalization() {
  Config cfg;
  Input in;
  in.has_map = true;
  in.has_dock_pose = true;
  in.quality_valid = true;
  in.quality_score = 0.11;
  in.lidar_dock_visible = false;
  auto d = evaluateDockPrecheck(in, cfg);
  assert(d.action == Action::START_RELOCALIZATION);
  assert(d.service_success);
  assert(d.code == "RELOCALIZING_BEFORE_DOCK");
  assert(d.state == "relocalizing_before_dock");
}

static void testRelocOutcomes() {
  Config cfg;
  // 1. In progress -> WAIT
  auto w = evaluateRelocOutcome("rotating_2_6", false, 0.10, false, -1.0, cfg);
  assert(w.action == RelocOutcomeAction::WAIT);

  // 2. Succeeded -> START_DOCK_NORMAL
  auto ok = evaluateRelocOutcome("succeeded", false, 0.79, false, -1.0, cfg);
  assert(ok.action == RelocOutcomeAction::START_DOCK_NORMAL);
  assert(ok.code == "RELOC_OK_START_DOCK");

  // 3. Failed without dock -> FAIL_LOCALIZATION
  auto fail = evaluateRelocOutcome("failed_no_match", false, 0.09, false, -1.0, cfg);
  assert(fail.action == RelocOutcomeAction::FAIL_LOCALIZATION);
  assert(fail.code == "LOCALIZATION_FAILED");
  assert(fail.dock_result == "dock_failed_localization");
  assert(fail.message.find("手动移动到充电桩附近或者创建地图") != std::string::npos);

  // 4. Failed but rotated onto a visible dock -> Strategy B fallback
  auto rescue = evaluateRelocOutcome("failed_no_match", false, 0.09, true, 1.35, cfg);
  assert(rescue.action == RelocOutcomeAction::START_DOCK_FALLBACK_LIDAR);
  assert(rescue.code == "DOCK_FALLBACK_LIDAR_ONLY");

  // 5. E-stop rejected even with visible dock -> must fail, not move
  auto estop = evaluateRelocOutcome("rejected_estop", false, 0.09, true, 1.00, cfg);
  assert(estop.action == RelocOutcomeAction::FAIL_LOCALIZATION);

  // 6. Canceled -> CANCELED
  auto cancel = evaluateRelocOutcome("canceled", false, 0.09, false, -1.0, cfg);
  assert(cancel.action == RelocOutcomeAction::CANCELED);
  assert(cancel.dock_result == "dock_canceled");
}

static void testFeedbackJsonFormat() {
  const std::string js = formatDockFeedbackJson(
      "LOCALIZATION_FAILED", "undock", 0.09, 0.32, false, -1.0,
      "定位错误(当前地图匹配分 0.09 < 0.32)");
  assert(js.find("\"code\":\"LOCALIZATION_FAILED\"") != std::string::npos);
  assert(js.find("\"map_match_score\":0.090") != std::string::npos);
  assert(js.find("\"lidar_dock_visible\":false") != std::string::npos);
  assert(js.front() == '{' && js.back() == '}');
}

int main() {
  testNoMapAndNoDockPoseRejected();
  testHealthyLocalizationStartsNormally();
  testMismatchWithVisibleDockTriggersStrategyBFallback();
  testMismatchWithoutDockStartsRelocalization();
  testRelocOutcomes();
  testFeedbackJsonFormat();
  std::cout << "test_dock_precheck_policy: ALL PASSED\n";
  return 0;
}
