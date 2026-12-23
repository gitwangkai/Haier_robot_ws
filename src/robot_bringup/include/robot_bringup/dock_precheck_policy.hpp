#pragma once

#include <cmath>
#include <cstdio>
#include <string>

namespace robot_bringup::dock_precheck {

struct Config {
  double quality_threshold{0.32};
  double lidar_dock_max_dist{2.40};
  double reloc_timeout_sec{90.0};
};

struct Input {
  bool has_map{false};
  bool has_dock_pose{false};
  bool is_busy{false};
  bool quality_valid{false};
  double quality_score{-1.0};
  bool lidar_dock_visible{false};
  double lidar_dock_dist{-1.0};
};

enum class Action {
  REJECT_NO_MAP,
  REJECT_NO_DOCK_POSE,
  REJECT_BUSY,
  START_DOCK_NORMAL,
  START_DOCK_FALLBACK_LIDAR,
  START_RELOCALIZATION
};

struct Decision {
  Action action{Action::REJECT_NO_MAP};
  bool service_success{false};
  std::string code;
  std::string state;
  std::string message;
};

enum class RelocOutcomeAction {
  WAIT,
  START_DOCK_NORMAL,
  START_DOCK_FALLBACK_LIDAR,
  FAIL_LOCALIZATION,
  CANCELED
};

struct RelocOutcomeDecision {
  RelocOutcomeAction action{RelocOutcomeAction::WAIT};
  std::string code;
  std::string state;
  std::string dock_result;
  std::string message;
};

inline std::string formatDouble2(double value) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.2f", value);
  return std::string(buf);
}

inline std::string escapeJson(const std::string& input) {
  std::string out;
  out.reserve(input.size() + 8);
  for (char c : input) {
    switch (c) {
      case '"':  out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:   out += c; break;
    }
  }
  return out;
}

inline std::string formatDockFeedbackJson(
    const std::string& code,
    const std::string& state,
    double map_match_score,
    double threshold,
    bool lidar_dock_visible,
    double lidar_dock_dist,
    const std::string& message) {
  char num_buf[128];
  const double safe_score = std::isfinite(map_match_score) ? map_match_score : -1.0;
  const double safe_thresh = std::isfinite(threshold) ? threshold : 0.32;
  const double safe_dist = (lidar_dock_visible && std::isfinite(lidar_dock_dist)) ? lidar_dock_dist : -1.0;
  std::snprintf(
      num_buf, sizeof(num_buf),
      "\"map_match_score\":%.3f,\"threshold\":%.2f,\"lidar_dock_visible\":%s,\"lidar_dock_dist\":%.2f",
      safe_score, safe_thresh, lidar_dock_visible ? "true" : "false", safe_dist);

  return std::string("{\"code\":\"") + escapeJson(code) +
         "\",\"state\":\"" + escapeJson(state) + "\"," +
         num_buf +
         ",\"message\":\"" + escapeJson(message) + "\"}";
}

inline Decision evaluateDockPrecheck(const Input& in, const Config& cfg) {
  if (in.is_busy) {
    return {
        Action::REJECT_BUSY,
        false,
        "DOCK_BUSY",
        "goto_dock_pose",
        "DOCK_BUSY: 回充或回充前重定位任务正在进行中"};
  }
  if (!in.has_map) {
    return {
        Action::REJECT_NO_MAP,
        false,
        "NO_MAP",
        "undock",
        "NO_MAP: 未加载地图，无法执行回充"};
  }
  if (!in.has_dock_pose) {
    return {
        Action::REJECT_NO_DOCK_POSE,
        false,
        "NO_DOCK_POSE",
        "undock",
        "NO_DOCK_POSE: 当前地图未设置充电桩位置，无法执行回充"};
  }

  const bool near_dock_seen =
      in.lidar_dock_visible && std::isfinite(in.lidar_dock_dist) &&
      in.lidar_dock_dist >= 0.0 && in.lidar_dock_dist <= cfg.lidar_dock_max_dist;

  // If quality topic is unavailable/stale, do not deadlock docking.
  if (!in.quality_valid || !std::isfinite(in.quality_score) || in.quality_score < 0.0) {
    return {
        Action::START_DOCK_NORMAL,
        true,
        "DOCK_INITIATED",
        "goto_dock_pose",
        "DOCK_INITIATED: 未获取到地图匹配分，按默认流程发起回充"};
  }

  if (in.quality_score >= cfg.quality_threshold) {
    return {
        Action::START_DOCK_NORMAL,
        true,
        "DOCK_INITIATED",
        "goto_dock_pose",
        "DOCK_INITIATED: 定位正常(匹配分 " + formatDouble2(in.quality_score) + ")，已发起回充"};
  }

  // Quality < threshold: Strategy B (lidar fallback if dock visible, else pre-dock relocalization)
  if (near_dock_seen) {
    return {
        Action::START_DOCK_FALLBACK_LIDAR,
        true,
        "DOCK_FALLBACK_LIDAR_ONLY",
        "goto_dock_pose",
        "DOCK_FALLBACK_LIDAR_ONLY: 地图不匹配(匹配分 " + formatDouble2(in.quality_score) +
            " < " + formatDouble2(cfg.quality_threshold) + ")，视野内已检测到充电桩(" +
            formatDouble2(in.lidar_dock_dist) + "m)，降级纯激光保命回充"};
  }

  return {
      Action::START_RELOCALIZATION,
      true,
      "RELOCALIZING_BEFORE_DOCK",
      "relocalizing_before_dock",
      "RELOCALIZING_BEFORE_DOCK: 当前地图匹配分过低(" + formatDouble2(in.quality_score) +
          " < " + formatDouble2(cfg.quality_threshold) + ")，正在先执行环境匹配与旋转重定位"};
}

inline RelocOutcomeDecision evaluateRelocOutcome(
    const std::string& rotate_status,
    bool timed_out,
    double quality_score,
    bool lidar_dock_visible,
    double lidar_dock_dist,
    const Config& cfg) {
  const bool near_dock_seen =
      lidar_dock_visible && std::isfinite(lidar_dock_dist) &&
      lidar_dock_dist >= 0.0 && lidar_dock_dist <= cfg.lidar_dock_max_dist;

  if (rotate_status == "succeeded") {
    return {
        RelocOutcomeAction::START_DOCK_NORMAL,
        "RELOC_OK_START_DOCK",
        "goto_dock_pose",
        "",
        "RELOC_OK_START_DOCK: 重定位成功(匹配分 " + formatDouble2(quality_score) +
            ")，已自动转入正常导航回充"};
  }

  if (rotate_status == "canceled") {
    return {
        RelocOutcomeAction::CANCELED,
        "CANCELED",
        "undock",
        "dock_canceled",
        "CANCELED: 回充前重定位已取消"};
  }

  const bool terminal_fail =
      timed_out ||
      rotate_status == "failed_no_match" ||
      rotate_status == "rejected_docked" ||
      rotate_status == "rejected_estop" ||
      rotate_status == "rejected_no_map" ||
      rotate_status == "rejected_no_obs";

  if (!terminal_fail) {
    return {RelocOutcomeAction::WAIT, "", "relocalizing_before_dock", "", ""};
  }

  // Strategy B fallback after rotation finishes: if dock is now visible in front, allow lidar-only rescue
  if (near_dock_seen && rotate_status != "rejected_estop" && rotate_status != "rejected_docked") {
    return {
        RelocOutcomeAction::START_DOCK_FALLBACK_LIDAR,
        "DOCK_FALLBACK_LIDAR_ONLY",
        "goto_dock_pose",
        "",
        "DOCK_FALLBACK_LIDAR_ONLY: 地图不匹配(匹配分 " + formatDouble2(quality_score) +
            " < " + formatDouble2(cfg.quality_threshold) + ")，旋转后视野内检测到充电桩(" +
            formatDouble2(lidar_dock_dist) + "m)，已降级为纯激光保命回充"};
  }

  return {
      RelocOutcomeAction::FAIL_LOCALIZATION,
      "LOCALIZATION_FAILED",
      "undock",
      "dock_failed_localization",
      "定位错误(当前地图匹配分 " + formatDouble2(quality_score) + " < " +
          formatDouble2(cfg.quality_threshold) + ")，需要手动移动到充电桩附近或者创建地图"};
}

}  // namespace robot_bringup::dock_precheck
