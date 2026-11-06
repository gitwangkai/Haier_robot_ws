// Copyright (c) 2026 Haier Robotics. All rights reserved.
// Author: Gemini & Antigravity Pair Programming
// Unit & Benchmark Test for LidarDockDetectorCore using Real Telemetry Datasets

#include "robot_bringup/lidar_dock_detector_core.hpp"
#include <nlohmann/json.hpp>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

using json = nlohmann::json;
using namespace robot_bringup;

struct PositionBenchmarkResult {
  std::string name;
  size_t total_frames{0};
  size_t detected_frames{0};
  double detection_rate{0.0};
  double mean_x{0.0};
  double mean_y{0.0};
  double mean_range{0.0};
  double mean_yaw_deg{0.0};
  double mean_center_dist_cm{0.0};
  double std_center_dist_cm{0.0};
  double avg_latency_us{0.0};
};

bool LoadLaserScanFromJson(const json &item, LaserScanInput &scan) {
  try {
    if (!item.contains("topic") || item["topic"].get<std::string>() != "/scan") {
      return false;
    }
    if (!item.contains("msg")) return false;
    const auto &msg = item["msg"];
    if (!msg.contains("ranges") || !msg.contains("intensities")) return false;

    scan.angle_min = msg["angle_min"].get<double>();
    scan.angle_max = msg["angle_max"].get<double>();
    scan.angle_increment = msg["angle_increment"].get<double>();
    scan.range_min = msg["range_min"].get<double>();
    scan.range_max = msg["range_max"].get<double>();

    const auto &ranges_json = msg["ranges"];
    scan.ranges.clear();
    scan.ranges.reserve(ranges_json.size());
    for (const auto &val : ranges_json) {
      if (val.is_null()) {
        scan.ranges.push_back(std::numeric_limits<float>::quiet_NaN());
      } else {
        scan.ranges.push_back(val.get<float>());
      }
    }

    const auto &intensities_json = msg["intensities"];
    scan.intensities.clear();
    scan.intensities.reserve(intensities_json.size());
    for (const auto &val : intensities_json) {
      if (val.is_null()) {
        scan.intensities.push_back(0.0f);
      } else {
        scan.intensities.push_back(val.get<float>());
      }
    }
    return true;
  } catch (const std::exception &e) {
    return false;
  }
}

PositionBenchmarkResult RunPositionBenchmark(const std::string &name,
                                             const std::string &jsonl_path,
                                             LidarDockDetectorCore &detector) {
  PositionBenchmarkResult res;
  res.name = name;

  std::ifstream infile(jsonl_path);
  if (!infile.is_open()) {
    std::cerr << "[ERROR] Cannot open file: " << jsonl_path << std::endl;
    return res;
  }

  detector.Reset();

  std::string line;
  std::vector<double> center_dists;
  std::vector<double> latencies;
  double sum_x = 0.0, sum_y = 0.0, sum_r = 0.0, sum_yaw = 0.0;

  while (std::getline(infile, line)) {
    if (line.empty()) continue;
    json item;
    try {
      item = json::parse(line);
    } catch (...) {
      continue;
    }

    LaserScanInput scan;
    if (!LoadLaserScanFromJson(item, scan)) continue;

    res.total_frames++;

    const auto t_start = std::chrono::high_resolution_clock::now();
    DetectedDockPose dock;
    const bool ok = detector.ProcessScan(scan, dock);
    const auto t_end = std::chrono::high_resolution_clock::now();

    const double us = std::chrono::duration<double, std::micro>(t_end - t_start).count();
    latencies.push_back(us);

    if (ok && dock.valid) {
      res.detected_frames++;
      sum_x += dock.x;
      sum_y += dock.y;
      sum_r += dock.range;
      sum_yaw += (dock.yaw * 180.0 / M_PI);
      center_dists.push_back(dock.center_distance * 100.0); // convert to cm
    }
  }

  if (res.total_frames > 0) {
    res.detection_rate = (static_cast<double>(res.detected_frames) / res.total_frames) * 100.0;
  }

  if (res.detected_frames > 0) {
    const double count = static_cast<double>(res.detected_frames);
    res.mean_x = sum_x / count;
    res.mean_y = sum_y / count;
    res.mean_range = sum_r / count;
    res.mean_yaw_deg = sum_yaw / count;

    double sum_d = 0.0;
    for (double d : center_dists) sum_d += d;
    res.mean_center_dist_cm = sum_d / count;

    double var = 0.0;
    for (double d : center_dists) {
      var += (d - res.mean_center_dist_cm) * (d - res.mean_center_dist_cm);
    }
    res.std_center_dist_cm = std::sqrt(var / count);
  }

  if (!latencies.empty()) {
    double sum_lat = 0.0;
    for (double l : latencies) sum_lat += l;
    res.avg_latency_us = sum_lat / static_cast<double>(latencies.size());
  }

  return res;
}

int main() {
  std::cout << "========================================================================\n";
  std::cout << "    LIDAR DOCK DETECTOR C++ CORE BENCHMARK & REAL DATASET VERIFICATION   \n";
  std::cout << "========================================================================\n\n";

  DetectorConfig config;
  config.min_range = 0.15;
  config.max_range = 2.80;
  config.min_intensity_nominal = 200.0;
  config.min_intensity_oblique = 160.0;
  config.pair_target_distance = 0.154; // 15.4 cm
  config.pair_distance_tolerance = 0.025; // ±2.5 cm
  config.check_valley = true;
  config.valley_max_intensity = 140.0;
  config.ema_alpha = 0.35;
  config.cluster_min_points = 1;
  config.enable_single_fallback = false;

  LidarDockDetectorCore detector(config);

  // Dataset location is machine-specific (originally a developer workstation path).
  // Override with LIDAR_DOCK_DATASET_DIR=<dir holding position_1..5.jsonl>.
  std::string base_dir = "/Users/wk/Sflare/导航相关/双反光条五位置测试_20261020/";
  if (const char* env_dir = std::getenv("LIDAR_DOCK_DATASET_DIR")) {
    if (env_dir[0] != '\0') {
      base_dir = env_dir;
      if (!base_dir.empty() && base_dir.back() != '/') base_dir += '/';
    }
  }
  {
    std::error_code fs_ec;
    if (!std::filesystem::exists(base_dir, fs_ec)) {
      std::cout << "[SKIP] telemetry dataset not available: " << base_dir << "\n"
                << "[SKIP] set LIDAR_DOCK_DATASET_DIR to the folder containing "
                   "position_1..5.jsonl to run this benchmark\n";
      return 77;
    }
  }
  const std::vector<std::pair<std::string, std::string>> tests = {
      {"Pos 1 (1.0m 正前)", base_dir + "position_1.jsonl"},
      {"Pos 2 (0.5m 左前45°)", base_dir + "position_2.jsonl"},
      {"Pos 3 (1.0m 左前45°)", base_dir + "position_3.jsonl"},
      {"Pos 4 (0.5m 右前45°)", base_dir + "position_4.jsonl"},
      {"Pos 5 (1.0m 右前45°)", base_dir + "position_5.jsonl"},
  };

  std::vector<PositionBenchmarkResult> results;
  size_t grand_total_frames = 0;
  size_t grand_detected_frames = 0;

  for (const auto &t : tests) {
    PositionBenchmarkResult res = RunPositionBenchmark(t.first, t.second, detector);
    results.push_back(res);
    grand_total_frames += res.total_frames;
    grand_detected_frames += res.detected_frames;

    std::cout << "[TEST] " << std::left << std::setw(25) << res.name
              << " Frames: " << std::setw(4) << res.total_frames
              << " | Detected: " << std::setw(4) << res.detected_frames
              << " (" << std::fixed << std::setprecision(1) << res.detection_rate << "%)"
              << " | Dist: " << std::fixed << std::setprecision(2) << res.mean_center_dist_cm
              << "±" << std::setprecision(2) << res.std_center_dist_cm << " cm"
              << " | Range: " << std::setprecision(3) << res.mean_range << " m"
              << " | Yaw: " << std::setprecision(1) << res.mean_yaw_deg << "°"
              << " | Avg Latency: " << std::setprecision(1) << res.avg_latency_us << " us"
              << std::endl;
  }

  const double global_rate = (grand_total_frames > 0)
      ? (static_cast<double>(grand_detected_frames) / grand_total_frames) * 100.0
      : 0.0;

  std::cout << "\n------------------------------------------------------------------------\n";
  std::cout << "  GLOBAL SUMMARY: Processed " << grand_total_frames << " frames, Detected "
            << grand_detected_frames << " frames (" << std::fixed << std::setprecision(2)
            << global_rate << "% overall hit rate)\n";
  std::cout << "------------------------------------------------------------------------\n";

  // Negative Tests: False positive rejection tests
  std::cout << "\n[TEST] Running Negative Test Suite (False Positive Rejection)...\n";
  bool neg_pass = true;

  // 1. Ambient low-reflectivity scan (walls and obstacles with intensity 30~80)
  {
    LaserScanInput amb_scan;
    amb_scan.angle_min = -2.2;
    amb_scan.angle_max = 2.2;
    amb_scan.angle_increment = 0.0052;
    amb_scan.ranges.assign(841, 1.2f);
    amb_scan.intensities.assign(841, 65.0f); // Low ambient intensity
    DetectedDockPose dock;
    detector.Reset();
    if (detector.ProcessScan(amb_scan, dock)) {
      std::cerr << "  [FAIL] Detected dock on pure ambient walls!\n";
      neg_pass = false;
    } else {
      std::cout << "  [PASS] Low-reflectivity ambient scan correctly rejected (0 false positives).\n";
    }
  }

  // 2. Single high-reflector plate (e.g. 50cm wide continuous reflective sheet without 14cm gap)
  {
    LaserScanInput single_board_scan;
    single_board_scan.angle_min = -2.2;
    single_board_scan.angle_max = 2.2;
    single_board_scan.angle_increment = 0.0052;
    single_board_scan.ranges.assign(841, 1.0f);
    single_board_scan.intensities.assign(841, 70.0f);
    // Continuous wide reflector spanning 50 beams (~25cm width)
    for (int i = 400; i <= 450; ++i) {
      single_board_scan.intensities[i] = 255.0f;
    }
    DetectedDockPose dock;
    detector.Reset();
    if (detector.ProcessScan(single_board_scan, dock)) {
      std::cerr << "  [FAIL] Wide continuous reflector incorrectly accepted!\n";
      neg_pass = false;
    } else {
      std::cout << "  [PASS] Wide continuous single reflector correctly rejected by width/cluster filter.\n";
    }
  }

  // 3. Dual reflectors with wrong distance (e.g. 35cm apart instead of 15.4cm)
  {
    LaserScanInput wrong_dist_scan;
    wrong_dist_scan.angle_min = -2.2;
    wrong_dist_scan.angle_max = 2.2;
    wrong_dist_scan.angle_increment = 0.0052;
    wrong_dist_scan.ranges.assign(841, 1.0f);
    wrong_dist_scan.intensities.assign(841, 70.0f);
    // Stripe 1 at index 350
    for (int i = 348; i <= 352; ++i) wrong_dist_scan.intensities[i] = 255.0f;
    // Stripe 2 at index 480 (~65cm apart)
    for (int i = 478; i <= 482; ++i) wrong_dist_scan.intensities[i] = 255.0f;
    DetectedDockPose dock;
    detector.Reset();
    if (detector.ProcessScan(wrong_dist_scan, dock)) {
      std::cerr << "  [FAIL] Wrong distance reflector pair incorrectly accepted!\n";
      neg_pass = false;
    } else {
      std::cout << "  [PASS] Reflector pair with wrong geometry distance correctly rejected.\n";
    }
  }

  // Assertions
  bool pass = neg_pass;
  if (global_rate < 99.0) {
    std::cerr << "[FAIL] Global hit rate " << global_rate << "% is below 99.0% threshold!\n";
    pass = false;
  }
  for (const auto &res : results) {
    if (res.detection_rate < 98.0) {
      std::cerr << "[FAIL] Test " << res.name << " hit rate " << res.detection_rate << "% is below 98.0%!\n";
      pass = false;
    }
    if (std::abs(res.mean_center_dist_cm - 15.4) > 1.0) {
      std::cerr << "[FAIL] Test " << res.name << " center distance " << res.mean_center_dist_cm << "cm deviates from 15.4cm!\n";
      pass = false;
    }
  }

  if (pass) {
    std::cout << "\n>>> ALL UNIT & BENCHMARK TESTS PASSED SUCCESSFULLY! <<<\n\n";
    return 0;
  } else {
    std::cerr << "\n>>> SOME UNIT TESTS FAILED! <<<\n\n";
    return 1;
  }
}
