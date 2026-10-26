// Copyright (c) 2026 Haier Robotics. All rights reserved.
// Author: Gemini & Antigravity Pair Programming
// Description: High-performance 2D LiDAR Dual-Reflector Dock Detector Core Algorithm

#pragma once

#include <vector>
#include <cmath>
#include <algorithm>
#include <numeric>
#include <optional>
#include <string>

namespace robot_bringup {

struct LaserScanInput {
  double angle_min{0.0};
  double angle_max{0.0};
  double angle_increment{0.0};
  double range_min{0.05};
  double range_max{20.0};
  std::vector<float> ranges;
  std::vector<float> intensities;
};

struct ReflectorPoint {
  int index{0};
  double range{0.0};
  double angle{0.0};
  double x{0.0};
  double y{0.0};
  double intensity{0.0};
};

struct ReflectorCluster {
  int id{0};
  std::vector<ReflectorPoint> points;
  double center_x{0.0};
  double center_y{0.0};
  double center_range{0.0};
  double center_angle{0.0};
  double mean_intensity{0.0};
  double max_intensity{0.0};
  double width{0.0};
  int min_index{0};
  int max_index{0};
};

struct DetectedDockPose {
  bool valid{false};
  double x{0.0};             // Dock center X in sensor frame (m)
  double y{0.0};             // Dock center Y in sensor frame (m)
  double z{0.0};             // Z (0.0 for 2D scan)
  double yaw{0.0};           // Orientation Yaw (radians, pointing outward from dock surface)
  double qz{0.0};            // Quaternion Z
  double qw{1.0};            // Quaternion W
  
  double center_distance{0.0}; // Measured distance between cluster centroids (m)
  double inner_gap{0.0};       // Net inner clearance between clusters (m)
  double range{0.0};           // Distance from robot sensor to dock center (m)
  double angle{0.0};           // Azimuth angle to dock center (radians)
  double score{0.0};           // Distance error |center_distance - target_distance| (m)
  
  ReflectorCluster cluster_left;
  ReflectorCluster cluster_right;
};

struct DetectorConfig {
  double min_range{0.15};              // Minimum valid detection range (m)
  double max_range{2.80};              // Maximum valid detection range (m)
  double min_intensity_nominal{200.0}; // Nominal high-reflectivity threshold (saturated tape)
  double min_intensity_oblique{160.0}; // Adaptive fallback threshold for large obliqueness
  int cluster_max_index_diff{2};      // Max index gap between points in the same cluster
  size_t cluster_min_points{1};        // Minimum points per cluster for dual-pairing (1 point allows 1.0m/45° oblique stripes)
  size_t cluster_max_points{15};       // Maximum points per cluster (reject broad surfaces)
  double cluster_max_width{0.09};      // Maximum physical cluster width (m, single stripe is ~2cm)
  double pair_target_distance{0.154};  // Nominal centroid-to-centroid distance (14cm gap + ~1.4cm)
  double pair_distance_tolerance{0.025};// Tolerance on centroid distance (±2.5cm)
  bool check_valley{true};             // Verify low intensity between two stripes
  double valley_max_intensity{140.0};  // Intensity threshold for inter-stripe valley check
  double ema_alpha{0.35};              // Exponential Moving Average filter smoothing factor (0.0~1.0)
  int max_lost_frames{5};              // Maximum missed frames before resetting temporal filter
  bool enable_single_fallback{false};  // Whether to fallback to single-cluster detection (disabled by default for dual-reflector dock)
  size_t single_cluster_min_points{3}; // Minimum points required for single cluster fallback if enabled
};

class LidarDockDetectorCore {
 public:
  explicit LidarDockDetectorCore(const DetectorConfig &config = DetectorConfig())
      : config_(config), is_tracking_(false), lost_frames_(0) {}

  void SetConfig(const DetectorConfig &config) { config_ = config; }
  const DetectorConfig &GetConfig() const { return config_; }

  void Reset() {
    is_tracking_ = false;
    lost_frames_ = 0;
    filtered_pose_ = DetectedDockPose();
  }

  bool ProcessScan(const LaserScanInput &scan, DetectedDockPose &output_dock) {
    if (scan.ranges.empty() || scan.intensities.empty() ||
        scan.ranges.size() != scan.intensities.size()) {
      HandleMissedFrame(output_dock);
      return false;
    }

    // Step 1 & 2: Extract candidate points with adaptive intensity thresholding
    // First try nominal high intensity (>= 200). If no pairs found, adapt to oblique (>= 160).
    std::vector<ReflectorCluster> clusters;
    bool found = ExtractAndMatch(scan, config_.min_intensity_nominal, clusters, output_dock);

    if (!found && config_.min_intensity_oblique < config_.min_intensity_nominal) {
      clusters.clear();
      found = ExtractAndMatch(scan, config_.min_intensity_oblique, clusters, output_dock);
    }

    if (!found) {
      HandleMissedFrame(output_dock);
      return false;
    }

    // Step 6: Temporal smoothing (EMA)
    ApplyTemporalFilter(output_dock);
    output_dock.valid = true;
    return true;
  }

  const std::vector<ReflectorCluster> &GetLastClusters() const {
    return last_clusters_;
  }

 private:
  bool ExtractAndMatch(const LaserScanInput &scan, double intensity_th,
                       std::vector<ReflectorCluster> &clusters,
                       DetectedDockPose &best_match) {
    // 1. Filter valid high-intensity points
    std::vector<ReflectorPoint> high_points;
    high_points.reserve(scan.ranges.size() / 10);

    const size_t n = scan.ranges.size();
    for (size_t i = 0; i < n; ++i) {
      const float r = scan.ranges[i];
      const float intens = scan.intensities[i];

      if (!std::isfinite(r) || r < config_.min_range || r > config_.max_range) {
        continue;
      }
      if (intens < intensity_th) {
        continue;
      }

      const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      ReflectorPoint pt;
      pt.index = static_cast<int>(i);
      pt.range = r;
      pt.angle = angle;
      pt.x = r * std::cos(angle);
      pt.y = r * std::sin(angle);
      pt.intensity = intens;
      high_points.push_back(pt);
    }

    if (high_points.empty()) {
      return false;
    }

    // 2. Beam-adjacent clustering
    clusters = ClusterBeams(high_points);
    last_clusters_ = clusters;

    // 3. First try dual-reflector pair-wise matching
    if (clusters.size() >= 2 && FindBestPair(scan, clusters, best_match)) {
      return true;
    }

    // 4. Fallback: single reflector cluster matching (only if explicitly enabled)
    if (!config_.enable_single_fallback) {
      return false;
    }

    double min_angle_diff = std::numeric_limits<double>::max();
    bool found_single = false;
    for (const auto &c : clusters) {
      // Frontal field of view (|angle| < 55 deg), valid distance, minimum points, and valid stripe width
      if (c.center_range >= 0.20 && c.center_range <= config_.max_range &&
          std::abs(c.center_angle) < (55.0 * M_PI / 180.0) &&
          c.points.size() >= config_.single_cluster_min_points &&
          c.width >= 0.015 && c.width <= config_.cluster_max_width) {
        const double angle_diff = std::abs(c.center_angle);
        if (angle_diff < min_angle_diff) {
          min_angle_diff = angle_diff;
          best_match = ComputePoseFromSingleCluster(c);
          found_single = true;
        }
      }
    }
    return found_single;
  }

  std::vector<ReflectorCluster> ClusterBeams(const std::vector<ReflectorPoint> &points) {
    std::vector<ReflectorCluster> clusters;
    if (points.empty()) return clusters;

    ReflectorCluster current;
    current.id = 1;
    current.points.push_back(points[0]);

    for (size_t i = 1; i < points.size(); ++i) {
      if (points[i].index - points[i - 1].index <= config_.cluster_max_index_diff) {
        current.points.push_back(points[i]);
      } else {
        FinalizeCluster(current);
        if (IsValidCluster(current)) {
          clusters.push_back(current);
        }
        current = ReflectorCluster();
        current.id = static_cast<int>(clusters.size()) + 1;
        current.points.push_back(points[i]);
      }
    }

    FinalizeCluster(current);
    if (IsValidCluster(current)) {
      clusters.push_back(current);
    }

    return clusters;
  }

  void FinalizeCluster(ReflectorCluster &c) {
    if (c.points.empty()) return;

    double sum_x = 0.0, sum_y = 0.0, sum_intens = 0.0;
    double max_i = 0.0;
    c.min_index = c.points.front().index;
    c.max_index = c.points.back().index;

    for (const auto &p : c.points) {
      sum_x += p.x;
      sum_y += p.y;
      sum_intens += p.intensity;
      if (p.intensity > max_i) max_i = p.intensity;
    }

    const double count = static_cast<double>(c.points.size());
    c.center_x = sum_x / count;
    c.center_y = sum_y / count;
    c.center_range = std::hypot(c.center_x, c.center_y);
    c.center_angle = std::atan2(c.center_y, c.center_x);
    c.mean_intensity = sum_intens / count;
    c.max_intensity = max_i;

    // Physical cluster span
    const double dx = c.points.back().x - c.points.front().x;
    const double dy = c.points.back().y - c.points.front().y;
    c.width = std::hypot(dx, dy);
  }

  bool IsValidCluster(const ReflectorCluster &c) const {
    if (c.points.size() < config_.cluster_min_points ||
        c.points.size() > config_.cluster_max_points) {
      return false;
    }
    if (c.width > config_.cluster_max_width) {
      return false;
    }
    return true;
  }

  bool FindBestPair(const LaserScanInput &scan,
                    const std::vector<ReflectorCluster> &clusters,
                    DetectedDockPose &best_match) {
    bool found = false;
    double min_error = std::numeric_limits<double>::max();

    const size_t m = clusters.size();
    for (size_t i = 0; i < m; ++i) {
      for (size_t j = i + 1; j < m; ++j) {
        const auto &c1 = clusters[i];
        const auto &c2 = clusters[j];

        const double dist = std::hypot(c1.center_x - c2.center_x,
                                       c1.center_y - c2.center_y);
        const double error = std::abs(dist - config_.pair_target_distance);

        if (error > config_.pair_distance_tolerance) {
          continue;
        }

        // Optional Step: Inter-stripe valley intensity check
        if (config_.check_valley && !VerifyValley(scan, c1, c2)) {
          continue;
        }

        if (error < min_error) {
          min_error = error;
          best_match = ComputePoseFromPair(c1, c2, dist, error);
          found = true;
        }
      }
    }

    return found;
  }

  bool VerifyValley(const LaserScanInput &scan,
                    const ReflectorCluster &c1,
                    const ReflectorCluster &c2) const {
    const int start_idx = std::min(c1.max_index, c2.max_index) + 1;
    const int end_idx = std::max(c1.min_index, c2.min_index) - 1;

    if (start_idx > end_idx) {
      return true; // No laser beams between them due to angular resolution
    }

    int high_count = 0;
    int total_gap = 0;
    for (int idx = start_idx; idx <= end_idx; ++idx) {
      if (idx >= 0 && static_cast<size_t>(idx) < scan.intensities.size()) {
        total_gap++;
        if (scan.intensities[idx] > config_.valley_max_intensity) {
          high_count++;
        }
      }
    }

    // Valley must not be filled with reflective material (>50% high points)
    if (total_gap > 0 && (static_cast<double>(high_count) / total_gap) > 0.40) {
      return false;
    }
    return true;
  }

  DetectedDockPose ComputePoseFromPair(const ReflectorCluster &c1,
                                      const ReflectorCluster &c2,
                                      double center_dist,
                                      double error) const {
    DetectedDockPose pose;
    // Identify left (+Y) and right (-Y) stripes
    const bool c1_is_left = (c1.center_y >= c2.center_y);
    pose.cluster_left = c1_is_left ? c1 : c2;
    pose.cluster_right = c1_is_left ? c2 : c1;

    // Midpoint position
    pose.x = (pose.cluster_left.center_x + pose.cluster_right.center_x) * 0.5;
    pose.y = (pose.cluster_left.center_y + pose.cluster_right.center_y) * 0.5;
    pose.z = 0.0;
    pose.range = std::hypot(pose.x, pose.y);
    pose.angle = std::atan2(pose.y, pose.x);
    pose.center_distance = center_dist;
    pose.score = error;

    // Estimate inner gap
    const double dx_inner = pose.cluster_left.points.front().x - pose.cluster_right.points.back().x;
    const double dy_inner = pose.cluster_left.points.front().y - pose.cluster_right.points.back().y;
    pose.inner_gap = std::hypot(dx_inner, dy_inner);

    // Orientation: Normal vector pointing INTO the dock surface
    // Standard opennav_docking convention: dock frame X-axis points into the dock (towards wall).
    // Sensor is at (0,0), dock is at (pose.x, pose.y).
    // Vector from dock to sensor is (-pose.x, -pose.y).
    // Baseline vector from Right stripe to Left stripe
    const double vx = pose.cluster_left.center_x - pose.cluster_right.center_x;
    const double vy = pose.cluster_left.center_y - pose.cluster_right.center_y;

    // Two possible normals: (-vy, vx) or (vy, -vx)
    // Dock normal points into dock (away from sensor), so dot product with (-pose.x, -pose.y) < 0
    double nx = -vy;
    double ny = vx;
    if ((nx * (-pose.x) + ny * (-pose.y)) > 0.0) {
      nx = -nx;
      ny = -ny;
    }

    pose.yaw = std::atan2(ny, nx);
    pose.qz = std::sin(pose.yaw * 0.5);
    pose.qw = std::cos(pose.yaw * 0.5);
    pose.valid = true;

    return pose;
  }

  DetectedDockPose ComputePoseFromSingleCluster(const ReflectorCluster &c) const {
    DetectedDockPose pose;
    pose.cluster_left = c;
    pose.cluster_right = c;

    pose.x = c.center_x;
    pose.y = c.center_y;
    pose.z = 0.0;
    pose.range = c.center_range;
    pose.angle = c.center_angle;
    pose.center_distance = 0.0;
    pose.score = 0.0;
    pose.inner_gap = 0.0;

    // Orientation: Normal vector pointing INTO the dock surface
    // If cluster has at least 3 points and measurable span, compute tangent line across stripe
    if (c.points.size() >= 3 && c.width > 0.02) {
      const double vx = c.points.back().x - c.points.front().x;
      const double vy = c.points.back().y - c.points.front().y;
      double nx = -vy;
      double ny = vx;
      if ((nx * (-pose.x) + ny * (-pose.y)) > 0.0) {
        nx = -nx;
        ny = -ny;
      }
      pose.yaw = std::atan2(ny, nx);
    } else {
      // Normal points directly along line of sight into dock
      pose.yaw = std::atan2(pose.y, pose.x);
    }

    pose.qz = std::sin(pose.yaw * 0.5);
    pose.qw = std::cos(pose.yaw * 0.5);
    pose.valid = true;

    return pose;
  }

  void ApplyTemporalFilter(DetectedDockPose &raw) {
    if (!is_tracking_) {
      filtered_pose_ = raw;
      is_tracking_ = true;
      lost_frames_ = 0;
      return;
    }

    const double alpha = config_.ema_alpha;
    // Position EMA
    filtered_pose_.x = alpha * raw.x + (1.0 - alpha) * filtered_pose_.x;
    filtered_pose_.y = alpha * raw.y + (1.0 - alpha) * filtered_pose_.y;
    filtered_pose_.z = 0.0;

    // Angle EMA with proper wrap-around handling
    const double diff_yaw = std::atan2(std::sin(raw.yaw - filtered_pose_.yaw),
                                       std::cos(raw.yaw - filtered_pose_.yaw));
    filtered_pose_.yaw = filtered_pose_.yaw + alpha * diff_yaw;
    filtered_pose_.yaw = std::atan2(std::sin(filtered_pose_.yaw),
                                    std::cos(filtered_pose_.yaw));

    filtered_pose_.qz = std::sin(filtered_pose_.yaw * 0.5);
    filtered_pose_.qw = std::cos(filtered_pose_.yaw * 0.5);

    filtered_pose_.range = std::hypot(filtered_pose_.x, filtered_pose_.y);
    filtered_pose_.angle = std::atan2(filtered_pose_.y, filtered_pose_.x);
    filtered_pose_.center_distance = raw.center_distance;
    filtered_pose_.inner_gap = raw.inner_gap;
    filtered_pose_.score = raw.score;
    filtered_pose_.cluster_left = raw.cluster_left;
    filtered_pose_.cluster_right = raw.cluster_right;

    lost_frames_ = 0;
    raw = filtered_pose_;
  }

  void HandleMissedFrame(DetectedDockPose &output) {
    if (is_tracking_) {
      lost_frames_++;
      if (lost_frames_ > config_.max_lost_frames) {
        Reset();
      }
    }
    output.valid = false;
  }

  DetectorConfig config_;
  bool is_tracking_{false};
  int lost_frames_{0};
  DetectedDockPose filtered_pose_;
  std::vector<ReflectorCluster> last_clusters_;
};

} // namespace robot_bringup
