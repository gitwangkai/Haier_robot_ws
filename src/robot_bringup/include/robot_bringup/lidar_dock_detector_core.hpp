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
  double score{0.0};           // Combined matching error (lower is better)
  bool v_groove_valid{false};  // Whether V-groove geometry was verified on this frame
  double v_groove_depth{0.0};  // Measured V-groove recess depth behind stripe baseline (m)
  double v_groove_apex_s{0.0}; // Apex lateral offset along stripe baseline (m)
  int v_groove_points{0};      // Number of valid interior points used for V-groove check
  
  ReflectorCluster cluster_left;
  ReflectorCluster cluster_right;
};

struct DetectorConfig {
  double min_range{0.15};              // Minimum valid detection range (m)
  double max_range{2.80};              // Maximum valid detection range (m)
  double min_intensity_nominal{115.0}; // Nominal high-reflectivity threshold (saturated tape)
  double min_intensity_oblique{100.0}; // Adaptive fallback threshold for large obliqueness
  int cluster_max_index_diff{2};      // Max index gap between points in the same cluster
  size_t cluster_min_points{1};        // Minimum points per cluster for dual-pairing (1 point allows 1.0m/45° oblique stripes)
  size_t cluster_max_points{15};       // Maximum points per cluster (reject broad surfaces)
  double cluster_max_width{0.09};      // Maximum physical cluster width (m, single stripe is ~2cm)
  double pair_target_distance{0.158};  // Nominal centroid-to-centroid distance (14cm gap + ~1.8cm)
  double pair_distance_tolerance{0.025};// Tolerance on centroid distance (±2.5cm)
  double pair_min_score_margin{0.0};   // Min score gap over best disjoint competing pair (0 disables ambiguity reject)
  bool check_valley{true};             // Verify low intensity between two stripes
  double valley_max_intensity{95.0};   // Intensity threshold for inter-stripe valley check
  // V-groove concave geometry verification & yaw fusion (all tunable via YAML)
  bool enable_v_groove_check{false};          // Enable V-groove concave geometry verification
  double v_groove_strict_max_range{1.80};     // Range (m) within which V-groove check is mandatory
  int v_groove_min_points{6};                 // Minimum interior beams required to evaluate V-groove
  int v_groove_edge_margin_beams{2};          // Beams trimmed inside each stripe edge (anti-blooming)
  double v_groove_min_depth{0.030};           // Minimum concave recess depth (m)
  double v_groove_max_depth{0.075};           // Maximum concave recess depth (m)
  double v_groove_apex_max_offset_ratio{0.35};// Max |apex_s| / (L/2) symmetry ratio
  double v_groove_min_wing_drop{0.012};       // Min (apex_depth - wing_mean_depth) to confirm V shape (m)
  double v_groove_yaw_fusion_weight{0.40};    // Blend weight [0..1] for V-groove symmetry yaw vs stripe baseline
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

    // 2. Beam-adjacent clustering (with ±pi wrap-around merge for 360° scans)
    const int total_beams = static_cast<int>(scan.ranges.size());
    const bool full_scan_wrap = IsFullScanWrap(scan);
    clusters = ClusterBeams(high_points, total_beams, full_scan_wrap);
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

  bool IsFullScanWrap(const LaserScanInput &scan) const {
    const int total_beams = static_cast<int>(scan.ranges.size());
    if (total_beams < 4 || std::abs(scan.angle_increment) <= 1e-9) {
      return false;
    }
    const double span =
        std::abs(scan.angle_max - scan.angle_min) + std::abs(scan.angle_increment);
    return std::abs(span - 2.0 * M_PI) <= 2.0 * std::abs(scan.angle_increment);
  }

  std::vector<ReflectorCluster> ClusterBeams(const std::vector<ReflectorPoint> &points,
                                             int total_beams,
                                             bool full_scan_wrap) {
    std::vector<ReflectorCluster> raw_clusters;
    if (points.empty()) return raw_clusters;

    ReflectorCluster current;
    current.points.push_back(points[0]);

    for (size_t i = 1; i < points.size(); ++i) {
      if (points[i].index - points[i - 1].index <= config_.cluster_max_index_diff) {
        current.points.push_back(points[i]);
      } else {
        raw_clusters.push_back(std::move(current));
        current = ReflectorCluster();
        current.points.push_back(points[i]);
      }
    }
    raw_clusters.push_back(std::move(current));

    if (full_scan_wrap && raw_clusters.size() >= 2 && total_beams > 0) {
      const int wrap_gap =
          raw_clusters.front().points.front().index + total_beams -
          raw_clusters.back().points.back().index;
      if (wrap_gap >= 0 && wrap_gap <= config_.cluster_max_index_diff) {
        raw_clusters.back().points.insert(
            raw_clusters.back().points.end(),
            raw_clusters.front().points.begin(),
            raw_clusters.front().points.end());
        raw_clusters.erase(raw_clusters.begin());
      }
    }

    std::vector<ReflectorCluster> clusters;
    clusters.reserve(raw_clusters.size());
    for (auto &c : raw_clusters) {
      FinalizeCluster(c);
      if (IsValidCluster(c)) {
        c.id = static_cast<int>(clusters.size()) + 1;
        clusters.push_back(std::move(c));
      }
    }

    return clusters;
  }

  void CollectGapIndices(int total_beams,
                         bool full_scan_wrap,
                         const ReflectorCluster &c1,
                         const ReflectorCluster &c2,
                         int margin,
                         std::vector<int> &out_indices) const {
    out_indices.clear();
    if (total_beams <= 0) {
      return;
    }
    const int safe_margin = std::max(0, margin);
    if (!full_scan_wrap) {
      const int start_idx = std::min(c1.max_index, c2.max_index) + 1 + safe_margin;
      const int end_idx = std::max(c1.min_index, c2.min_index) - 1 - safe_margin;
      if (start_idx > end_idx) {
        return;
      }
      out_indices.reserve(static_cast<size_t>(end_idx - start_idx + 1));
      for (int idx = start_idx; idx <= end_idx; ++idx) {
        if (idx >= 0 && idx < total_beams) {
          out_indices.push_back(idx);
        }
      }
      return;
    }

    const int gap_12 = (c2.min_index - c1.max_index - 1 + total_beams) % total_beams;
    const int gap_21 = (c1.min_index - c2.max_index - 1 + total_beams) % total_beams;
    const bool use_12 = (gap_12 <= gap_21);
    const int gap_len = use_12 ? gap_12 : gap_21;
    const int from_max = use_12 ? c1.max_index : c2.max_index;

    if (gap_len <= 0 || gap_len > total_beams / 2 || 2 * safe_margin >= gap_len) {
      return;
    }
    out_indices.reserve(static_cast<size_t>(gap_len - 2 * safe_margin));
    for (int k = safe_margin; k <= gap_len - 1 - safe_margin; ++k) {
      out_indices.push_back((from_max + 1 + k) % total_beams);
    }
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

  struct VGrooveResult {
    bool evaluated{false};
    bool valid{false};
    double depth{0.0};
    double apex_s{0.0};
    int point_count{0};
    bool has_yaw{false};
    double fused_yaw{0.0};
  };

  VGrooveResult EvaluateVGroove(const LaserScanInput &scan,
                                const ReflectorCluster &c1,
                                const ReflectorCluster &c2,
                                double center_dist) const {
    VGrooveResult res;
    if (center_dist < 1e-4) {
      return res;
    }

    const int margin = std::max(0, config_.v_groove_edge_margin_beams);
    std::vector<int> gap_indices;
    CollectGapIndices(static_cast<int>(scan.ranges.size()), IsFullScanWrap(scan),
                      c1, c2, margin, gap_indices);
    if (gap_indices.empty()) {
      return res;
    }

    const bool c1_is_left = (c1.center_y >= c2.center_y);
    const auto &cl = c1_is_left ? c1 : c2;
    const auto &cr = c1_is_left ? c2 : c1;

    const double mx = 0.5 * (cl.center_x + cr.center_x);
    const double my = 0.5 * (cl.center_y + cr.center_y);
    const double vx = cl.center_x - cr.center_x;
    const double vy = cl.center_y - cr.center_y;
    const double tx = vx / center_dist;
    const double ty = vy / center_dist;

    double nx = -ty;
    double ny = tx;
    if ((nx * (-mx) + ny * (-my)) > 0.0) {
      nx = -nx;
      ny = -ny;
    }

    struct VPt { double s; double d; double x; double y; };
    std::vector<VPt> pts;
    pts.reserve(gap_indices.size());

    const size_t n = scan.ranges.size();
    for (int idx : gap_indices) {
      if (idx < 0 || static_cast<size_t>(idx) >= n) continue;
      const float r = scan.ranges[idx];
      if (!std::isfinite(r) || r < config_.min_range || r > config_.max_range) continue;
      const double ang = scan.angle_min + static_cast<double>(idx) * scan.angle_increment;
      const double px = r * std::cos(ang);
      const double py = r * std::sin(ang);
      const double dx = px - mx;
      const double dy = py - my;
      const double s = dx * tx + dy * ty;
      const double d = dx * nx + dy * ny;
      pts.push_back({s, d, px, py});
    }

    res.point_count = static_cast<int>(pts.size());
    if (res.point_count < config_.v_groove_min_points) {
      return res;
    }
    res.evaluated = true;

    // Top-3 deepest points average for noise-robust apex depth & lateral position
    std::vector<VPt> sorted_pts = pts;
    std::sort(sorted_pts.begin(), sorted_pts.end(),
              [](const VPt &a, const VPt &b) { return a.d > b.d; });
    const size_t k_top = std::min<size_t>(3, sorted_pts.size());
    double sum_d = 0.0, sum_s = 0.0;
    for (size_t k = 0; k < k_top; ++k) {
      sum_d += sorted_pts[k].d;
      sum_s += sorted_pts[k].s;
    }
    res.depth = sum_d / static_cast<double>(k_top);
    res.apex_s = sum_s / static_cast<double>(k_top);

    const bool depth_ok = (res.depth >= config_.v_groove_min_depth &&
                           res.depth <= config_.v_groove_max_depth);
    const double max_s = 0.5 * center_dist * config_.v_groove_apex_max_offset_ratio;
    const bool apex_ok = (std::abs(res.apex_s) <= max_s);

    // Confirm both left and right wings are shallower than the apex (rejects flat/tilted walls)
    double left_sum = 0.0, right_sum = 0.0;
    int left_cnt = 0, right_cnt = 0;
    const double wing_thresh = 0.22 * center_dist;
    for (const auto &p : pts) {
      if (p.s >= wing_thresh) { left_sum += p.d; left_cnt++; }
      else if (p.s <= -wing_thresh) { right_sum += p.d; right_cnt++; }
    }
    bool wings_ok = false;
    if (left_cnt >= 2 && right_cnt >= 2) {
      const double left_mean = left_sum / left_cnt;
      const double right_mean = right_sum / right_cnt;
      wings_ok = ((res.depth - left_mean) >= config_.v_groove_min_wing_drop &&
                  (res.depth - right_mean) >= config_.v_groove_min_wing_drop);
    }

    res.valid = depth_ok && apex_ok && wings_ok;

    // Fit left & right V-groove slopes in (s, d) to estimate V-symmetry normal correction
    if (res.valid) {
      auto fit_slope = [](const std::vector<VPt> &side, double &slope_out) -> bool {
        if (side.size() < 3) return false;
        double ms = 0.0, md = 0.0;
        for (const auto &p : side) { ms += p.s; md += p.d; }
        ms /= side.size(); md /= side.size();
        double num = 0.0, den = 0.0;
        for (const auto &p : side) {
          num += (p.s - ms) * (p.d - md);
          den += (p.s - ms) * (p.s - ms);
        }
        if (den < 1e-7) return false;
        slope_out = num / den;
        return true;
      };

      std::vector<VPt> left_side, right_side;
      for (const auto &p : pts) {
        if (p.s > res.apex_s + 0.006) left_side.push_back(p);
        else if (p.s < res.apex_s - 0.006) right_side.push_back(p);
      }
      double slope_l = 0.0, slope_r = 0.0;
      if (fit_slope(left_side, slope_l) && fit_slope(right_side, slope_r)) {
        // Symmetric V has slope_l < 0 and slope_r > 0; average slope measures residual tilt
        const double mean_slope = 0.5 * (slope_l + slope_r);
        const double delta_yaw = std::clamp(std::atan(mean_slope), -0.25, 0.25);
        const double base_yaw = std::atan2(ny, nx);
        const double w = std::clamp(config_.v_groove_yaw_fusion_weight, 0.0, 1.0);
        res.fused_yaw = std::atan2(std::sin(base_yaw + w * delta_yaw),
                                   std::cos(base_yaw + w * delta_yaw));
        res.has_yaw = true;
      }
    }
    return res;
  }

  bool FindBestPair(const LaserScanInput &scan,
                    const std::vector<ReflectorCluster> &clusters,
                    DetectedDockPose &best_match) {
    struct PairCandidate {
      size_t i{0};
      size_t j{0};
      double score{0.0};
      bool v_groove_valid{false};
      DetectedDockPose pose;
    };
    std::vector<PairCandidate> candidates;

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

        const double mid_range = std::hypot(0.5 * (c1.center_x + c2.center_x),
                                            0.5 * (c1.center_y + c2.center_y));
        VGrooveResult vres;
        double candidate_score = error;

        if (config_.enable_v_groove_check) {
          vres = EvaluateVGroove(scan, c1, c2, dist);
          if (mid_range <= config_.v_groove_strict_max_range) {
            if (!vres.evaluated || !vres.valid) {
              continue;  // Reject unverified or non-V-groove pairs in strict zone
            }
            candidate_score *= 0.7;  // Prefer V-groove verified pair
          } else if (vres.valid) {
            candidate_score *= 0.8;  // Far-range bonus when V-groove is also visible
          }
        }

        candidates.push_back(PairCandidate{
            i, j, candidate_score, vres.valid,
            ComputePoseFromPair(c1, c2, dist, candidate_score, vres)});
      }
    }

    if (candidates.empty()) {
      return false;
    }

    const auto best_it = std::min_element(
        candidates.begin(), candidates.end(),
        [](const PairCandidate &a, const PairCandidate &b) {
          return a.score < b.score;
        });

    if (config_.pair_min_score_margin > 0.0) {
      for (const auto &other : candidates) {
        const bool disjoint = (other.i != best_it->i && other.i != best_it->j &&
                               other.j != best_it->i && other.j != best_it->j);
        if (!disjoint) {
          continue;
        }
        const bool compatible_tier = (!best_it->v_groove_valid || other.v_groove_valid);
        if (compatible_tier &&
            (other.score - best_it->score) < config_.pair_min_score_margin) {
          return false;
        }
      }
    }

    best_match = best_it->pose;
    return true;
  }

  bool VerifyValley(const LaserScanInput &scan,
                    const ReflectorCluster &c1,
                    const ReflectorCluster &c2) const {
    std::vector<int> gap_indices;
    CollectGapIndices(static_cast<int>(scan.intensities.size()), IsFullScanWrap(scan),
                      c1, c2, 0, gap_indices);

    if (gap_indices.empty()) {
      return false; // Zero interior beams cannot verify a valley between distinct stripes
    }

    int high_count = 0;
    int total_gap = 0;
    for (int idx : gap_indices) {
      if (idx >= 0 && static_cast<size_t>(idx) < scan.intensities.size()) {
        total_gap++;
        if (scan.intensities[idx] > config_.valley_max_intensity) {
          high_count++;
        }
      }
    }

    if (total_gap == 0) {
      return false;
    }

    // Valley must not be filled with reflective material (>40% high points)
    if ((static_cast<double>(high_count) / total_gap) > 0.40) {
      return false;
    }
    return true;
  }

  DetectedDockPose ComputePoseFromPair(const ReflectorCluster &c1,
                                      const ReflectorCluster &c2,
                                      double center_dist,
                                      double error,
                                      const VGrooveResult &vres) const {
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
    pose.v_groove_valid = vres.valid;
    pose.v_groove_depth = vres.depth;
    pose.v_groove_apex_s = vres.apex_s;
    pose.v_groove_points = vres.point_count;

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

    pose.yaw = (vres.valid && vres.has_yaw) ? vres.fused_yaw : std::atan2(ny, nx);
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
    filtered_pose_.v_groove_valid = raw.v_groove_valid;
    filtered_pose_.v_groove_depth = raw.v_groove_depth;
    filtered_pose_.v_groove_apex_s = raw.v_groove_apex_s;
    filtered_pose_.v_groove_points = raw.v_groove_points;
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
