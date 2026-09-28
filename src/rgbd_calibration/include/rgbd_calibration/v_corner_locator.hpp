#pragma once

#include <Eigen/Core>

#include <cstddef>
#include <vector>

namespace rgbd_calibration {

struct VCornerParams {
  double expected_corner_angle_deg{90.0};
  double corner_tolerance_deg{12.0};
  double line_inlier_distance{0.02};
  double grid_cell{0.02};
  std::size_t min_cell_points{2};
  double end_trim{0.02};
  int max_lines{4};
  int ransac_iterations{300};
  std::size_t min_line_inliers{15};
  std::size_t min_total_inliers{25};
  double min_line_length{0.2};
  double max_v_line_residual{0.05};
  double v_pair_spread_deg{5.0};
  double max_correction_deg{15.0};
};

struct EdgeLine {
  Eigen::Vector2d point{Eigen::Vector2d::Zero()};
  Eigen::Vector2d direction{Eigen::Vector2d::UnitX()};
  Eigen::Vector2d start{Eigen::Vector2d::Zero()};
  Eigen::Vector2d end{Eigen::Vector2d::Zero()};
  double angle_rad{0.0};
  double residual{0.0};
  double length{0.0};
  std::size_t inliers{0};
  std::vector<std::size_t> indices;
};

struct VCornerResult {
  bool valid{false};
  Eigen::Vector2d vertex{Eigen::Vector2d::Zero()};
  EdgeLine first;
  EdgeLine second;
  double corner_angle_deg{0.0};
  double line_residual{0.0};
  double yaw_correction_rad{0.0};
  std::size_t total_inliers{0};
};

double wrapLineAngle(double angle_rad);
std::vector<Eigen::Vector2d> extractOutlinePoints(
  const std::vector<Eigen::Vector2d>& points,
  const VCornerParams& params);
std::vector<EdgeLine> fitEdgeLines(
  const std::vector<Eigen::Vector2d>& points,
  const VCornerParams& params,
  unsigned int seed);
VCornerResult locateVCorner(
  const std::vector<Eigen::Vector2d>& points,
  const VCornerParams& params,
  unsigned int seed);
std::vector<Eigen::Vector2d> excludeVLines(
  const std::vector<Eigen::Vector2d>& points,
  const VCornerResult& corner,
  double margin);
std::vector<Eigen::Vector2d> cropAroundVertex(
  const std::vector<Eigen::Vector2d>& points,
  const Eigen::Vector2d& vertex,
  double radius);

}  // namespace rgbd_calibration
