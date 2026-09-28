#pragma once

#include <Eigen/Core>

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace rgbd_calibration {

// Parameters observed in the v1.0.52 node's ROS parameter set.
struct VCornerParams {
  double grid_cell{0.02};
  int min_cell_points{2};
  double line_inlier_distance{0.02};
  double end_trim{0.02};
  std::size_t min_line_inliers{15};
  double min_line_length{0.2};
  int max_lines{4};
  int ransac_iterations{300};
  std::size_t min_total_inliers{25};
  double expected_corner_angle_deg{90.0};
  double corner_tolerance_deg{12.0};
  double v_pair_spread_deg{5.0};
  double max_v_line_residual{0.05};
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
  std::vector<int> indices;
};

// The two point sets are expressed in their own sensor frames. Lines are
// paired across the views and can then be transformed into a common frame.
struct VCornerResult {
  bool valid{false};
  Eigen::Vector2d source_vertex{Eigen::Vector2d::Zero()};
  Eigen::Vector2d target_vertex{Eigen::Vector2d::Zero()};
  std::array<EdgeLine, 2> source_lines{};
  std::array<EdgeLine, 2> target_lines{};
  double source_corner_angle_deg{0.0};
  double target_corner_angle_deg{0.0};
  double yaw_correction_rad{0.0};
  double pair_spread_deg{0.0};
  double line_residual{0.0};
  std::size_t total_inliers{0};
  std::string diagnostic;
};

double wrapLineAngle(double angle_rad);
std::vector<Eigen::Vector2d> extractOutlinePoints(
  const std::vector<Eigen::Vector2d>& points, double grid_cell, int min_cell_points);
std::vector<EdgeLine> fitEdgeLines(
  const std::vector<Eigen::Vector2d>& points,
  const VCornerParams& params,
  unsigned int seed);
VCornerResult locateVCorner(
  const std::vector<Eigen::Vector2d>& source_points,
  const std::vector<Eigen::Vector2d>& target_points,
  const VCornerParams& params,
  unsigned int seed);
std::vector<Eigen::Vector2d> excludeVLines(
  const std::vector<Eigen::Vector2d>& points,
  const std::array<EdgeLine, 2>& lines,
  double margin);
std::vector<Eigen::Vector2d> cropAroundVertex(
  const std::vector<Eigen::Vector2d>& points,
  const Eigen::Vector2d& vertex,
  double radius);
bool intersectLines(
  const EdgeLine& first, const EdgeLine& second, Eigen::Vector2d& intersection);

}  // namespace rgbd_calibration
