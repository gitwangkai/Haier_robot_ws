#include "rgbd_calibration/v_corner_locator.hpp"

#include <algorithm>
#include <cmath>
#include <Eigen/Eigenvalues>
#include <limits>
#include <map>
#include <numeric>
#include <random>

namespace rgbd_calibration {
namespace {
constexpr double kPi = 3.14159265358979323846;

double distanceToLine(const Eigen::Vector2d& point, const EdgeLine& line)
{
  return std::abs((point - line.point).x() * line.direction.y() -
                  (point - line.point).y() * line.direction.x());
}

bool intersectLines(const EdgeLine& lhs, const EdgeLine& rhs, Eigen::Vector2d& out)
{
  const double determinant = lhs.direction.x() * rhs.direction.y() -
    lhs.direction.y() * rhs.direction.x();
  if (std::abs(determinant) < 1e-6) {
    return false;
  }
  const Eigen::Vector2d delta = rhs.point - lhs.point;
  const double t = (delta.x() * rhs.direction.y() - delta.y() * rhs.direction.x()) /
    determinant;
  out = lhs.point + t * lhs.direction;
  return out.allFinite();
}

EdgeLine refitLine(const std::vector<Eigen::Vector2d>& points,
                   const std::vector<std::size_t>& indices)
{
  EdgeLine line;
  line.indices = indices;
  line.inliers = indices.size();
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  for (const auto index : indices) {
    mean += points[index];
  }
  mean /= static_cast<double>(indices.size());
  Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
  for (const auto index : indices) {
    const Eigen::Vector2d delta = points[index] - mean;
    covariance.noalias() += delta * delta.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(covariance);
  line.point = mean;
  line.direction = solver.eigenvectors().col(1).normalized();
  if (line.direction.x() < 0.0) {
    line.direction = -line.direction;
  }
  line.angle_rad = std::atan2(line.direction.y(), line.direction.x());

  double squared_error = 0.0;
  double min_projection = std::numeric_limits<double>::max();
  double max_projection = std::numeric_limits<double>::lowest();
  for (const auto index : indices) {
    const double error = distanceToLine(points[index], line);
    squared_error += error * error;
    const double projection = line.direction.dot(points[index] - mean);
    min_projection = std::min(min_projection, projection);
    max_projection = std::max(max_projection, projection);
  }
  line.residual = std::sqrt(squared_error / static_cast<double>(indices.size()));
  line.start = mean + min_projection * line.direction;
  line.end = mean + max_projection * line.direction;
  line.length = max_projection - min_projection;
  return line;
}

}  // namespace

double wrapLineAngle(double angle_rad)
{
  while (angle_rad >= kPi / 2.0) {
    angle_rad -= kPi;
  }
  while (angle_rad < -kPi / 2.0) {
    angle_rad += kPi;
  }
  return angle_rad;
}

std::vector<Eigen::Vector2d> extractOutlinePoints(
  const std::vector<Eigen::Vector2d>& points, const VCornerParams& params)
{
  if (points.empty() || params.grid_cell <= 0.0) {
    return {};
  }
  struct Cell { std::size_t count{0}; Eigen::Vector2d min, max; };
  std::map<std::pair<long long, long long>, Cell> cells;
  for (const auto& point : points) {
    if (!point.allFinite()) { continue; }
    const auto key = std::make_pair(
      static_cast<long long>(std::floor(point.x() / params.grid_cell)),
      static_cast<long long>(std::floor(point.y() / params.grid_cell)));
    auto& cell = cells[key];
    if (cell.count++ == 0) { cell.min = point; cell.max = point; }
    else { cell.min = cell.min.cwiseMin(point); cell.max = cell.max.cwiseMax(point); }
  }
  std::vector<Eigen::Vector2d> outline;
  outline.reserve(cells.size());
  for (const auto& entry : cells) {
    const auto& cell = entry.second;
    if (cell.count >= params.min_cell_points) {
      outline.push_back((cell.min + cell.max) * 0.5);
    }
  }
  return outline;
}

std::vector<EdgeLine> fitEdgeLines(
  const std::vector<Eigen::Vector2d>& points, const VCornerParams& params,
  unsigned int seed)
{
  std::vector<EdgeLine> lines;
  std::vector<std::size_t> remaining(points.size());
  std::iota(remaining.begin(), remaining.end(), 0);
  std::mt19937 generator(seed);
  for (int line_number = 0; line_number < params.max_lines &&
       remaining.size() >= params.min_line_inliers; ++line_number) {
    std::vector<std::size_t> best;
    const int iterations = std::max(1, params.ransac_iterations);
    std::uniform_int_distribution<std::size_t> pick(0, remaining.size() - 1);
    for (int iteration = 0; iteration < iterations; ++iteration) {
      const auto i = pick(generator), j = pick(generator);
      if (i == j) { continue; }
      const Eigen::Vector2d delta = points[remaining[j]] - points[remaining[i]];
      if (delta.norm() < 1e-6) { continue; }
      EdgeLine candidate;
      candidate.point = points[remaining[i]];
      candidate.direction = delta.normalized();
      std::vector<std::size_t> inliers;
      for (const auto index : remaining) {
        if (distanceToLine(points[index], candidate) <= params.line_inlier_distance) {
          inliers.push_back(index);
        }
      }
      if (inliers.size() > best.size()) { best = std::move(inliers); }
    }
    if (best.size() < params.min_line_inliers) { break; }
    auto line = refitLine(points, best);
    if (line.length >= params.min_line_length && line.residual <= params.max_v_line_residual) {
      const double trim = std::min(params.end_trim, line.length * 0.25);
      line.start += trim * line.direction;
      line.end -= trim * line.direction;
      line.length = (line.end - line.start).norm();
      lines.push_back(std::move(line));
    }
    std::sort(best.begin(), best.end());
    remaining.erase(std::remove_if(remaining.begin(), remaining.end(),
      [&](std::size_t index) { return std::binary_search(best.begin(), best.end(), index); }),
      remaining.end());
  }
  std::sort(lines.begin(), lines.end(), [](const EdgeLine& a, const EdgeLine& b) {
    return a.inliers > b.inliers;
  });
  return lines;
}

VCornerResult locateVCorner(
  const std::vector<Eigen::Vector2d>& points, const VCornerParams& params,
  unsigned int seed)
{
  VCornerResult best;
  const auto outline = extractOutlinePoints(points, params);
  const auto lines = fitEdgeLines(outline, params, seed);
  const double expected = params.expected_corner_angle_deg * kPi / 180.0;
  const double tolerance = params.corner_tolerance_deg * kPi / 180.0;
  for (std::size_t i = 0; i < lines.size(); ++i) {
    for (std::size_t j = i + 1; j < lines.size(); ++j) {
      Eigen::Vector2d vertex;
      if (!intersectLines(lines[i], lines[j], vertex)) { continue; }
      const double raw_angle = std::acos(std::clamp(
        std::abs(lines[i].direction.dot(lines[j].direction)), 0.0, 1.0));
      if (std::abs(raw_angle - expected) > tolerance) { continue; }
      const double residual = lines[i].residual + lines[j].residual;
      const std::size_t inliers = lines[i].inliers + lines[j].inliers;
      if (residual > params.max_v_line_residual * 2.0 ||
          inliers < params.min_total_inliers || inliers <= best.total_inliers) { continue; }
      double yaw = 0.5 * (lines[i].angle_rad + lines[j].angle_rad);
      const double parallel_delta = wrapLineAngle(lines[j].angle_rad - lines[i].angle_rad);
      yaw = lines[i].angle_rad + 0.5 * parallel_delta;
      yaw = wrapLineAngle(yaw);
      if (std::abs(yaw) > params.max_correction_deg * kPi / 180.0) { continue; }
      best.valid = true;
      best.vertex = vertex;
      best.first = lines[i];
      best.second = lines[j];
      best.corner_angle_deg = raw_angle * 180.0 / kPi;
      best.line_residual = residual;
      best.yaw_correction_rad = yaw;
      best.total_inliers = inliers;
    }
  }
  return best;
}

std::vector<Eigen::Vector2d> excludeVLines(
  const std::vector<Eigen::Vector2d>& points, const VCornerResult& corner, double margin)
{
  if (!corner.valid) { return points; }
  std::vector<Eigen::Vector2d> filtered;
  filtered.reserve(points.size());
  for (const auto& point : points) {
    if (distanceToLine(point, corner.first) > margin &&
        distanceToLine(point, corner.second) > margin) {
      filtered.push_back(point);
    }
  }
  return filtered;
}

std::vector<Eigen::Vector2d> cropAroundVertex(
  const std::vector<Eigen::Vector2d>& points, const Eigen::Vector2d& vertex, double radius)
{
  std::vector<Eigen::Vector2d> cropped;
  const double radius_squared = radius * radius;
  for (const auto& point : points) {
    if ((point - vertex).squaredNorm() <= radius_squared) { cropped.push_back(point); }
  }
  return cropped;
}

}  // namespace rgbd_calibration
