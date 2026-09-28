#include "rgbd_calibration/v_corner_locator.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <numeric>
#include <random>
#include <sstream>

namespace rgbd_calibration {
namespace {
constexpr double kPi = 3.14159265358979323846;

Eigen::Vector2d lineNormal(const EdgeLine& line)
{
  return Eigen::Vector2d(-line.direction.y(), line.direction.x());
}

double distanceToLine(const Eigen::Vector2d& point, const EdgeLine& line)
{
  return std::abs(lineNormal(line).dot(point - line.point));
}

void fitDirection(
  const std::vector<Eigen::Vector2d>& points,
  const std::vector<int>& indices,
  Eigen::Vector2d& center,
  Eigen::Vector2d& direction)
{
  center.setZero();
  for (const int index : indices) {
    center += points[static_cast<std::size_t>(index)];
  }
  center /= static_cast<double>(indices.size());

  Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
  for (const int index : indices) {
    const Eigen::Vector2d delta = points[static_cast<std::size_t>(index)] - center;
    covariance.noalias() += delta * delta.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(covariance);
  direction = solver.eigenvectors().col(1).normalized();
  if (direction.x() < 0.0 || (std::abs(direction.x()) < 1e-12 && direction.y() < 0.0)) {
    direction = -direction;
  }
}

bool measureLine(
  const std::vector<Eigen::Vector2d>& points,
  const std::vector<int>& indices,
  const VCornerParams& params,
  EdgeLine& line)
{
  if (indices.size() < 2) {
    return false;
  }
  fitDirection(points, indices, line.point, line.direction);
  line.angle_rad = std::atan2(line.direction.y(), line.direction.x());
  line.indices = indices;
  line.inliers = indices.size();

  double squared_residual = 0.0;
  double min_projection = std::numeric_limits<double>::max();
  double max_projection = std::numeric_limits<double>::lowest();
  for (const int index : indices) {
    const auto& point = points[static_cast<std::size_t>(index)];
    const double residual = distanceToLine(point, line);
    squared_residual += residual * residual;
    const double projection = line.direction.dot(point - line.point);
    min_projection = std::min(min_projection, projection);
    max_projection = std::max(max_projection, projection);
  }
  line.residual = std::sqrt(squared_residual / static_cast<double>(indices.size()));
  const double trim = std::min(std::max(0.0, params.end_trim), (max_projection - min_projection) * 0.25);
  line.start = line.point + (min_projection + trim) * line.direction;
  line.end = line.point + (max_projection - trim) * line.direction;
  line.length = (line.end - line.start).norm();
  return line.length >= params.min_line_length && line.residual <= params.max_v_line_residual;
}

bool refitLine(
  const std::vector<Eigen::Vector2d>& points,
  const std::vector<int>& indices,
  const VCornerParams& params,
  double threshold,
  EdgeLine& line)
{
  if (indices.size() < params.min_line_inliers) {
    return false;
  }
  EdgeLine initial;
  fitDirection(points, indices, initial.point, initial.direction);
  std::vector<int> refined;
  refined.reserve(indices.size());
  for (const int index : indices) {
    if (distanceToLine(points[static_cast<std::size_t>(index)], initial) <= threshold) {
      refined.push_back(index);
    }
  }
  if (refined.size() < params.min_line_inliers) {
    return false;
  }
  return measureLine(points, refined, params, line);
}

bool ransacLine(
  const std::vector<Eigen::Vector2d>& points,
  const std::vector<int>& candidates,
  const VCornerParams& params,
  std::mt19937& random,
  EdgeLine& line)
{
  if (candidates.size() < params.min_line_inliers) {
    return false;
  }
  std::uniform_int_distribution<std::size_t> pick(0, candidates.size() - 1);
  std::vector<int> best_inliers;
  EdgeLine hypothesis;
  const int iterations = std::max(1, params.ransac_iterations);
  for (int iteration = 0; iteration < iterations; ++iteration) {
    const int first = candidates[pick(random)];
    const int second = candidates[pick(random)];
    if (first == second) {
      continue;
    }
    const Eigen::Vector2d delta =
      points[static_cast<std::size_t>(second)] - points[static_cast<std::size_t>(first)];
    if (delta.squaredNorm() < 1e-12) {
      continue;
    }
    hypothesis.point = points[static_cast<std::size_t>(first)];
    hypothesis.direction = delta.normalized();
    std::vector<int> inliers;
    for (const int index : candidates) {
      if (distanceToLine(points[static_cast<std::size_t>(index)], hypothesis) <=
          params.line_inlier_distance)
      {
        inliers.push_back(index);
      }
    }
    if (inliers.size() > best_inliers.size()) {
      best_inliers = std::move(inliers);
    }
  }
  return refitLine(points, best_inliers, params, params.line_inlier_distance, line);
}

bool findCorner(
  const std::vector<EdgeLine>& lines,
  const VCornerParams& params,
  std::array<EdgeLine, 2>& best_pair,
  Eigen::Vector2d& vertex,
  double& angle_deg,
  double& score)
{
  const double expected = params.expected_corner_angle_deg * kPi / 180.0;
  const double tolerance = params.corner_tolerance_deg * kPi / 180.0;
  bool found = false;
  score = std::numeric_limits<double>::lowest();
  for (std::size_t i = 0; i < lines.size(); ++i) {
    for (std::size_t j = i + 1; j < lines.size(); ++j) {
      const double cosine = std::clamp(
        std::abs(lines[i].direction.dot(lines[j].direction)), 0.0, 1.0);
      const double angle = std::acos(cosine);
      if (std::abs(angle - expected) > tolerance) {
        continue;
      }
      Eigen::Vector2d candidate_vertex;
      if (!intersectLines(lines[i], lines[j], candidate_vertex)) {
        continue;
      }
      const double residual = lines[i].residual + lines[j].residual;
      const double candidate_score = static_cast<double>(lines[i].inliers + lines[j].inliers) -
        100.0 * residual - 2.0 * std::abs(angle - expected);
      if (!found || candidate_score > score) {
        found = true;
        score = candidate_score;
        best_pair = {lines[i], lines[j]};
        vertex = candidate_vertex;
        angle_deg = angle * 180.0 / kPi;
      }
    }
  }
  return found;
}

std::string describeLines(const std::vector<EdgeLine>& lines)
{
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(1);
  for (std::size_t i = 0; i < lines.size(); ++i) {
    if (i != 0) {
      stream << "; ";
    }
    stream << "line" << i << "(n=" << lines[i].inliers
           << ", angle=" << lines[i].angle_rad * 180.0 / kPi
           << " deg, len=" << lines[i].length << " m, rms="
           << lines[i].residual << " m)";
  }
  return stream.str();
}

bool bestPairing(
  const std::array<EdgeLine, 2>& source,
  const std::array<EdgeLine, 2>& target,
  const VCornerParams& params,
  double& yaw_correction,
  double& spread_deg)
{
  const double max_spread = params.v_pair_spread_deg;
  const double max_correction = params.max_correction_deg;
  double best_spread = std::numeric_limits<double>::max();
  double best_correction = 0.0;
  bool found = false;
  for (int swap = 0; swap < 2; ++swap) {
    const auto& target_first = target[static_cast<std::size_t>(swap)];
    const auto& target_second = target[static_cast<std::size_t>(1 - swap)];
    const double first_delta = wrapLineAngle(target_first.angle_rad - source[0].angle_rad);
    const double second_delta = wrapLineAngle(target_second.angle_rad - source[1].angle_rad);
    const double spread = std::abs(wrapLineAngle(first_delta - second_delta)) * 180.0 / kPi;
    const double correction = wrapLineAngle(first_delta + 0.5 * wrapLineAngle(second_delta - first_delta));
    if (spread <= max_spread &&
        std::abs(correction) <= max_correction * kPi / 180.0 &&
        spread < best_spread)
    {
      best_spread = spread;
      best_correction = correction;
      found = true;
    }
  }
  spread_deg = best_spread;
  yaw_correction = best_correction;
  return found;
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
  const std::vector<Eigen::Vector2d>& points, double grid_cell, int min_cell_points)
{
  if (points.empty() || !std::isfinite(grid_cell) || grid_cell <= 0.0) {
    return {};
  }
  struct Cell {
    std::size_t count{0};
    Eigen::Vector2d sum{Eigen::Vector2d::Zero()};
  };

  std::map<std::pair<int, int>, Cell> grid;
  for (const auto& point : points) {
    if (!point.allFinite()) {
      continue;
    }
    const auto key = std::make_pair(
      static_cast<int>(std::floor(point.x() / grid_cell)),
      static_cast<int>(std::floor(point.y() / grid_cell)));
    auto& cell = grid[key];
    cell.sum += point;
    ++cell.count;
  }

  std::vector<Eigen::Vector2d> outline;
  outline.reserve(grid.size());
  const auto required = static_cast<std::size_t>(std::max(1, min_cell_points));
  for (const auto& entry : grid) {
    const auto& cell = entry.second;
    if (cell.count < required) {
      continue;
    }
    bool boundary = false;
    for (int dx = -1; dx <= 1 && !boundary; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const auto neighbor = grid.find({entry.first.first + dx, entry.first.second + dy});
        if (neighbor == grid.end() || neighbor->second.count < required) {
          boundary = true;
          break;
        }
      }
    }
    if (!boundary) {
      continue;
    }
    // Averaging each boundary cell yields a density-independent outline.
    outline.push_back(cell.sum / static_cast<double>(cell.count));
  }
  return outline;
}

std::vector<EdgeLine> fitEdgeLines(
  const std::vector<Eigen::Vector2d>& points,
  const VCornerParams& params,
  unsigned int seed)
{
  std::vector<EdgeLine> lines;
  std::vector<int> remaining;
  remaining.reserve(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (points[i].allFinite()) {
      remaining.push_back(static_cast<int>(i));
    }
  }

  std::mt19937 random(seed);
  const int max_lines = std::max(0, params.max_lines);
  for (int line_index = 0; line_index < max_lines &&
       remaining.size() >= params.min_line_inliers; ++line_index)
  {
    EdgeLine line;
    if (!ransacLine(points, remaining, params, random, line)) {
      break;
    }
    lines.push_back(line);
    const auto& inliers = lines.back().indices;
    std::vector<int> next;
    next.reserve(remaining.size() - std::min(remaining.size(), inliers.size()));
    for (const int index : remaining) {
      if (!std::binary_search(inliers.begin(), inliers.end(), index)) {
        next.push_back(index);
      }
    }
    if (next.size() == remaining.size()) {
      break;
    }
    remaining = std::move(next);
  }
  std::sort(lines.begin(), lines.end(), [](const EdgeLine& lhs, const EdgeLine& rhs) {
    return lhs.inliers > rhs.inliers;
  });
  return lines;
}

bool intersectLines(
  const EdgeLine& first, const EdgeLine& second, Eigen::Vector2d& intersection)
{
  const double determinant = first.direction.x() * second.direction.y() -
    first.direction.y() * second.direction.x();
  if (std::abs(determinant) < 1e-6) {
    return false;
  }
  const Eigen::Vector2d delta = second.point - first.point;
  const double parameter =
    (delta.x() * second.direction.y() - delta.y() * second.direction.x()) / determinant;
  intersection = first.point + parameter * first.direction;
  return intersection.allFinite();
}

VCornerResult locateVCorner(
  const std::vector<Eigen::Vector2d>& source_points,
  const std::vector<Eigen::Vector2d>& target_points,
  const VCornerParams& params,
  unsigned int seed)
{
  VCornerResult result;
  if (params.expected_corner_angle_deg <= 0.0) {
    return result;
  }

  const auto source_outline = extractOutlinePoints(source_points, params.grid_cell, params.min_cell_points);
  const auto target_outline = extractOutlinePoints(target_points, params.grid_cell, params.min_cell_points);
  const auto source_lines = fitEdgeLines(source_outline, params, seed);
  const auto target_lines = fitEdgeLines(target_outline, params, seed + 1U);
  if (source_lines.empty() || target_lines.empty()) {
    std::ostringstream message;
    message << "no usable edge line: outline points source=" << source_outline.size()
            << " target=" << target_outline.size() << "; lines source="
            << describeLines(source_lines) << "; target=" << describeLines(target_lines);
    result.diagnostic = message.str();
    return result;
  }

  std::array<EdgeLine, 2> source_pair;
  std::array<EdgeLine, 2> target_pair;
  double source_angle = 0.0;
  double target_angle = 0.0;
  double source_score = 0.0;
  double target_score = 0.0;
  if (!findCorner(source_lines, params, source_pair, result.source_vertex,
                  source_angle, source_score) ||
      !findCorner(target_lines, params, target_pair, result.target_vertex,
                  target_angle, target_score))
  {
    std::ostringstream message;
    message << "no V corner pair found near " << params.expected_corner_angle_deg
            << " deg; source=" << describeLines(source_lines)
            << "; target=" << describeLines(target_lines);
    result.diagnostic = message.str();
    return result;
  }

  double yaw_correction = 0.0;
  double spread_deg = 0.0;
  if (!bestPairing(source_pair, target_pair, params, yaw_correction, spread_deg)) {
    result.diagnostic = "V corner line pairs exceed yaw spread or correction limits";
    return result;
  }
  const std::size_t source_support = source_pair[0].inliers + source_pair[1].inliers;
  const std::size_t target_support = target_pair[0].inliers + target_pair[1].inliers;
  if (source_support < params.min_total_inliers || target_support < params.min_total_inliers) {
    result.diagnostic = "V corner inliers below yaw_min_total_inliers";
    return result;
  }

  result.valid = true;
  result.source_lines = source_pair;
  result.target_lines = target_pair;
  result.source_corner_angle_deg = source_angle;
  result.target_corner_angle_deg = target_angle;
  result.yaw_correction_rad = yaw_correction;
  result.pair_spread_deg = spread_deg;
  result.line_residual = source_pair[0].residual + source_pair[1].residual +
    target_pair[0].residual + target_pair[1].residual;
  result.total_inliers = std::min(source_support, target_support);
  (void)source_score;
  (void)target_score;
  return result;
}

std::vector<Eigen::Vector2d> excludeVLines(
  const std::vector<Eigen::Vector2d>& points,
  const std::array<EdgeLine, 2>& lines,
  double margin)
{
  std::vector<Eigen::Vector2d> filtered;
  filtered.reserve(points.size());
  for (const auto& point : points) {
    if (distanceToLine(point, lines[0]) > margin && distanceToLine(point, lines[1]) > margin) {
      filtered.push_back(point);
    }
  }
  return filtered;
}

std::vector<Eigen::Vector2d> cropAroundVertex(
  const std::vector<Eigen::Vector2d>& points,
  const Eigen::Vector2d& vertex,
  double radius)
{
  std::vector<Eigen::Vector2d> cropped;
  if (!vertex.allFinite() || !std::isfinite(radius) || radius <= 0.0) {
    return cropped;
  }
  const double radius_squared = radius * radius;
  for (const auto& point : points) {
    if ((point - vertex).squaredNorm() <= radius_squared) {
      cropped.push_back(point);
    }
  }
  return cropped;
}

}  // namespace rgbd_calibration
