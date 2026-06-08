/*
 * Copyright 2026 The Cartographer Authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "cartographer/mapping/internal/2d/scan_matching/occupied_space_cost_function_2d.h"

#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/probability_values.h"
#include "cartographer/sensor/point_cloud.h"
#include "gflags/gflags.h"
#include "glog/logging.h"

DEFINE_int32(num_points, 2048,
             "Number of points in the synthetic point cloud.");
DEFINE_int32(num_x_cells, 256, "Number of grid cells along X.");
DEFINE_int32(num_y_cells, 256, "Number of grid cells along Y.");
DEFINE_double(resolution, 0.05, "Grid resolution in meters.");
DEFINE_int32(iterations, 200,
             "Number of measured Evaluate() iterations per backend.");
DEFINE_int32(warmup_iterations, 20,
             "Number of warmup Evaluate() iterations per backend.");
DEFINE_double(rotation, 0.35, "Pose rotation in radians.");
DEFINE_double(scaling_factor, 1., "Occupied-space scaling factor.");

namespace cartographer {
namespace mapping {
namespace scan_matching {
namespace {

constexpr char kForceCpuEnvVar[] =
    "CARTOGRAPHER_OCCUPIED_SPACE_COST_2D_FORCE_CPU";
constexpr char kUseOpenClEnvVar[] =
  "CARTOGRAPHER_OCCUPIED_SPACE_COST_2D_USE_OPENCL";

struct BenchmarkResult {
  std::string label;
  double total_ms = 0.;
  double average_us = 0.;
  double checksum = 0.;
};

void SetBackendEnv(const bool use_opencl, const bool force_cpu) {
  if (use_opencl) {
    CHECK_EQ(setenv(kUseOpenClEnvVar, "1", 1), 0)
        << "Failed to set " << kUseOpenClEnvVar;
  } else {
    CHECK_EQ(unsetenv(kUseOpenClEnvVar), 0)
        << "Failed to unset " << kUseOpenClEnvVar;
  }

  if (force_cpu) {
    CHECK_EQ(setenv(kForceCpuEnvVar, "1", 1), 0)
        << "Failed to set " << kForceCpuEnvVar;
    return;
  }
  CHECK_EQ(unsetenv(kForceCpuEnvVar), 0)
      << "Failed to unset " << kForceCpuEnvVar;
}

ProbabilityGrid BuildGrid(ValueConversionTables* conversion_tables) {
  CHECK(conversion_tables != nullptr);
  const double width = FLAGS_num_x_cells * FLAGS_resolution;
  const double height = FLAGS_num_y_cells * FLAGS_resolution;
  ProbabilityGrid grid(
      MapLimits(FLAGS_resolution, Eigen::Vector2d(width, height),
                CellLimits(FLAGS_num_y_cells, FLAGS_num_x_cells)),
      conversion_tables);

  const float probability_span = kMaxProbability - kMinProbability;
  for (int row = 0; row < FLAGS_num_y_cells; ++row) {
    for (int column = 0; column < FLAGS_num_x_cells; ++column) {
      const double normalized =
          0.5 + 0.25 * std::sin(0.031 * static_cast<double>(row)) +
          0.25 * std::cos(0.047 * static_cast<double>(column));
      const float probability =
          kMinProbability + probability_span * static_cast<float>(normalized);
      grid.SetProbability(Eigen::Array2i(column, row), probability);
    }
  }

  return grid;
}

sensor::PointCloud BuildPointCloud() {
  sensor::PointCloud point_cloud;

  for (int index = 0; index < FLAGS_num_points; ++index) {
    const double angle = 2. * M_PI * static_cast<double>(index) /
                         static_cast<double>(FLAGS_num_points);
    const float radius =
        2.5f + 0.35f * std::sin(0.11f * static_cast<float>(index)) +
        0.15f * std::cos(0.037f * static_cast<float>(index));
    point_cloud.push_back({Eigen::Vector3f(radius * std::cos(angle),
                                           0.85f * radius * std::sin(angle),
                                           0.f)});
  }

  return point_cloud;
}

BenchmarkResult RunBenchmark(const std::string& label,
                             const bool use_opencl,
                             const bool force_cpu,
                             const sensor::PointCloud& point_cloud,
                             const Grid2D& grid,
                             const std::array<double, 3>& pose) {
  SetBackendEnv(use_opencl, force_cpu);

  std::unique_ptr<ceres::CostFunction> cost_function(
      CreateOccupiedSpaceCostFunction2D(FLAGS_scaling_factor, point_cloud,
                                        grid));
  CHECK(cost_function != nullptr);
  CHECK_EQ(cost_function->num_residuals(), point_cloud.size());

  std::vector<double> residuals(point_cloud.size());
  std::vector<double> jacobian_storage(point_cloud.size() * 3);
  std::array<double*, 1> jacobians{{jacobian_storage.data()}};
  std::array<const double*, 1> parameter_blocks{{pose.data()}};

  for (int iteration = 0; iteration < FLAGS_warmup_iterations; ++iteration) {
    CHECK(cost_function->Evaluate(parameter_blocks.data(), residuals.data(),
                                 jacobians.data()));
  }

  double checksum = 0.;
  const auto start = std::chrono::steady_clock::now();
  for (int iteration = 0; iteration < FLAGS_iterations; ++iteration) {
    CHECK(cost_function->Evaluate(parameter_blocks.data(), residuals.data(),
                                 jacobians.data()));
    checksum += residuals[static_cast<size_t>(iteration) % residuals.size()];
    checksum += jacobian_storage[(static_cast<size_t>(iteration) * 3) %
                                 jacobian_storage.size()];
  }
  const auto end = std::chrono::steady_clock::now();

  const double total_ms =
      std::chrono::duration<double, std::milli>(end - start).count();
  return BenchmarkResult{label, total_ms,
                         total_ms * 1000. / FLAGS_iterations, checksum};
}

}  // namespace
}  // namespace scan_matching
}  // namespace mapping
}  // namespace cartographer

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  google::SetUsageMessage(
      "Benchmarks the 2D occupied-space cost function Evaluate() path for "
      "forced CPU and explicit OpenCL selection.");
  google::ParseCommandLineFlags(&argc, &argv, true);

  CHECK_GT(FLAGS_num_points, 0);
  CHECK_GT(FLAGS_num_x_cells, 0);
  CHECK_GT(FLAGS_num_y_cells, 0);
  CHECK_GT(FLAGS_resolution, 0.);
  CHECK_GT(FLAGS_iterations, 0);
  CHECK_GE(FLAGS_warmup_iterations, 0);

  cartographer::mapping::ValueConversionTables conversion_tables;
  auto grid = cartographer::mapping::scan_matching::BuildGrid(
      &conversion_tables);
  const auto point_cloud =
      cartographer::mapping::scan_matching::BuildPointCloud();

  const double width = FLAGS_num_x_cells * FLAGS_resolution;
  const double height = FLAGS_num_y_cells * FLAGS_resolution;
  const std::array<double, 3> pose{{0.5 * width, 0.5 * height, FLAGS_rotation}};

  const auto cpu_result = cartographer::mapping::scan_matching::RunBenchmark(
      "forced_cpu_autodiff", false, true, point_cloud, grid, pose);
    const auto opencl_result =
      cartographer::mapping::scan_matching::RunBenchmark(
        "opencl_opt_in", true, false, point_cloud, grid, pose);
    unsetenv("CARTOGRAPHER_OCCUPIED_SPACE_COST_2D_USE_OPENCL");
  unsetenv("CARTOGRAPHER_OCCUPIED_SPACE_COST_2D_FORCE_CPU");

  std::cout << std::fixed << std::setprecision(3);
  std::cout << "occupied_space_cost_function_2d benchmark\n";
  std::cout << "points=" << FLAGS_num_points << ", grid=" << FLAGS_num_x_cells
            << "x" << FLAGS_num_y_cells << ", resolution="
            << FLAGS_resolution << "m, iterations=" << FLAGS_iterations
            << ", warmup_iterations=" << FLAGS_warmup_iterations << "\n";
  std::cout << cpu_result.label << ": total_ms=" << cpu_result.total_ms
            << ", avg_us_per_eval=" << cpu_result.average_us
            << ", checksum=" << cpu_result.checksum << "\n";
  std::cout << opencl_result.label << ": total_ms="
            << opencl_result.total_ms << ", avg_us_per_eval="
            << opencl_result.average_us << ", checksum="
            << opencl_result.checksum << "\n";
  std::cout << "speedup_vs_forced_cpu="
            << cpu_result.average_us / opencl_result.average_us << "x\n";

  return EXIT_SUCCESS;
}