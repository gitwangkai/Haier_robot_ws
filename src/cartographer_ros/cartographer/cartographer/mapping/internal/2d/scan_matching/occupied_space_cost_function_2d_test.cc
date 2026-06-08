/*
 * Copyright 2018 The Cartographer Authors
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

#include <cstdlib>
#include <dlfcn.h>
#include <random>

#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/probability_values.h"
#include "gmock/gmock.h"
#include "gtest/gtest.h"

namespace cartographer {
namespace mapping {
namespace scan_matching {
namespace {

using ::testing::DoubleEq;
using ::testing::ElementsAre;

constexpr char kForceCpuEnvVar[] =
    "CARTOGRAPHER_OCCUPIED_SPACE_COST_2D_FORCE_CPU";
constexpr char kUseOpenClEnvVar[] =
  "CARTOGRAPHER_OCCUPIED_SPACE_COST_2D_USE_OPENCL";

class ScopedEnvVar {
 public:
  ScopedEnvVar(const char* name, const char* value) : name_(name) {
    const char* current_value = std::getenv(name_);
    if (current_value != nullptr) {
      had_original_value_ = true;
      original_value_ = current_value;
    }

    if (value != nullptr) {
      setenv(name_, value, 1);
    } else {
      unsetenv(name_);
    }
  }

  ~ScopedEnvVar() {
    if (had_original_value_) {
      setenv(name_, original_value_.c_str(), 1);
    } else {
      unsetenv(name_);
    }
  }

 private:
  const char* const name_;
  bool had_original_value_ = false;
  std::string original_value_;
};

bool OpenClHelperLibraryAvailable() {
  void* handle = dlopen("libaid_opencl_process.so", RTLD_LAZY | RTLD_LOCAL);
  if (handle == nullptr) {
    return false;
  }
  dlclose(handle);
  return true;
}

void EvaluateCostFunction(const sensor::PointCloud& point_cloud,
                          const Grid2D& grid,
                          const std::array<double, 3>& pose_estimate,
                          const char* use_opencl_env_value,
                          const char* force_cpu_env_value,
                          std::vector<double>* residuals,
                          std::vector<double>* jacobians) {
  ScopedEnvVar scoped_use_opencl(kUseOpenClEnvVar, use_opencl_env_value);
  ScopedEnvVar scoped_force_cpu(kForceCpuEnvVar, force_cpu_env_value);
  std::unique_ptr<ceres::CostFunction> cost_function(
      CreateOccupiedSpaceCostFunction2D(1., point_cloud, grid));

  const std::array<const double*, 1> parameter_blocks{{pose_estimate.data()}};
  residuals->assign(point_cloud.size(), 0.);
  jacobians->assign(point_cloud.size() * 3, 0.);
  std::array<double*, 1> jacobians_ptrs{{jacobians->data()}};

  ASSERT_TRUE(cost_function->Evaluate(parameter_blocks.data(), residuals->data(),
                                      jacobians_ptrs.data()));
}

TEST(OccupiedSpaceCostFunction2DTest, SmokeTest) {
  ValueConversionTables conversion_tables;
  ProbabilityGrid grid(MapLimits(1., Eigen::Vector2d(1., 1.), CellLimits(2, 2)),
                       &conversion_tables);
  sensor::PointCloud point_cloud({{Eigen::Vector3f{0.f, 0.f, 0.f}}});
  ceres::Problem problem;
  std::unique_ptr<ceres::CostFunction> cost_function(
      CreateOccupiedSpaceCostFunction2D(1.f, point_cloud, grid));

  const std::array<double, 3> pose_estimate{{0., 0., 0.}};
  const std::array<const double*, 1> parameter_blocks{{pose_estimate.data()}};

  std::array<double, 1> residuals;
  std::array<std::array<double, 3>, 1> jacobians;
  std::array<double*, 1> jacobians_ptrs;
  for (int i = 0; i < 1; ++i) jacobians_ptrs[i] = jacobians[i].data();
  cost_function->Evaluate(parameter_blocks.data(), residuals.data(),
                          jacobians_ptrs.data());

  EXPECT_THAT(residuals, ElementsAre(DoubleEq(kMaxProbability)));
}

TEST(OccupiedSpaceCostFunction2DTest, OpenClMatchesCpuResidualsAndJacobians) {
  if (!OpenClHelperLibraryAvailable()) {
    GTEST_SKIP() << "libaid_opencl_process.so is not available; set LD_LIBRARY_PATH to the workspace install lib directory to exercise the OpenCL path.";
  }

  ValueConversionTables conversion_tables;
  ProbabilityGrid grid(MapLimits(0.5, Eigen::Vector2d(2., 2.), CellLimits(4, 4)),
                       &conversion_tables);
  grid.SetProbability(Eigen::Array2i(0, 0), 0.15f);
  grid.SetProbability(Eigen::Array2i(1, 1), 0.80f);
  grid.SetProbability(Eigen::Array2i(2, 1), 0.45f);
  grid.SetProbability(Eigen::Array2i(1, 2), 0.60f);
  grid.SetProbability(Eigen::Array2i(3, 3), 0.95f);

  sensor::PointCloud point_cloud({
      {Eigen::Vector3f{0.10f, -0.20f, 0.f}},
      {Eigen::Vector3f{0.35f, 0.40f, 0.f}},
      {Eigen::Vector3f{-0.15f, 0.25f, 0.f}},
  });
  const std::array<double, 3> pose_estimate{{0.2, -0.1, 0.35}};

  std::vector<double> cpu_residuals;
  std::vector<double> cpu_jacobians;
  EvaluateCostFunction(point_cloud, grid, pose_estimate, nullptr, "1",
                       &cpu_residuals, &cpu_jacobians);

  std::vector<double> opencl_residuals;
  std::vector<double> opencl_jacobians;
  EvaluateCostFunction(point_cloud, grid, pose_estimate, "1", nullptr,
                       &opencl_residuals, &opencl_jacobians);

  ASSERT_EQ(cpu_residuals.size(), opencl_residuals.size());
  ASSERT_EQ(cpu_jacobians.size(), opencl_jacobians.size());
  for (size_t i = 0; i < cpu_residuals.size(); ++i) {
    EXPECT_NEAR(cpu_residuals[i], opencl_residuals[i], 1e-5);
  }
  for (size_t i = 0; i < cpu_jacobians.size(); ++i) {
    EXPECT_NEAR(cpu_jacobians[i], opencl_jacobians[i], 1e-4);
  }
}

TEST(OccupiedSpaceCostFunction2DTest,
     HelperPathMatchesCpuAcrossRandomizedInputs) {
  if (!OpenClHelperLibraryAvailable()) {
    GTEST_SKIP() << "libaid_opencl_process.so is not available; set LD_LIBRARY_PATH to the workspace install lib directory to exercise the helper path.";
  }

  std::mt19937 random_engine(42);
  std::uniform_real_distribution<float> probability_distribution(0.1f, 0.9f);
  std::uniform_real_distribution<float> point_distribution(-1.5f, 1.5f);
  std::uniform_real_distribution<double> translation_distribution(-0.3, 0.3);
  std::uniform_real_distribution<double> rotation_distribution(-0.7, 0.7);
  constexpr int kNumXCells = 32;
  constexpr int kNumYCells = 40;
  constexpr int kHelperPathPointCount = 9000;

  ValueConversionTables conversion_tables;
  ProbabilityGrid grid(
      MapLimits(0.05, Eigen::Vector2d(2.0, 1.6),
                CellLimits(kNumXCells, kNumYCells)),
      &conversion_tables);
  for (int row = 0; row < kNumYCells; ++row) {
    for (int column = 0; column < kNumXCells; ++column) {
      grid.SetProbability(Eigen::Array2i(column, row),
                          probability_distribution(random_engine));
    }
  }

  sensor::PointCloud point_cloud;
  for (int index = 0; index < kHelperPathPointCount; ++index) {
    point_cloud.push_back({Eigen::Vector3f(point_distribution(random_engine),
                                           point_distribution(random_engine),
                                           0.f)});
  }

  for (int pose_index = 0; pose_index < 3; ++pose_index) {
    const std::array<double, 3> pose_estimate{{
        1.0 + translation_distribution(random_engine),
        0.8 + translation_distribution(random_engine),
        rotation_distribution(random_engine),
    }};

    std::vector<double> cpu_residuals;
    std::vector<double> cpu_jacobians;
    EvaluateCostFunction(point_cloud, grid, pose_estimate, nullptr, "1",
                         &cpu_residuals, &cpu_jacobians);

    std::vector<double> helper_residuals;
    std::vector<double> helper_jacobians;
    EvaluateCostFunction(point_cloud, grid, pose_estimate, "1", nullptr,
                         &helper_residuals, &helper_jacobians);

    ASSERT_EQ(cpu_residuals.size(), helper_residuals.size());
    ASSERT_EQ(cpu_jacobians.size(), helper_jacobians.size());
    for (size_t i = 0; i < cpu_residuals.size(); ++i) {
      EXPECT_NEAR(cpu_residuals[i], helper_residuals[i], 1e-6)
          << "residual mismatch at pose " << pose_index << ", point " << i;
    }
    for (size_t i = 0; i < cpu_jacobians.size(); ++i) {
      EXPECT_NEAR(cpu_jacobians[i], helper_jacobians[i], 1e-5)
          << "jacobian mismatch at pose " << pose_index << ", entry " << i;
    }
  }
}

}  // namespace
}  // namespace scan_matching
}  // namespace mapping
}  // namespace cartographer
