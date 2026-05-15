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

#include <atomic>
#include <cstdlib>
#include <dlfcn.h>

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "cartographer/mapping/probability_values.h"
#include "ceres/cubic_interpolation.h"
#include "glog/logging.h"

namespace cartographer {
namespace mapping {
namespace scan_matching {
namespace {

constexpr char kForceCpuEnvVar[] =
    "CARTOGRAPHER_OCCUPIED_SPACE_COST_2D_FORCE_CPU";
constexpr char kUseOpenClEnvVar[] =
  "CARTOGRAPHER_OCCUPIED_SPACE_COST_2D_USE_OPENCL";
constexpr char kDebugCompareEnvVar[] =
  "CARTOGRAPHER_OCCUPIED_SPACE_COST_2D_DEBUG_COMPARE";
constexpr size_t kMinPointCountForOpenCl = 8192;

bool EnvVarIsTruthy(const char* const env_var_name) {
  const char* const value = std::getenv(env_var_name);
  return value != nullptr && value[0] != '\0' && std::string(value) != "0";
}

// Computes a cost for matching the 'point_cloud' to the 'grid' with
// a 'pose'. The cost increases with poorer correspondence of the grid and the
// point observation (e.g. points falling into less occupied space).
class AutoDiffOccupiedSpaceCostFunction2D {
 public:
  AutoDiffOccupiedSpaceCostFunction2D(const double scaling_factor,
                                      const sensor::PointCloud& point_cloud,
                                      const Grid2D& grid)
      : scaling_factor_(scaling_factor),
        point_cloud_(point_cloud),
        grid_(grid) {}

  template <typename T>
  bool operator()(const T* const pose, T* residual) const {
    Eigen::Matrix<T, 2, 1> translation(pose[0], pose[1]);
    Eigen::Rotation2D<T> rotation(pose[2]);
    Eigen::Matrix<T, 2, 2> rotation_matrix = rotation.toRotationMatrix();
    Eigen::Matrix<T, 3, 3> transform;
    transform << rotation_matrix, translation, T(0.), T(0.), T(1.);

    const GridArrayAdapter adapter(grid_);
    ceres::BiCubicInterpolator<GridArrayAdapter> interpolator(adapter);
    const MapLimits& limits = grid_.limits();

    for (size_t i = 0; i < point_cloud_.size(); ++i) {
      // Note that this is a 2D point. The third component is a scaling factor.
      const Eigen::Matrix<T, 3, 1> point((T(point_cloud_[i].position.x())),
                                         (T(point_cloud_[i].position.y())),
                                         T(1.));
      const Eigen::Matrix<T, 3, 1> world = transform * point;
      interpolator.Evaluate(
          (limits.max().x() - world[0]) / limits.resolution() - 0.5 +
              static_cast<double>(kPadding),
          (limits.max().y() - world[1]) / limits.resolution() - 0.5 +
              static_cast<double>(kPadding),
          &residual[i]);
      residual[i] = scaling_factor_ * residual[i];
    }
    return true;
  }

 private:
  static constexpr int kPadding = INT_MAX / 4;
  class GridArrayAdapter {
   public:
    enum { DATA_DIMENSION = 1 };

    explicit GridArrayAdapter(const Grid2D& grid) : grid_(grid) {}

    void GetValue(const int row, const int column, double* const value) const {
      if (row < kPadding || column < kPadding || row >= NumRows() - kPadding ||
          column >= NumCols() - kPadding) {
        *value = kMaxCorrespondenceCost;
      } else {
        *value = static_cast<double>(grid_.GetCorrespondenceCost(
            Eigen::Array2i(column - kPadding, row - kPadding)));
      }
    }

    int NumRows() const {
      return grid_.limits().cell_limits().num_y_cells + 2 * kPadding;
    }

    int NumCols() const {
      return grid_.limits().cell_limits().num_x_cells + 2 * kPadding;
    }

   private:
    const Grid2D& grid_;
  };

  AutoDiffOccupiedSpaceCostFunction2D(
      const AutoDiffOccupiedSpaceCostFunction2D&) = delete;
  AutoDiffOccupiedSpaceCostFunction2D& operator=(
      const AutoDiffOccupiedSpaceCostFunction2D&) = delete;

  const double scaling_factor_;
  const sensor::PointCloud& point_cloud_;
  const Grid2D& grid_;
};

struct AidOpenClOccupiedSpaceCost2DHandle;

using AidOpenClCreateOccupiedSpaceCost2D = AidOpenClOccupiedSpaceCost2DHandle* (
    const float*, size_t, const float*, int, int, double, double, double,
    float, double);
using AidOpenClEvaluateOccupiedSpaceCost2D = int (
    AidOpenClOccupiedSpaceCost2DHandle*, double, double, double, double*,
    double*, double*);
using AidOpenClDestroyOccupiedSpaceCost2D = void (
    AidOpenClOccupiedSpaceCost2DHandle*);

struct OpenClOccupiedSpaceCost2DApi {
  void* library_handle = nullptr;
  AidOpenClCreateOccupiedSpaceCost2D* create = nullptr;
  AidOpenClEvaluateOccupiedSpaceCost2D* evaluate = nullptr;
  AidOpenClDestroyOccupiedSpaceCost2D* destroy = nullptr;

  bool available() const {
    return library_handle != nullptr && create != nullptr && evaluate != nullptr &&
           destroy != nullptr;
  }
};

class CopiedGridArrayAdapter {
 public:
  enum { DATA_DIMENSION = 1 };

  CopiedGridArrayAdapter(const std::vector<float>& grid_values,
                         const int num_x_cells,
                         const int num_y_cells,
                         const float max_correspondence_cost)
      : grid_values_(grid_values),
        num_x_cells_(num_x_cells),
        num_y_cells_(num_y_cells),
        max_correspondence_cost_(max_correspondence_cost) {}

  void GetValue(const int row, const int column, double* const value) const {
    if (row < 0 || column < 0 || row >= num_y_cells_ || column >= num_x_cells_) {
      *value = max_correspondence_cost_;
      return;
    }
    *value = static_cast<double>(
        grid_values_[static_cast<size_t>(row) * num_x_cells_ + column]);
  }

 private:
  const std::vector<float>& grid_values_;
  const int num_x_cells_;
  const int num_y_cells_;
  const float max_correspondence_cost_;
};

const OpenClOccupiedSpaceCost2DApi& GetOpenClOccupiedSpaceCost2DApi() {
  static const OpenClOccupiedSpaceCost2DApi api = [] {
    OpenClOccupiedSpaceCost2DApi loaded_api;
    loaded_api.library_handle =
        dlopen("libaid_opencl_process.so", RTLD_LAZY | RTLD_LOCAL);
    if (loaded_api.library_handle == nullptr) {
      LOG(INFO) << "aid_opencl_process library not available for 2D occupied "
                   "space cost acceleration; using Ceres autodiff fallback.";
      return loaded_api;
    }

    loaded_api.create = reinterpret_cast<AidOpenClCreateOccupiedSpaceCost2D*>(
        dlsym(loaded_api.library_handle,
              "aid_opencl_create_occupied_space_cost_2d"));
    loaded_api.evaluate =
        reinterpret_cast<AidOpenClEvaluateOccupiedSpaceCost2D*>(dlsym(
            loaded_api.library_handle,
            "aid_opencl_evaluate_occupied_space_cost_2d"));
    loaded_api.destroy = reinterpret_cast<AidOpenClDestroyOccupiedSpaceCost2D*>(
        dlsym(loaded_api.library_handle,
              "aid_opencl_destroy_occupied_space_cost_2d"));
    if (!loaded_api.available()) {
      LOG(WARNING) << "aid_opencl_process library is present but the 2D occupied "
                      "space cost symbols are missing; using Ceres autodiff fallback.";
    }
    return loaded_api;
  }();
  return api;
}

class OpenClOccupiedSpaceCostFunction2D : public ceres::CostFunction {
 public:
  static ceres::CostFunction* CreateIfAvailable(
      const double scaling_factor,
      const sensor::PointCloud& point_cloud,
      const Grid2D& grid) {
    const auto& api = GetOpenClOccupiedSpaceCost2DApi();
    if (!api.available() || point_cloud.empty() ||
        point_cloud.size() < kMinPointCountForOpenCl) {
      return nullptr;
    }

    std::vector<float> points_xy;
    points_xy.reserve(point_cloud.size() * 2);
    std::vector<Eigen::Vector2f> local_points;
    local_points.reserve(point_cloud.size());
    for (const auto& point : point_cloud) {
      const Eigen::Vector2f point_xy = point.position.head<2>();
      local_points.push_back(point_xy);
      points_xy.push_back(point_xy.x());
      points_xy.push_back(point_xy.y());
    }

    const auto& limits = grid.limits();
    const int num_x_cells = limits.cell_limits().num_x_cells;
    const int num_y_cells = limits.cell_limits().num_y_cells;
    std::vector<float> grid_values(static_cast<size_t>(num_x_cells) *
                                   static_cast<size_t>(num_y_cells));
    for (int row = 0; row < num_y_cells; ++row) {
      for (int column = 0; column < num_x_cells; ++column) {
        grid_values[static_cast<size_t>(row) * num_x_cells + column] =
            grid.GetCorrespondenceCost(Eigen::Array2i(column, row));
      }
    }

    AidOpenClOccupiedSpaceCost2DHandle* handle = api.create(
        points_xy.data(), point_cloud.size(), grid_values.data(), num_x_cells,
        num_y_cells, limits.resolution(), limits.max().x(), limits.max().y(),
        grid.GetMaxCorrespondenceCost(), scaling_factor);
    if (handle == nullptr) {
      LOG(WARNING) << "Failed to initialize OpenCL 2D occupied space cost "
                      "evaluator; using Ceres autodiff fallback.";
      return nullptr;
    }

    return new OpenClOccupiedSpaceCostFunction2D(
      api, handle, std::move(local_points), std::move(grid_values),
      num_x_cells, num_y_cells, limits.resolution(), limits.max().x(),
      limits.max().y(), grid.GetMaxCorrespondenceCost(), scaling_factor);
  }

  ~OpenClOccupiedSpaceCostFunction2D() override {
    api_.destroy(handle_);
  }

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    if (parameters == nullptr || parameters[0] == nullptr || residuals == nullptr) {
      return false;
    }

    const double* const pose = parameters[0];
    std::vector<double> dresidual_dworld_x;
    std::vector<double> dresidual_dworld_y;
    double* dresidual_dworld_x_ptr = nullptr;
    double* dresidual_dworld_y_ptr = nullptr;
    if (jacobians != nullptr && jacobians[0] != nullptr) {
      dresidual_dworld_x.resize(points_.size());
      dresidual_dworld_y.resize(points_.size());
      dresidual_dworld_x_ptr = dresidual_dworld_x.data();
      dresidual_dworld_y_ptr = dresidual_dworld_y.data();
    }

    if (!api_.evaluate(handle_, pose[0], pose[1], pose[2], residuals,
                       dresidual_dworld_x_ptr,
                       dresidual_dworld_y_ptr)) {
      return false;
    }

    if (EnvVarIsTruthy(kDebugCompareEnvVar)) {
      DebugCompareAgainstCeresReference(pose, residuals, dresidual_dworld_x_ptr,
                                        dresidual_dworld_y_ptr);
    }

    if (jacobians != nullptr && jacobians[0] != nullptr) {
      const double cos_theta = std::cos(pose[2]);
      const double sin_theta = std::sin(pose[2]);
      for (size_t i = 0; i < points_.size(); ++i) {
        const double point_x = points_[i].x();
        const double point_y = points_[i].y();
        jacobians[0][3 * i + 0] = dresidual_dworld_x[i];
        jacobians[0][3 * i + 1] = dresidual_dworld_y[i];
        jacobians[0][3 * i + 2] =
            dresidual_dworld_x[i] * (-sin_theta * point_x - cos_theta * point_y) +
            dresidual_dworld_y[i] * (cos_theta * point_x - sin_theta * point_y);
      }
    }
    return true;
  }

 private:
  OpenClOccupiedSpaceCostFunction2D(const OpenClOccupiedSpaceCost2DApi& api,
                                    AidOpenClOccupiedSpaceCost2DHandle* handle,
                                    std::vector<Eigen::Vector2f> points,
                                    std::vector<float> grid_values,
                                    const int num_x_cells,
                                    const int num_y_cells,
                                    const double resolution,
                                    const double max_x,
                                    const double max_y,
                                    const float max_correspondence_cost,
                                    const double scaling_factor)
      : api_(api),
        handle_(handle),
        points_(std::move(points)),
        grid_values_(std::move(grid_values)),
        num_x_cells_(num_x_cells),
        num_y_cells_(num_y_cells),
        resolution_(resolution),
        max_x_(max_x),
        max_y_(max_y),
        max_correspondence_cost_(max_correspondence_cost),
        scaling_factor_(scaling_factor) {
    set_num_residuals(points_.size());
    mutable_parameter_block_sizes()->push_back(3);
  }

  void DebugCompareAgainstCeresReference(
      const double* pose,
      const double* residuals,
      const double* dresidual_dworld_x,
      const double* dresidual_dworld_y) const {
    static std::atomic<int> remaining_logs{3};
    int remaining = remaining_logs.load();
    while (remaining > 0 &&
           !remaining_logs.compare_exchange_weak(remaining, remaining - 1)) {
    }
    if (remaining <= 0) {
      return;
    }

    const CopiedGridArrayAdapter adapter(grid_values_, num_x_cells_,
                                         num_y_cells_,
                                         max_correspondence_cost_);
    ceres::BiCubicInterpolator<CopiedGridArrayAdapter> interpolator(adapter);
    const double cos_theta = std::cos(pose[2]);
    const double sin_theta = std::sin(pose[2]);
    double max_residual_diff = 0.;
    double max_dx_diff = 0.;
    double max_dy_diff = 0.;
    size_t max_residual_index = 0;
    size_t max_dx_index = 0;
    size_t max_dy_index = 0;
    for (size_t i = 0; i < points_.size(); ++i) {
      const double point_x = points_[i].x();
      const double point_y = points_[i].y();
      const double world_x = cos_theta * point_x - sin_theta * point_y + pose[0];
      const double world_y = sin_theta * point_x + cos_theta * point_y + pose[1];
      const double row_coordinate = (max_x_ - world_x) / resolution_ - 0.5;
      const double column_coordinate = (max_y_ - world_y) / resolution_ - 0.5;
      double reference_value = 0.;
      double reference_drow = 0.;
      double reference_dcolumn = 0.;
      interpolator.Evaluate(row_coordinate, column_coordinate, &reference_value,
                            &reference_drow, &reference_dcolumn);
      const double reference_residual = scaling_factor_ * reference_value;
      const double reference_dx = scaling_factor_ * reference_drow *
                                  (-1.0 / resolution_);
      const double reference_dy = scaling_factor_ * reference_dcolumn *
                                  (-1.0 / resolution_);

      const double residual_diff = std::abs(residuals[i] - reference_residual);
      if (residual_diff > max_residual_diff) {
        max_residual_diff = residual_diff;
        max_residual_index = i;
      }
      if (dresidual_dworld_x != nullptr) {
        const double dx_diff = std::abs(dresidual_dworld_x[i] - reference_dx);
        if (dx_diff > max_dx_diff) {
          max_dx_diff = dx_diff;
          max_dx_index = i;
        }
      }
      if (dresidual_dworld_y != nullptr) {
        const double dy_diff = std::abs(dresidual_dworld_y[i] - reference_dy);
        if (dy_diff > max_dy_diff) {
          max_dy_diff = dy_diff;
          max_dy_index = i;
        }
      }
    }

    LOG(INFO) << "occupied_space_cost_2d helper-vs-ceres diff: points="
              << points_.size() << ", max_residual_diff=" << max_residual_diff
              << " @" << max_residual_index << ", max_dx_diff="
              << max_dx_diff << " @" << max_dx_index << ", max_dy_diff="
              << max_dy_diff << " @" << max_dy_index;
  }

  const OpenClOccupiedSpaceCost2DApi& api_;
  AidOpenClOccupiedSpaceCost2DHandle* const handle_;
  const std::vector<Eigen::Vector2f> points_;
  const std::vector<float> grid_values_;
  const int num_x_cells_;
  const int num_y_cells_;
  const double resolution_;
  const double max_x_;
  const double max_y_;
  const float max_correspondence_cost_;
  const double scaling_factor_;
};

}  // namespace

ceres::CostFunction* CreateOccupiedSpaceCostFunction2D(
    const double scaling_factor, const sensor::PointCloud& point_cloud,
    const Grid2D& grid) {
  if (EnvVarIsTruthy(kUseOpenClEnvVar) &&
      !EnvVarIsTruthy(kForceCpuEnvVar)) {
    if (ceres::CostFunction* const opencl_cost_function =
            OpenClOccupiedSpaceCostFunction2D::CreateIfAvailable(
                scaling_factor, point_cloud, grid)) {
      return opencl_cost_function;
    }
  }

  return new ceres::AutoDiffCostFunction<AutoDiffOccupiedSpaceCostFunction2D,
                                         ceres::DYNAMIC /* residuals */,
                                         3 /* pose variables */>(
      new AutoDiffOccupiedSpaceCostFunction2D(scaling_factor, point_cloud,
                                              grid),
      point_cloud.size());
}

}  // namespace scan_matching
}  // namespace mapping
}  // namespace cartographer
