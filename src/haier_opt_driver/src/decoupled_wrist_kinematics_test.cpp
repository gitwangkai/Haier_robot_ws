#include "haier_opt_driver/decoupled_wrist_kinematics.hpp"

#include <cmath>
#include <exception>
#include <iomanip>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

namespace {

constexpr double kRadToDeg = 180.0 / M_PI;

struct PoseCase {
  double pitch_deg;
  double roll_deg;
  std::string label;
};

double absMax(double a, double b)
{
  return std::max(std::abs(a), std::abs(b));
}

}  // namespace

int main()
{
  using haier_opt_driver::DecoupledWristKinematics;

  try {
    DecoupledWristKinematics engine;
    std::cout << std::fixed << std::setprecision(6);

    const std::vector<PoseCase> sample_cases{
      {10.0, 0.0, "pure pitch +10"},
      {-10.0, 0.0, "pure pitch -10"},
      {0.0, 5.0, "pure roll +5"},
      {0.0, -5.0, "pure roll -5"},
      {12.0, 5.0, "combined +12/+5"},
    };

    std::cout << "=== Sample IK/FK validation ===\n";
    for (const auto& pose : sample_cases) {
      auto [th6_rad, th7_rad] = engine.inverseKinematics(pose.pitch_deg, pose.roll_deg);
      auto [fk_pitch_deg, fk_roll_deg] =
        engine.forwardKinematics(th6_rad, th7_rad, pose.pitch_deg, pose.roll_deg);

      std::cout << pose.label
                << " | target=(" << pose.pitch_deg << ", " << pose.roll_deg << ") deg"
                << " | motor=(" << th6_rad * kRadToDeg << ", " << th7_rad * kRadToDeg << ") deg"
                << " | fk=(" << fk_pitch_deg << ", " << fk_roll_deg << ") deg"
                << " | err=(" << fk_pitch_deg - pose.pitch_deg
                << ", " << fk_roll_deg - pose.roll_deg << ") deg\n";
    }

    std::cout << "\n=== Round-trip sweep validation ===\n";
    constexpr double kPitchMin = -12.0;
    constexpr double kPitchMax = 12.0;
    constexpr double kRollMin = -6.0;
    constexpr double kRollMax = 6.0;
    constexpr double kStep = 2.0;
    constexpr double kToleranceDeg = 1e-4;

    int total_cases = 0;
    double worst_pitch_err = 0.0;
    double worst_roll_err = 0.0;
    std::pair<double, double> worst_pose{0.0, 0.0};

    for (double pitch_deg = kPitchMin; pitch_deg <= kPitchMax + 1e-9; pitch_deg += kStep) {
      for (double roll_deg = kRollMin; roll_deg <= kRollMax + 1e-9; roll_deg += kStep) {
        auto [th6_rad, th7_rad] = engine.inverseKinematics(pitch_deg, roll_deg);
        auto [fk_pitch_deg, fk_roll_deg] =
          engine.forwardKinematics(th6_rad, th7_rad, pitch_deg, roll_deg);

        const double pitch_err = std::abs(fk_pitch_deg - pitch_deg);
        const double roll_err = std::abs(fk_roll_deg - roll_deg);
        ++total_cases;

        if (absMax(pitch_err, roll_err) > absMax(worst_pitch_err, worst_roll_err)) {
          worst_pitch_err = pitch_err;
          worst_roll_err = roll_err;
          worst_pose = {pitch_deg, roll_deg};
        }

        if (pitch_err > kToleranceDeg || roll_err > kToleranceDeg) {
          std::cerr << "Round-trip validation failed at target=("
                    << pitch_deg << ", " << roll_deg << ") deg"
                    << ", fk=(" << fk_pitch_deg << ", " << fk_roll_deg << ") deg"
                    << ", abs_err=(" << pitch_err << ", " << roll_err << ") deg\n";
          return 1;
        }
      }
    }

    std::cout << "Validated " << total_cases << " poses"
              << " | tolerance=" << kToleranceDeg << " deg"
              << " | worst_pose=(" << worst_pose.first << ", " << worst_pose.second << ") deg"
              << " | worst_abs_err=(" << worst_pitch_err << ", " << worst_roll_err << ") deg\n";

    std::cout << "\n=== Jacobian spot check ===\n";
    const double jac_pitch_deg = 12.0;
    const double jac_roll_deg = 5.0;
    const auto jacobian = engine.fullDecoupledJacobian(jac_pitch_deg, jac_roll_deg);
    std::cout << "J(" << jac_pitch_deg << ", " << jac_roll_deg << ") = ["
              << jacobian[0][0] << ", " << jacobian[0][1] << "; "
              << jacobian[1][0] << ", " << jacobian[1][1] << "]\n";

    std::cout << "\nAll decoupled wrist kinematics checks passed.\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "Test aborted: " << e.what() << '\n';
    return 1;
  }
}
