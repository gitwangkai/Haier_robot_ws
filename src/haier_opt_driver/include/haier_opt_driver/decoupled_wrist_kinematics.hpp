#pragma once

/// @file decoupled_wrist_kinematics.hpp
/// @brief 腕部解耦机构运动学 — 姿态角 (Pitch/Roll) ↔ 电机弧度 (J6/J7)

#include <array>
#include <optional>
#include <utility>

namespace haier_opt_driver {

class DecoupledWristKinematics {
public:
    // ── 软硬件方向对齐（可在构造后按需修改） ──
    double sign_pitch =  1.0;
    double sign_roll  = -1.0;
    double sign_m6    =  1.0;
    double sign_m7    = -1.0;
    bool enable_fk_residual_check = true;

    DecoupledWristKinematics();

    // ========================================================================
    //  IK：末端姿态角 (°) → 电机物理弧度
    // ========================================================================
    /// @return (theta6_rad, theta7_rad)
    std::pair<double, double> inverseKinematics(double pitch_deg,
                                                 double roll_deg,
                                                 bool update_memory = true);

    // ========================================================================
    //  FK：电机物理弧度 → 末端姿态角 (°)
    // ========================================================================
    /// @return (pitch_deg, roll_deg)
    std::pair<double, double> forwardKinematics(double th6_rad,
                                                 double th7_rad,
                                                 double guess_pitch_deg = 0.0,
                                                 double guess_roll_deg  = 0.0) const;

    // ========================================================================
    //  全解耦雅可比 (2×2)
    // ========================================================================
    /// @return {{J00, J01}, {J10, J11}}
    std::array<std::array<double, 2>, 2> fullDecoupledJacobian(double pitch_deg,
                                                                double roll_deg) const;

private:
    double theta6_last_ = 0.0;
    double theta7_last_ = 0.0;
    double theta6_zero_ = 0.0;
    double theta7_zero_ = 0.0;

    std::pair<double, double> rawIkBackend(double pitch_deg_math,
                                            double roll_deg_math,
                                            std::optional<double> prev_th6,
                                            std::optional<double> prev_th7) const;
};

}  // namespace haier_opt_driver
