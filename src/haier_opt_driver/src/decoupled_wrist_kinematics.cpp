#include "haier_opt_driver/decoupled_wrist_kinematics.hpp"

#include <Eigen/Dense>

#include <optional>
#include <cmath>
#include <stdexcept>

namespace haier_opt_driver {

// ============================================================================
// 机构几何常量
// ============================================================================
static constexpr double kL6     = 0.11629;
static constexpr double kL7     = 0.09105;
static constexpr double kA      = 0.010;
static constexpr double kDMotor = 0.008;

static constexpr double kDTip   = 0.014;

// ============================================================================
// 工具函数 (匿名命名空间)
// ============================================================================
namespace {

using Matrix2d = Eigen::Matrix2d;
using Matrix3d = Eigen::Matrix3d;
using Vector2d = Eigen::Vector2d;
using Vector3d = Eigen::Vector3d;

const Vector3d kPm6{0.01952, -kDMotor, 0.11295};
const Vector3d kPm7{0.01952,  kDMotor, 0.08745};
const Vector3d kTip6{kDTip, -kDTip, -0.003};
const Vector3d kTip7{kDTip,  kDTip, -0.003};

double deg2rad(double d) { return d * M_PI / 180.0; }
double rad2deg(double r) { return r * 180.0 / M_PI; }

Matrix3d rotationMatrix(double pitch_rad, double roll_rad)
{
    double cp = std::cos(pitch_rad), sp = std::sin(pitch_rad);
    double cr = std::cos(roll_rad),  sr = std::sin(roll_rad);
    Matrix3d rotation;
    rotation << cp,  sp * sr,  sp * cr,
                0.0, cr,       -sr,
                -sp, cp * sr,  cp * cr;
    return rotation;
}

double evalConstraint(const Vector3d& p_tip,
                      const Vector3d& p_motor,
                      double L,
                      double theta)
{
    Vector3d delta = p_tip - p_motor;
    double dx = delta.x();
    double Y  = delta.y();
    double Z  = delta.z();
    double M  = -2.0 * kA * Y;
    double N  = -2.0 * kA * Z;
    double K  = (L * L - dx * dx) - kA * kA - Y * Y - Z * Z;
    return M * std::cos(theta) + N * std::sin(theta) - K;
}

double dConstraintDTheta(const Vector3d& p_tip,
                         const Vector3d& p_motor,
                         double theta)
{
    Vector3d delta = p_tip - p_motor;
    double Y = delta.y();
    double Z = delta.z();
    double M = -2.0 * kA * Y;
    double N = -2.0 * kA * Z;
    return -M * std::sin(theta) + N * std::cos(theta);
}

}  // namespace

// ============================================================================
// 构造
// ============================================================================
DecoupledWristKinematics::DecoupledWristKinematics()
{
    auto [th6_0, th7_0] = rawIkBackend(0.0, 0.0, std::nullopt, std::nullopt);
    theta6_zero_ = th6_0;
    theta7_zero_ = th7_0;
}

// ============================================================================
// IK
// ============================================================================
std::pair<double, double>
DecoupledWristKinematics::inverseKinematics(double pitch_deg, double roll_deg,
                                              bool update_memory)
{
    double p_math = pitch_deg * sign_pitch;
    double r_math = roll_deg  * sign_roll;

    std::optional<double> p_th6 =
        update_memory ? std::optional<double>(theta6_last_) : std::nullopt;
    std::optional<double> p_th7 =
        update_memory ? std::optional<double>(theta7_last_) : std::nullopt;

    auto [th6_abs, th7_abs] = rawIkBackend(p_math, r_math, p_th6, p_th7);

    if (update_memory) {
        theta6_last_ = th6_abs;
        theta7_last_ = th7_abs;
    }

    double th6_cmd_math = th6_abs - theta6_zero_;
    double th7_cmd_math = th7_abs - theta7_zero_;

    double th6_physical = th6_cmd_math * sign_m6;
    double th7_physical = th7_cmd_math * sign_m7;

    return {th6_physical, th7_physical};
}

// ============================================================================
// FK (Newton 多变量迭代)
// ============================================================================
std::pair<double, double>
DecoupledWristKinematics::forwardKinematics(double th6_physical_rad,
                                              double th7_physical_rad,
                                              double guess_pitch_deg,
                                              double guess_roll_deg) const
{
    double th6_cmd_math = th6_physical_rad * sign_m6;
    double th7_cmd_math = th7_physical_rad * sign_m7;

    double th6_abs = th6_cmd_math + theta6_zero_;
    double th7_abs = th7_cmd_math + theta7_zero_;

    double p_math = guess_pitch_deg * sign_pitch;
    double r_math = guess_roll_deg  * sign_roll;

    constexpr int    kMaxIters = 20;
    constexpr double kTol      = 1e-7;
    constexpr double kEps      = 1e-6;

    for (int iter = 0; iter < kMaxIters; ++iter) {
        double p_rad = deg2rad(p_math);
        double r_rad = deg2rad(r_math);

        Matrix3d R = rotationMatrix(p_rad, r_rad);
        Vector3d P6 = R * kTip6;
        Vector3d P7 = R * kTip7;

        double f6 = evalConstraint(P6, kPm6, kL6, th6_abs);
        double f7 = evalConstraint(P7, kPm7, kL7, th7_abs);

        if (Vector2d(f6, f7).norm() < kTol) break;

        // 数值差分求 B
        Matrix3d R_dp = rotationMatrix(p_rad + kEps, r_rad);
        Vector3d P6_dp = R_dp * kTip6;
        Vector3d P7_dp = R_dp * kTip7;
        double f6_dp = evalConstraint(P6_dp, kPm6, kL6, th6_abs);
        double f7_dp = evalConstraint(P7_dp, kPm7, kL7, th7_abs);

        Matrix3d R_dr = rotationMatrix(p_rad, r_rad + kEps);
        Vector3d P6_dr = R_dr * kTip6;
        Vector3d P7_dr = R_dr * kTip7;
        double f6_dr = evalConstraint(P6_dr, kPm6, kL6, th6_abs);
        double f7_dr = evalConstraint(P7_dr, kPm7, kL7, th7_abs);

        Matrix2d B;
        B << (f6_dp - f6) / kEps, (f6_dr - f6) / kEps,
             (f7_dp - f7) / kEps, (f7_dr - f7) / kEps;

        double det = B.determinant();
        if (std::abs(det) < 1e-12) {
            throw std::runtime_error("FK singularity: Jacobian B is not invertible");
        }
        Vector2d delta = B.inverse() * Vector2d(-f6, -f7);
        double dp = delta.x();
        double dr = delta.y();

        p_math += rad2deg(dp);
        r_math += rad2deg(dr);
    }

    double p_rad = deg2rad(p_math);
    double r_rad = deg2rad(r_math);
    Matrix3d R = rotationMatrix(p_rad, r_rad);
    Vector3d P6 = R * kTip6;
    Vector3d P7 = R * kTip7;
    double f6 = evalConstraint(P6, kPm6, kL6, th6_abs);
    double f7 = evalConstraint(P7, kPm7, kL7, th7_abs);
    if (enable_fk_residual_check && Vector2d(f6, f7).norm() >= kTol) {
        throw std::runtime_error("FK did not converge within max iterations");
    }

    return {p_math * sign_pitch, r_math * sign_roll};
}

// ============================================================================
// 全解耦雅可比
// ============================================================================
std::array<std::array<double, 2>, 2>
DecoupledWristKinematics::fullDecoupledJacobian(double pitch_deg,
                                                  double roll_deg) const
{
    double p_math = pitch_deg * sign_pitch;
    double r_math = roll_deg  * sign_roll;

    auto [th6_abs, th7_abs] = rawIkBackend(p_math, r_math,
                                            theta6_last_, theta7_last_);

    double p_rad = deg2rad(p_math);
    double r_rad = deg2rad(r_math);
    Matrix3d R = rotationMatrix(p_rad, r_rad);
    Vector3d P6 = R * kTip6;
    Vector3d P7 = R * kTip7;

    double df1_dth6 = dConstraintDTheta(P6, kPm6, th6_abs);
    double df2_dth7 = dConstraintDTheta(P7, kPm7, th7_abs);

    constexpr double kEps = 1e-6;

    auto evalBoth = [&](double pp, double rr) {
        Matrix3d Rt = rotationMatrix(pp, rr);
        Vector3d Pt6 = Rt * kTip6;
        Vector3d Pt7 = Rt * kTip7;
        return std::make_pair(
            evalConstraint(Pt6, kPm6, kL6, th6_abs),
            evalConstraint(Pt7, kPm7, kL7, th7_abs));
    };

    auto [f6_0, f7_0]  = evalBoth(p_rad, r_rad);
    auto [f6_dp, f7_dp] = evalBoth(p_rad + kEps, r_rad);
    auto [f6_dr, f7_dr] = evalBoth(p_rad, r_rad + kEps);

    Matrix2d B;
    B << (f6_dp - f6_0) / kEps, (f6_dr - f6_0) / kEps,
         (f7_dp - f7_0) / kEps, (f7_dr - f7_0) / kEps;

    if (std::abs(df1_dth6) < 1e-12 || std::abs(df2_dth7) < 1e-12) {
        throw std::runtime_error("Jacobian singularity: matrix A is not invertible");
    }

    Matrix2d A_inv = Matrix2d::Zero();
    A_inv(0, 0) = 1.0 / df1_dth6;
    A_inv(1, 1) = 1.0 / df2_dth7;

    Matrix2d sign_matrix = Matrix2d::Zero();
    sign_matrix(0, 0) = sign_m6 * sign_pitch;
    sign_matrix(0, 1) = sign_m6 * sign_roll;
    sign_matrix(1, 0) = sign_m7 * sign_pitch;
    sign_matrix(1, 1) = sign_m7 * sign_roll;

    Matrix2d J = -(A_inv * B).cwiseProduct(sign_matrix);
    return {{{J(0, 0), J(0, 1)}, {J(1, 0), J(1, 1)}}};
}

// ============================================================================
// 单闭环几何解析器
// ============================================================================
namespace {

double solveSingleLoop(const Vector3d& p_tip,
                       const Vector3d& p_motor,
                       double L,
                       std::optional<double> prev_theta)
{
    Vector3d tip_offset = p_tip - p_motor;
    double dx = tip_offset.x();
    double L_eff_sq = L * L - dx * dx;
    if (L_eff_sq < 0.0) {
        throw std::runtime_error("IK no solution: link length insufficient");
    }
    double L_eff = std::sqrt(L_eff_sq);

    double Y = tip_offset.y();
    double Z = tip_offset.z();

    double M = -2.0 * kA * Y;
    double N = -2.0 * kA * Z;
    double K = L_eff*L_eff - kA*kA - Y*Y - Z*Z;

    double D = M*M + N*N - K*K;
    if (D < 0.0) {
        throw std::runtime_error("IK singularity: circle/sphere no intersection");
    }
    double sqrtD = std::sqrt(D);

    double base  = std::atan2(N, M);
    double angle_delta = std::atan2(sqrtD, K);

    double t1 = base - angle_delta;
    double t2 = base + angle_delta;

    if (!prev_theta.has_value()) {
        return t1;
    }

    double d1 = std::abs(t1 - *prev_theta);
    double d2 = std::abs(t2 - *prev_theta);
    return (d1 <= d2) ? t1 : t2;
}

}  // namespace

// ============================================================================
// 纯数学域逆解内核
// ============================================================================
std::pair<double, double>
DecoupledWristKinematics::rawIkBackend(double pitch_deg_math,
                                         double roll_deg_math,
                                         std::optional<double> prev_th6,
                                         std::optional<double> prev_th7) const
{
    double p = deg2rad(pitch_deg_math);
    double r = deg2rad(roll_deg_math);
    Matrix3d Rot = rotationMatrix(p, r);

    Vector3d P6_tip = Rot * kTip6;
    Vector3d P7_tip = Rot * kTip7;

    double th6_abs = solveSingleLoop(P6_tip, kPm6, kL6, prev_th6);
    double th7_abs = solveSingleLoop(P7_tip, kPm7, kL7, prev_th7);
    return {th6_abs, th7_abs};
}

}  // namespace haier_opt_driver
