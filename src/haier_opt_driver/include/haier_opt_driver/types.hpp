#pragma once

#include <cstdint>
#include <string>
#include <vector>
#include <array>

namespace haier_opt_driver {

// ============================================================================
// DriveMode — 对应 Python opt_emi_fisheye_driver.DriveMode
// ============================================================================
enum class DriveMode : uint8_t {
    kIdle         = 0,  // 已完全停止，可安全初始化
    kInitializing = 1,  // 正在连接硬件/初始化线程
    kServoJ       = 2,  // 实时下发模式 (活跃状态)
    kSwitching    = 3,  // 正在模式切换 (ServoJ <-> Jog)
    kStopping     = 4,  // 正在释放资源，禁止新连接
};

inline const char* drive_mode_name(DriveMode m) {
    switch (m) {
        case DriveMode::kIdle:         return "kIdle";
        case DriveMode::kInitializing: return "kInitializing";
        case DriveMode::kServoJ:       return "kServoJ";
        case DriveMode::kSwitching:    return "kSwitching";
        case DriveMode::kStopping:     return "kStopping";
        default:                       return "Unknown";
    }
}

// ============================================================================
// ArmStatus — 对应 Python fish_driver_node.ArmStatus
// ============================================================================
enum class ArmStatus : uint8_t {
    IDLE         = 0,
    INITIALIZING = 1,
    READY        = 2,
    RESETTING    = 3,
    STOPPING     = 4,
};

inline const char* arm_status_value(ArmStatus s) {
    switch (s) {
        case ArmStatus::IDLE:         return "idle";
        case ArmStatus::INITIALIZING: return "initializing";
        case ArmStatus::READY:        return "ready";
        case ArmStatus::RESETTING:    return "resetting";
        case ArmStatus::STOPPING:     return "stopping";
        default:                      return "unknown";
    }
}

// ============================================================================
// RobotInfo — 对应 Python OptArmDriver.get_robot_info() 返回值
// ============================================================================
struct RobotInfo {
    int error_code = 0;
    int robot_state = 0;
    std::vector<double> joint_angles_deg;
};

// ============================================================================
// Arm joint limits (degrees) — 对应 Python __init_arm_limits
// ============================================================================
constexpr std::array<double, 7> kArmMaxDeg = {
    194.92, 104.96, 49.96, 89.95, 84.96, 20.0, 20.0
};
constexpr std::array<double, 7> kArmMinDeg = {
    -64.97, 0.0, -49.96, 0.0, -84.96, -20.0, -20.0
};

constexpr int kArmJointCount = 7;
constexpr int kFullStateCount = 8;  // 7 joints + 1 gripper（仅本地完整状态，不进 shm）
constexpr int kShmDataCount = kFullStateCount;  // 兼容旧代码引用

// ============================================================================
// EMI parameters (默认值，实际运行时由配置文件覆盖)
// ============================================================================
constexpr uint32_t kEmiCtrlWord = 2048;
constexpr uint8_t  kEmiScenes = 1;       // 非实时在线
constexpr float    kEmiPeriod = 0.04f;   // 25Hz
constexpr int16_t  kEmiRepeat = 0;
constexpr uint8_t  kEmiCheckRecvTimeout = 0;

}  // namespace haier_opt_driver
