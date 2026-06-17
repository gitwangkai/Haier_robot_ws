#pragma once

/// @file pallas_sdk_bridge.hpp
/// @brief 桥接层：将第三方 PallasSDK（全局命名空间）映射到 PallasSDK 命名空间，
///        并提供 EMIData 包装类型以适配驱动层代码。

// ── 引入第三方 SDK 头文件 ──
#include "Controller.h"
#include "Robot.h"
#include "RobotTypes.h"
#include "RobotProtocol.h"
#include "ErrorCode.h"
#include "PallasException.h"

#include <vector>
#include <memory>
#include <cstdint>
#include <functional>

namespace PallasSDK {

// ============================================================================
// 类型别名 — 将全局命名空间的 SDK 类型引入 PallasSDK 命名空间
// ============================================================================
using Controller   = ::Controller;
using Robot        = ::Robot;
using Tool         = ::Tool;
using UserFrame    = ::UserFrame;
using Profile      = ::Profile;
using ComPort      = ::ComPort;
using EMIFeedbackCallback = ::EMIFeedbackCallback;

// ============================================================================
// EMIData — 包装 ::EMIFeedbackData，提供 std::vector 风格接口
//
// 驱动层期望:
//   data.robot_joint_pos.size()  →  关节数
//   data.robot_joint_pos[i]      →  第 i 关节角度 (deg)
//   data.error_code              →  错误码
//   data.robot_state             →  机器人状态位
// ============================================================================
struct EMIData {
    std::vector<double> robot_joint_pos;
    int32_t  error_code  = 0;
    uint32_t robot_state = 0;

    EMIData() = default;

    /// 从原生 EMIFeedbackData 构造（自动转换 C 数组 → vector）
    explicit EMIData(const ::EMIFeedbackData& fb)
        : error_code(fb.error_code)
        , robot_state(fb.robot_state)
    {
        // EMIFeedbackData::robot_joint_pos 为 double[12]，取前 7 个关节
        robot_joint_pos.assign(fb.robot_joint_pos,
                               fb.robot_joint_pos + 7);
    }
};

// ============================================================================
// 工厂函数 — 创建 Controller 实例
// ============================================================================
inline std::unique_ptr<Controller> create_controller(bool auto_init = true) {
    return std::make_unique<Controller>(auto_init);
}

// ============================================================================
// 辅助: 将原生 EMIFeedbackCallback 包装为驱动层回调
//
// 用法:
//   robot->set_emi_feedback_callback(
//       PallasSDK::wrapEmiCallback([this](const PallasSDK::EMIData& d) {
//           this->emiCallback(d);
//       }));
// ============================================================================
template <typename UserCallback>
inline ::EMIFeedbackCallback wrapEmiCallback(UserCallback&& cb) {
    return [cb = std::forward<UserCallback>(cb)](const ::EMIFeedbackData& raw) {
        cb(EMIData(raw));
    };
}

}  // namespace PallasSDK
