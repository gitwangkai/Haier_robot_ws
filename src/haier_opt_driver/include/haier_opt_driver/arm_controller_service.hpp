#pragma once

/// @file arm_controller_service.hpp

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "haier_opt_driver/types.hpp"

namespace haier_opt_driver {

/// 单臂串口/夹爪配置（可选，空则跳过对应设置）
struct ArmSideConfig {
    std::string com_port;                       // 夹爪串口名（空=不配置）
    std::vector<uint16_t> hand_open_pose;
    std::vector<uint8_t>  hand_open_speed;
    std::vector<uint16_t> hand_close_pose;
    std::vector<uint8_t>  hand_close_speed;
};

/// 控制器全局配置（单控制器 + 双机器人；控制器物理编号：左=robot2、右=robot1 固定）
struct ArmControllerConfig {
    std::string controller_ip;
    int         controller_port = 2094;
    double      rt_freq        = 100.0;
    uint32_t    emi_ctrl_word  = kEmiCtrlWord;
    uint8_t     emi_scenes     = kEmiScenes;
    float       emi_period     = kEmiPeriod;
    double      lookahead_time = 0.04;
    double      gain           = 900.0;
    /// 目标来源：
    ///   true  = 库内 EMI 线程直读共享内存 /arm_joint_target（遥操链路，
    ///           无需外部写入，也不额外开线程）；
    ///   false = 外部调用 setJointTarget/setJointTargetWithWristFK 写入
    ///           本地缓存（轨迹链路，如 haier_real_robot_bridge）。
    bool        use_shared_memory = false;
    /// 夹爪串口（左右手共用一条 485 线）；空则回退到 left/right.com_port
    std::string hand_com_port;
    ArmSideConfig left;
    ArmSideConfig right;
};

class ArmControllerService {
public:
    using Logger = std::function<void(int, const std::string&)>;

    explicit ArmControllerService(const ArmControllerConfig& cfg, Logger logger);
    ~ArmControllerService();

    ArmControllerService(const ArmControllerService&) = delete;
    ArmControllerService& operator=(const ArmControllerService&) = delete;

    // ========================================================================
    //  连接（独占；任何失败只报错，不退出进程）
    // ========================================================================
    /// @return (ok, msg)；失败分类：
    ///   ERR_BUSY_CONTROLLER — 控制器已被其他上位机占用（login/attach 失败）
    ///   ERR_NET             — 网络不通（内部按 timeout 重试）
    std::pair<bool, std::string> connect(double timeout_s = 8.0);
    void disconnect();
    bool isConnected() const;

    // ========================================================================
    //  按臂上电/下电（robot_id = 控制器物理编号：1=右臂、2=左臂；必须先 connect 成功）
    // ========================================================================
    /// 上电 + EMI 启动 + 等首帧反馈。**成功后本臂保持不打包**（防止 EMI 用旧
    /// 目标源数据下发跳变），调用方必须在外部目标源同步（如 servo sync_joint）
    /// 后调用 finishTargetSync 恢复打包。
    std::pair<bool, std::string> powerOn(uint8_t robot_id, double timeout_s = 8.0);
    std::pair<bool, std::string> powerOff(uint8_t robot_id);
    bool isArmReady(uint8_t robot_id) const;

    /// 关节复位（Jog 回限位）：期间该臂不打包。
    /// **复位完成后本臂保持不打包**，调用方必须在外部目标源（如伺服 sync_joint）
    /// 更新完成后调用 finishTargetSync 恢复。
    /// @return (ok, 复位后当前关节弧度)；失败时为空
    std::pair<bool, std::vector<double>> startJointMove(uint8_t robot_id);

    /// 上电/复位收尾：用实际关节角重同步目标缓存并恢复打包（配对
    /// powerOn / startJointMove 调用）。目的：外部目标源已更新为实际关节，
    /// 避免旧数据（如旧 shm 目标）下发跳变。
    /// @return ok=false（无效 robot_id/目标长度错误）时保持不打包
    std::pair<bool, std::string> finishTargetSync(uint8_t robot_id,
                                                  const std::vector<double>& joints_rad);

    // ========================================================================
    //  目标下发（本地缓存，由库内统一 EMI 线程消费）
    // ========================================================================
    /// 物理关节弧度 7 个 [j0..j6]
    /// 注意：config.use_shared_memory=true 时该调用被忽略（目标唯一来源是
    /// 共享内存 /arm_joint_target，两种来源严格互斥）。
    void setJointTarget(uint8_t robot_id, const std::vector<double>& joints_rad);
    /// 前5关节 + 末端 pitch/roll (rad)，库内做腕部解耦 IK
    void setJointTargetWithWristFK(uint8_t robot_id,
                                   const std::vector<double>& joints_pitch_roll);

    // ========================================================================
    //  状态查询
    // ========================================================================
    std::vector<double> getJointState(uint8_t robot_id) const;   // rad
    /// 腕部关节 6/7 经 FK 解算：返回 [j0..j4(rad), pitch_rad, roll_rad, gripper]
    /// （8 元素，供 MoveIt 等下游）；异常/未就绪时为空
    std::vector<double> getJointStateWithWristFK(uint8_t robot_id) const;
    std::vector<double> getLastCommandDeg(uint8_t robot_id) const;
    RobotInfo getRobotInfo(uint8_t robot_id) const;
    DriveMode getArmMode(uint8_t robot_id) const;

    // ========================================================================
    //  夹爪
    // ========================================================================
    void setGripper(uint8_t robot_id, bool open);
    void processGripperCommands();               // 调用方定时驱动（双臂）
    /// 手指状态查询（调用方定时驱动）。硬件操作（上电/下电/复位/断开）进行中
    /// 自动跳过；query_left/query_right 供调用方按臂抑制（如该臂正在执行阻塞操作）。
    void queryFingerStatus(bool query_left = true, bool query_right = true);
    bool getGripperStatus(uint8_t robot_id) const;
    bool getLastGripperCmd(uint8_t robot_id) const;
    std::vector<double> getHandCurrentPose(uint8_t robot_id) const;

    // ========================================================================
    //  整体停止：停 EMI 线程 + 双臂下电 + 断开连接
    // ========================================================================
    void stopAll();

private:
    class Impl;                       // 实现细节全部隐藏在 .cpp
    std::unique_ptr<Impl> impl_;
};

}  // namespace haier_opt_driver
