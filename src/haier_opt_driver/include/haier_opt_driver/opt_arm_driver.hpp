#pragma once

#include <string>
#include <vector>
#include <thread>
#include <mutex>
#include <atomic>
#include <cstdint>
#include <condition_variable>
#include <functional>
#include <memory>
#include <optional>

#include "haier_opt_driver/types.hpp"
#include "haier_opt_driver/hand_agreement.hpp"
#include "haier_opt_driver/joint_state_shm.hpp"
#include "haier_opt_driver/pallas_sdk_bridge.hpp"
#include "haier_opt_driver/decoupled_wrist_kinematics.hpp"

namespace haier_opt_driver {

/// @brief 单臂驱动核心 — 对应 Python opt_emi_fisheye_driver.OptArmDriver
///
/// 封装 PallasSDK 的 Controller/Robot，管理：
///   - 硬件连接 / 上电 / EMI 实时控制 / Jog 关节复位
///   - 夹爪串口通信
///   - 共享内存关节目标读取 (RCU)
///   - DriveMode 状态机与线程安全
class OptArmDriver {
public:
    /// @param network_ip  控制器 IP（可选）
    /// @param rt_freq     实时下发频率 (Hz)
    /// @param side        "left" / "right"
    /// @param logger      日志回调: (level, msg)
    using Logger = std::function<void(int, const std::string&)>;
    OptArmDriver(const std::string& network_ip = "",
                 double rt_freq = 100.0,
                 const std::string& side = "right",
                 Logger logger = nullptr);

    ~OptArmDriver();

    // ── 禁止拷贝 ──
    OptArmDriver(const OptArmDriver&) = delete;
    OptArmDriver& operator=(const OptArmDriver&) = delete;

    // ========================================================================
    //  生命周期
    // ========================================================================

    /// 初始化上电并等待首帧反馈
    /// @return (ok, msg)
    std::pair<bool, std::string> initializePowerAndWait(double timeout = 8.0);

    /// 关节复位 (Jog 回限位)
    /// @return (ok, current_joint_angles_rad) — angle 失败时为空
    std::pair<bool, std::vector<double>> startJointMove();

    /// 停止并释放所有资源
    void stop();

    // ========================================================================
    //  状态查询
    // ========================================================================

    DriveMode getMode() const;
    RobotInfo getRobotInfo() const;
    std::vector<double> getCurrentJoint() const;    // 返回弧度
    std::vector<double> getFullState() const;        // [j0..j6, gripper]

    // ========================================================================
    //  控制接口
    // ========================================================================

    /// 设置目标角度 (弧度) — 暂存，由 send loop 下发
    void setTargetAngles(const std::vector<double>& angles);

    /// 设置目标角度并对手腕 (关节 6/7) 做 IK 解耦
    /// @param angles  [j0..j4(rad), pitch_rad, roll_rad]  — 前5关节 + 末端姿态(弧度)
    void setTargetAnglesWithWristIK(const std::vector<double>& angles);

    /// 获取完整状态并对腕部关节 6/7 做 FK 解算
    /// @return [j0..j4(rad), pitch_rad, roll_rad, gripper]  — 8 元素；异常时返回空
    std::vector<double> getFullStateWithWristFK() const;

    /// 设置夹爪状态 (true=打开, false=关闭)
    void setGripperStatus(bool status);

    /// 初始化成功标志 + 同步初始角度
    void setInitSuccess(bool success, const std::vector<double>& angles = {});

    /// 目标来源开关：true=共享内存，false=本地 setTargetAngles
    void setUseSharedMemoryTargets(bool use_shared_memory);

    /// 获取最近一次下发的关节指令（度），供外部高频发布
    /// @return 7 元素关节度数组；若尚无指令则返回空 vector
    std::vector<double> getLastCommandDeg() const;

    /// 获取最后一次下发的夹爪指令 (true=开, false=关)
    bool getLastGripperCmd() const { return last_gripper_cmd_.load(); }

    /// 获取夹爪目标手指位置 (0-65535)，根据当前夹爪状态返回开/闭嘴姿
    std::vector<double> getHandTargetPose() const;

    /// 获取当前夹爪状态 (true=开, false=关)
    bool getGripperStatus() const { return gripper_status_.load(); }

    /// 处理一次待发送的夹爪指令（由外部线程周期性调用，如 FishDriverNode::gripperLoop）
    void processGripperCommand();

    /// 查询当前手指实时位置（通过串口发送查询帧并解析返回）
    void queryFingerStatus();

    /// 获取手指实时当前位置 (0-65535)，6 元素；未就绪返回全 0
    std::vector<double> getHandCurrentPose() const;

    /// 手指状态是否就绪（查询成功过至少一次）
    bool isFingerStatusReady() const { return finger_status_ready_.load(); }

    // ========================================================================
    //  参数配置（在 initializePowerAndWait 前调用）
    // ========================================================================

    void setComPort(const std::string& port) { com_port_ = port; }
    void setLookaheadTime(double t) { lookahead_time_ = t; }
    void setGain(double g) { gain_ = g; }

    /// EMI 参数（在 initializePowerAndWait 前调用）
    void setEmiCtrlWord(uint32_t v) { emi_ctrl_word_ = v; }
    void setEmiScenes(uint8_t v)    { emi_scenes_ = v; }
    void setEmiPeriod(float v)      { emi_period_ = v; }

    /// 夹爪开/闭参数（在 initializePowerAndWait 前调用）
    void setHandOpenParams(const std::vector<uint16_t>& pose,
                           const std::vector<uint8_t>& speed) {
        hand_.setOpenParams(pose, speed);
    }
    void setHandCloseParams(const std::vector<uint16_t>& pose,
                            const std::vector<uint8_t>& speed) {
        hand_.setCloseParams(pose, speed);
    }

private:
    // ── 日志 ──
    Logger logger_ = nullptr;
    void log(int level, const std::string& msg) const;

    // ── 硬件参数 ──
    std::string network_ip_{};
    double rt_freq_ = 100.0;
    std::string side_{"right"};
    double loop_period_ = 0.01;   // 1/100
    std::string com_port_{};
    double lookahead_time_ = 0.03;
    double gain_ = 500.0;

    // ── EMI 参数 ──
    uint32_t emi_ctrl_word_ = kEmiCtrlWord;
    uint8_t  emi_scenes_    = kEmiScenes;
    float    emi_period_    = kEmiPeriod;

    // ── PallasSDK 对象 ──
    std::unique_ptr<PallasSDK::Controller> ctrl_;
    PallasSDK::Robot* robot_ = nullptr;  // owned by ctrl_

    // ── 夹爪协议 ──
    HandAgreement hand_;

    // ── 腕部解耦运动学 ──
    DecoupledWristKinematics wrist_ik_;


    alignas(64) std::array<double, 7> cmd_buf_{};
    mutable std::mutex cmd_buf_mutex_;

    // ── 共享内存 ──
    JointStateSharedMemory target_shm_;

    // ── 状态 ──
    mutable std::mutex status_mtx_;
    std::atomic<DriveMode> current_mode_;
    bool is_connected_ = false;

    // ── 关节数据 ──
    mutable std::mutex state_lock_;
    std::vector<double> current_angles_;   // 弧度
    int error_code_ = 0;
    int robot_state_ = 0;
    std::condition_variable state_cv_;
    bool state_received_ = false;

    std::mutex target_lock_;
    std::vector<double> target_angles_;
    bool init_success_ = false;
    bool use_shared_memory_targets_ = true;

    // ── 线程控制 ──
    std::atomic<bool> threads_running_{false};
    std::thread send_thread_;

    // ── 夹爪控制 ──
    std::mutex gripper_cmd_lock_;
    std::optional<bool> gripper_command_;
    std::atomic<bool> gripper_cmd_pending_{false};
    std::atomic<bool> gripper_status_{false};
    std::atomic<bool> last_gripper_cmd_{false};  // 最后一次下发的夹爪指令

    // ── 手指实时状态（通过 queryFingerStatus 更新）──
    mutable std::mutex finger_state_mutex_;
    std::vector<uint16_t> current_finger_positions_{0, 0, 0, 0, 0, 0};
    std::atomic<bool> finger_status_ready_{false};

    // ── 内部方法 ──
    void setMode(DriveMode new_mode);
    void forceToIdle();
    std::string getCurrentTimeStr() const;
    std::pair<bool, std::string> connectInternal(const std::string& ip);
    void startEmiMode(int speed_pct);
    void startBackgroundThreads();
    void sendLoop();
    void emiCallback(const PallasSDK::EMIData& data);
};

}  // namespace haier_opt_driver
