#include "haier_opt_driver/opt_arm_driver.hpp"
#include "haier_opt_driver/pallas_sdk_bridge.hpp"

#include <rclcpp/rclcpp.hpp>
#include <cmath>
#include <chrono>
#include <ctime>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <stdexcept>

namespace haier_opt_driver {

// ============================================================================
// 构造 / 析构
// ============================================================================
OptArmDriver::OptArmDriver(const std::string& network_ip, double rt_freq,
                           const std::string& side, Logger logger)
    : logger_(std::move(logger))
    , network_ip_(network_ip)
    , rt_freq_(rt_freq)
    , side_(side)
    , loop_period_(1.0 / std::max(1.0, rt_freq))
    , ctrl_(PallasSDK::create_controller())
    , target_shm_(side, false, "arm_joint_target")
{
    current_mode_.store(DriveMode::kIdle);
    log(2, "DriveMode: None -> " + std::string(drive_mode_name(DriveMode::kIdle)));
    target_shm_.open();
}

OptArmDriver::~OptArmDriver() {
    stop();
}

// ============================================================================
// 日志
// ============================================================================
void OptArmDriver::log(int level, const std::string& msg) const {
    if (logger_) {
        logger_(level, "[" + side_ + "] " + msg);
    }
}

// ============================================================================
// 模式管理
// ============================================================================
void OptArmDriver::setMode(DriveMode new_mode) {
    auto old = current_mode_.load();
    current_mode_.store(new_mode);
    log(2, "DriveMode: " + std::string(drive_mode_name(old))
         + " -> " + std::string(drive_mode_name(new_mode)));
}

DriveMode OptArmDriver::getMode() const {
    return current_mode_.load();
}

void OptArmDriver::forceToIdle() {
    stop();
}

// ============================================================================
// 时间字符串
// ============================================================================
std::string OptArmDriver::getCurrentTimeStr() const {
    auto now = std::chrono::system_clock::now();
    auto t = std::chrono::system_clock::to_time_t(now);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                  now.time_since_epoch()) % 1000;

    std::tm local_tm{};
    localtime_r(&t, &local_tm);

    std::ostringstream oss;
    oss << std::put_time(&local_tm, "%Y-%m-%d %H:%M:%S")
        << '.' << std::setw(3) << std::setfill('0') << ms.count();
    return oss.str();
}

// ============================================================================
// 连接内部
// ============================================================================
std::pair<bool, std::string> OptArmDriver::connectInternal(const std::string& ip) {
    try {
        log(2, "Connecting to " + ip + ":2094...");
        ctrl_->connect(ip, 2094);

        if (!com_port_.empty()) {
            try {
                ctrl_->com_open(com_port_, PallasSDK::ComPort::Com_485,
                                115200, 8, 1, 0, true);
            } catch (const std::exception& e) {
                log(3, std::string("Serial port open failed: ") + e.what() + ", continuing...");
            } catch (...) {
                log(3, "Serial port open failed (unknown exception), continuing...");
            }
        }

        ctrl_->set_time(getCurrentTimeStr());
        ctrl_->set_power_enable(true);
        robot_ = &ctrl_->add_robot(1);
        startEmiMode(10);

        // 注册 EMI 回调（通过 bridge 将原生 EMIFeedbackData 转换为 EMIData）
        robot_->set_emi_feedback_callback(
            PallasSDK::wrapEmiCallback([this](const PallasSDK::EMIData& data) {
                this->emiCallback(data);
            }));

        return {true, ""};
    } catch (const std::exception& e) {
        log(3, std::string("emi mode: ") + e.what());
        return {false, e.what()};
    }
}

// ============================================================================
// 启动 EMI 模式
// ============================================================================
void OptArmDriver::startEmiMode(int speed_pct) {
    if (!robot_) return;

    robot_->set_speed(static_cast<double>(speed_pct));
    robot_->set_profile(PallasSDK::Profile(50, 0, 50, 50, 0.1, 0.1, -1));
    robot_->set_frame_type(2);  // World
    robot_->set_tool(PallasSDK::Tool(0, 0, 0, 0, 0, 0));
    robot_->set_userframe(PallasSDK::UserFrame(0, 0, 0, 0, 0, 0));

    std::string emi_state = ctrl_->idn_read("1203.1");
    if (emi_state == "1") {
        robot_->emi_end();
    }
    robot_->set_jog_mode(0, false);
}

// ============================================================================
// 后台线程
// ============================================================================
void OptArmDriver::startBackgroundThreads() {
    if (threads_running_.exchange(true)) return;
    send_thread_ = std::thread(&OptArmDriver::sendLoop, this);
}

// ============================================================================
// EMI 回调 (来自硬件线程)
// ============================================================================
void OptArmDriver::emiCallback(const PallasSDK::EMIData& data) {
    if (data.robot_joint_pos.size() >= 7) {
        std::lock_guard<std::mutex> lock(state_lock_);
        current_angles_.clear();
        for (size_t i = 0; i < 7; ++i) {
            current_angles_.push_back(data.robot_joint_pos[i] * M_PI / 180.0);
        }
        robot_state_ = data.robot_state;
        error_code_ = data.error_code;
        state_received_ = true;
    }
    state_cv_.notify_one();
}

// ============================================================================
// 初始化上电
// ============================================================================
std::pair<bool, std::string> OptArmDriver::initializePowerAndWait(double timeout) {
    {
        std::lock_guard<std::mutex> lock(status_mtx_);
        if (current_mode_ != DriveMode::kIdle) {
            return {false, "Cannot initialize. Current status: "
                    + std::string(drive_mode_name(current_mode_))};
        }
    }
    setMode(DriveMode::kInitializing);

    try {
        // 1. 连接
        if (!network_ip_.empty()) {
            auto start = std::chrono::steady_clock::now();
            bool connected = false;
            while (rclcpp::ok()) {
                auto elapsed = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - start).count();
                if (elapsed > timeout) break;

                auto [ok, msg] = connectInternal(network_ip_);
                if (ok) {
                    connected = true;
                    break;
                }
                log(3, "connect retry failed: " + msg);
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
            }
            if (!connected) {
                forceToIdle();
                return {false, "connection_timeout"};
            }
        }

        // 2. 等待首帧反馈
        {
            std::unique_lock<std::mutex> lock(state_lock_);
            bool received = state_cv_.wait_for(lock,
                std::chrono::duration<double>(timeout),
                [this] { return state_received_; });
            if (!received) {
                forceToIdle();
                return {false, "no_feedback_from_robot"};
            }
        }

        startBackgroundThreads();
        robot_->emi_start(emi_ctrl_word_, emi_scenes_, emi_period_, kEmiRepeat, kEmiCheckRecvTimeout);

        {
            std::lock_guard<std::mutex> lock(status_mtx_);
            current_mode_ = DriveMode::kServoJ;
            is_connected_ = true;
        }
        log(2, "OptArmDriver: System Initialized.");
        return {true, "ok"};

    } catch (const std::exception& e) {
        forceToIdle();
        return {false, e.what()};
    }
}

// ============================================================================
// 关节复位 (Jog)
// ============================================================================
std::pair<bool, std::vector<double>> OptArmDriver::startJointMove() {
    {
        std::lock_guard<std::mutex> lock(status_mtx_);
        log(2, "start_joint_move: " + std::string(drive_mode_name(current_mode_)));
        if (current_mode_ != DriveMode::kServoJ) {
            return {false, {}};
        }
    }
    setMode(DriveMode::kSwitching);
    auto* robot = robot_;

    // 暂停发送循环
    {
        std::lock_guard<std::mutex> lock(target_lock_);
        init_success_ = false;
    }

    constexpr double kTimeoutLimit = 300.0;
    auto start_time = std::chrono::steady_clock::now();
    bool is_timeout = false;

    try {
        log(2, "OptArmDriver: Entering JointMove (Jog)...");
        // robot->emi_enable(false);
        std::string emi_state = ctrl_->idn_read("1203.1");
        if (emi_state == "1") {
            robot->emi_end();
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));
        ctrl_->set_power_enable(true);
        robot->set_speed(50);
        robot->set_frame_type(1);       // Joint
        robot->set_jog_mode(0, true);   // 连续模式

        for (int ii = 1; ii <= 7; ++ii) {
            if (is_timeout) break;

            auto limit = robot->get_limit(ii);
            if (limit.size() < 2) {
                log(3, "获取轴 " + std::to_string(ii) + " 限位失败，跳过");
                continue;
            }
            std::string jog_axis = "J" + std::to_string(ii);

            while (rclcpp::ok()) {
                auto elapsed = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - start_time).count();
                if (elapsed > kTimeoutLimit) {
                    log(3, "start_joint_move 全局超时 (" +
                        std::to_string(kTimeoutLimit) + "s)！轴 " +
                        std::to_string(ii) + " 未能完成移动。");
                    is_timeout = true;
                    break;
                }

                auto locj = robot->get_joint_pos();
                double curr_pos = locj.j[ii - 1];
                double pos_limit = limit[0];
                double neg_limit = limit[1];

                if (curr_pos < neg_limit + 2.0) {
                    log(2, "轴 " + std::to_string(ii) + " 超负限位(" +
                        std::to_string(curr_pos) + "), 正在正向移动");
                    robot->move_along(jog_axis, 50);
                    std::this_thread::sleep_for(std::chrono::seconds(1));
                    robot->move_stop_jog();
                } else if (curr_pos > pos_limit - 2.0) {
                    log(2, "轴 " + std::to_string(ii) + " 超正限位(" +
                        std::to_string(curr_pos) + "), 正在负向移动");
                    robot->move_along(jog_axis, -50);
                    std::this_thread::sleep_for(std::chrono::seconds(1));
                    robot->move_stop_jog();
                } else {
                    log(2, "轴 " + std::to_string(ii) + " 在限位内 (" +
                        std::to_string(curr_pos) + ")");
                    break;
                }
            }
        }

        // 恢复 EMI 模式
        robot->set_jog_mode(0, false);
        startEmiMode(10);

        auto current_pos = robot->get_joint_pos();
        std::vector<double> current_angle;
        if (current_pos.j.size() >= 7) {
            for (int i = 0; i < 7; ++i) {
                current_angle.push_back(current_pos.j[i] * M_PI / 180.0);
            }
            {
                std::lock_guard<std::mutex> lock(target_lock_);
                target_angles_ = current_angle;
            }
        }

        robot->emi_start(emi_ctrl_word_, emi_scenes_, emi_period_, kEmiRepeat, kEmiCheckRecvTimeout);
        setMode(DriveMode::kServoJ);

        log(2, std::string("OptArmDriver: JointMove ") +
            (is_timeout ? "超时结束" : "正常完成") + "已切回 ServoJ.");
        return {!is_timeout, current_angle};

    } catch (const std::exception& e) {
        log(3, std::string("start_joint_move 异常: ") + e.what());
        forceToIdle();
        return {false, {}};
    }
}

// ============================================================================
// 停止
// ============================================================================
void OptArmDriver::stop() {
    PallasSDK::Robot* robot_to_clean = nullptr;
    {
        if (current_mode_.load() == DriveMode::kIdle ||
            current_mode_.load() == DriveMode::kStopping) {
            return;
        }
        setMode(DriveMode::kStopping);
        std::lock_guard<std::mutex> lock(status_mtx_);
        robot_to_clean = robot_;
        robot_ = nullptr;
    }
    init_success_ = false;
    log(2, "OptArmDriver: Shutting down hardware...");
    threads_running_ = false;
    gripper_cmd_pending_ = false;  // 唤醒可能阻塞的 send loop

    if (send_thread_.joinable()) {
        send_thread_.join();
    }

    try {
        if (robot_to_clean) {
            robot_to_clean->emi_end();
        }
        ctrl_->set_power_enable(false);
        ctrl_->reset_robots();
        if (ctrl_->is_connected()) {
            log(2, "OptArmDriver: Disconnecting controller...");
            ctrl_->disconnect();
            log(2, "OptArmDriver: Disconnect successful.");
        }
    } catch (const std::exception& e) {
        log(3, std::string("Cleanup error: ") + e.what());
    }

    target_shm_.close();
    {
        std::lock_guard<std::mutex> lock(status_mtx_);
        current_mode_ = DriveMode::kIdle;
        is_connected_ = false;
    }
    log(2, "OptArmDriver: Fully Stopped.");
}

// ============================================================================
// 发送循环 — 使用 POSIX clock_nanosleep(TIMER_ABSTIME) 绝对时间模式
//             消除累积漂移，保证长期频率稳定
// ============================================================================
void OptArmDriver::sendLoop() {
    int gripper_counter = 0;
    constexpr int kGripperCheckInterval = 5;  // 100Hz / 5 = 20Hz
    std::vector<double> last_target;

    // ── 周期统计：每 5 秒打印一次实际频率 ──
    // constexpr double kStatWindowSec = 5.0;
    // const int kStatCycles = static_cast<int>(kStatWindowSec / loop_period_);
    // int stat_counter = 0;
    struct timespec stat_begin {};

    // ── 绝对时间定时 ──
    auto period_ns = static_cast<long>(loop_period_ * 1e9);
    struct timespec next_time;
    clock_gettime(CLOCK_MONOTONIC, &next_time);
    stat_begin = next_time;

    log(2, "sendLoop started: target=" + std::to_string(static_cast<int>(1.0 / loop_period_))
         + "Hz, period=" + std::to_string(period_ns) + "ns");

    while (threads_running_) {
        // 绝对时间推进（无累积漂移）
        next_time.tv_nsec += period_ns;
        if (next_time.tv_nsec >= 1000000000L) {
            next_time.tv_sec += next_time.tv_nsec / 1000000000L;
            next_time.tv_nsec %= 1000000000L;
        }
        int ret = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_time, nullptr);
        if (ret != 0 && !threads_running_) break;

        // // ── 周期统计 ──
        // if (++stat_counter >= kStatCycles) {
        //     struct timespec now;
        //     clock_gettime(CLOCK_MONOTONIC, &now);
        //     double elapsed = (now.tv_sec - stat_begin.tv_sec) +
        //                      (now.tv_nsec - stat_begin.tv_nsec) * 1e-9;
        //     double actual_hz = kStatCycles / elapsed;
        //     log(2, "sendLoop stat: target=" + std::to_string(static_cast<int>(1.0 / loop_period_))
        //          + "Hz, actual=" + std::to_string(static_cast<int>(actual_hz))
        //          + "Hz, avg_period=" + std::to_string(elapsed / kStatCycles * 1e3) + "ms");
        //     stat_counter = 0;
        //     stat_begin = now;
        // }

        PallasSDK::Robot* robot = nullptr;
        {
            if (current_mode_.load() != DriveMode::kServoJ || !init_success_) {
                continue;
            }
            robot = robot_;
        }
        if (!robot) continue;

        // ── 读取共享内存 ──
        auto [is_new, shm_data] = target_shm_.read();
        std::vector<double> target;

        if (shm_data.size() >= kShmDataCount) {
            target.assign(shm_data.begin(), shm_data.begin() + 7);
            last_target = target;
            // 夹爪命令 (shm_data[7])
            // -1.0 表示"不变"，仅 >=0 时才是有效指令
            double gripper_raw = shm_data[7];
            if (gripper_raw >= 0.0) {
                bool new_gripper = gripper_raw < 0.5;
                if (new_gripper != gripper_status_) {
                    setGripperStatus(new_gripper);
                }
            }
        } else if (!last_target.empty()) {
            target = last_target;
        } else {
            continue;
        }

        // ── ServoJ 下发 (100Hz) ──
        if (target.size() >= 7) {
            try {
                std::array<double, 12> cmd = {};
                for (size_t i = 0; i < 7; ++i) {
                    double deg = target[i] * 180.0 / M_PI;
                    // clip to limits
                    deg = std::max(kArmMinDeg[i], std::min(kArmMaxDeg[i], deg));
                    cmd[i] = deg;
                }
                robot->servo_j(cmd, 0.0, 0.0, emi_period_, lookahead_time_, gain_);
            } catch (const std::exception& exc) {
                log(3, std::string("Failed to send angles: ") + exc.what());
            }
        }

        // ── 夹爪控制 (20Hz) ──
        if (++gripper_counter >= kGripperCheckInterval) {
            gripper_counter = 0;
            if (gripper_cmd_pending_.exchange(false)) {
                std::optional<bool> cmd;
                {
                    std::lock_guard<std::mutex> lock(gripper_cmd_lock_);
                    cmd = gripper_command_;
                    gripper_command_.reset();
                }
                if (cmd.has_value() && !com_port_.empty()) {
                    try {
                        log(2, std::string(cmd.value() ? "打开" : "关闭") + "夹爪指令");
                        auto frame = cmd.value() ? hand_.openHand() : hand_.closeHand();
                        ctrl_->com_send(com_port_, HandAgreement::toHex(frame));
                    } catch (const std::exception& e) {
                        log(3, std::string("通信异常: ") + e.what());
                    }
                }
            }
        }
    }
}

// ============================================================================
// 控制接口
// ============================================================================
void OptArmDriver::setTargetAngles(const std::vector<double>& angles) {
    if (angles.size() == 7) {
        std::lock_guard<std::mutex> lock(target_lock_);
        target_angles_ = angles;
    }
}

void OptArmDriver::setGripperStatus(bool status) {
    {
        std::lock_guard<std::mutex> lock(gripper_cmd_lock_);
        gripper_command_ = status;
        gripper_status_ = status;
    }
    gripper_cmd_pending_ = true;
}

void OptArmDriver::setInitSuccess(bool success, const std::vector<double>& angles) {
    if (success && angles.size() == 7) {
        std::lock_guard<std::mutex> lock(target_lock_);
        target_angles_ = angles;
        init_success_ = true;
    } else if (!success) {
        std::lock_guard<std::mutex> lock(target_lock_);
        init_success_ = false;
    }
}

// ============================================================================
// 状态查询
// ============================================================================
RobotInfo OptArmDriver::getRobotInfo() const {
    RobotInfo info;
    std::lock_guard<std::mutex> lock(state_lock_);
    info.error_code = error_code_;
    info.robot_state = robot_state_;
    for (auto a : current_angles_) {
        info.joint_angles_deg.push_back(a * 180.0 / M_PI);
    }
    return info;
}

std::vector<double> OptArmDriver::getCurrentJoint() const {
    std::lock_guard<std::mutex> lock(state_lock_);
    return current_angles_;
}

std::vector<double> OptArmDriver::getFullState() const {
    std::vector<double> joints;
    {
        std::lock_guard<std::mutex> lock(state_lock_);
        joints = current_angles_;
    }
    joints.resize(kShmDataCount, 0.0);
    joints[7] = gripper_status_ ? 1.0 : 0.0;
    return joints;
}

}  // namespace haier_opt_driver
