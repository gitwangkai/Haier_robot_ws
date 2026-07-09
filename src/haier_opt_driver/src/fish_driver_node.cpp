#include "haier_opt_driver/fish_driver_node.hpp"
#include "haier_opt_driver/version.hpp"

#include <nlohmann/json.hpp>
#include <cmath>
#include <chrono>
#include <memory>
#include <thread>

using json = nlohmann::json;

namespace haier_opt_driver {

// ============================================================================
// 静态指令映射
// ============================================================================
const std::map<std::string, std::string> FishDriverNode::kModeMap = {
    {"left_start",         "左臂开机"},
    {"left_stop",          "左臂复位并关机"},
    {"left_init",          "左臂复位"},
    {"left_open",          "左臂打开夹爪"},
    {"left_close",         "左臂关闭夹爪"},
    {"left_move",          "左臂运动中"},
    {"left_reset_joint",   "左臂归位"},
    {"right_start",        "右臂开机"},
    {"right_stop",         "右臂复位并关机"},
    {"right_init",         "右臂复位"},
    {"right_open",         "右臂打开夹爪"},
    {"right_close",        "右臂关闭夹爪"},
    {"right_move",         "右臂运动中"},
    {"right_reset_joint",  "右臂归位"},
};

// ============================================================================
// 构造
// ============================================================================
FishDriverNode::FishDriverNode()
    : Node("fish_driver_node")
{
    RCLCPP_INFO(get_logger(), "FishDriverNode Version: %s Build: %s",
                haier_opt_driver::kVersion, haier_opt_driver::kBuildTime);

    // ── 参数声明 ──
    declare_parameter("simulation",       false);
    declare_parameter("enable_left_arm",  false);
    declare_parameter("enable_right_arm", true);
    declare_parameter("left_arm_ip",      "192.168.3.101");
    declare_parameter("right_arm_ip",     "192.168.3.100");
    declare_parameter("arm_status_hz",    20.0);
    declare_parameter("joint_state_hz",   60.0);  // /arm_joint_states + /arm_joint_command 高频发布
    declare_parameter("rt_freq",          100.0);
    // 左臂 EMI
    declare_parameter("left_emi_ctrl_word",   2048);
    declare_parameter("left_emi_scenes",      1);
    declare_parameter("left_emi_period",      0.04);
    // 右臂 EMI
    declare_parameter("right_emi_ctrl_word",  2048);
    declare_parameter("right_emi_scenes",     1);
    declare_parameter("right_emi_period",     0.04);
    // 左臂调参
    declare_parameter("left_serial_port",     "com2");
    declare_parameter("left_lookahead_time",  0.03);
    declare_parameter("left_gain",            500.0);
    // 右臂调参
    declare_parameter("right_serial_port",    "com3");
    declare_parameter("right_lookahead_time", 0.03);
    declare_parameter("right_gain",           500.0);
    // 左臂夹爪
    declare_parameter("left_hand_open_pose",   std::vector<int64_t>{0, 0, 0, 0, 0, 49500});
    declare_parameter("left_hand_open_speed",  std::vector<int64_t>{240, 240, 120, 120, 120, 120});
    declare_parameter("left_hand_close_pose",  std::vector<int64_t>{24000, 20000, 26000, 26000, 22000, 49500});
    declare_parameter("left_hand_close_speed", std::vector<int64_t>{240, 240, 120, 120, 120, 120});
    // 右臂夹爪
    declare_parameter("right_hand_open_pose",   std::vector<int64_t>{0, 0, 0, 0, 0, 49500});
    declare_parameter("right_hand_open_speed",  std::vector<int64_t>{240, 240, 120, 120, 120, 120});
    declare_parameter("right_hand_close_pose",  std::vector<int64_t>{24000, 20000, 26000, 26000, 22000, 49500});
    declare_parameter("right_hand_close_speed", std::vector<int64_t>{240, 240, 120, 120, 120, 120});

    simulation_         = get_parameter("simulation").as_bool();
    enable_left_arm_    = get_parameter("enable_left_arm").as_bool();
    enable_right_arm_   = get_parameter("enable_right_arm").as_bool();
    left_arm_ip_        = get_parameter("left_arm_ip").as_string();
    right_arm_ip_       = get_parameter("right_arm_ip").as_string();
    arm_status_hz_      = get_parameter("arm_status_hz").as_double();
    joint_state_hz_     = get_parameter("joint_state_hz").as_double();
    rt_freq_            = get_parameter("rt_freq").as_double();
    left_emi_ctrl_word_  = get_parameter("left_emi_ctrl_word").as_int();
    left_emi_scenes_     = get_parameter("left_emi_scenes").as_int();
    left_emi_period_     = get_parameter("left_emi_period").as_double();
    right_emi_ctrl_word_ = get_parameter("right_emi_ctrl_word").as_int();
    right_emi_scenes_    = get_parameter("right_emi_scenes").as_int();
    right_emi_period_    = get_parameter("right_emi_period").as_double();
    left_serial_port_       = get_parameter("left_serial_port").as_string();
    left_lookahead_time_    = get_parameter("left_lookahead_time").as_double();
    left_gain_              = get_parameter("left_gain").as_double();
    right_serial_port_      = get_parameter("right_serial_port").as_string();
    right_lookahead_time_   = get_parameter("right_lookahead_time").as_double();
    right_gain_             = get_parameter("right_gain").as_double();
    left_hand_open_pose_    = get_parameter("left_hand_open_pose").as_integer_array();
    left_hand_open_speed_   = get_parameter("left_hand_open_speed").as_integer_array();
    left_hand_close_pose_   = get_parameter("left_hand_close_pose").as_integer_array();
    left_hand_close_speed_  = get_parameter("left_hand_close_speed").as_integer_array();
    right_hand_open_pose_   = get_parameter("right_hand_open_pose").as_integer_array();
    right_hand_open_speed_  = get_parameter("right_hand_open_speed").as_integer_array();
    right_hand_close_pose_  = get_parameter("right_hand_close_pose").as_integer_array();
    right_hand_close_speed_ = get_parameter("right_hand_close_speed").as_integer_array();

    RCLCPP_INFO(get_logger(),
        "FishDriverNode config: SIM=%d LEFT=%d(%s) RIGHT=%d(%s) status_hz=%.1f joint_hz=%.1f rt_freq=%.1f",
        simulation_,
        enable_left_arm_, left_arm_ip_.c_str(),
        enable_right_arm_, right_arm_ip_.c_str(),
        arm_status_hz_, joint_state_hz_, rt_freq_);

    // ── 关节名（与 MoveIt URDF 一致）──
    left_joint_names_ = {
        "left_arm_J1_joint",
        "left_arm_J2_joint",
        "left_arm_J3_joint",
        "left_arm_J4_joint",
        "left_arm_J5_joint",
        "left_arm_J6_wrist_1_joint",
        "left_arm_J6_wrist_2_joint",
    };
    right_joint_names_ = {
        "right_arm_J1_joint",
        "right_arm_J2_joint",
        "right_arm_J3_joint",
        "right_arm_J4_joint",
        "right_arm_J5_joint",
        "right_arm_J6_wrist_1_joint",
        "right_arm_J6_wrist_2_joint",
    };
    left_hand_finger_names_ = {
        "left_hand_finger_1", "left_hand_finger_2", "left_hand_finger_3",
        "left_hand_finger_4", "left_hand_finger_5", "left_hand_finger_6",
    };
    right_hand_finger_names_ = {
        "right_hand_finger_1", "right_hand_finger_2", "right_hand_finger_3",
        "right_hand_finger_4", "right_hand_finger_5", "right_hand_finger_6",
    };

    // ── 回调组 ──
    service_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    general_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    // ── 初始化驱动 ──
    initDrivers();

    // ── 夹爪控制线程 (20Hz) ──
    gripper_thread_running_ = true;
    gripper_thread_ = std::thread(&FishDriverNode::gripperLoop, this);

    // ── QoS ──
    auto rt_qos = rclcpp::QoS(1).best_effort().keep_last(1);

    // ── 发布器 ──
    status_pub_ = create_publisher<std_msgs::msg::String>("/arm_status", rt_qos);
    joint_state_pub_   = create_publisher<sensor_msgs::msg::JointState>("/arm_joint_states",  rt_qos);
    joint_command_pub_ = create_publisher<sensor_msgs::msg::JointState>("/arm_joint_command", rt_qos);
    hand_state_pub_    = create_publisher<sensor_msgs::msg::JointState>("/arm_hand_state",    rt_qos);

    // ── 定时器 ──
    // /arm_status 仍保持 20Hz
    auto status_period = std::chrono::milliseconds(static_cast<int>(1000.0 / arm_status_hz_));
    status_timer_ = create_wall_timer(status_period,
        std::bind(&FishDriverNode::publishArmStatus, this), general_cb_group_);
    // /arm_joint_states + /arm_joint_command 按 60Hz 高频发布
    auto js_period = std::chrono::milliseconds(static_cast<int>(1000.0 / joint_state_hz_));
    joint_state_timer_ = create_wall_timer(js_period,
        std::bind(&FishDriverNode::publishJointStates, this), general_cb_group_);

    // ── 服务 ──
    arm_control_srv_ = create_service<aid_robot_msgs::srv::ArmControl>(
        "/arm_control_act",
        std::bind(&FishDriverNode::handleArmControl, this,std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_cb_group_);

    // ── 通知客户端 ──
    notify_client_ = create_client<aid_robot_msgs::srv::ArmControl>(
        "/arm_driver_notify");

    // ── 订阅 ──
    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = general_cb_group_;
    fisheye_sub_ = create_subscription<std_msgs::msg::String>(
        "/fisheye_hand_status", rt_qos,
        std::bind(&FishDriverNode::onFisheyeHandStatus, this, std::placeholders::_1),
        sub_opts);

    RCLCPP_INFO(get_logger(), "FishDriverNode 启动完成，等待服务调用…");
}

FishDriverNode::~FishDriverNode() {
    stopAllDrivers();
}

// ============================================================================
// 停止所有驱动（可在析构外主动调用，如 shutdown hook）
// ============================================================================
void FishDriverNode::stopAllDrivers() {
    for (auto& [side, driver] : drivers_) {
        if (driver) {
            try {
                RCLCPP_INFO(get_logger(), "Stopping %s arm driver...", side.c_str());
                driver->stop();
                RCLCPP_INFO(get_logger(), "%s arm driver stopped.", side.c_str());
            } catch (const std::exception& e) {
                RCLCPP_WARN(get_logger(), "%s arm driver stop exception: %s",
                            side.c_str(), e.what());
            } catch (...) {
                RCLCPP_WARN(get_logger(), "%s arm driver stop unknown error", side.c_str());
            }
        }
    }
    drivers_.clear();
    gripper_thread_running_ = false;
    if (gripper_thread_.joinable()) {
        gripper_thread_.join();
    }
    if (joint_state_timer_ && !joint_state_timer_->is_canceled()) {
        joint_state_timer_->cancel();
    }
    if(status_timer_->is_canceled()) return;
    status_timer_->cancel();
}

// ============================================================================
// 驱动初始化
// ============================================================================
void FishDriverNode::initDrivers() {
    if (simulation_) {
        RCLCPP_WARN(get_logger(),
            "*** 仿真模式 (simulation=true)：不连接真实硬件，"
            "所有硬件指令将返回模拟结果 ***");
        // 仿真模式下仍设置初始状态，使服务可响应
        if (enable_left_arm_)  setArmStatus("left",  ArmStatus::IDLE);
        if (enable_right_arm_) setArmStatus("right", ArmStatus::IDLE);
        return;
    }

    auto create_driver = [this](const std::string& side,
                                bool enabled, const std::string& ip,
                                const std::string& serial_port,
                                double lookahead_time, double gain,
                                const std::vector<int64_t>& open_pose,
                                const std::vector<int64_t>& open_speed,
                                const std::vector<int64_t>& close_pose,
                                const std::vector<int64_t>& close_speed) {
        if (!enabled) return;
        try {
            auto logger = [this, side](int level, const std::string& msg) {
                switch (level) {
                    case 2: RCLCPP_INFO(get_logger(), "%s", msg.c_str()); break;
                    case 3: RCLCPP_WARN(get_logger(), "%s", msg.c_str()); break;
                    default: RCLCPP_DEBUG(get_logger(), "%s", msg.c_str()); break;
                }
            };
            drivers_[side] = std::make_unique<OptArmDriver>(ip, rt_freq_, side, logger);
            drivers_[side]->setComPort(serial_port);
            drivers_[side]->setLookaheadTime(lookahead_time);
            drivers_[side]->setGain(gain);
            {
                bool is_left = (side == "left");
                drivers_[side]->setEmiCtrlWord(static_cast<uint32_t>(
                    is_left ? left_emi_ctrl_word_ : right_emi_ctrl_word_));
                drivers_[side]->setEmiScenes(static_cast<uint8_t>(
                    is_left ? left_emi_scenes_ : right_emi_scenes_));
                drivers_[side]->setEmiPeriod(static_cast<float>(
                    is_left ? left_emi_period_ : right_emi_period_));
            }
            // 夹爪参数
            {
                auto to_u16 = [](const std::vector<int64_t>& src) {
                    std::vector<uint16_t> dst; dst.reserve(src.size());
                    for (auto v : src) dst.push_back(static_cast<uint16_t>(v));
                    return dst;
                };
                auto to_u8 = [](const std::vector<int64_t>& src) {
                    std::vector<uint8_t> dst; dst.reserve(src.size());
                    for (auto v : src) dst.push_back(static_cast<uint8_t>(v));
                    return dst;
                };
                drivers_[side]->setHandOpenParams(to_u16(open_pose), to_u8(open_speed));
                drivers_[side]->setHandCloseParams(to_u16(close_pose), to_u8(close_speed));
            }
            setArmStatus(side, ArmStatus::IDLE);
            bool is_left = (side == "left");
            RCLCPP_INFO(get_logger(),
                "%s arm driver created | common: sim=%d hz=%.1f rt=%.1f | "
                "arm: ip=%s serial=%s lookahead=%.3f gain=%.1f | "
                "emi: ctrl=0x%x scenes=%d period=%.3f",
                side.c_str(),
                simulation_, arm_status_hz_, rt_freq_,
                ip.c_str(), serial_port.c_str(),
                lookahead_time, gain,
                static_cast<uint32_t>(is_left ? left_emi_ctrl_word_ : right_emi_ctrl_word_),
                static_cast<uint8_t>(is_left ? left_emi_scenes_ : right_emi_scenes_),
                static_cast<float>(is_left ? left_emi_period_ : right_emi_period_));
        } catch (const std::exception& ex) {
            RCLCPP_WARN(get_logger(), "Failed to create %s arm driver: %s",
                        side.c_str(), ex.what());
        }
    };

    create_driver("left",  enable_left_arm_,  left_arm_ip_,
                  left_serial_port_,  left_lookahead_time_,  left_gain_,
                  left_hand_open_pose_, left_hand_open_speed_,
                  left_hand_close_pose_, left_hand_close_speed_);
    create_driver("right", enable_right_arm_, right_arm_ip_,
                  right_serial_port_, right_lookahead_time_, right_gain_,
                  right_hand_open_pose_, right_hand_open_speed_,
                  right_hand_close_pose_, right_hand_close_speed_);
}

// ============================================================================
// 状态管理 (线程安全)
// ============================================================================
ArmStatus FishDriverNode::getArmStatus(const std::string& side) const {
    std::lock_guard<std::mutex> lock(arm_status_lock_);
    auto it = arm_status_.find(side);
    return it != arm_status_.end() ? it->second : ArmStatus::IDLE;
}

void FishDriverNode::setArmStatus(const std::string& side, ArmStatus status) {
    std::lock_guard<std::mutex> lock(arm_status_lock_);
    auto old = arm_status_[side];
    arm_status_[side] = status;
    if (old != status) {
        RCLCPP_INFO(get_logger(), "%s arm status: %s → %s",
                    side.c_str(), arm_status_value(old), arm_status_value(status));
    }
}

bool FishDriverNode::tryTransition(const std::string& side,
                                   ArmStatus expected, ArmStatus new_status) {
    std::lock_guard<std::mutex> lock(arm_status_lock_);
    if (arm_status_[side] == expected) {
        arm_status_[side] = new_status;
        RCLCPP_INFO(get_logger(), "%s arm status: %s → %s",
                    side.c_str(), arm_status_value(expected),
                    arm_status_value(new_status));
        return true;
    }
    return false;
}

bool FishDriverNode::isArmReady(const std::string& side) const {
    return getArmStatus(side) == ArmStatus::READY;
}

// ============================================================================
// 定时器: 发布机械臂状态
// ============================================================================
void FishDriverNode::publishArmStatus() {
    json status;

    // 加锁快照 arm_status_，避免 service 线程并发修改导致迭代器 UB
    std::map<std::string, ArmStatus> status_snapshot;
    {
        std::lock_guard<std::mutex> lock(arm_status_lock_);
        status_snapshot = arm_status_;
    }

    for (const auto& side : {"left", "right"}) {
        auto it_st = status_snapshot.find(side);
        if (it_st == status_snapshot.end()) continue;
        auto arm_st = it_st->second;

        if (simulation_) {
            // 仿真模式：发布模拟数据
            status[side] = arm_status_value(arm_st);
            status[std::string(side) + "_robot_info"] = {
                {"error_code",        0},
                {"robot_state",       (arm_st == ArmStatus::READY) ? 1 : 0},
                {"joint_angles_deg",  json::array({0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0})},
            };
            continue;
        }

        auto it_drv = drivers_.find(side);
        if (it_drv != drivers_.end()) {
            if(arm_st == ArmStatus::READY || arm_st == ArmStatus::RESETTING){
                auto drv_mode = it_drv->second->getMode();
                if (drv_mode == DriveMode::kIdle || drv_mode == DriveMode::kStopping) {
                    setArmStatus(side, ArmStatus::IDLE);
                    arm_st = ArmStatus::IDLE;
                }
            }
            auto info = it_drv->second->getRobotInfo();
            status[std::string(side) + "_robot_info"] = {
                {"error_code",        info.error_code},
                {"robot_state",       info.robot_state},
                {"joint_angles_deg",  info.joint_angles_deg},
            };
        }
        status[side] = arm_status_value(arm_st);
    }
    {
        std::lock_guard<std::mutex> lock(fisheye_status_lock_);
        status["fisheye"] = {
            {"left_online",  fisheye_left_online_},
            {"right_online", fisheye_right_online_},
        };
    }

    auto msg = std::make_unique<std_msgs::msg::String>();
    msg->data = status.dump();
    status_pub_->publish(std::move(msg));
}

// ============================================================================
// 定时器: 高频发布 /arm_joint_states 、/arm_joint_command 和 /arm_hand_state (60Hz)
//   上电/下电/就绪全阶段均发布，有数据用真实值，无数据用 0.0 占位。
// ============================================================================
void FishDriverNode::publishJointStates() {
    if (simulation_) return;

    auto stamp = now();

    // ── /arm_joint_states — 当前实际关节弧度 ──
    {
        auto msg = std::make_unique<sensor_msgs::msg::JointState>();
        msg->header.stamp = stamp;

        for (const auto& side : {"left", "right"}) {
            const bool is_left = (side == std::string("left"));
            if (is_left ? !enable_left_arm_ : !enable_right_arm_) continue;

            const auto& jn = is_left ? left_joint_names_ : right_joint_names_;
            auto it = drivers_.find(side);
            std::vector<double> current;
            if (it != drivers_.end()) {
                current = it->second->getCurrentJoint();
            }

            for (size_t i = 0; i < jn.size(); ++i) {
                msg->name.push_back(jn[i]);
                msg->position.push_back((i < current.size()) ? current[i] : 0.0);
            }
        }

        if (!msg->name.empty()) {
            joint_state_pub_->publish(std::move(msg));
        }
    }

    // ── /arm_joint_command — 最近一次下发的指令关节度 + 夹爪控制指令 ──
    {
        auto msg = std::make_unique<sensor_msgs::msg::JointState>();
        msg->header.stamp = stamp;

        for (const auto& side : {"left", "right"}) {
            const bool is_left = (side == std::string("left"));
            if (is_left ? !enable_left_arm_ : !enable_right_arm_) continue;

            const auto& jn = is_left ? left_joint_names_ : right_joint_names_;
            auto it = drivers_.find(side);
            std::vector<double> cmd_deg;
            if (it != drivers_.end()) {
                cmd_deg = it->second->getLastCommandDeg();
            }

            for (size_t i = 0; i < jn.size(); ++i) {
                msg->name.push_back(jn[i]);
                const double val = (i < cmd_deg.size()) ? cmd_deg[i] : 0.0;
                msg->position.push_back(val * M_PI / 180.0);
            }

            // 夹爪控制指令 joint
            std::string gripper_cmd_name = is_left ? "left_hand_gripper_cmd" : "right_hand_gripper_cmd";
            msg->name.push_back(gripper_cmd_name);
            if (it != drivers_.end()) {
                msg->position.push_back(it->second->getLastGripperCmd() ? 1.0 : 0.0);
            } else {
                msg->position.push_back(0.0);
            }
        }

        if (!msg->name.empty()) {
            joint_command_pub_->publish(std::move(msg));
        }
    }

    // ── /arm_hand_state — 夹爪状态（开合 + 各手指实时位置）──
    {
        auto msg = std::make_unique<sensor_msgs::msg::JointState>();
        msg->header.stamp = stamp;

        for (const auto& side : {"left", "right"}) {
            const bool is_left = (side == std::string("left"));
            if (is_left ? !enable_left_arm_ : !enable_right_arm_) continue;

            const auto& fn = is_left ? left_hand_finger_names_ : right_hand_finger_names_;
            auto it = drivers_.find(side);

            std::vector<double> finger_pose;
            double gripper_state = 0.0;
            if (it != drivers_.end()) {
                finger_pose = it->second->getHandCurrentPose();
                gripper_state = it->second->getGripperStatus() ? 1.0 : 0.0;
            }

            for (size_t i = 0; i < fn.size(); ++i) {
                msg->name.push_back(fn[i]);
                msg->position.push_back((i < finger_pose.size()) ? finger_pose[i] : 0.0);
            }

            std::string gripper_name = is_left ? "left_hand_gripper" : "right_hand_gripper";
            msg->name.push_back(gripper_name);
            msg->position.push_back(gripper_state);
        }

        if (!msg->name.empty()) {
            hand_state_pub_->publish(std::move(msg));
        }
    }
}

// ============================================================================
// 夹爪控制线程 (20Hz) — 独立于 sendLoop，统一管理左右臂夹爪
// ============================================================================
void FishDriverNode::gripperLoop() {
    constexpr double kGripperHz = 40.0;
    constexpr auto kPeriod = std::chrono::nanoseconds(static_cast<long>(1e9 / kGripperHz));
    int query_counter = 0;
    constexpr int kQueryInterval = 20;  // 40Hz / 20 = 2Hz 查询手指状态

    RCLCPP_INFO(get_logger(), "gripperLoop started: %.0fHz", kGripperHz);

    while (gripper_thread_running_ && rclcpp::ok()) {
        auto next = std::chrono::steady_clock::now() + kPeriod;

        const bool do_query = (++query_counter >= kQueryInterval);
        if (do_query) query_counter = 0;

        auto process_arm = [&](const std::string& side) {
            auto it = drivers_.find(side);
            if (it == drivers_.end()) return;
            it->second->processGripperCommand();
            if (do_query) it->second->queryFingerStatus();
        };

        if (enable_left_arm_)  process_arm("left");
        if (enable_right_arm_) process_arm("right");

        std::this_thread::sleep_until(next);
    }
    RCLCPP_INFO(get_logger(), "gripperLoop stopped.");
}

// ============================================================================
// 鱼眼手柄在线状态
// ============================================================================
void FishDriverNode::onFisheyeHandStatus(const std_msgs::msg::String::SharedPtr msg) {
    try {
        auto data = json::parse(msg->data);
        std::lock_guard<std::mutex> lock(fisheye_status_lock_);
        fisheye_left_online_  = data.value("left_online", false);
        fisheye_right_online_ = data.value("right_online", false);
    } catch (...) {}
}

// ============================================================================
// 通知 servo_control_node
// ============================================================================
std::pair<bool, std::string> FishDriverNode::notifyServoControl(
        const std::string& act, const std::string& side,
        const std::string& data_json) {
    // 关机过程中不再尝试 ROS 通信
    if (!rclcpp::ok()) {
        return {false, "node shutting down"};
    }
    RCLCPP_INFO(get_logger(), "Preparing to notify servo_control_node");
    if (!notify_client_->wait_for_service(std::chrono::seconds(5))) {
        RCLCPP_WARN(get_logger(), "/arm_driver_notify 服务不可用");
        return {false, "notify service unavailable"};
    }

    auto req = std::make_shared<aid_robot_msgs::srv::ArmControl::Request>();
    json payload = {{"act", act}, {"side", side}};
    if (!data_json.empty() && data_json != "{}") {
        payload["data"] = json::parse(data_json);
    }
    req->request = payload.dump();

    RCLCPP_INFO(get_logger(), "Notifying servo_control_node %s wait signal", act.c_str());
    auto future = notify_client_->async_send_request(req);

    auto status = future.wait_for(std::chrono::seconds(60));
    if (status == std::future_status::ready && future.get()) {
        try {
            auto res = json::parse(future.get()->response);
            return {res.value("code", 400) == 200, res.value("msg", "")};
        } catch (...) {}
    }
    return {false, "notify timeout"};
}

// ============================================================================
// /arm_control_act 服务处理
// ============================================================================
void FishDriverNode::handleArmControl(
        const aid_robot_msgs::srv::ArmControl::Request::SharedPtr request,
        aid_robot_msgs::srv::ArmControl::Response::SharedPtr response) {
    // RAII: 函数退出时自动打印 response 报文
    struct ResponseLogGuard {
        aid_robot_msgs::srv::ArmControl::Response::SharedPtr resp;
        rclcpp::Logger logger;
        ResponseLogGuard(aid_robot_msgs::srv::ArmControl::Response::SharedPtr r,
                         rclcpp::Logger l)
            : resp(r), logger(l) {}
        ~ResponseLogGuard() {
            RCLCPP_INFO(logger, "handleArmControl response: %s",
                        resp->response.c_str());
        }
    } log_guard(response, get_logger());

    json res_data = {{"code", 400}, {"reqid", 0}, {"msg", "服务异常"}};
    try {
        auto data    = json::parse(request->request);
        int64_t reqid = data.value("reqid", int64_t{0});
        auto act     = data.value("act", "");
        auto act_str = data.value("data", "");
        res_data["reqid"] = reqid;

        RCLCPP_INFO(get_logger(), "Received arm_control_act: act=%s, data=%s",
                    act.c_str(), act_str.c_str());

        if (kModeMap.find(act) == kModeMap.end()) {
            res_data["msg"] = "未知指令: " + act;
            response->response = res_data.dump();
            return;
        }

        std::string side   = (act.find("left_") == 0) ? "left" : "right";
        std::string action = act.substr(act.find('_') + 1);
        auto status = getArmStatus(side);

        // ── 实时指令：move / open / close ──
        if (action == "move" || action == "open" || action == "close") {
            if (!isArmReady(side)) {
                res_data["msg"] = side + "臂未就绪(状态:" +
                                  std::string(arm_status_value(status)) + ")";
                response->response = res_data.dump();
                return;
            }
            bool moving = false;
            try { moving = json::parse(act_str).value("moving", false); } catch (...) {}
            auto [ok, msg] = executeAction(action, side, moving);
            res_data["code"] = ok ? 200 : 400;
            res_data["msg"] = msg;
        }
        // ── 阻塞指令：start / stop / init / reset_joint ──
        else {
            // 防重入：使用 RAII 确保异常/早期 return 也能重置 busy 标记
            {
                std::lock_guard<std::mutex> lock(arm_status_lock_);
                if (arm_busy_op_[side]) {
                    res_data["msg"] = side + "臂正在执行其他操作，请稍后重试";
                    response->response = res_data.dump();
                    return;
                }
                arm_busy_op_[side] = true;
            }
            // RAII 守卫：无论正常返回、早期 return 还是异常，都会释放 busy 标记
            std::shared_ptr<void> busy_guard(nullptr, [this, side](void*) {
                std::lock_guard<std::mutex> lock(arm_status_lock_);
                if (arm_busy_op_[side]) {
                    arm_busy_op_[side] = false;
                }
            });

            try {
                if (action == "start") {
                    if (status == ArmStatus::READY) {
                        res_data["code"] = 200;
                        res_data["msg"]  = "已上电,无法重复上电";
                        response->response = res_data.dump();
                        return;
                    }
                    if (!tryTransition(side, ArmStatus::IDLE, ArmStatus::INITIALIZING)) {
                        res_data["msg"] = side + "臂当前状态(" +
                                          std::string(arm_status_value(status)) +
                                          ")，无法重复上电";
                        response->response = res_data.dump();
                        return;
                    }
                } else if (action == "stop") {
                    if (status == ArmStatus::IDLE) {
                        res_data["code"] = 200;
                        res_data["msg"]  = "已下电,无法重复下电";
                        response->response = res_data.dump();
                        return;
                    }
                    if (!tryTransition(side, ArmStatus::READY, ArmStatus::STOPPING)) {
                        res_data["msg"] = side + "臂当前状态(" +
                                          std::string(arm_status_value(status)) +
                                          ")，无法执行下电";
                        response->response = res_data.dump();
                        return;
                    }
                } else {  // init / reset_joint
                    if (!isArmReady(side)) {
                        res_data["msg"] = side + "臂未就绪(状态:" +
                                          std::string(arm_status_value(status)) + ")";
                        response->response = res_data.dump();
                        return;
                    }
                }

                auto [ok, msg] = executeAction(action, side, false);
                res_data["code"] = ok ? 200 : 400;
                res_data["msg"]  = msg;
            } catch (const std::exception& e) {
                res_data["msg"] = std::string("执行异常: ") + e.what();
                if (action == "start" || action == "stop") {
                    setArmStatus(side, ArmStatus::IDLE);
                }
            }
        }
    } catch (const std::exception& e) {
        res_data["msg"] = std::string("解析异常: ") + e.what();
    }
    response->response = res_data.dump();
}

// ============================================================================
// 具体动作执行
// ============================================================================
std::pair<bool, std::string> FishDriverNode::executeAction(
        const std::string& action, const std::string& side, bool moving) {
    auto it = drivers_.find(side);
    auto* driver = (it != drivers_.end()) ? it->second.get() : nullptr;

    // ── 仿真模式：直接返回成功，不操作真实硬件 ──
    if (simulation_) {
        // 关机过程中不再发 ROS 通知
        if (!rclcpp::ok()) return {false, "shutting down"};
        if (action == "start") {
            setArmStatus(side, ArmStatus::READY);
            notifyServoControl("power_on", side);
            return {true, "simulation: power_on ok"};
        }
        if (action == "stop") {
            notifyServoControl("request_reset", side);
            setArmStatus(side, ArmStatus::IDLE);
            notifyServoControl("power_off", side);
            return {true, "simulation: power_off ok"};
        }
        if (action == "init") {
            notifyServoControl("request_reset", side);
            return {true, "simulation: init ok"};
        }
        if (action == "open")  return {true, "simulation: gripper open ok"};
        if (action == "close") return {true, "simulation: gripper close ok"};
        if (action == "move") {
            json data = {{"moving", moving}};
            notifyServoControl("set_moving", side, data.dump());
            return {true, "simulation: move ok"};
        }
        if (action == "reset_joint") {
            setArmStatus(side, ArmStatus::RESETTING);
            notifyServoControl("set_busy", side, R"({"busy":true})");
            // 模拟关节复位
            std::vector<double> mock_joints = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            json data = {{"angles", mock_joints}};
            notifyServoControl("joint_reset_done", side, data.dump());
            setArmStatus(side, ArmStatus::READY);
            notifyServoControl("set_busy", side, R"({"busy":false})");
            return {true, "simulation: reset_joint ok"};
        }
        return {false, "simulation: unknown action"};
    }

    if (action == "start") {
        if (!driver) {
            setArmStatus(side, ArmStatus::IDLE);
            return {false, side + "臂驱动未创建"};
        }
        notifyServoControl("set_busy", side, R"({"busy":true})");
        auto [ok, msg] = driver->initializePowerAndWait();
        RCLCPP_INFO(get_logger(), "%s arm init: ok=%d, msg=%s",side.c_str(), ok, msg.c_str());
        if (ok) {
            auto joints = driver->getCurrentJoint();
            setArmStatus(side, ArmStatus::READY);
            driver->setInitSuccess(true, joints);
            json data = {{"angles", joints}};
            notifyServoControl("power_on", side, data.dump());
        } else {
            setArmStatus(side, ArmStatus::IDLE);
            notifyServoControl("set_busy", side, R"({"busy":false})");
            return {false, "上电异常"};
        }
        notifyServoControl("set_busy", side, R"({"busy":false})");
        return {true, ""};
    }

    if (action == "stop") {
        notifyServoControl("request_reset", side);
        if (driver) driver->stop();
        setArmStatus(side, ArmStatus::IDLE);
        notifyServoControl("power_off", side);
        return {true, ""};
    }

    if (!isArmReady(side)) {
        return {false, side + "臂未就绪"};
    }

    if (action == "init") {
        notifyServoControl("request_reset", side);
        return {true, ""};
    }
    if (action == "open") {
        if (driver) driver->setGripperStatus(true);
        return {true, ""};
    }
    if (action == "close") {
        if (driver) driver->setGripperStatus(false);
        return {true, ""};
    }
    if (action == "move") {
        json data = {{"moving", moving}};
        notifyServoControl("set_moving", side, data.dump());
        return {true, ""};
    }
    if (action == "reset_joint") {
        if (!driver) return {false, side + "臂驱动未创建"};
        setArmStatus(side, ArmStatus::RESETTING);
        notifyServoControl("set_busy", side, R"({"busy":true})");
        try {
            auto [success, current_joint] = driver->startJointMove();
            if (!success || current_joint.size() < 7) {
                setArmStatus(side, ArmStatus::IDLE);
                notifyServoControl("power_off", side);
                notifyServoControl("set_busy", side, R"({"busy":false})");
                return {false, side + "臂关节复位失败"};
            }
            json data = {{"angles", current_joint}};
            notifyServoControl("joint_reset_done", side, data.dump());
            driver->setInitSuccess(true, current_joint);
            setArmStatus(side, ArmStatus::READY);
        } catch (const std::exception& e) {
            RCLCPP_WARN(get_logger(), "reset_joint error: %s", e.what());
            setArmStatus(side, ArmStatus::READY);
            notifyServoControl("set_busy", side, R"({"busy":false})");
            return {false, e.what()};
        }
        notifyServoControl("set_busy", side, R"({"busy":false})");
        return {true, ""};
    }

    return {false, "未知指令"};
}

}  // namespace haier_opt_driver
