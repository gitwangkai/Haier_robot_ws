#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <aid_robot_msgs/srv/arm_control.hpp>

#include <string>
#include <memory>
#include <mutex>
#include <map>
#include <atomic>

#include "haier_opt_driver/types.hpp"
#include "haier_opt_driver/opt_arm_driver.hpp"

namespace haier_opt_driver {

/// @brief 硬件驱动 + 遥控桥接节点 — 对应 Python fish_driver_node.FishDriverNode
///
/// 职责:
///   1. 管理左/右臂 OptArmDriver 实例（上电、下电、夹爪、关节复位）
///   2. 通过共享内存 (JointStateSharedMemory) 接收关节目标
///   3. 发布 /arm_status (JSON)
///   4. 提供 /arm_control_act 服务 (ArmControl)
///   5. 通过 /arm_driver_notify 客户端通知 servo_control_node
class FishDriverNode : public rclcpp::Node {
public:
    FishDriverNode();
    ~FishDriverNode() override;
    void stopAllDrivers();
private:
    // ========================================================================
    //  参数
    // ========================================================================
    bool simulation_ = false;          // 仿真模式：不连接真实硬件
    bool enable_left_arm_  = false;
    bool enable_right_arm_ = true;
    std::string left_arm_ip_{"10.251.251.100"};
    std::string right_arm_ip_{"192.168.3.100"};
    double arm_status_hz_ = 20.0;
    double joint_state_hz_ = 60.0;  // /arm_joint_states + /arm_joint_command 频率
    double rt_freq_ = 100.0;

    // ── 关节名（与 MoveIt URDF 一致）──
    std::vector<std::string> left_joint_names_;
    std::vector<std::string> right_joint_names_;
    // 夹爪手指名
    std::vector<std::string> left_hand_finger_names_;
    std::vector<std::string> right_hand_finger_names_;
    // 左臂 EMI
    int left_emi_ctrl_word_ = 2048;
    int left_emi_scenes_ = 1;
    double left_emi_period_ = 0.04;
    // 右臂 EMI
    int right_emi_ctrl_word_ = 2048;
    int right_emi_scenes_ = 1;
    double right_emi_period_ = 0.04;
    // 左臂
    std::string left_serial_port_{"com2"};
    double left_lookahead_time_ = 0.03;
    double left_gain_ = 500.0;
    // 右臂
    std::string right_serial_port_{"com3"};
    double right_lookahead_time_ = 0.03;
    double right_gain_ = 500.0;

    // ── 夹爪参数 ──
    std::vector<int64_t> left_hand_open_pose_;
    std::vector<int64_t> left_hand_open_speed_;
    std::vector<int64_t> left_hand_close_pose_;
    std::vector<int64_t> left_hand_close_speed_;
    std::vector<int64_t> right_hand_open_pose_;
    std::vector<int64_t> right_hand_open_speed_;
    std::vector<int64_t> right_hand_close_pose_;
    std::vector<int64_t> right_hand_close_speed_;

    // ========================================================================
    //  驱动实例
    // ========================================================================
    std::map<std::string, std::unique_ptr<OptArmDriver>> drivers_;

    // ========================================================================
    //  状态
    // ========================================================================
    mutable std::mutex arm_status_lock_;
    std::map<std::string, ArmStatus> arm_status_;
    std::map<std::string, bool> arm_busy_op_;

    mutable std::mutex fisheye_status_lock_;
    bool fisheye_left_online_  = false;
    bool fisheye_right_online_ = false;

    // ========================================================================
    //  ROS2 接口
    // ========================================================================
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;     // /arm_joint_states
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_command_pub_;   // /arm_joint_command
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr hand_state_pub_;      // /arm_hand_state
    rclcpp::Service<aid_robot_msgs::srv::ArmControl>::SharedPtr arm_control_srv_;
    rclcpp::Client<aid_robot_msgs::srv::ArmControl>::SharedPtr notify_client_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fisheye_sub_;
    rclcpp::TimerBase::SharedPtr status_timer_;
    rclcpp::TimerBase::SharedPtr joint_state_timer_;

    // ── 夹爪控制线程 ──
    std::atomic<bool> gripper_thread_running_{false};
    std::thread gripper_thread_;

    // ========================================================================
    //  回调组 (服务专用线程)
    // ========================================================================
    rclcpp::CallbackGroup::SharedPtr service_cb_group_;
    rclcpp::CallbackGroup::SharedPtr general_cb_group_;

    // ========================================================================
    //  内部方法
    // ========================================================================
    void initDrivers();
    ArmStatus getArmStatus(const std::string& side) const;
    void setArmStatus(const std::string& side, ArmStatus status);
    bool tryTransition(const std::string& side, ArmStatus expected, ArmStatus new_status);
    bool isArmReady(const std::string& side) const;

    void publishArmStatus();
    void publishJointStates();  // 60Hz: /arm_joint_states + /arm_joint_command
    void gripperLoop();         // 20Hz: 左右臂夹爪控制
    void onFisheyeHandStatus(const std_msgs::msg::String::SharedPtr msg);
    void handleArmControl(
        const aid_robot_msgs::srv::ArmControl::Request::SharedPtr request,
        aid_robot_msgs::srv::ArmControl::Response::SharedPtr response);

    std::pair<bool, std::string> executeAction(
        const std::string& action, const std::string& side, bool moving = false);

    std::pair<bool, std::string> notifyServoControl(
        const std::string& act, const std::string& side,
        const std::string& data_json = "{}");

    // ========================================================================
    //  指令映射
    // ========================================================================
    static const std::map<std::string, std::string> kModeMap;
};

}  // namespace haier_opt_driver
