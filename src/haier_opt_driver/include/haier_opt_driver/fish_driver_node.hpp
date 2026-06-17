#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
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
    double rt_freq_ = 100.0;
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
    rclcpp::Service<aid_robot_msgs::srv::ArmControl>::SharedPtr arm_control_srv_;
    rclcpp::Client<aid_robot_msgs::srv::ArmControl>::SharedPtr notify_client_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fisheye_sub_;
    rclcpp::TimerBase::SharedPtr status_timer_;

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
