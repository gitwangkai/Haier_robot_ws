#pragma once
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "can_msgs/msg/frame.hpp"
#include "std_msgs/msg/string.hpp"

// 模式定义 (手册4.1-4.4节)
#define ZLAC_MODE_POSITION 0x01
#define ZLAC_MODE_VELOCITY 0x03
#define ZLAC_MODE_TORQUE   0x04

// 控制字定义 (手册4.5节)
#define ZLAC_CTRL_SHUTDOWN     0x06
#define ZLAC_CTRL_SWITCH_ON    0x07
#define ZLAC_CTRL_ENABLE_OP    0x0F
#define ZLAC_CTRL_DISABLE_OP   0x00
#define ZLAC_CTRL_QUICK_STOP   0x02
#define ZLAC_CTRL_FAULT_RESET  0x80

// 对象字典索引定义 (手册9.对象字典)
#define ZLAC_OD_ERROR_CODE       0x603f
#define ZLAC_OD_CONTROL_WORD     0x6040
#define ZLAC_OD_STATUS_WORD      0x6041
#define ZLAC_OD_OPERATION_MODE   0x6060
#define ZLAC_OD_ACTUAL_POSITION  0x6064
#define ZLAC_OD_ACTUAL_VELOCITY  0x606C
#define ZLAC_OD_TARGET_TORQUE    0x6071
#define ZLAC_OD_ACTUAL_TORQUE    0x6077
#define ZLAC_OD_TARGET_VELOCITY  0x60FF
#define ZLAC_OD_TARGET_POSITION  0x607A
#define ZLAC_OD_MAX_VELOCITY     0x6081
#define ZLAC_OD_PROFILE_VELOCITY 0x6082
#define ZLAC_OD_ACCELERATION     0x6083
#define ZLAC_OD_DECELERATION     0x6084
#define ZLAC_OD_EMERGENCY_DECEL  0x6085
#define ZLAC_OD_TORQUE_SLOPE     0x6087
#define ZLAC_OD_COMMUNICATION_OFFLINE_PROTECTION_TIME 0x2000
#define ZLAC_OD_RATED_CURRENT     0x2014
#define ZLAC_OD_MAX_CURRENT       0x2015
#define ZLAC_OD_OVERLOAD_PROTECTION_TIME 0x2016
#define ZLAC_OD_VELOCITY_KP       0x201D
#define ZLAC_OD_VELOCITY_KI       0x201E
#define ZLAC_OD_VELOCITY_KF       0x201F

#define ZLAC_TPD00_INDEX 0x1A00
#define ZLAC_TPD01_INDEX 0x1A01

// SDO命令字定义 (手册3.3.2节)
#define ZLAC_SDO_WRITE_1BYTE  0x2F
#define ZLAC_SDO_WRITE_2BYTE  0x2B
#define ZLAC_SDO_WRITE_4BYTE  0x23
#define ZLAC_SDO_READ_REQUEST 0x40
#define ZLAC_SDO_READ_REPLY   0x60

class ZLAC8015D {
public:
    ZLAC8015D(rclcpp::Node* node, const std::string& can_interface, uint8_t node_id, std::function<void()> on_receive_callback = nullptr);
    ~ZLAC8015D();
    
    
    bool connect();
    void disconnect();
    bool set_mode(uint8_t mode, bool wait_for_response = true);
    bool enable();
    bool disable();
    bool set_velocity(int16_t left_rpm, int16_t right_rpm);
    bool set_position(int32_t left_pos, int32_t right_pos);
    bool set_torque(int16_t left_mA, int16_t right_mA);
    bool emergency_stop();
    bool reset_error();
    void get_wheel_info(double& left_pos, double& right_pos, 
                        double& left_vel, double& right_vel, 
                        double& left_torque, double& right_torque
                       , rclcpp::Time& last_feedback_time);  // position: rad, velocity: rad/s
    void can_frame_callback(const can_msgs::msg::Frame::SharedPtr msg);
    void set_velocity_auto_feedback(uint16_t time_ms);
    void set_torque_auto_feedback(uint16_t time_ms);
    bool set_communication_offline_protection_time(uint16_t time_ms);
    bool set_rated_current(uint16_t current_deciampere);
    bool set_max_current(uint16_t current_deciampere);
    bool set_overload_protection_time(uint16_t time_10ms);
    bool set_velocity_loop_gains(uint16_t left_kp, uint16_t right_kp,
                                 uint16_t left_ki, uint16_t right_ki,
                                 uint16_t left_kf, uint16_t right_kf);
    void set_acceleration(uint32_t acceleration);
    void set_deceleration(uint32_t deceleration);
    bool get_mode_feedback();
    

private:
    bool send_sdo(uint16_t index, uint8_t sub_index, uint8_t cmd, const std::vector<uint8_t>& data, bool is_wait_for_response = true);
    bool send_pdo(uint16_t cob_id, const std::vector<uint8_t>& data);
    bool send_nmt(uint8_t command);
    bool wait_for_response(uint16_t expected_index, uint8_t expected_sub_index, uint32_t timeout_ms);
    std::string parse_status_word(uint16_t status);
    std::string parse_error_code(uint32_t error);
    
    rclcpp::Node* node_;
    std::function<void()> on_receive_callback_;
    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_sub_;
    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr error_pub_;
    std::string can_interface_;
    uint8_t node_id_;
    uint8_t current_mode_;
    bool is_connected_;
    
    // Odometry data
    double left_wheel_position_;
    double right_wheel_position_;
    double left_wheel_velocity_;   // rad/s
    double right_wheel_velocity_;  // rad/s
    double left_wheel_torque_;
    double right_wheel_torque_;
    rclcpp::Time last_feedback_time_;
    // Conversion factors
    const double encoder_resolution_ = 1024.0; // 编码器分辨率
    const double gear_ratio_ = 1.0;           // 减速比
    uint16_t return_index_;
    uint8_t sub_return_index_;
    bool is_get_new_index_;
    uint16_t set_wait_index_;
    uint8_t set_wait_subindex_;
    bool is_wait_response_;
};
