#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "can_msgs/msg/frame.hpp"
#include "std_msgs/msg/string.hpp"

// 运行模式 6060h (手册 3.4.3 / 3.7, CiA402)
#define SYNTORN_MODE_POSITION 0x01  // PP 协议位置模式
#define SYNTORN_MODE_VELOCITY 0x03  // PV 协议速度模式
#define SYNTORN_MODE_TORQUE   0x04  // PT 转矩模式
#define SYNTORN_MODE_HOMING   0x06  // HM 回零点模式

// 控制字 6040h (手册 3.4.1)
// 首次使能须依次写入 0x06、0x07、0x0F；之后写 0x07 断使能，写 0x0F 使能
#define SYNTORN_CTRL_SHUTDOWN     0x06
#define SYNTORN_CTRL_SWITCH_ON    0x07  // 断使能
#define SYNTORN_CTRL_ENABLE_OP    0x0F  // 使能
#define SYNTORN_CTRL_QUICK_STOP   0x02
#define SYNTORN_CTRL_FAULT_RESET  0x80

// 对象字典 (手册 3.4.3)
#define SYNTORN_OD_ERROR_CODE        0x603F
#define SYNTORN_OD_CONTROL_WORD      0x6040
#define SYNTORN_OD_STATUS_WORD       0x6041
#define SYNTORN_OD_OPERATION_MODE    0x6060
#define SYNTORN_OD_MODE_DISPLAY      0x6061
#define SYNTORN_OD_POSITION_ACTUAL   0x6063  // increments
#define SYNTORN_OD_VEL_SENSOR_ACT    0x6069  // 0.1rpm INT32 实际速度
#define SYNTORN_OD_VEL_DEMAND        0x606B
#define SYNTORN_OD_VEL_ACTUAL        0x606C
#define SYNTORN_OD_TARGET_TORQUE     0x6071  // 0.1%Torque INT16
#define SYNTORN_OD_MAX_CURRENT       0x6073  // 额定电流的千分比 UINT16
#define SYNTORN_OD_RATED_CURRENT     0x6075  // mA UINT32
#define SYNTORN_OD_MAX_CURRENT_OUTPUT 0x242A // Fn4.02A 最大电流输出设定, 10mA, 0~10000
#define SYNTORN_OD_TARGET_POSITION   0x607A  // pulse INT32
#define SYNTORN_OD_POSITION_WINDOW   0x6067  // pulse (建议10)
#define SYNTORN_OD_POSITION_WIN_TIME 0x6068  // ms (建议10)
#define SYNTORN_OD_POSITION_FACTOR   0x6093  // 电子齿轮比 sub1=分子 sub2=分母
#define SYNTORN_OD_PROFILE_VELOCITY  0x6081  // 0.1rpm
#define SYNTORN_OD_ACCELERATION      0x6083  // ms (0->3000rpm)
#define SYNTORN_OD_DECELERATION      0x6084  // ms (0->3000rpm)
#define SYNTORN_OD_TORQUE_SLOPE      0x6087
#define SYNTORN_OD_TARGET_VELOCITY   0x60FF  // 0.1rpm INT32 目标速度
#define SYNTORN_OD_HEARTBEAT         0x1017

// 制造商参数 Pn (手册 1.4 / 3.3)
#define SYNTORN_PN_WRITE_PROTECT          0x450A  // Pn5.00A 写保护
#define SYNTORN_PN_CAN_DISCONNECT_TIME    0x450B  // Pn5.00B 断线检测时间 ms
#define SYNTORN_PN_CAN_DISCONNECT_ACTION  0x450C  // Pn5.00C 断线动作 0报警/1关使能/2零速

// TPDO 映射/通信参数 (手册 3.6.4)
#define SYNTORN_TPDO1_MAP_INDEX   0x1A00
#define SYNTORN_TPDO1_COMM_INDEX  0x1800
#define SYNTORN_TPDO2_MAP_INDEX   0x1A01
#define SYNTORN_TPDO2_COMM_INDEX  0x1801

// SDO 命令字 (手册 3.6.3)
#define SYNTORN_SDO_WRITE_1BYTE   0x2F
#define SYNTORN_SDO_WRITE_2BYTE   0x2B
#define SYNTORN_SDO_WRITE_4BYTE   0x23
#define SYNTORN_SDO_READ_REQUEST  0x40
#define SYNTORN_SDO_WRITE_REPLY   0x60
#define SYNTORN_SDO_READ_REPLY_4  0x43
#define SYNTORN_SDO_READ_REPLY_2  0x4B
#define SYNTORN_SDO_READ_REPLY_1  0x4F
#define SYNTORN_SDO_ABORT         0x80

// CANopen COB-ID 基址 (手册 3.5)
#define SYNTORN_COB_NMT      0x000
#define SYNTORN_COB_EMCY     0x080
#define SYNTORN_COB_TPDO1    0x180
#define SYNTORN_COB_TPDO2    0x280
#define SYNTORN_COB_SDO_RX   0x600  // 主站 -> 从站 (请求)
#define SYNTORN_COB_SDO_TX   0x580  // 从站 -> 主站 (应答)
#define SYNTORN_COB_HEARTBEAT 0x700

// NMT 命令字 (手册 3.6.1)
#define SYNTORN_NMT_START        0x01
#define SYNTORN_NMT_STOP         0x02
#define SYNTORN_NMT_ENTER_PREOP  0x80
#define SYNTORN_NMT_RESET_NODE   0x81
#define SYNTORN_NMT_RESET_COMM   0x82

// 双轴驱动器: A 轴=左轮, B 轴=右轮, 各为独立 CANopen 节点
class SyntornDrive {
 public:
  SyntornDrive(rclcpp::Node* node, const std::string& can_interface,
               uint8_t left_node_id, uint8_t right_node_id,
               double gear_ratio = 1.0,
               std::function<void()> on_receive_callback = nullptr);
  ~SyntornDrive();

  bool connect();
  void disconnect();
  bool set_mode(uint8_t mode, bool wait_for_response = true);
  bool enable();
  bool disable();
  bool set_velocity(int16_t left_rpm, int16_t right_rpm);
  bool set_position(int32_t left_pos, int32_t right_pos);
  bool set_torque(int16_t left_tenth_pct, int16_t right_tenth_pct);
  bool emergency_stop();
  bool reset_error();
  void get_wheel_info(double& left_pos, double& right_pos,
                      double& left_vel, double& right_vel,
                      double& left_torque, double& right_torque,
                      rclcpp::Time& last_feedback_time);  // pos: rad, vel: rad/s
  void can_frame_callback(const can_msgs::msg::Frame::SharedPtr msg);
  void set_velocity_auto_feedback(uint16_t time_ms);
  void set_status_auto_feedback(uint16_t time_ms);
  bool set_communication_offline_protection_time(uint16_t time_ms);
  bool set_rated_current(uint32_t current_ma);
  bool set_max_current(uint16_t current_per_mille);
  void set_acceleration(uint32_t acceleration);
  void set_deceleration(uint32_t deceleration);

 private:
  bool send_sdo(uint8_t node_id, uint16_t index, uint8_t sub_index, uint8_t cmd,
                const std::vector<uint8_t>& data, bool is_wait_for_response = true);
  bool send_sdo_both(uint16_t index, uint8_t sub_index, uint8_t cmd,
                     const std::vector<uint8_t>& data, bool is_wait_for_response = true);
  bool send_nmt(uint8_t node_id, uint8_t command);
  bool send_nmt_both(uint8_t command);
  bool send_pdo(uint16_t cob_id, const std::vector<uint8_t>& data);
  std::string parse_status_word(uint16_t status);
  std::string parse_error_code(uint32_t error);

  rclcpp::Node* node_;
  std::function<void()> on_receive_callback_;
  rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_sub_;
  rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr error_pub_;
  std::string can_interface_;
  uint8_t left_node_id_;
  uint8_t right_node_id_;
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
  double gear_ratio_;

  // SDO 应答同步
  uint16_t return_index_;
  uint8_t sub_return_index_;
  bool is_get_new_index_;
  uint16_t set_wait_index_;
  uint8_t set_wait_subindex_;
  uint8_t set_wait_node_id_;
  bool is_wait_response_;
};
