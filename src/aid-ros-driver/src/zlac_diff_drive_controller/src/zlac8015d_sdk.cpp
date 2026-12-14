#include "zlac8015d_sdk.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

ZLAC8015D::ZLAC8015D(rclcpp::Node* node, const std::string& can_interface,
                     uint8_t node_id, std::function<void()> on_receive_callback)
    : node_(node),
      can_interface_(can_interface),
      node_id_(node_id),
      current_mode_(ZLAC_MODE_VELOCITY),
      is_connected_(false),
      left_wheel_position_(0.0),
      right_wheel_position_(0.0),
      left_wheel_velocity_(0.0),
      right_wheel_velocity_(0.0),
      is_get_new_index_(false) {
  // 使用ros2socketcan_bridge进行CAN通信
  can_pub_ = node_->create_publisher<can_msgs::msg::Frame>(
      "/CAN/" + can_interface_ + "/transmit", 10);
  can_sub_ = node_->create_subscription<can_msgs::msg::Frame>(
      "/CAN/" + can_interface_ + "/receive", 10,
      std::bind(&ZLAC8015D::can_frame_callback, this, std::placeholders::_1));
  status_pub_ =
      node_->create_publisher<std_msgs::msg::String>("zlac8015d/status", 10);
  error_pub_ =
      node_->create_publisher<std_msgs::msg::String>("zlac8015d/error", 10);
  on_receive_callback_ = on_receive_callback;
  while (rclcpp::ok() && can_pub_->get_subscription_count() == 0) {
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
}

ZLAC8015D::~ZLAC8015D() { disconnect(); }

bool ZLAC8015D::connect() {
  double offline_protection_time_s =
      node_->get_parameter("driver_offline_protection_time").as_double();
  if (offline_protection_time_s < 0.0) {
    RCLCPP_WARN(node_->get_logger(),
                "driver_offline_protection_time < 0, clamping to 0");
    offline_protection_time_s = 0.0;
  }

  const double offline_protection_time_ms_double =
      offline_protection_time_s * 1000.0;
  uint16_t offline_protection_time_ms = 0;
  constexpr uint16_t kMaxOfflineProtectionTimeMs = 32767;
  if (offline_protection_time_ms_double >
      static_cast<double>(kMaxOfflineProtectionTimeMs)) {
    offline_protection_time_ms = kMaxOfflineProtectionTimeMs;
    RCLCPP_WARN(node_->get_logger(),
                "driver_offline_protection_time is too large, clamping to %u ms",
                offline_protection_time_ms);
  } else {
    offline_protection_time_ms =
        static_cast<uint16_t>(std::lround(offline_protection_time_ms_double));
  }

  if (!set_communication_offline_protection_time(
          offline_protection_time_ms)) {
    RCLCPP_ERROR(node_->get_logger(),
                 "Failed to configure communication offline protection time");
    return false;
  }

  // 发送NMT启动命令
  if (!send_nmt(0x01)) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to send NMT start command");
    return false;
  }

  // 设置为速度模式
  if (!set_mode(ZLAC_MODE_VELOCITY)) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to set velocity mode");
    return false;
  }
  int max_acceleration_time =
      node_->get_parameter("max_acceleration_time").as_int();
  set_acceleration(max_acceleration_time);
  set_deceleration(max_acceleration_time);

  is_connected_ = true;

  return true;
}

void ZLAC8015D::disconnect() {
  if (is_connected_) {
    disable();
    send_nmt(0x80);  // NMT停止命令
    is_connected_ = false;
  }
}

bool ZLAC8015D::set_mode(uint8_t mode, bool wait_for_response) {
  std::vector<uint8_t> data = {mode, 0x00, 0x00, 0x00};
  if (!send_sdo(ZLAC_OD_OPERATION_MODE, 0x00, ZLAC_SDO_WRITE_1BYTE, data,
                wait_for_response)) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to set mode");
    return false;
  }
  current_mode_ = mode;
  return true;
}

bool ZLAC8015D::enable() {
  // Re-arm the drive after an emergency-stop disable. A long e-stop leaves the
  // drive in "Switch On Disabled" (control word 0x00); reaching Operation
  // Enabled needs the full CiA 402 sequence:
  //     Shutdown(0x06) -> Ready to Switch On
  //     Switch On(0x07) -> Switched On
  //     Enable Op(0x0F) -> Operation Enabled (holding brake re-engages)
  // The three control-word writes MUST be spaced apart: the drive samples the
  // control word on its own tick, and back-to-back SDO writes can leave the
  // final Enable Op ignored, so the brake never re-engages and the robot stays
  // free-rolling after the button is released. We retry the whole sequence so a
  // transiently dropped SDO still converges.
  const int kMaxAttempts = 5;
  const auto kStepDelay = std::chrono::milliseconds(50);
  const auto kSettle = std::chrono::milliseconds(120);

  std::vector<uint8_t> data(4, 0x00);
  for (int attempt = 1; attempt <= kMaxAttempts; ++attempt) {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    data[0] = ZLAC_CTRL_SHUTDOWN;
    if (!send_sdo(ZLAC_OD_CONTROL_WORD, 0x00, ZLAC_SDO_WRITE_2BYTE, data)) {
      RCLCPP_ERROR(node_->get_logger(), "enable: Shutdown write failed (attempt %d)", attempt);
      return false;
    }
    std::this_thread::sleep_for(kStepDelay);

    data[0] = ZLAC_CTRL_SWITCH_ON;
    if (!send_sdo(ZLAC_OD_CONTROL_WORD, 0x00, ZLAC_SDO_WRITE_2BYTE, data)) {
      RCLCPP_ERROR(node_->get_logger(), "enable: Switch On write failed (attempt %d)", attempt);
      return false;
    }
    std::this_thread::sleep_for(kStepDelay);

    data[0] = ZLAC_CTRL_ENABLE_OP;
    if (!send_sdo(ZLAC_OD_CONTROL_WORD, 0x00, ZLAC_SDO_WRITE_2BYTE, data)) {
      RCLCPP_ERROR(node_->get_logger(), "enable: Enable Op write failed (attempt %d)", attempt);
      return false;
    }
    std::this_thread::sleep_for(kSettle);

    RCLCPP_INFO(node_->get_logger(), "enable: success (attempt %d)", attempt);
    return true;
  }

  RCLCPP_ERROR(node_->get_logger(), "enable: failed after %d attempts", kMaxAttempts);
  return false;
}


bool ZLAC8015D::disable() {
  std::vector<uint8_t> data = {ZLAC_CTRL_DISABLE_OP, 0x00, 0x00, 0x00};
  return send_sdo(ZLAC_OD_CONTROL_WORD, 0x00, ZLAC_SDO_WRITE_2BYTE, data);
}

bool ZLAC8015D::set_communication_offline_protection_time(uint16_t time_ms) {
  std::vector<uint8_t> data = {static_cast<uint8_t>(time_ms & 0xFF),
                               static_cast<uint8_t>((time_ms >> 8) & 0xFF),
                               0x00, 0x00};

  if (!send_sdo(ZLAC_OD_COMMUNICATION_OFFLINE_PROTECTION_TIME, 0x00,
                ZLAC_SDO_WRITE_2BYTE, data)) {
    RCLCPP_ERROR(node_->get_logger(),
                 "Failed to set communication offline protection time to %u ms",
                 time_ms);
    return false;
  }

  RCLCPP_INFO(node_->get_logger(),
              "Communication offline protection time set to %u ms", time_ms);
  return true;
}

bool ZLAC8015D::set_velocity(int16_t left_rpm, int16_t right_rpm) {
  if (current_mode_ != ZLAC_MODE_VELOCITY) {
    if (!set_mode(ZLAC_MODE_VELOCITY, false)) {
      return false;
    }
  }
  left_rpm = -left_rpm;

  std::vector<uint8_t> data = {static_cast<uint8_t>(left_rpm & 0xFF),
                               static_cast<uint8_t>((left_rpm >> 8) & 0xFF),
                               static_cast<uint8_t>(right_rpm & 0xFF),
                               static_cast<uint8_t>((right_rpm >> 8) & 0xFF)};

  return send_sdo(ZLAC_OD_TARGET_VELOCITY, 0x03, ZLAC_SDO_WRITE_4BYTE, data,
                  false);
}

bool ZLAC8015D::set_position(int32_t left_pos, int32_t right_pos) {
  if (current_mode_ != ZLAC_MODE_POSITION) {
    if (!set_mode(ZLAC_MODE_POSITION, false)) {
      return false;
    }
  }

  std::vector<uint8_t> data = {static_cast<uint8_t>(left_pos & 0xFF),
                               static_cast<uint8_t>((left_pos >> 8) & 0xFF),
                               static_cast<uint8_t>((left_pos >> 16) & 0xFF),
                               static_cast<uint8_t>((left_pos >> 24) & 0xFF),
                               static_cast<uint8_t>(right_pos & 0xFF),
                               static_cast<uint8_t>((right_pos >> 8) & 0xFF),
                               static_cast<uint8_t>((right_pos >> 16) & 0xFF),
                               static_cast<uint8_t>((right_pos >> 24) & 0xFF)};

  return send_pdo(0x300 + node_id_, data);
}

bool ZLAC8015D::set_torque(int16_t left_mA, int16_t right_mA) {
  if (current_mode_ != ZLAC_MODE_TORQUE) {
    if (!set_mode(ZLAC_MODE_TORQUE, false)) {
      return false;
    }
  }

  std::vector<uint8_t> data = {static_cast<uint8_t>(left_mA & 0xFF),
                               static_cast<uint8_t>((left_mA >> 8) & 0xFF),
                               static_cast<uint8_t>(right_mA & 0xFF),
                               static_cast<uint8_t>((right_mA >> 8) & 0xFF)};

  return send_pdo(0x300 + node_id_, data);
}

bool ZLAC8015D::emergency_stop() {
  std::vector<uint8_t> data = {ZLAC_CTRL_QUICK_STOP, 0x00, 0x00, 0x00};
  return send_sdo(ZLAC_OD_CONTROL_WORD, 0x00, ZLAC_SDO_WRITE_2BYTE, data);
}

bool ZLAC8015D::reset_error() {
  std::vector<uint8_t> data = {ZLAC_CTRL_FAULT_RESET, 0x00, 0x00, 0x00};
  return send_sdo(ZLAC_OD_CONTROL_WORD, 0x00, ZLAC_SDO_WRITE_2BYTE, data);
}

void ZLAC8015D::get_wheel_info(double& left_pos, double& right_pos,
                               double& left_vel, double& right_vel,
                               double& left_torque, double& right_torque,
                              rclcpp::Time& last_feedback_time) {
  left_pos = -left_wheel_position_;
  right_pos = right_wheel_position_;
  left_vel = -left_wheel_velocity_;
  right_vel = right_wheel_velocity_;
  left_torque = -left_wheel_torque_;
  right_torque = right_wheel_torque_;
  last_feedback_time = last_feedback_time_;

}

void ZLAC8015D::can_frame_callback(const can_msgs::msg::Frame::SharedPtr msg) {
  if (msg->id == (0x180 + node_id_)) {
    // TPDO1: 速度反馈
    double left_wheel_velocity =
        static_cast<int16_t>(msg->data[0] | (msg->data[1] << 8)) * 0.1;
    double right_wheel_velocity =
        static_cast<int16_t>(msg->data[2] | (msg->data[3] << 8)) * 0.1;

    left_wheel_velocity_ =
        (left_wheel_velocity / 60.0) * M_PI * 2.0 / gear_ratio_;
    right_wheel_velocity_ =
        (right_wheel_velocity / 60.0) * M_PI * 2.0 / gear_ratio_;

    static auto last_time = std::chrono::steady_clock::now();
    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - last_time).count();
    last_time = now;

    left_wheel_position_ += left_wheel_velocity_ * dt;
    right_wheel_position_ += right_wheel_velocity_ * dt;
    last_feedback_time_ = node_->now();
    if(on_receive_callback_) {
      on_receive_callback_();
    }

  } else if (msg->id == (0x280 + node_id_)) {
    left_wheel_torque_ =
        static_cast<int16_t>(msg->data[0] | (msg->data[1] << 8)) * 0.1;
    right_wheel_torque_ =
        static_cast<int16_t>(msg->data[2] | (msg->data[3] << 8)) * 0.1;


  } else if (msg->id == (0x580 + node_id_)) {
    uint16_t index = msg->data[1] | (msg->data[2] << 8);
    uint8_t sub = msg->data[3];

    // -------------------- 状态字 & 故障码反馈 --------------------
    if (index == ZLAC_OD_STATUS_WORD) {
      uint16_t status = msg->data[4] | (msg->data[5] << 8);
      std::string status_msg = parse_status_word(status);
      auto out = std_msgs::msg::String();
      out.data = status_msg;
      status_pub_->publish(out);
      RCLCPP_INFO(node_->get_logger(), "%s", status_msg.c_str());
    } else if (index == ZLAC_OD_ERROR_CODE) {
      uint32_t err = msg->data[4] | (msg->data[5] << 8) | (msg->data[6] << 16) |
                     (msg->data[7] << 24);
      std::string err_msg = parse_error_code(err);
      auto out = std_msgs::msg::String();
      out.data = err_msg;
      error_pub_->publish(out);
      RCLCPP_ERROR(node_->get_logger(), "%s", err_msg.c_str());
    }

    if (msg->data[0] == ZLAC_SDO_READ_REPLY) {
      return_index_ = msg->data[2] << 8 | msg->data[1];
      sub_return_index_ = msg->data[3];
      is_get_new_index_ = true;
      if (set_wait_index_ == return_index_ &&
          set_wait_subindex_ == sub_return_index_) {
        is_wait_response_ = true;
      }
    }
  }
}

bool ZLAC8015D::send_sdo(uint16_t index, uint8_t sub_index, uint8_t cmd,
                         const std::vector<uint8_t>& data,
                         bool is_wait_for_response) {
  auto frame = std::make_unique<can_msgs::msg::Frame>();
  frame->id = 0x600 + node_id_;  // 手册3.3.1节 COB-ID格式
  frame->dlc = 8;
  // frame->is_extended = true;

  frame->data[0] = cmd;
  frame->data[1] = index & 0xFF;
  frame->data[2] = (index >> 8) & 0xFF;
  frame->data[3] = sub_index;

  // 复制数据(如果需要用零填充)
  size_t data_size = std::min(data.size(), static_cast<size_t>(4));
  for (size_t i = 0; i < data_size; ++i) {
    frame->data[4 + i] = data[i];
  }
  for (size_t i = data_size; i < 4; ++i) {
    frame->data[4 + i] = 0x00;
  }

  can_pub_->publish(*frame);

  if (!is_wait_for_response) {
    return true;
  }

  auto time_start = node_->now();
  int try_cont = 0;
  is_wait_response_ = false;
  set_wait_index_ = index;
  set_wait_subindex_ = sub_index;
  while (rclcpp::ok() && !is_wait_response_) {
    try {
      rclcpp::spin_some(node_->get_node_base_interface());
    } catch (const std::exception& e) {
      // When this node is already being spun by an executor, calling spin_some
      // here can throw (e.g. "node already added to an executor"). In that
      // runtime case, do not block inside callbacks; treat the request as
      // fire-and-forget to avoid crashing.
      RCLCPP_WARN(node_->get_logger(),
                  "SDO wait skipped (node already spinning?): %s", e.what());
      return true;
    }

    if ((node_->now() - time_start).seconds() > 1.0) {
      RCLCPP_WARN(node_->get_logger(), "SDO request timeout, index: %d", index);
      can_pub_->publish(*frame);
      time_start = node_->now();
      try_cont++;
    }
    if (try_cont > 5) {
      return false;
    }
  }
  if(is_wait_for_response) {
    RCLCPP_INFO(node_->get_logger(), "SDO request success, index: %d", index);
    RCLCPP_INFO(node_->get_logger(), "SDO wait time: %.3f seconds",
                (node_->now() - time_start).seconds());
  }

  return true;
}

bool ZLAC8015D::send_pdo(uint16_t cob_id, const std::vector<uint8_t>& data) {
  auto frame = std::make_unique<can_msgs::msg::Frame>();
  frame->id = cob_id;
  frame->dlc = data.size() > 8 ? 8 : data.size();

  for (size_t i = 0; i < frame->dlc; ++i) {
    frame->data[i] = data[i];
  }

  can_pub_->publish(std::move(frame));
  return true;
}

bool ZLAC8015D::send_nmt(uint8_t command) {
  auto frame = std::make_unique<can_msgs::msg::Frame>();
  frame->id = 0x000;
  frame->dlc = 2;
  frame->data[0] = command;
  frame->data[1] = node_id_;

  can_pub_->publish(std::move(frame));
  return true;
}

void ZLAC8015D::set_velocity_auto_feedback(uint16_t time_ms) {
  std::vector<uint8_t> data = {0, 0, 0, 0};
  // 清除映射
  if (send_sdo(ZLAC_TPD00_INDEX, 0x00, ZLAC_SDO_WRITE_1BYTE, data) == false) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to clear PDO mapping");
    return;
  }

  data = {0x20, 0x03, ZLAC_OD_ACTUAL_VELOCITY & 0xff,
          ZLAC_OD_ACTUAL_VELOCITY >> 8};
  if (send_sdo(ZLAC_TPD00_INDEX, 0x01, ZLAC_SDO_WRITE_4BYTE, data) ==
      false) {  // 映射实际速度
    RCLCPP_ERROR(node_->get_logger(), "Failed to set PDO speed mapping");
    return;
  }

  data = {0xff, 0x00, 0x00, 0x00};
  if (send_sdo(0x1800, 0x02, ZLAC_SDO_WRITE_1BYTE, data) ==
      false) {  // 设置 TPDO0 的传输方式为定时器触发
    RCLCPP_ERROR(node_->get_logger(), "Failed to set PDO transmission type");
    return;
  }

  uint16_t time_tmp = time_ms * 2;
  data = {(uint8_t)(time_tmp & 0x00ff), (uint8_t)(time_tmp >> 8), 0x00, 0x00};
  if (send_sdo(0x1800, 0x05, ZLAC_SDO_WRITE_2BYTE, data) ==
      false) {  // 设置定时器周期
    RCLCPP_ERROR(node_->get_logger(), "Failed to set PDO timer period");
    return;
  }

  data = {0x01, 0x00, 0, 0};
  if (send_sdo(ZLAC_TPD00_INDEX, 0x00, ZLAC_SDO_WRITE_1BYTE,
               data) == false) {  // 激活映射
    RCLCPP_ERROR(node_->get_logger(), "Failed to activate PDO mapping");
    return;
  }
}
void ZLAC8015D::set_torque_auto_feedback(uint16_t time_ms) {
  std::vector<uint8_t> data = {0, 0, 0, 0};
  // 清除映射
  if (send_sdo(ZLAC_TPD01_INDEX, 0x00, ZLAC_SDO_WRITE_1BYTE, data) == false) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to clear PDO mapping");
    return;
  }

  data = {0x20, 0x03, ZLAC_OD_ACTUAL_TORQUE & 0xff,
          ZLAC_OD_ACTUAL_TORQUE >> 8};
  if (send_sdo(ZLAC_TPD01_INDEX, 0x01, ZLAC_SDO_WRITE_4BYTE, data) ==
      false) {  // 映射实际速度
    RCLCPP_ERROR(node_->get_logger(), "Failed to set PDO speed mapping");
    return;
  }

  data = {0xff, 0x00, 0x00, 0x00};
  if (send_sdo(0x1801, 0x02, ZLAC_SDO_WRITE_1BYTE, data) ==
      false) {  // 设置 TPDO0 的传输方式为定时器触发
    RCLCPP_ERROR(node_->get_logger(), "Failed to set PDO transmission type");
    return;
  }

  uint16_t time_tmp = time_ms * 2;
  data = {(uint8_t)(time_tmp & 0x00ff), (uint8_t)(time_tmp >> 8), 0x00, 0x00};
  if (send_sdo(0x1801, 0x05, ZLAC_SDO_WRITE_2BYTE, data) ==
      false) {  // 设置定时器周期
    RCLCPP_ERROR(node_->get_logger(), "Failed to set PDO timer period");
    return;
  }

  data = {0x01, 0x00, 0, 0};
  if (send_sdo(ZLAC_TPD01_INDEX, 0x00, ZLAC_SDO_WRITE_1BYTE,
               data) == false) {  // 激活映射
    RCLCPP_ERROR(node_->get_logger(), "Failed to activate PDO mapping");
    return;
  }
}

void ZLAC8015D::set_acceleration(uint32_t acceleration) {
  std::vector<uint8_t> data = {
      static_cast<uint8_t>(acceleration & 0xFF),
      static_cast<uint8_t>((acceleration >> 8) & 0xFF),
      static_cast<uint8_t>((acceleration >> 16) & 0xFF),
      static_cast<uint8_t>((acceleration >> 24) & 0xFF)};
  if (!send_sdo(ZLAC_OD_ACCELERATION, 0x01, ZLAC_SDO_WRITE_4BYTE, data)) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to set left acceleration");
    return;
  }
  if (!send_sdo(ZLAC_OD_ACCELERATION, 0x02, ZLAC_SDO_WRITE_4BYTE, data)) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to set right acceleration");
    return;
  }
}

void ZLAC8015D::set_deceleration(uint32_t deceleration) {
  std::vector<uint8_t> data = {
      static_cast<uint8_t>(deceleration & 0xFF),
      static_cast<uint8_t>((deceleration >> 8) & 0xFF),
      static_cast<uint8_t>((deceleration >> 16) & 0xFF),
      static_cast<uint8_t>((deceleration >> 24) & 0xFF)};
  if (!send_sdo(ZLAC_OD_DECELERATION, 0x01, ZLAC_SDO_WRITE_4BYTE, data)) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to set left deceleration");
    return;
  }
  if (!send_sdo(ZLAC_OD_DECELERATION, 0x02, ZLAC_SDO_WRITE_4BYTE, data)) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to set right deceleration");
    return;
  }
}

// -------------------- 获取驱动器模式反馈 --------------------
bool ZLAC8015D::get_mode_feedback() {
  std::vector<uint8_t> data;
  if (send_sdo(0x6061, 0x00, ZLAC_SDO_WRITE_1BYTE, data, true) == false) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to read mode feedback");
    return false;
  }
  current_mode_ = data[0];
  return true;
}

// -------------------- 状态字解析 --------------------
std::string ZLAC8015D::parse_status_word(uint16_t status) {
  std::ostringstream ss;
  ss << "StatusWord=0x" << std::hex << status << " [";
  if (status & (1 << 5))
    ss << "NotQuickStop ";
  else
    ss << "QuickStop ";
  if (status & (1 << 10)) ss << "TargetReached ";
  if (status & (1 << 12)) ss << "ZeroSpeed ";
  if (status & (1 << 14)) ss << "Running ";
  if (status & (1 << 15)) ss << "ExternalStop ";
  ss << "]";
  return ss.str();
}

// -------------------- 故障码解析 --------------------
std::string ZLAC8015D::parse_error_code(uint32_t error) {
  if (error == 0) return "No Error";

  std::ostringstream ss;
  uint16_t left = error & 0xFFFF;
  uint16_t right = (error >> 16) & 0xFFFF;

  auto decode = [](uint16_t code) {
    switch (code) {
      case 0x0001:
        return "Over Voltage";
      case 0x0002:
        return "Under Voltage";
      case 0x0004:
        return "Over Current";
      case 0x0008:
        return "Overload";
      case 0x0020:
        return "Encoder Error";
      case 0x0400:
        return "Motor Over Temp";
      case 0x0800:
        return "Encoder Fault";
      case 0x2000:
        return "Speed Command Error";
      default:
        return "Unknown Error";
    }
  };

  if (left) ss << "Left: " << decode(left) << "; ";
  if (right) ss << "Right: " << decode(right) << "; ";
  return ss.str();
}
