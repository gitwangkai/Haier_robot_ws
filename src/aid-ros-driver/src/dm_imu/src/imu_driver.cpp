#include "dm_imu/imu_driver.h"

namespace dmbot_serial {
FlowControl get_flow_control(const std::string &flow_control_str) {
  if (flow_control_str == "none") {
    return FlowControl::NONE;
  } else if (flow_control_str == "hardware") {
    return FlowControl::HARDWARE;
  } else if (flow_control_str == "software") {
    return FlowControl::SOFTWARE;
  }

  throw std::invalid_argument("Invalid flow control");
}

Parity get_parity(const std::string &parity_str) {
  if (parity_str == "none") {
    return Parity::NONE;
  } else if (parity_str == "odd") {
    return Parity::ODD;
  } else if (parity_str == "even") {
    return Parity::EVEN;
  }

  throw std::invalid_argument("Invalid parity");
}

StopBits get_stop_bits(const std::string &stop_bits_str) {
  if (stop_bits_str == "1") {
    return StopBits::ONE;
  } else if (stop_bits_str == "1.5") {
    return StopBits::ONE_POINT_FIVE;
  } else if (stop_bits_str == "2") {
    return StopBits::TWO;
  }

  throw std::invalid_argument("Invalid stop bits");
}
void DmImu::imu_data_receive_prepare(uint8_t data) {
  static uint8_t RxBuffer[256];
  static uint8_t _data_len = 0, _data_cnt = 0;
  static uint8_t state = 0;

  if (state == 0 && data == 0x55) {
    state = 1;
    RxBuffer[0] = data;
  } else if (state == 1 && data == 0xAA) {
    state = 2;
    RxBuffer[1] = data;
  } else if (state == 2 && (data == 1 || data == 2)) {
    state = 3;
    RxBuffer[2] = data;
  } else if (state == 3 && data < 5) {
    state = 4;
    RxBuffer[3] = data;
    if (data == 0x01 || data == 0x02 || data == 0x03) {
      _data_len = 14;
    } else if (data == 0x04) {
      _data_len = 18;
    } else {
      state = 0;
    }
    _data_cnt = 0;
  } else if (state == 4 && _data_len > 0) {
    _data_len--;
    RxBuffer[4 + _data_cnt++] = data;
    if (_data_len == 0) state = 5;
  } else if (state == 5) {
    state = 0;
    RxBuffer[4 + _data_cnt] = data;
    process_imu_data((const uint8_t *)RxBuffer, _data_cnt + 5);

  } else
    state = 0;
}

void DmImu::get_imu_data_thread() {
  auto port = serial_driver_->port();
  std::vector<uint8_t> data;
  data.resize(1024);

  while (rclcpp::ok() && !stop_thread_) {
    auto size_data = port->receive(data);
    for (size_t i = 0; i < size_data; i++) {
      imu_data_receive_prepare(data[i]);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

void DmImu::async_receive_message() {
  auto port = serial_driver_->port();

  rec_thread = std::thread(&DmImu::get_imu_data_thread, this);
}

DmImu::DmImu(const rclcpp::NodeOptions &options) : Node("dm_imu", options) {
  this->declare_parameter<std::string>("port", "/dev/ttyHS1");
  this->declare_parameter<int>("baud", 921600);
  this->declare_parameter<std::string>("flow_control", "none");
  this->declare_parameter<std::string>("parity", "none");
  this->declare_parameter<std::string>("stop_bits", "1");

  imu_serial_port = this->get_parameter("port").as_string();
  imu_seial_baud = this->get_parameter("baud").as_int();

  imu_msgs.header.frame_id = "imu_link";

  init_imu_serial();  // 初始化串口

  imu_pub_[0] = this->create_publisher<sensor_msgs::msg::Imu>("imu1/data", 2);
  imu_pub_[1] = this->create_publisher<sensor_msgs::msg::Imu>("imu2/data", 2);
  // imu_pose_pub_ =
  //     this->create_publisher<geometry_msgs::msg::PoseStamped>("pose", 100);
  // euler2_pub_ =
  //     this->create_publisher<std_msgs::msg::Float64MultiArray>("dm/imu", 9);
  // tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

  // enter_setting_mode();
  // rclcpp::sleep_for(10ms);

  // turn_on_accel();
  // rclcpp::sleep_for(10ms);

  // turn_on_gyro();
  // rclcpp::sleep_for(10ms);

  // turn_on_euler();
  // rclcpp::sleep_for(10ms);

  // turn_off_quat();
  // rclcpp::sleep_for(10ms);

  // set_output_1000HZ();
  // rclcpp::sleep_for(10ms);

  // save_imu_para();
  // rclcpp::sleep_for(10ms);

  // exit_setting_mode();
  // rclcpp::sleep_for(100ms);

  async_receive_message();

  RCLCPP_INFO(this->get_logger(), "imu init complete");
}

DmImu::~DmImu() {
  RCLCPP_INFO(this->get_logger(), "enter ~DmImu()");

  stop_thread_ = true;

  if (rec_thread.joinable()) {
    rec_thread.join();
  }

  if (serial_driver_) {
    try {
      std::lock_guard<std::mutex> lock(*serial_mutex_);
      serial_driver_->port()->close();
    } catch (const std::exception &ex) {
      RCLCPP_ERROR(this->get_logger(), "Error closing serial port: %s",
                   ex.what());
    }
  }
}
void DmImu::send_command(const std::vector<uint8_t> &cmd) {
  if (!serial_driver_ || !serial_driver_->port()->is_open()) {
    RCLCPP_WARN(this->get_logger(),
                "Serial port not open, cannot send command");
    return;
  }

  try {
    std::lock_guard<std::mutex> lock(*serial_mutex_);
    serial_driver_->port()->send(cmd);
  } catch (const std::exception &e) {
    RCLCPP_ERROR(this->get_logger(), "Serial write error: %s", e.what());
  }
}

void DmImu::init_imu_serial() {
  const auto fc =
      get_flow_control(this->get_parameter("flow_control").as_string());
  const auto pt = get_parity(this->get_parameter("parity").as_string());
  const auto sb = get_stop_bits(this->get_parameter("stop_bits").as_string());
  SerialPortConfig serial_config(imu_seial_baud, fc, pt, sb);
  try {
    io_context_ = std::make_shared<IoContext>(1);
    serial_driver_ = std::make_unique<SerialDriver>(*io_context_);
    serial_driver_->init_port(imu_serial_port, serial_config);
    serial_driver_->port()->open();
    serial_mutex_ = std::make_shared<std::mutex>();
    RCLCPP_INFO(this->get_logger(), "Initialized serial driver for %s",
                imu_serial_port.c_str());
  } catch (const std::exception &ex) {
    RCLCPP_ERROR(this->get_logger(), "Error creating serial driver: %s",
                 ex.what());
    throw;
  }
}

void DmImu::enter_setting_mode() {
  std::vector<uint8_t> txbuf = {0xAA, 0x06, 0x01, 0x0D};

  {
    send_command(txbuf);
    rclcpp::sleep_for(10ms);
  }
}

void DmImu::turn_on_accel() {
  std::vector<uint8_t> txbuf = {0xAA, 0x01, 0x14, 0x0D};

  {
    send_command(txbuf);
    rclcpp::sleep_for(10ms);
  }
}

void DmImu::turn_on_gyro() {
  std::vector<uint8_t> txbuf = {0xAA, 0x01, 0x15, 0x0D};

  {
    send_command(txbuf);
    rclcpp::sleep_for(10ms);
  }
}

void DmImu::turn_on_euler() {
  std::vector<uint8_t> txbuf = {0xAA, 0x01, 0x16, 0x0D};

  {
    send_command(txbuf);
    rclcpp::sleep_for(10ms);
  }
}

void DmImu::turn_off_quat() {
  std::vector<uint8_t> txbuf = {0xAA, 0x01, 0x07, 0x0D};

  {
    send_command(txbuf);
    rclcpp::sleep_for(10ms);
  }
}

void DmImu::set_output_1000HZ() {
  std::vector<uint8_t> txbuf = {0xAA, 0x02, 0x01, 0x00, 0x0D};

  {
    send_command(txbuf);
    rclcpp::sleep_for(10ms);
  }
}

void DmImu::save_imu_para() {
  std::vector<uint8_t> txbuf = {0xAA, 0x03, 0x01, 0x0D};

  {
    send_command(txbuf);
    rclcpp::sleep_for(10ms);
  }
}

void DmImu::exit_setting_mode() {
  std::vector<uint8_t> txbuf = {0xAA, 0x06, 0x00, 0x0D};

  {
    send_command(txbuf);
    rclcpp::sleep_for(10ms);
  }
}

void DmImu::restart_imu() {
  std::vector<uint8_t> txbuf = {0xAA, 0x00, 0x00, 0x0D};

  {
    send_command(txbuf);
    rclcpp::sleep_for(10ms);
  }
}
void DmImu::process_imu_data(const uint8_t *data, size_t size) {
  IMU_Vector4_Frame vector4_data;
  if (data[3] == 4) {
    std::memcpy(&vector4_data, data, sizeof(IMU_Vector4_Frame));
    return;
  } else {
    std::memcpy(&receive_data, data, sizeof(IMU_Vector3_Frame));

  }

  // Verify frame headers
  int imu_index = 0;
  if (receive_data.slave_id1 == 0x01) {
    imu_index = 0;
  } else if (receive_data.slave_id1 == 0x02) {
    imu_index = 1;
  }

  // Process data if CRC checks pass
  if (Get_CRC16((uint8_t *)(&receive_data.FrameHeader1), 16) ==
      receive_data.crc1) {
    if (receive_data.reg == 1) {
      this->imu_data[imu_index].accx = *((float *)(&receive_data.x_u32));
      this->imu_data[imu_index].accy = *((float *)(&receive_data.y_u32));
      this->imu_data[imu_index].accz = *((float *)(&receive_data.z_u32));
    } else if (receive_data.reg == 2) {
      this->imu_data[imu_index].gyrox = *((float *)(&receive_data.x_u32));
      this->imu_data[imu_index].gyroy = *((float *)(&receive_data.y_u32));
      this->imu_data[imu_index].gyroz = *((float *)(&receive_data.z_u32));
    } else if (receive_data.reg == 3) {
      this->imu_data[imu_index].roll = *((float *)(&receive_data.x_u32));
      this->imu_data[imu_index].pitch = *((float *)(&receive_data.y_u32));
      this->imu_data[imu_index].yaw = *((float *)(&receive_data.z_u32));
      publish_imu_data(this->imu_data[imu_index], receive_data.slave_id1);
    }
  }
}

void DmImu::publish_imu_data(IMU_Data imu_data, int imu_id) {
  // Publish IMU message
  imu_msgs.header.stamp = this->now();
  imu_msgs.header.frame_id = "imu_link" + std::to_string(imu_id);

  // Convert Euler angles to quaternion
  tf2::Quaternion q;
  q.setRPY(imu_data.roll / 180.0 * M_PI, imu_data.pitch / 180.0 * M_PI,
           imu_data.yaw / 180.0 * M_PI);
  imu_msgs.orientation.x = q.x();
  imu_msgs.orientation.y = q.y();
  imu_msgs.orientation.z = q.z();
  imu_msgs.orientation.w = q.w();

  imu_msgs.angular_velocity.x = imu_data.gyrox;
  imu_msgs.angular_velocity.y = imu_data.gyroy;
  imu_msgs.angular_velocity.z = imu_data.gyroz;

  imu_msgs.linear_acceleration.x = imu_data.accx;
  imu_msgs.linear_acceleration.y = imu_data.accy;
  imu_msgs.linear_acceleration.z = imu_data.accz;

  if (imu_id == 1)
    imu_pub_[0]->publish(imu_msgs);
  else if (imu_id == 2)
    imu_pub_[1]->publish(imu_msgs);

  // // Publish pose message
  // auto pose = std::make_unique<geometry_msgs::msg::PoseStamped>();
  // pose->header.frame_id = "imu_link";
  // pose->header.stamp = imu_msgs.header.stamp;
  // pose->pose.orientation = imu_msgs.orientation;
  // imu_pose_pub_->publish(std::move(pose));

  // // Publish Euler angles
  // auto euler_msg = std::make_unique<std_msgs::msg::Float64MultiArray>();
  // euler_msg->data.resize(9);
  // euler_msg->data[0] = imu_data.gyrox;
  // euler_msg->data[1] = imu_data.gyroy;
  // euler_msg->data[2] = imu_data.gyroz;
  // euler_msg->data[3] = imu_data.accx;
  // euler_msg->data[4] = imu_data.accy;
  // euler_msg->data[5] = imu_data.accz;
  // euler_msg->data[6] = imu_data.roll / 180.0 * M_PI;
  // euler_msg->data[7] = imu_data.pitch / 180.0 * M_PI;
  // euler_msg->data[8] = imu_data.yaw / 180.0 * M_PI;
  // euler2_pub_->publish(std::move(euler_msg));
}

}  // namespace dmbot_serial

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(dmbot_serial::DmImu)