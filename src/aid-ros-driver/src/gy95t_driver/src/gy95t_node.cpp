#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <tf2/LinearMath/Quaternion.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/temperature.hpp>

#include <serial_driver/serial_driver.hpp>

using namespace std::chrono_literals;
using namespace drivers::serial_driver;

namespace {

uint8_t checksum8(const std::vector<uint8_t> &bytes)
{
  uint32_t sum = 0;
  for (auto b : bytes) {
    sum += b;
  }
  return static_cast<uint8_t>(sum & 0xFF);
}

std::vector<uint8_t> buildReadFrame(uint8_t id, uint8_t start_reg, uint8_t count)
{
  std::vector<uint8_t> frame;
  frame.reserve(5);
  frame.push_back(id);
  frame.push_back(0x03);
  frame.push_back(start_reg);
  frame.push_back(count);
  frame.push_back(checksum8(frame));
  return frame;
}

std::vector<uint8_t> buildWriteFrame(uint8_t id, uint8_t reg, const std::vector<uint8_t> &data)
{
  std::vector<uint8_t> frame;
  frame.reserve(4 + data.size());
  frame.push_back(id);
  frame.push_back(0x06);
  frame.push_back(reg);
  frame.insert(frame.end(), data.begin(), data.end());
  frame.push_back(checksum8(frame));
  return frame;
}

int16_t s16_le(uint8_t lo, uint8_t hi)
{
  uint16_t u = static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8) | lo);
  return static_cast<int16_t>(u);
}

double deg2rad(double deg) { return deg * M_PI / 180.0; }

struct Gy95tSample
{
  int16_t acc_x{0}, acc_y{0}, acc_z{0};
  int16_t gyro_x{0}, gyro_y{0}, gyro_z{0};
  double roll_deg{0.0}, pitch_deg{0.0}, yaw_deg{0.0};
  uint8_t level{0};
  double temp_c{0.0};
  int16_t mag_x{0}, mag_y{0}, mag_z{0};
};

bool parseRead08_22(const std::vector<uint8_t> &data, Gy95tSample &out)
{
  // expected registers 0x08..0x22 inclusive => 27 bytes
  if (data.size() < 0x1B) {
    return false;
  }

  auto idx = [](uint8_t reg) -> size_t { return static_cast<size_t>(reg - 0x08); };

  out.acc_x = s16_le(data[idx(0x08)], data[idx(0x09)]);
  out.acc_y = s16_le(data[idx(0x0A)], data[idx(0x0B)]);
  out.acc_z = s16_le(data[idx(0x0C)], data[idx(0x0D)]);

  out.gyro_x = s16_le(data[idx(0x0E)], data[idx(0x0F)]);
  out.gyro_y = s16_le(data[idx(0x10)], data[idx(0x11)]);
  out.gyro_z = s16_le(data[idx(0x12)], data[idx(0x13)]);

  out.roll_deg = static_cast<double>(s16_le(data[idx(0x14)], data[idx(0x15)])) / 100.0;
  out.pitch_deg = static_cast<double>(s16_le(data[idx(0x16)], data[idx(0x17)])) / 100.0;
  out.yaw_deg = static_cast<double>(s16_le(data[idx(0x18)], data[idx(0x19)])) / 100.0;

  out.level = data[idx(0x1A)];
  out.temp_c = static_cast<double>(s16_le(data[idx(0x1B)], data[idx(0x1C)])) / 100.0;

  out.mag_x = s16_le(data[idx(0x1D)], data[idx(0x1E)]);
  out.mag_y = s16_le(data[idx(0x1F)], data[idx(0x20)]);
  out.mag_z = s16_le(data[idx(0x21)], data[idx(0x22)]);
  return true;
}

}  // namespace

class Gy95tNode : public rclcpp::Node
{
public:
  Gy95tNode() : Node("gy95t_node")
  {
    // Parameters (aligned with uart_ultrasonics style)
    this->declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
    this->declare_parameter<int>("baud_rate", 115200);
    this->declare_parameter<std::string>("flow_control", "none");
    this->declare_parameter<std::string>("parity", "none");
    this->declare_parameter<std::string>("stop_bits", "1");

    this->declare_parameter<int>("device_id", 0xA4);
    this->declare_parameter<std::string>("output_mode", "query");  // query|continuous
    this->declare_parameter<double>("publish_rate", 100.0);
    this->declare_parameter<int>("response_timeout_ms", 50);

    this->declare_parameter<bool>("configure_device", true);
    this->declare_parameter<bool>("set_output_format_ascii", false);
    this->declare_parameter<bool>("set_output_mode_query", true);
    this->declare_parameter<int>("set_update_rate", 2);

    this->declare_parameter<std::string>("frame_id", "imu_link");
    this->declare_parameter<std::string>("imu_topic", "imu/data");
    this->declare_parameter<std::string>("mag_topic", "imu/mag");
    this->declare_parameter<std::string>("temp_topic", "imu/temperature");
    this->declare_parameter<bool>("publish_mag", true);
    this->declare_parameter<bool>("publish_temp", true);

    this->declare_parameter<double>("accel_range_g", 16.0);
    this->declare_parameter<double>("gyro_range_dps", 2000.0);

    serial_port_ = this->get_parameter("serial_port").as_string();
    baud_rate_ = this->get_parameter("baud_rate").as_int();
    frame_id_ = this->get_parameter("frame_id").as_string();
    imu_topic_ = this->get_parameter("imu_topic").as_string();
    mag_topic_ = this->get_parameter("mag_topic").as_string();
    temp_topic_ = this->get_parameter("temp_topic").as_string();

    output_mode_ = this->get_parameter("output_mode").as_string();
    publish_rate_ = this->get_parameter("publish_rate").as_double();
    response_timeout_ms_ = this->get_parameter("response_timeout_ms").as_int();
    publish_mag_ = this->get_parameter("publish_mag").as_bool();
    publish_temp_ = this->get_parameter("publish_temp").as_bool();
    accel_range_g_ = this->get_parameter("accel_range_g").as_double();
    gyro_range_dps_ = this->get_parameter("gyro_range_dps").as_double();

    device_id_ = this->get_parameter("device_id").as_int() & 0xFF;

    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(imu_topic_, 10);
    if (publish_mag_) {
      mag_pub_ = this->create_publisher<sensor_msgs::msg::MagneticField>(mag_topic_, 10);
    }
    if (publish_temp_) {
      temp_pub_ = this->create_publisher<sensor_msgs::msg::Temperature>(temp_topic_, 10);
    }

    initSerial();
    asyncReceive();

    if (this->get_parameter("configure_device").as_bool()) {
      configureDevice();
    }

    if (output_mode_ == "query") {
      auto period = std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate_));
      timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::milliseconds>(period),
        std::bind(&Gy95tNode::pollOnce, this));
    }

    RCLCPP_INFO(this->get_logger(), "GY95T node started: port=%s baud=%d id=0x%02X mode=%s",
      serial_port_.c_str(), baud_rate_, device_id_, output_mode_.c_str());
  }

  ~Gy95tNode() override
  {
    stop_thread_.store(true);
    if (rec_thread_.joinable()) {
      rec_thread_.join();
    }
    closeSerial();
  }

private:
  struct ExpectedResponse
  {
    uint8_t func{0};
    uint8_t reg_or_start{0};
    uint8_t count{0};
  };

  static uint8_t parseHexByte(const std::string &s, uint8_t def)
  {
    try {
      size_t idx = 0;
      int base = 10;
      if (s.rfind("0x", 0) == 0 || s.rfind("0X", 0) == 0) {
        base = 16;
      }
      auto v = std::stoul(s, &idx, base);
      (void)idx;
      return static_cast<uint8_t>(v & 0xFF);
    } catch (...) {
      return def;
    }
  }

  FlowControl getFlowControl(const std::string &flow_control_str)
  {
    if (flow_control_str == "none") return FlowControl::NONE;
    if (flow_control_str == "hardware") return FlowControl::HARDWARE;
    if (flow_control_str == "software") return FlowControl::SOFTWARE;
    throw std::invalid_argument("Invalid flow control");
  }

  Parity getParity(const std::string &parity_str)
  {
    if (parity_str == "none") return Parity::NONE;
    if (parity_str == "odd") return Parity::ODD;
    if (parity_str == "even") return Parity::EVEN;
    throw std::invalid_argument("Invalid parity");
  }

  StopBits getStopBits(const std::string &stop_bits_str)
  {
    if (stop_bits_str == "1") return StopBits::ONE;
    if (stop_bits_str == "1.5") return StopBits::ONE_POINT_FIVE;
    if (stop_bits_str == "2") return StopBits::TWO;
    throw std::invalid_argument("Invalid stop bits");
  }

  void initSerial()
  {
    const auto fc = getFlowControl(this->get_parameter("flow_control").as_string());
    const auto pt = getParity(this->get_parameter("parity").as_string());
    const auto sb = getStopBits(this->get_parameter("stop_bits").as_string());
    SerialPortConfig cfg(baud_rate_, fc, pt, sb);

    try {
      io_context_ = std::make_shared<IoContext>(1);
      serial_driver_ = std::make_unique<SerialDriver>(*io_context_);
      serial_driver_->init_port(serial_port_, cfg);
      serial_driver_->port()->open();
      serial_mutex_ = std::make_shared<std::mutex>();
      RCLCPP_INFO(this->get_logger(), "Initialized serial driver for %s", serial_port_.c_str());
    } catch (const std::exception &ex) {
      RCLCPP_ERROR(this->get_logger(), "Error creating serial driver: %s", ex.what());
      throw;
    }
  }

  void closeSerial()
  {
    if (!serial_driver_) {
      return;
    }
    try {
      std::lock_guard<std::mutex> lock(*serial_mutex_);
      if (serial_driver_->port() && serial_driver_->port()->is_open()) {
        serial_driver_->port()->close();
      }
    } catch (const std::exception &ex) {
      RCLCPP_WARN(this->get_logger(), "Error closing serial port: %s", ex.what());
    }
  }

  void asyncReceive()
  {
    rec_thread_ = std::thread(&Gy95tNode::receiveThread, this);
  }

  void receiveThread()
  {
    auto port = serial_driver_->port();
    std::vector<uint8_t> data;
    data.resize(1024);

    while (rclcpp::ok() && !stop_thread_.load()) {
      try {
        auto n = port->receive(data);
        for (size_t i = 0; i < n; i++) {
          onByte(data[i]);
        }
      } catch (const std::exception &e) {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Serial receive error: %s", e.what());
      }
      std::this_thread::sleep_for(1ms);
    }
  }

  // Frame format:
  //  Read request:  [ID][0x03][start][count][cs]
  //  Read response: [ID][0x03][start][count][data...][cs]
  //  Write request: [ID][0x06][reg][data...][cs]
  //  Write response: echo request
  //  Error: [ID][0x83|0x86][code][cs]
  void onByte(uint8_t b)
  {
    switch (rx_state_) {
      case 0:  // wait ID
        if (b == device_id_) {
          rx_buf_.clear();
          rx_buf_.push_back(b);
          rx_state_ = 1;
        }
        break;
      case 1:  // function
        rx_buf_.push_back(b);
        rx_func_ = b;
        if (rx_func_ == 0x03 || rx_func_ == 0x06) {
          rx_state_ = 2;
        } else if (rx_func_ == 0x83 || rx_func_ == 0x86) {
          rx_state_ = 100;  // error needs 2 more bytes: code + cs
        } else {
          rx_state_ = 0;
        }
        break;
      case 2:  // start_reg or reg
        rx_buf_.push_back(b);
        rx_reg_ = b;
        rx_state_ = 3;
        break;
      case 3:  // count (read) or first data byte (write)
        rx_buf_.push_back(b);
        if (rx_func_ == 0x03) {
          rx_count_ = b;
          rx_data_.clear();
          rx_expected_data_len_ = rx_count_;
          rx_state_ = (rx_expected_data_len_ == 0) ? 5 : 4;
        } else {
          // write: for our usage, we expect 1-byte payload replies (echo). If user writes multiple bytes, we accept up to 4.
          rx_data_.clear();
          rx_data_.push_back(b);
          rx_expected_data_len_ = 1;
          rx_state_ = 5;
        }
        break;
      case 4:  // read data bytes
        rx_buf_.push_back(b);
        rx_data_.push_back(b);
        if (rx_data_.size() >= rx_expected_data_len_) {
          rx_state_ = 5;
        }
        break;
      case 5:  // checksum
        rx_buf_.push_back(b);
        finalizeFrame();
        rx_state_ = 0;
        break;
      case 100:  // error code
        rx_buf_.push_back(b);
        rx_state_ = 101;
        break;
      case 101:  // error checksum
        rx_buf_.push_back(b);
        finalizeFrame();
        rx_state_ = 0;
        break;
      default:
        rx_state_ = 0;
        break;
    }
  }

  void finalizeFrame()
  {
    if (rx_buf_.size() < 3) {
      return;
    }
    uint8_t cs = rx_buf_.back();
    std::vector<uint8_t> no_cs(rx_buf_.begin(), rx_buf_.end() - 1);
    if (checksum8(no_cs) != cs) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "GY95T checksum mismatch");
      return;
    }

    // Notify waiting request only if it matches expectation
    bool matched = false;
    {
      std::lock_guard<std::mutex> lk(resp_mutex_);
      if (waiting_ && expected_.has_value()) {
        const auto &e = expected_.value();
        if (rx_buf_.size() >= 3 && rx_buf_[1] == e.func) {
          if (e.func == 0x03) {
            // [ID][0x03][start][count]...
            if (rx_buf_.size() >= 4 && rx_buf_[2] == e.reg_or_start && rx_buf_[3] == e.count) {
              matched = true;
            }
          } else if (e.func == 0x06) {
            // [ID][0x06][reg]...
            if (rx_buf_[2] == e.reg_or_start) {
              matched = true;
            }
          } else if (e.func == 0x83 || e.func == 0x86) {
            matched = true;
          }
        }
      }

      if (matched) {
        last_frame_ = rx_buf_;
        waiting_ = false;
        expected_.reset();
      }
    }
    if (matched) {
      resp_cv_.notify_all();
    }

    // Continuous mode: publish immediately on read frames
    if (output_mode_ == "continuous" && rx_buf_.size() >= 6 && rx_buf_[1] == 0x03) {
      handleReadResponse(rx_buf_);
    }
  }

  bool sendAndWait(const std::vector<uint8_t> &tx, int timeout_ms)
  {
    if (tx.size() < 3) {
      return false;
    }
    ExpectedResponse exp;
    exp.func = tx[1];
    exp.reg_or_start = tx[2];
    exp.count = (tx[1] == 0x03 && tx.size() >= 4) ? tx[3] : 0;
    {
      std::lock_guard<std::mutex> lk(resp_mutex_);
      waiting_ = true;
      last_frame_.reset();
      expected_ = exp;
    }

    try {
      std::lock_guard<std::mutex> lock(*serial_mutex_);
      serial_driver_->port()->send(tx);
    } catch (const std::exception &e) {
      RCLCPP_ERROR(this->get_logger(), "Serial send error: %s", e.what());
      return false;
    }

    std::unique_lock<std::mutex> lk(resp_mutex_);
    bool ok = resp_cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), [&]() { return !waiting_; });
    if (!ok) {
      expected_.reset();
    }
    return ok && last_frame_.has_value();
  }

  void configureDevice()
  {
    // 0x04 output format: 0 hex, 1 ascii
    bool ascii = this->get_parameter("set_output_format_ascii").as_bool();
    auto wfmt = buildWriteFrame(device_id_, 0x04, {static_cast<uint8_t>(ascii ? 0x01 : 0x00)});
    (void)sendAndWait(wfmt, response_timeout_ms_);

    // 0x02 update rate (0..3)
    int rate = this->get_parameter("set_update_rate").as_int();
    uint8_t rate_u8 = static_cast<uint8_t>(std::max(0, std::min(3, rate)));
    auto wrate = buildWriteFrame(device_id_, 0x02, {rate_u8});
    (void)sendAndWait(wrate, response_timeout_ms_);

    // 0x03 output mode: 0 continuous, 1 query
    bool set_query = this->get_parameter("set_output_mode_query").as_bool();
    auto wmode = buildWriteFrame(device_id_, 0x03, {static_cast<uint8_t>(set_query ? 0x01 : 0x00)});
    (void)sendAndWait(wmode, response_timeout_ms_);
  }

  void pollOnce()
  {
    // read 0x08..0x22 => start 0x08, count 0x1B
    auto tx = buildReadFrame(device_id_, 0x08, 0x1B);
    if (!sendAndWait(tx, response_timeout_ms_)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "GY95T read timeout");
      return;
    }
    std::optional<std::vector<uint8_t>> frame;
    {
      std::lock_guard<std::mutex> lk(resp_mutex_);
      frame = last_frame_;
    }
    if (!frame.has_value()) {
      return;
    }
    handleReadResponse(frame.value());
  }

  void handleReadResponse(const std::vector<uint8_t> &frame)
  {
    if (frame.size() < 6) {
      return;
    }
    if (frame[0] != device_id_) {
      return;
    }
    uint8_t func = frame[1];
    if (func == 0x83) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "GY95T read error");
      return;
    }
    if (func != 0x03) {
      return;
    }
    uint8_t start = frame[2];
    uint8_t count = frame[3];
    if (frame.size() != static_cast<size_t>(5 + count)) {
      // ID + func + start + count + data(count) + cs
      return;
    }
    std::vector<uint8_t> data(frame.begin() + 4, frame.end() - 1);

    if (start == 0x08 && count >= 0x1B) {
      Gy95tSample s;
      if (!parseRead08_22(data, s)) {
        return;
      }
      publishSample(s);
    }
  }

  void publishSample(const Gy95tSample &s)
  {
    auto stamp = this->now();
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = stamp;
    imu.header.frame_id = frame_id_;

    // Orientation from Euler angles (degrees)
    tf2::Quaternion q;
    q.setRPY(deg2rad(s.roll_deg), deg2rad(s.pitch_deg), deg2rad(s.yaw_deg));
    imu.orientation.x = q.x();
    imu.orientation.y = q.y();
    imu.orientation.z = q.z();
    imu.orientation.w = q.w();

    // Convert raw to SI using configured ranges
    // Assume raw spans full-scale: [-32768,32767] -> [-range, +range]
    double accel_scale = (accel_range_g_ * 9.80665) / 32768.0;
    double gyro_scale = deg2rad(gyro_range_dps_) / 32768.0;

    imu.linear_acceleration.x = static_cast<double>(s.acc_x) * accel_scale;
    imu.linear_acceleration.y = static_cast<double>(s.acc_y) * accel_scale;
    imu.linear_acceleration.z = static_cast<double>(s.acc_z) * accel_scale;

    imu.angular_velocity.x = static_cast<double>(s.gyro_x) * gyro_scale;
    imu.angular_velocity.y = static_cast<double>(s.gyro_y) * gyro_scale;
    imu.angular_velocity.z = static_cast<double>(s.gyro_z) * gyro_scale;

    // Unknown covariances
    imu.orientation_covariance[0] = -1.0;
    imu.angular_velocity_covariance[0] = -1.0;
    imu.linear_acceleration_covariance[0] = -1.0;

    imu_pub_->publish(imu);

    if (publish_mag_ && mag_pub_) {
      sensor_msgs::msg::MagneticField mag;
      mag.header.stamp = stamp;
      mag.header.frame_id = frame_id_;
      // raw units are not specified (likely LSB); publish raw as Tesla-scaled placeholder (set to 0). Keep in microtesla-ish scale.
      // If you know the sensor scale, replace this conversion.
      mag.magnetic_field.x = static_cast<double>(s.mag_x) * 1e-6;
      mag.magnetic_field.y = static_cast<double>(s.mag_y) * 1e-6;
      mag.magnetic_field.z = static_cast<double>(s.mag_z) * 1e-6;
      mag.magnetic_field_covariance[0] = -1.0;
      mag_pub_->publish(mag);
    }

    if (publish_temp_ && temp_pub_) {
      sensor_msgs::msg::Temperature t;
      t.header.stamp = stamp;
      t.header.frame_id = frame_id_;
      t.temperature = s.temp_c;
      t.variance = 0.0;
      temp_pub_->publish(t);
    }
  }

  // ROS
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr temp_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // Params
  std::string serial_port_;
  int baud_rate_{115200};
  uint8_t device_id_{0xA4};
  std::string output_mode_{"query"};
  double publish_rate_{100.0};
  int response_timeout_ms_{50};
  std::string frame_id_;
  std::string imu_topic_;
  std::string mag_topic_;
  std::string temp_topic_;
  bool publish_mag_{true};
  bool publish_temp_{true};
  double accel_range_g_{16.0};
  double gyro_range_dps_{2000.0};

  // serial
  std::shared_ptr<IoContext> io_context_;
  std::unique_ptr<SerialDriver> serial_driver_;
  std::shared_ptr<std::mutex> serial_mutex_;

  // RX thread
  std::thread rec_thread_;
  std::atomic<bool> stop_thread_{false};

  // frame state machine
  int rx_state_{0};
  uint8_t rx_func_{0};
  uint8_t rx_reg_{0};
  uint8_t rx_count_{0};
  size_t rx_expected_data_len_{0};
  std::vector<uint8_t> rx_buf_;
  std::vector<uint8_t> rx_data_;

  // request/response sync
  std::mutex resp_mutex_;
  std::condition_variable resp_cv_;
  bool waiting_{false};
  std::optional<std::vector<uint8_t>> last_frame_;
  std::optional<ExpectedResponse> expected_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Gy95tNode>());
  rclcpp::shutdown();
  return 0;
}
