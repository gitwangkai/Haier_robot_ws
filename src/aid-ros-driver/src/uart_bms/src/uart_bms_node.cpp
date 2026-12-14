#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include <serial_driver/serial_driver.hpp>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <future>
#include <mutex>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>
#include <string>
#include <sstream>
#include <stdexcept>

using namespace std::chrono_literals;
using namespace drivers::serial_driver;

class UartBmsNode : public rclcpp::Node {
public:
    UartBmsNode() : Node("uart_bms_node") {
        declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
        declare_parameter<int>("baud_rate", 9600);
        declare_parameter<std::string>("flow_control", "none");
        declare_parameter<std::string>("parity", "none");
        declare_parameter<std::string>("stop_bits", "1");
        declare_parameter<double>("basic_info_rate", 1.0);
        declare_parameter<double>("cell_voltage_rate", 0.5);
        declare_parameter<double>("hw_version_rate", 0.05);
        declare_parameter<std::string>("frame_id", "battery_link");
        declare_parameter<std::string>("battery_topic", "battery_state");
        declare_parameter<std::string>("cell_voltage_topic", "battery/cell_voltage");
        declare_parameter<std::string>("temperature_topic", "battery/temperatures");
        declare_parameter<std::string>("hw_version_topic", "battery/hw_version");
        declare_parameter<bool>("rs485_use_dtr_direction", false);
        declare_parameter<bool>("rs485_tx_active_high", true);
        declare_parameter<int>("rs485_pre_tx_delay_us", 2000);
        declare_parameter<int>("rs485_post_tx_delay_us", 2000);

        serial_port_ = get_parameter("serial_port").as_string();
        baud_rate_ = get_parameter("baud_rate").as_int();
        basic_info_rate_ = get_parameter("basic_info_rate").as_double();
        cell_voltage_rate_ = get_parameter("cell_voltage_rate").as_double();
        hw_version_rate_ = get_parameter("hw_version_rate").as_double();
        frame_id_ = get_parameter("frame_id").as_string();
        battery_topic_ = get_parameter("battery_topic").as_string();
        cell_voltage_topic_ = get_parameter("cell_voltage_topic").as_string();
        temperature_topic_ = get_parameter("temperature_topic").as_string();
        hw_version_topic_ = get_parameter("hw_version_topic").as_string();
        rs485_use_dtr_direction_ = get_parameter("rs485_use_dtr_direction").as_bool();
        rs485_tx_active_high_ = get_parameter("rs485_tx_active_high").as_bool();
        rs485_pre_tx_delay_us_ = get_parameter("rs485_pre_tx_delay_us").as_int();
        rs485_post_tx_delay_us_ = get_parameter("rs485_post_tx_delay_us").as_int();

        serial_mutex_ = std::make_shared<std::mutex>();

        if (!initSerialSync()) {
            if (!rclcpp::ok()) {
                return;
            }
            RCLCPP_WARN(
                get_logger(),
                "BMS serial init failed %d times, starting node anyway and reconnecting in background",
                kInitMaxAttempts);
            reconnect_requested_.store(true);
        }

        battery_pub_ = create_publisher<sensor_msgs::msg::BatteryState>(battery_topic_, 10);
        cell_voltage_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(cell_voltage_topic_, 10);
        temperature_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(temperature_topic_, 10);
        // Hardware version rarely changes; latch it so late subscribers
        // immediately receive the last published value without waiting for
        // the next 0x05 query cycle (default 20s).
        rclcpp::QoS hw_version_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local();
        hw_version_pub_ = create_publisher<std_msgs::msg::String>(hw_version_topic_, hw_version_qos);

        // A single round-robin scheduler guarantees that read commands are never
        // issued back-to-back. The BMS drops queries that arrive while it is still
        // processing a previous one, so firing independent timers for 0x03/0x04/0x05
        // at the same instant caused 0x04 (cell voltage) and 0x05 (hw version) to
        // never receive responses.
        query_timer_ = create_wall_timer(
            std::chrono::milliseconds(kQueryTickMs),
            std::bind(&UartBmsNode::querySchedulerTick, this));

        mos_clear_service_ = create_service<std_srvs::srv::Trigger>(
            "mos_clear",
            std::bind(&UartBmsNode::mosClearCallback, this, std::placeholders::_1, std::placeholders::_2));
        mos_charge_off_service_ = create_service<std_srvs::srv::Trigger>(
            "mos_charge_off",
            std::bind(&UartBmsNode::mosChargeOffCallback, this, std::placeholders::_1, std::placeholders::_2));
        mos_discharge_off_service_ = create_service<std_srvs::srv::Trigger>(
            "mos_discharge_off",
            std::bind(&UartBmsNode::mosDischargeOffCallback, this, std::placeholders::_1, std::placeholders::_2));
        mos_both_off_service_ = create_service<std_srvs::srv::Trigger>(
            "mos_both_off",
            std::bind(&UartBmsNode::mosBothOffCallback, this, std::placeholders::_1, std::placeholders::_2));

        async_receive_message();

        RCLCPP_INFO(get_logger(), "UART BMS Node initialized");
        RCLCPP_INFO(get_logger(), "Serial Port: %s, Baud Rate: %d", serial_port_.c_str(), baud_rate_);
    }

    ~UartBmsNode() override {
        stop_thread_ = true;
        if (rec_thread_.joinable()) {
            rec_thread_.join();
        }
        closePortQuietly();
    }

private:
    void openAuxFd() {
        if (dtr_control_fd_ >= 0) {
            ::close(dtr_control_fd_);
            dtr_control_fd_ = -1;
        }
        dtr_control_fd_ = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (dtr_control_fd_ < 0) {
            throw std::runtime_error(
                std::string("Failed to open auxiliary fd for ") + serial_port_ + ": " +
                std::strerror(errno));
        }
    }

    void initSerial() {
        const auto fc = getFlowControl(get_parameter("flow_control").as_string());
        const auto pt = getParity(get_parameter("parity").as_string());
        const auto sb = getStopBits(get_parameter("stop_bits").as_string());
        SerialPortConfig serial_config(baud_rate_, fc, pt, sb);

        std::lock_guard<std::mutex> lock(*serial_mutex_);
        try {
            if (serial_driver_ && serial_driver_->port() && serial_driver_->port()->is_open()) {
                serial_driver_->port()->close();
            }
            serial_driver_.reset();
            io_context_.reset();

            io_context_ = std::make_shared<IoContext>(1);
            serial_driver_ = std::make_unique<SerialDriver>(*io_context_);
            serial_driver_->init_port(serial_port_, serial_config);
            serial_driver_->port()->open();
            openAuxFd();
            if (rs485_use_dtr_direction_) {
                initDtrDirectionControl();
            }
            RCLCPP_INFO(get_logger(), "Initialized serial driver for %s", serial_port_.c_str());
        } catch (const std::exception &ex) {
            RCLCPP_ERROR(get_logger(), "Error creating serial driver: %s", ex.what());
            throw;
        }
    }

    void initDtrDirectionControl() {
        if (dtr_control_fd_ < 0) {
            openAuxFd();
        }
        setRs485Direction(false);
        RCLCPP_INFO(
            get_logger(),
            "RS485 DTR direction control enabled on %s (tx_active_high=%s, pre_tx=%dus, post_tx=%dus)",
            serial_port_.c_str(),
            rs485_tx_active_high_ ? "true" : "false",
            rs485_pre_tx_delay_us_,
            rs485_post_tx_delay_us_);
    }

    void setRs485Direction(bool transmit) {
        if (!rs485_use_dtr_direction_ || dtr_control_fd_ < 0) {
            return;
        }

        const int modem_flag = TIOCM_DTR;
        const bool assert_dtr = transmit ? rs485_tx_active_high_ : !rs485_tx_active_high_;
        const int request = assert_dtr ? TIOCMBIS : TIOCMBIC;
        if (::ioctl(dtr_control_fd_, request, &modem_flag) != 0) {
            throw std::runtime_error(
                std::string("Failed to set DTR for RS485 direction: ") + std::strerror(errno));
        }
    }

    void sleepForMicroseconds(int delay_us) {
        if (delay_us > 0) {
            std::this_thread::sleep_for(std::chrono::microseconds(delay_us));
        }
    }

    int estimateFrameTxTimeUs(size_t bytes) const {
        if (baud_rate_ <= 0 || bytes == 0) {
            return 0;
        }

        constexpr double bits_per_byte = 10.0;
        const double seconds = (static_cast<double>(bytes) * bits_per_byte) / static_cast<double>(baud_rate_);
        return static_cast<int>(std::ceil(seconds * 1e6));
    }

    void waitForTransmitComplete(size_t bytes_sent) {
        if (!rs485_use_dtr_direction_) {
            return;
        }

        if (dtr_control_fd_ >= 0 && ::tcdrain(dtr_control_fd_) == 0) {
            return;
        }

        const int fallback_delay_us = estimateFrameTxTimeUs(bytes_sent);
        if (fallback_delay_us > 0) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "tcdrain failed for %s, falling back to delay-based RS485 turnaround: %s",
                serial_port_.c_str(), std::strerror(errno));
            sleepForMicroseconds(fallback_delay_us);
        }
    }

    void flushSerialBuffer() {
        if (!serial_driver_ || !serial_driver_->port()->is_open()) {
            return;
        }

        try {
            auto port = serial_driver_->port();
            std::vector<uint8_t> dummy_buffer(1024);
            size_t total_flushed = 0;
            for (int i = 0; i < 10; i++) {
                auto bytes_read = port->receive(dummy_buffer);
                if (bytes_read == 0) {
                    break;
                }
                total_flushed += bytes_read;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            if (total_flushed > 0) {
                RCLCPP_INFO(get_logger(), "Flushed %zu bytes from serial buffer", total_flushed);
            }
        } catch (const std::exception &e) {
            RCLCPP_WARN(get_logger(), "Error flushing serial buffer: %s", e.what());
        }
    }

    int waitForRxBytes(int timeout_ms) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (rclcpp::ok() && !stop_thread_) {
            int n = 0;
            int fd = dtr_control_fd_;
            if (fd >= 0 && ::ioctl(fd, FIONREAD, &n) == 0 && n > 0) {
                return n;
            }
            if (std::chrono::steady_clock::now() >= deadline) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        return 0;
    }

    bool initSerialSync() {
        for (int attempt = 0; attempt < kInitMaxAttempts; attempt++) {
            if (!rclcpp::ok() || stop_thread_) {
                return false;
            }
            try {
                initSerial();
            } catch (const std::exception &ex) {
                RCLCPP_ERROR(get_logger(), "initSerial failed on probe attempt %d: %s", attempt + 1, ex.what());
                closePortQuietly();
                std::this_thread::sleep_for(std::chrono::seconds(1));
                continue;
            }
            sendReadCommand(0x03);
            int n = waitForRxBytes(kInitProbeTimeoutMs);
            if (n > 0) {
                RCLCPP_INFO(get_logger(), "BMS serial init success on attempt %d, buffer has %d bytes", attempt + 1, n);
                return true;
            }
            RCLCPP_WARN(get_logger(), "BMS init attempt %d: no response within %dms, retrying in 1s...", attempt + 1, kInitProbeTimeoutMs);
            closePortQuietly();
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
        RCLCPP_WARN(
            get_logger(),
            "BMS did not answer the init probe after %d attempts (timeout=%dms), starting node anyway and reconnecting in background",
            kInitMaxAttempts, kInitProbeTimeoutMs);
        closePortQuietly();
        return false;
    }

    void resetRxState() {
        rx_state_ = RxState::WAIT_START;
        rx_cmd_ = 0;
        rx_status_ = 0;
        rx_len_ = 0;
        rx_checksum_ = 0;
        rx_checksum_h_ = 0;
        rx_checksum_l_ = 0;
        rx_data_.clear();
    }

    bool isSerialReady() {
        std::lock_guard<std::mutex> lock(*serial_mutex_);
        return serial_driver_ && serial_driver_->port() &&
               serial_driver_->port()->is_open() && dtr_control_fd_ >= 0;
    }

    bool ensureSerialReady() {
        if (isSerialReady() && !reconnect_requested_.load() &&
            ::access(serial_port_.c_str(), F_OK) == 0) {
            return true;
        }
        if (reconnect_requested_.load()) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "Watchdog requested serial reconnect on %s", serial_port_.c_str());
        } else if (::access(serial_port_.c_str(), F_OK) != 0) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "Serial device %s disappeared, waiting for it to reappear", serial_port_.c_str());
        }
        return reconnectSerial();
    }

    bool reconnectSerial() {
        closePortQuietly();
        while (rclcpp::ok() && !stop_thread_) {
            if (::access(serial_port_.c_str(), F_OK) != 0) {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 5000,
                    "Serial device %s not present, waiting to reconnect", serial_port_.c_str());
                std::this_thread::sleep_for(std::chrono::seconds(1));
                continue;
            }
            try {
                initSerial();
                reconnect_requested_.store(false);
                consecutive_timeouts_.store(0);
                waiting_for_response_.store(false);
                RCLCPP_INFO(get_logger(), "BMS serial reconnected on %s", serial_port_.c_str());
                return true;
            } catch (const std::exception &ex) {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 5000,
                    "Serial reconnect failed for %s: %s", serial_port_.c_str(), ex.what());
                closePortQuietly();
                std::this_thread::sleep_for(std::chrono::seconds(1));
            }
        }
        return false;
    }

    void closePortQuietly() {
        std::lock_guard<std::mutex> lock(*serial_mutex_);
        try {
            if (serial_driver_ && serial_driver_->port() && serial_driver_->port()->is_open()) {
                serial_driver_->port()->close();
            }
        } catch (const std::exception &ex) {
            RCLCPP_DEBUG(get_logger(), "closePortQuietly: %s", ex.what());
        }
        serial_driver_.reset();
        io_context_.reset();
        if (dtr_control_fd_ >= 0) {
            ::close(dtr_control_fd_);
            dtr_control_fd_ = -1;
        }
        resetRxState();
    }

    void async_receive_message() {
        rec_thread_ = std::thread(&UartBmsNode::get_data_thread, this);
    }

    void get_data_thread() {
        uint8_t buf[1024];

        while (rclcpp::ok() && !stop_thread_) {
            if (!ensureSerialReady()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
                continue;
            }

            int fd = -1;
            {
                std::lock_guard<std::mutex> lock(*serial_mutex_);
                fd = dtr_control_fd_;
            }
            if (fd < 0) {
                reconnect_requested_.store(true);
                continue;
            }

            struct pollfd pfd{};
            pfd.fd = fd;
            pfd.events = POLLIN;
            int pret = ::poll(&pfd, 1, 200);
            if (pret < 0) {
                if (errno == EINTR) {
                    continue;
                }
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "poll() failed on %s: %s", serial_port_.c_str(), std::strerror(errno));
                reconnect_requested_.store(true);
                continue;
            }
            if (pret == 0) {
                continue;
            }
            if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) {
                RCLCPP_WARN(get_logger(),
                    "Serial device %s hangup/error (revents=0x%02X), reconnecting",
                    serial_port_.c_str(), static_cast<unsigned int>(pfd.revents));
                reconnect_requested_.store(true);
                continue;
            }
            if (pfd.revents & POLLIN) {
                ssize_t n = ::read(fd, buf, sizeof(buf));
                if (n > 0) {
                    consecutive_timeouts_.store(0);
                    waiting_for_response_.store(false);
                    for (ssize_t i = 0; i < n; i++) {
                        data_receive_prepare(buf[i]);
                    }
                    RCLCPP_DEBUG(get_logger(), "Received Hex Data: %s",
                        [&buf, n]() {
                            std::ostringstream oss;
                            for (ssize_t i = 0; i < n; i++) {
                                oss << "0x" << std::hex << static_cast<int>(buf[i]) << " ";
                            }
                            return oss.str();
                        }().c_str());
                } else if (n == 0) {
                    RCLCPP_WARN(get_logger(),
                        "Serial device %s returned EOF, reconnecting", serial_port_.c_str());
                    reconnect_requested_.store(true);
                } else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                        "Serial read error on %s: %s", serial_port_.c_str(), std::strerror(errno));
                    reconnect_requested_.store(true);
                }
            }
        }
    }

    void data_receive_prepare(uint8_t byte) {
        switch (rx_state_) {
            case RxState::WAIT_START:
                if (byte == kFrameStart) {
                    rx_state_ = RxState::CMD;
                    rx_data_.clear();
                    rx_checksum_ = 0;
                }
                break;
            case RxState::CMD:
                rx_cmd_ = byte;
                rx_checksum_ = 0;
                rx_state_ = RxState::STATUS;
                break;
            case RxState::STATUS:
                rx_status_ = byte;
                rx_checksum_ += byte;
                rx_state_ = RxState::LEN;
                break;
            case RxState::LEN:
                rx_len_ = byte;
                rx_checksum_ += byte;
                rx_data_.clear();
                if (rx_len_ == 0) {
                    rx_state_ = RxState::CHECKSUM_H;
                } else {
                    rx_state_ = RxState::DATA;
                }
                break;
            case RxState::DATA:
                rx_data_.push_back(byte);
                rx_checksum_ += byte;
                if (rx_data_.size() >= rx_len_) {
                    rx_state_ = RxState::CHECKSUM_H;
                }
                break;
            case RxState::CHECKSUM_H:
                rx_checksum_h_ = byte;
                rx_state_ = RxState::CHECKSUM_L;
                break;
            case RxState::CHECKSUM_L:
                rx_checksum_l_ = byte;
                rx_state_ = RxState::STOP;
                break;
            case RxState::STOP:
                if (byte == kFrameStop) {
                    validateAndHandleFrame();
                } else {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                        "Invalid stop byte: 0x%02X", byte);
                }
                rx_state_ = RxState::WAIT_START;
                break;
        }
    }

    void validateAndHandleFrame() {
        uint16_t checksum_calc = static_cast<uint16_t>((~rx_checksum_ + 1) & 0xFFFF);
        uint16_t checksum_rx = (static_cast<uint16_t>(rx_checksum_h_) << 8) | rx_checksum_l_;

        if (checksum_calc != checksum_rx) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                "Checksum mismatch cmd=0x%02X calc=0x%04X recv=0x%04X",
                rx_cmd_, checksum_calc, checksum_rx);
            return;
        }

        if (rx_status_ != 0x00) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                "BMS returned error status: 0x%02X for cmd=0x%02X", rx_status_, rx_cmd_);
            return;
        }

        handleFrame(rx_cmd_, rx_data_);
    }

    void handleFrame(uint8_t cmd, const std::vector<uint8_t> &data) {
        switch (cmd) {
            case 0x03:
                parseBasicInfo(data);
                break;
            case 0x04:
                parseCellVoltages(data);
                break;
            case 0x05:
                parseHardwareVersion(data);
                break;
            case 0xE1:
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                    "MOS control acknowledged");
                break;
            default:
                RCLCPP_DEBUG(get_logger(), "Unhandled cmd: 0x%02X", cmd);
                break;
        }
    }

    void parseBasicInfo(const std::vector<uint8_t> &data) {
        size_t idx = 0;
        auto read_u16 = [&](uint16_t &out) -> bool {
            if (idx + 1 >= data.size()) {
                return false;
            }
            out = (static_cast<uint16_t>(data[idx]) << 8) | data[idx + 1];
            idx += 2;
            return true;
        };

        uint16_t total_voltage_raw = 0;//总电压
        uint16_t current_raw = 0; //总电流
        uint16_t remaining_raw = 0; //剩余容量
        uint16_t nominal_raw = 0; //额定容量
        uint16_t cycle_raw = 0; //循环次数
        uint16_t prod_date_raw = 0;//生产日期
        uint16_t balance_low = 0; //均衡电压下限
        uint16_t balance_high = 0; //均衡电压上限
        uint16_t protection = 0;  //保护状态

        if (!read_u16(total_voltage_raw) || !read_u16(current_raw) ||
            !read_u16(remaining_raw) || !read_u16(nominal_raw) ||
            !read_u16(cycle_raw) || !read_u16(prod_date_raw) ||
            !read_u16(balance_low) || !read_u16(balance_high) ||
            !read_u16(protection)) {
            RCLCPP_WARN(get_logger(), "Basic info frame too short");
            return;
        }

        if (idx + 5 > data.size()) {
            RCLCPP_WARN(get_logger(), "Basic info frame missing tail fields");
            return;
        }

        uint8_t sw_version_raw = data[idx++]; //软件版本
        uint8_t rsoc = data[idx++]; //剩余电量百分比
        uint8_t fet_status = data[idx++]; //FET状态
        uint8_t series_count = data[idx++]; //电池串数
        uint8_t ntc_count = data[idx++]; //NTC数量

        std::vector<float> temperatures;
        temperatures.reserve(ntc_count);
        for (uint8_t i = 0; i < ntc_count; ++i) {
            uint16_t ntc_raw = 0;
            if (!read_u16(ntc_raw)) {
                RCLCPP_WARN(get_logger(), "NTC data length mismatch");
                break;
            }
            float temp_c = (static_cast<int>(ntc_raw) - 2731) / 10.0f;
            temperatures.push_back(temp_c);
        }

        float voltage = total_voltage_raw * 0.01f;
        float current = 0.0f;
        if (current_raw & 0x8000) {
            current = -static_cast<float>(65536 - current_raw) * 0.01f;
        } else {
            current = static_cast<float>(current_raw) * 0.01f;
        }
        float remaining = remaining_raw * 0.01f;
        float nominal = nominal_raw * 0.01f;
        float percentage = static_cast<float>(rsoc) / 100.0f;

        sensor_msgs::msg::BatteryState msg;
        msg.header.stamp = now();
        msg.header.frame_id = frame_id_;
        msg.voltage = voltage;
        msg.current = current;
        msg.charge = current >= 0.0f ? current : 0.0f;
        msg.capacity = remaining;
        msg.design_capacity = nominal;
        msg.percentage = percentage;
        msg.present = true;
        msg.temperature = !temperatures.empty() ? temperatures[0] : NAN;

        const bool has_charging_current = std::fabs(msg.charge) > 1e-1f;
        const bool at_full_charge = msg.percentage >= 0.99f;
        msg.power_supply_status =
            sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_NOT_CHARGING;
        if (has_charging_current) {
            msg.power_supply_status =
                sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING;
            if (at_full_charge) {
                msg.power_supply_status =
                    sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_FULL;
            }
        } else if (at_full_charge &&
                   last_power_supply_status_ ==
                       sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_FULL) {
            msg.power_supply_status = last_power_supply_status_;
        }
        last_power_supply_status_ = msg.power_supply_status;

        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            msg.cell_voltage = last_cell_voltages_;
            msg.cell_temperature = temperatures;
            last_temperatures_ = temperatures;
        }

        battery_pub_->publish(msg);

        if (!temperatures.empty()) {
            std_msgs::msg::Float32MultiArray temp_msg;
            temp_msg.data = temperatures;
            temperature_pub_->publish(temp_msg);
        }

        std::stringstream ss;
        auto date = decodeProductionDate(prod_date_raw);
        ss << "voltage=" << voltage << "V, current=" << current << "A, "
           << "rsoc=" << static_cast<int>(rsoc) << "%, series=" << static_cast<int>(series_count)
           << ", cycles=" << cycle_raw << ", sw=0x" << std::hex << static_cast<int>(sw_version_raw)
           << ", fet=0x" << std::hex << static_cast<int>(fet_status)
           << ", prod=" << date;

        RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 2000, "%s", ss.str().c_str());
    }

    void parseCellVoltages(const std::vector<uint8_t> &data) {
        if (data.size() % 2 != 0) {
            RCLCPP_WARN(get_logger(), "Cell voltage length invalid: %zu", data.size());
            return;
        }

        std::vector<float> voltages;
        voltages.reserve(data.size() / 2);

        for (size_t i = 0; i + 1 < data.size(); i += 2) {
            uint16_t mv = (static_cast<uint16_t>(data[i]) << 8) | data[i + 1];
            voltages.push_back(static_cast<float>(mv) / 1000.0f);
        }

        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            last_cell_voltages_ = voltages;
        }

        std_msgs::msg::Float32MultiArray msg;
        msg.data = voltages;
        cell_voltage_pub_->publish(msg);
    }

    void parseHardwareVersion(const std::vector<uint8_t> &data) {
        std::string version(data.begin(), data.end());
        std_msgs::msg::String msg;
        msg.data = version;
        hw_version_pub_->publish(msg);
    }

    std::string decodeProductionDate(uint16_t raw) {
        uint16_t day = raw & 0x1F;
        uint16_t month = (raw >> 5) & 0x0F;
        uint16_t year = 2000 + (raw >> 9);
        std::ostringstream oss;
        oss << year << "-";
        if (month < 10) oss << "0";
        oss << month << "-";
        if (day < 10) oss << "0";
        oss << day;
        return oss.str();
    }

    void queryBasicInfo() {
        sendReadCommand(0x03);
    }

    void querySchedulerTick() {
        if (!isSerialReady() || reconnect_requested_.load()) {
            return;
        }
        const auto now = std::chrono::steady_clock::now();
        if (waiting_for_response_.load() && now - last_any_send_ >= 2s) {
            waiting_for_response_.store(false);
            const int timeouts = consecutive_timeouts_.fetch_add(1) + 1;
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "BMS query timeout: no response within 2s");
            if (timeouts >= kMaxConsecutiveTimeouts) {
                RCLCPP_WARN(get_logger(),
                    "%d consecutive BMS query timeouts, requesting serial reconnect", timeouts);
                consecutive_timeouts_.store(0);
                reconnect_requested_.store(true);
                return;
            }
        }
        const auto min_gap = std::chrono::milliseconds(kMinQueryGapMs);
        if (now - last_any_send_ < min_gap) {
            return;
        }

        struct Entry {
            uint8_t cmd;
            double rate;
            std::chrono::steady_clock::time_point last;
        };
        std::vector<Entry> enabled;
        if (basic_info_rate_ > 0.0) {
            enabled.push_back({0x03, basic_info_rate_, last_basic_send_});
        }
        if (cell_voltage_rate_ > 0.0) {
            enabled.push_back({0x04, cell_voltage_rate_, last_cell_send_});
        }
        if (hw_version_rate_ > 0.0) {
            enabled.push_back({0x05, hw_version_rate_, last_hw_send_});
        }
        if (enabled.empty()) {
            return;
        }

        // Round-robin starting from rr_index_; pick the first enabled query whose
        // configured period has elapsed since its last send.
        for (size_t step = 0; step < enabled.size(); ++step) {
            const auto &e = enabled[(rr_index_ + step) % enabled.size()];
            const auto period = std::chrono::duration<double>(1.0 / e.rate);
            if (now - e.last >= period) {
                sendReadCommand(e.cmd);
                waiting_for_response_.store(true);
                if (e.cmd == 0x03) last_basic_send_ = now;
                else if (e.cmd == 0x04) last_cell_send_ = now;
                else last_hw_send_ = now;
                last_any_send_ = now;
                rr_index_ = (rr_index_ + step + 1) % enabled.size();
                break;
            }
        }
    }

    void queryCellVoltages() {
        sendReadCommand(0x04);
    }

    void queryHardwareVersion() {
        sendReadCommand(0x05);
    }

    void sendReadCommand(uint8_t cmd) {
        std::vector<uint8_t> payload = {cmd, 0x00};
        auto checksum = calcChecksum(payload);
        std::vector<uint8_t> frame = {
            kFrameStart, kReadStatus, cmd, 0x00,
            static_cast<uint8_t>(checksum >> 8),
            static_cast<uint8_t>(checksum & 0xFF),
            kFrameStop
        };
        sendCommand(frame);
    }

    void sendMosControl(uint8_t control) {
        std::vector<uint8_t> payload = {0xE1, 0x02, 0x00, control};
        auto checksum = calcChecksum(payload);
        std::vector<uint8_t> frame = {
            kFrameStart, kWriteStatus, 0xE1, 0x02, 0x00, control,
            static_cast<uint8_t>(checksum >> 8),
            static_cast<uint8_t>(checksum & 0xFF),
            kFrameStop
        };
        sendCommand(frame);
    }

    void sendCommand(const std::vector<uint8_t> &cmd) {
        if (!isSerialReady()) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000,
                "Serial port %s is not open, skip sending until reconnect completes",
                serial_port_.c_str());
            return;
        }
        RCLCPP_DEBUG(get_logger(), "Sending command, length=%zu", cmd.size());
        RCLCPP_DEBUG(get_logger(), "Send Data: %s",
            [&cmd]() {
                std::ostringstream oss;
                for (auto b : cmd) {
                    oss << "0x" << std::hex << static_cast<int>(b) << " ";
                }
                return oss.str();
            }().c_str());
        try {
            std::lock_guard<std::mutex> lock(*serial_mutex_);
            if (!serial_driver_ || !serial_driver_->port() || !serial_driver_->port()->is_open()) {
                return;
            }
            if (rs485_use_dtr_direction_) {
                setRs485Direction(true);
                sleepForMicroseconds(rs485_pre_tx_delay_us_);
            }
            serial_driver_->port()->send(cmd);
            if (rs485_use_dtr_direction_) {
                waitForTransmitComplete(cmd.size());
                sleepForMicroseconds(rs485_post_tx_delay_us_);
                setRs485Direction(false);
            }
        } catch (const std::exception &e) {
            if (rs485_use_dtr_direction_) {
                try {
                    setRs485Direction(false);
                } catch (const std::exception &direction_ex) {
                    RCLCPP_ERROR(
                        get_logger(),
                        "Failed to restore RS485 receive direction after send error: %s",
                        direction_ex.what());
                }
            }
            RCLCPP_ERROR(get_logger(), "Serial write error: %s", e.what());
            reconnect_requested_.store(true);
        }
    }

    uint16_t calcChecksum(const std::vector<uint8_t> &bytes) {
        uint16_t sum = 0;
        for (auto b : bytes) {
            sum += b;
        }
        return static_cast<uint16_t>((~sum + 1) & 0xFFFF);
    }

    FlowControl getFlowControl(const std::string &flow_control_str) {
        if (flow_control_str == "none") return FlowControl::NONE;
        if (flow_control_str == "hardware") return FlowControl::HARDWARE;
        if (flow_control_str == "software") return FlowControl::SOFTWARE;
        throw std::invalid_argument("Invalid flow control");
    }

    Parity getParity(const std::string &parity_str) {
        if (parity_str == "none") return Parity::NONE;
        if (parity_str == "odd") return Parity::ODD;
        if (parity_str == "even") return Parity::EVEN;
        throw std::invalid_argument("Invalid parity");
    }

    StopBits getStopBits(const std::string &stop_bits_str) {
        if (stop_bits_str == "1") return StopBits::ONE;
        if (stop_bits_str == "1.5") return StopBits::ONE_POINT_FIVE;
        if (stop_bits_str == "2") return StopBits::TWO;
        throw std::invalid_argument("Invalid stop bits");
    }

    void mosClearCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        sendMosControl(0x00);
        response->success = true;
        response->message = "MOS clear command sent";
    }

    void mosChargeOffCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        sendMosControl(0x01);
        response->success = true;
        response->message = "MOS charge off command sent";
    }

    void mosDischargeOffCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        sendMosControl(0x02);
        response->success = true;
        response->message = "MOS discharge off command sent";
    }

    void mosBothOffCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        sendMosControl(0x03);
        response->success = true;
        response->message = "MOS charge+discharge off command sent";
    }

    enum class RxState {
        WAIT_START,
        CMD,
        STATUS,
        LEN,
        DATA,
        CHECKSUM_H,
        CHECKSUM_L,
        STOP
    };

    static constexpr uint8_t kFrameStart = 0xDD;
    static constexpr uint8_t kFrameStop = 0x77;
    static constexpr uint8_t kReadStatus = 0xA5;
    static constexpr uint8_t kWriteStatus = 0x5A;

    std::string serial_port_;
    int baud_rate_ = 9600;
    double basic_info_rate_ = 1.0;
    double cell_voltage_rate_ = 0.5;
    double hw_version_rate_ = 0.05;
    std::string frame_id_;
    std::string battery_topic_;
    std::string cell_voltage_topic_;
    std::string temperature_topic_;
    std::string hw_version_topic_;
    bool rs485_use_dtr_direction_ = false;
    bool rs485_tx_active_high_ = true;
    int rs485_pre_tx_delay_us_ = 2000;
    int rs485_post_tx_delay_us_ = 2000;

    std::shared_ptr<IoContext> io_context_;
    std::unique_ptr<SerialDriver> serial_driver_;
    std::shared_ptr<std::mutex> serial_mutex_;
    int dtr_control_fd_ = -1;

    std::thread rec_thread_;
    std::atomic<bool> stop_thread_{false};
    std::atomic<bool> reconnect_requested_{false};
    std::atomic<bool> waiting_for_response_{false};
    std::atomic<int> consecutive_timeouts_{0};

    static constexpr int kInitMaxAttempts = 5;
    static constexpr int kInitProbeTimeoutMs = 500;
    static constexpr int kMaxConsecutiveTimeouts = 5;

    rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr cell_voltage_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr temperature_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr hw_version_pub_;

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr mos_clear_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr mos_charge_off_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr mos_discharge_off_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr mos_both_off_service_;

    rclcpp::TimerBase::SharedPtr query_timer_;

    static constexpr int kQueryTickMs = 50;
    static constexpr int kMinQueryGapMs = 250;
    size_t rr_index_ = 0;
    std::chrono::steady_clock::time_point last_basic_send_;
    std::chrono::steady_clock::time_point last_cell_send_;
    std::chrono::steady_clock::time_point last_hw_send_;
    std::chrono::steady_clock::time_point last_any_send_;

    RxState rx_state_{RxState::WAIT_START};
    uint8_t rx_cmd_ = 0;
    uint8_t rx_status_ = 0;
    uint8_t rx_len_ = 0;
    uint16_t rx_checksum_ = 0;
    uint8_t rx_checksum_h_ = 0;
    uint8_t rx_checksum_l_ = 0;
    std::vector<uint8_t> rx_data_;

    std::mutex data_mutex_;
    std::vector<float> last_cell_voltages_;
    std::vector<float> last_temperatures_;
    uint8_t last_power_supply_status_{
        sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN};
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);

    try {
        auto node = std::make_shared<UartBmsNode>();
        rclcpp::spin(node);
    } catch (const std::exception &e) {
        RCLCPP_ERROR(rclcpp::get_logger("uart_bms"), "Exception: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
