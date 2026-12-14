#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include <serial_driver/serial_driver.hpp>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <optional>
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
        declare_parameter<double>("extended_info_rate", 0.02);
        declare_parameter<std::string>("frame_id", "battery_link");
        declare_parameter<std::string>("battery_topic", "battery_state");
        declare_parameter<std::string>("cell_voltage_topic", "battery/cell_voltage");
        declare_parameter<std::string>("temperature_topic", "battery/temperatures");
        declare_parameter<std::string>("rated_capacity_topic", "battery/rated_capacity");
        declare_parameter<std::string>("actual_capacity_topic", "battery/actual_capacity");
        declare_parameter<std::string>("software_version_topic", "battery/software_version");
        declare_parameter<std::string>("hw_version_topic", "battery/hw_version");
        declare_parameter<std::string>("platform_version_topic", "battery/platform_version");
        declare_parameter<std::string>("serial_number_topic", "battery/serial_number");
        declare_parameter<std::string>("machine_code_topic", "battery/machine_code");
        declare_parameter<bool>("rs485_use_dtr_direction", false);
        declare_parameter<bool>("rs485_tx_active_high", true);
        declare_parameter<int>("rs485_pre_tx_delay_us", 2000);
        declare_parameter<int>("rs485_post_tx_delay_us", 2000);

        serial_port_ = get_parameter("serial_port").as_string();
        baud_rate_ = get_parameter("baud_rate").as_int();
        basic_info_rate_ = get_parameter("basic_info_rate").as_double();
        extended_info_rate_ = get_parameter("extended_info_rate").as_double();
        frame_id_ = get_parameter("frame_id").as_string();
        battery_topic_ = get_parameter("battery_topic").as_string();
        cell_voltage_topic_ = get_parameter("cell_voltage_topic").as_string();
        temperature_topic_ = get_parameter("temperature_topic").as_string();
        rated_capacity_topic_ = get_parameter("rated_capacity_topic").as_string();
        actual_capacity_topic_ = get_parameter("actual_capacity_topic").as_string();
        software_version_topic_ = get_parameter("software_version_topic").as_string();
        hw_version_topic_ = get_parameter("hw_version_topic").as_string();
        platform_version_topic_ = get_parameter("platform_version_topic").as_string();
        serial_number_topic_ = get_parameter("serial_number_topic").as_string();
        machine_code_topic_ = get_parameter("machine_code_topic").as_string();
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
        rated_capacity_pub_ = create_publisher<std_msgs::msg::Float32>(
            rated_capacity_topic_, transientLocalQos());
        actual_capacity_pub_ = create_publisher<std_msgs::msg::Float32>(
            actual_capacity_topic_, transientLocalQos());
        software_version_pub_ = create_publisher<std_msgs::msg::String>(
            software_version_topic_, transientLocalQos());
        hw_version_pub_ = create_publisher<std_msgs::msg::String>(
            hw_version_topic_, transientLocalQos());
        platform_version_pub_ = create_publisher<std_msgs::msg::String>(
            platform_version_topic_, transientLocalQos());
        serial_number_pub_ = create_publisher<std_msgs::msg::String>(
            serial_number_topic_, transientLocalQos());
        machine_code_pub_ = create_publisher<std_msgs::msg::String>(
            machine_code_topic_, transientLocalQos());

        // The KVMS realtime register block contains cell voltage, temperature,
        // pack voltage, current, SOC and status in one 0x03 response.
        query_timer_ = create_wall_timer(
            std::chrono::milliseconds(kQueryTickMs),
            std::bind(&UartBmsNode::querySchedulerTick, this));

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
    struct PendingQuery {
        uint16_t start_address = 0;
        uint16_t register_count = 0;
        std::chrono::steady_clock::time_point sent_at;
    };

    rclcpp::QoS transientLocalQos() const {
        return rclcpp::QoS(rclcpp::KeepLast(1)).transient_local();
    }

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
                RCLCPP_INFO(get_logger(), "BMS serial init aborted: node is shutting down");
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
            sendReadCommand(kRealtimeStartAddress, kRealtimeRegisterCount);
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
        rx_modbus_buffer_.clear();
        std::lock_guard<std::mutex> lock(pending_query_mutex_);
        pending_query_.reset();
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
                RCLCPP_INFO(get_logger(), "KVMS serial reconnected on %s", serial_port_.c_str());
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
        if (rx_modbus_buffer_.empty() && byte != kResponseAddress) {
            return;
        }

        rx_modbus_buffer_.push_back(byte);

        while (!rx_modbus_buffer_.empty()) {
            auto start = std::find(
                rx_modbus_buffer_.begin(), rx_modbus_buffer_.end(), kResponseAddress);
            if (start == rx_modbus_buffer_.end()) {
                rx_modbus_buffer_.clear();
                return;
            }
            if (start != rx_modbus_buffer_.begin()) {
                rx_modbus_buffer_.erase(rx_modbus_buffer_.begin(), start);
            }
            if (rx_modbus_buffer_.size() < 2) {
                return;
            }

            size_t frame_size = 0;
            const uint8_t function = rx_modbus_buffer_[1];
            if (function == kReadHoldingRegisters) {
                if (rx_modbus_buffer_.size() < 3) {
                    return;
                }
                frame_size = 3U + rx_modbus_buffer_[2] + 2U;
            } else if (function == static_cast<uint8_t>(kReadHoldingRegisters | 0x80)) {
                frame_size = 5;
            } else {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 1000,
                    "Unexpected KVMS function code: 0x%02X", function);
                rx_modbus_buffer_.erase(rx_modbus_buffer_.begin());
                continue;
            }

            if (rx_modbus_buffer_.size() < frame_size) {
                return;
            }

            std::vector<uint8_t> frame(
                rx_modbus_buffer_.begin(), rx_modbus_buffer_.begin() + frame_size);
            rx_modbus_buffer_.erase(
                rx_modbus_buffer_.begin(), rx_modbus_buffer_.begin() + frame_size);
            validateAndHandleFrame(frame);
        }
    }

    void validateAndHandleFrame(const std::vector<uint8_t> &frame) {
        if (frame.size() < 5) {
            return;
        }

        const std::vector<uint8_t> crc_data(frame.begin(), frame.end() - 2);
        const uint16_t crc_calc = calcChecksum(crc_data);
        const uint16_t crc_rx =
            static_cast<uint16_t>(frame[frame.size() - 2]) |
            (static_cast<uint16_t>(frame[frame.size() - 1]) << 8);
        if (crc_calc != crc_rx) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                "KVMS CRC mismatch calc=0x%04X recv=0x%04X", crc_calc, crc_rx);
            return;
        }

        if (frame[1] == static_cast<uint8_t>(kReadHoldingRegisters | 0x80)) {
            {
                std::lock_guard<std::mutex> lock(pending_query_mutex_);
                pending_query_.reset();
            }
            RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "KVMS returned Modbus exception code 0x%02X", frame[2]);
            return;
        }

        PendingQuery query;
        {
            std::lock_guard<std::mutex> lock(pending_query_mutex_);
            if (!pending_query_.has_value()) {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 1000,
                    "Received KVMS response without a pending query");
                return;
            }
            query = *pending_query_;
            pending_query_.reset();
        }

        const size_t expected_bytes = static_cast<size_t>(query.register_count) * 2U;
        if (frame[2] != expected_bytes) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "Unexpected KVMS payload length for start=0x%04X: %u (expected %zu)",
                query.start_address,
                static_cast<unsigned int>(frame[2]),
                expected_bytes);
            return;
        }

        const std::vector<uint8_t> data(frame.begin() + 3, frame.end() - 2);
        handleFrame(query.start_address, data);
    }

    void handleFrame(uint16_t start_address, const std::vector<uint8_t> &data) {
        switch (start_address) {
            case kRealtimeStartAddress:
                parseBasicInfo(data);
                break;
            case kCapacityStartAddress:
                parseCapacityInfo(data);
                break;
            case kDeviceInfoStartAddress:
                parseDeviceInfo(data);
                break;
            default:
                RCLCPP_DEBUG(
                    get_logger(), "Unhandled KVMS register block: 0x%04X", start_address);
                break;
        }
    }

    uint16_t readRegister(const std::vector<uint8_t> &data, size_t index) const {
        const size_t offset = index * 2U;
        return (static_cast<uint16_t>(data[offset]) << 8) | data[offset + 1];
    }

    uint32_t readU32(const std::vector<uint8_t> &data, size_t index) const {
        return (static_cast<uint32_t>(readRegister(data, index)) << 16) |
            readRegister(data, index + 1);
    }

    std::string readRegisterString(
        const std::vector<uint8_t> &data, size_t first_register, size_t register_count) const {
        const size_t first_byte = first_register * 2U;
        const size_t byte_count = register_count * 2U;
        std::string value;
        value.reserve(byte_count);
        for (size_t i = 0; i < byte_count; ++i) {
            const uint8_t byte = data[first_byte + i];
            if (byte == 0x00 || byte == 0xFF) {
                break;
            }
            value.push_back(static_cast<char>(byte));
        }
        while (!value.empty() && value.back() == ' ') {
            value.pop_back();
        }
        return value;
    }

    void publishString(
        const rclcpp::Publisher<std_msgs::msg::String>::SharedPtr &publisher,
        const std::string &value) {
        std_msgs::msg::String msg;
        msg.data = value;
        publisher->publish(msg);
    }

    void parseCapacityInfo(const std::vector<uint8_t> &data) {
        if (data.size() != kCapacityRegisterCount * 2U) {
            return;
        }

        rated_capacity_ah_ = static_cast<float>(readU32(data, 0)) * 0.001f;
        actual_capacity_ah_ = static_cast<float>(readU32(data, 2)) * 0.001f;

        std_msgs::msg::Float32 rated_msg;
        rated_msg.data = rated_capacity_ah_;
        rated_capacity_pub_->publish(rated_msg);

        std_msgs::msg::Float32 actual_msg;
        actual_msg.data = actual_capacity_ah_;
        actual_capacity_pub_->publish(actual_msg);

        RCLCPP_INFO(
            get_logger(), "KVMS rated capacity=%.3fAh actual capacity=%.3fAh",
            rated_capacity_ah_, actual_capacity_ah_);
    }

    void parseDeviceInfo(const std::vector<uint8_t> &data) {
        if (data.size() != kDeviceInfoRegisterCount * 2U) {
            return;
        }

        software_version_ = readRegisterString(data, 0x178 - kDeviceInfoStartAddress, 7);
        hardware_version_ = readRegisterString(data, 0x17F - kDeviceInfoStartAddress, 7);
        platform_version_ = readRegisterString(data, 0x186 - kDeviceInfoStartAddress, 7);
        serial_number_ = readRegisterString(data, 0x18D - kDeviceInfoStartAddress, 14);
        machine_code_ = readRegisterString(data, 0x19B - kDeviceInfoStartAddress, 16);

        publishString(software_version_pub_, software_version_);
        publishString(hw_version_pub_, hardware_version_);
        publishString(platform_version_pub_, platform_version_);
        publishString(serial_number_pub_, serial_number_);
        publishString(machine_code_pub_, machine_code_);
        device_info_received_ = true;

        RCLCPP_INFO(
            get_logger(),
            "KVMS software=%s hardware=%s platform=%s SN=%s machine=%s",
            software_version_.c_str(), hardware_version_.c_str(),
            platform_version_.c_str(), serial_number_.c_str(),
            machine_code_.c_str());
    }

    uint8_t inferPowerSupplyStatus(float current_a, float percentage) const {
        constexpr float kCurrentThresholdA = 0.3f;
        if (current_a > kCurrentThresholdA) {
            return sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING;
        }
        if (current_a < -kCurrentThresholdA) {
            return sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
        }
        return percentage >= 0.999f
            ? sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_FULL
            : sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_NOT_CHARGING;
    }

    void parseBasicInfo(const std::vector<uint8_t> &data) {
        auto read_register = [&](size_t address, uint16_t &out) -> bool {
            const size_t offset = address * 2;
            if (offset + 1 >= data.size()) {
                return false;
            }
            out = (static_cast<uint16_t>(data[offset]) << 8) | data[offset + 1];
            return true;
        };

        uint16_t total_voltage_raw = 0;
        uint16_t current_raw = 0;
        uint16_t soc_raw = 0;
        uint16_t cell_count_raw = 0;
        uint16_t temperature_count_raw = 0;
        uint16_t charge_discharge_state = 0;
        uint16_t remaining_capacity_raw = 0;
        uint16_t cycle_count = 0;
        if (!read_register(0x38, total_voltage_raw) ||
            !read_register(0x39, current_raw) ||
            !read_register(0x3A, soc_raw) ||
            !read_register(0x3C, cell_count_raw) ||
            !read_register(0x3D, temperature_count_raw) ||
            !read_register(0x48, charge_discharge_state) ||
            !read_register(0x4B, remaining_capacity_raw) ||
            !read_register(0x4C, cycle_count)) {
            RCLCPP_WARN(get_logger(), "KVMS realtime data frame is too short");
            return;
        }

        const size_t cell_count = std::min<size_t>(cell_count_raw, kMaxCellCount);
        const size_t temperature_count =
            std::min<size_t>(temperature_count_raw, kMaxTemperatureCount);
        if (cell_count_raw > kMaxCellCount || temperature_count_raw > kMaxTemperatureCount) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "KVMS count out of range: cells=%u temperatures=%u",
                cell_count_raw, temperature_count_raw);
        }

        std::vector<float> voltages;
        voltages.reserve(cell_count);
        for (size_t i = 0; i < cell_count; ++i) {
            uint16_t cell_voltage_raw = 0;
            if (!read_register(i, cell_voltage_raw)) {
                break;
            }
            voltages.push_back(static_cast<float>(cell_voltage_raw) * 0.001f);
        }

        std::vector<float> temperatures;
        temperatures.reserve(temperature_count);
        for (size_t i = 0; i < temperature_count; ++i) {
            uint16_t temperature_raw = 0;
            if (!read_register(0x30 + i, temperature_raw)) {
                break;
            }
            temperatures.push_back(static_cast<float>(temperature_raw) - 40.0f);
        }

        const float voltage = static_cast<float>(total_voltage_raw) * 0.1f;
        const float protocol_current =
            static_cast<float>(static_cast<int>(current_raw) - 30000) * 0.1f;
        const float ros_current = protocol_current;
        const float remaining_capacity =
            static_cast<float>(remaining_capacity_raw) * 0.1f;
        const float percentage =
            std::clamp(static_cast<float>(soc_raw) * 0.001f, 0.0f, 1.0f);

        sensor_msgs::msg::BatteryState msg;
        msg.header.stamp = now();
        msg.header.frame_id = frame_id_;
        msg.voltage = voltage;
        msg.current = ros_current;
        msg.charge = ros_current > 0.0f ? ros_current : 0.0f;
        msg.capacity = remaining_capacity;
        msg.design_capacity = std::isnan(rated_capacity_ah_) ? NAN : rated_capacity_ah_;
        msg.percentage = percentage;
        msg.present = true;
        msg.temperature = NAN;
        if (!temperatures.empty()) {
            float temperature_sum = 0.0f;
            for (float temperature : temperatures) {
                temperature_sum += temperature;
            }
            msg.temperature = temperature_sum / static_cast<float>(temperatures.size());
        }

        msg.power_supply_status = inferPowerSupplyStatus(ros_current, percentage);
        msg.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
        msg.power_supply_technology =
            sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_UNKNOWN;

        msg.cell_voltage = voltages;
        msg.cell_temperature = temperatures;
        msg.serial_number = serial_number_;

        battery_pub_->publish(msg);

        std_msgs::msg::Float32MultiArray cell_msg;
        cell_msg.data = voltages;
        cell_voltage_pub_->publish(cell_msg);

        if (!temperatures.empty()) {
            std_msgs::msg::Float32MultiArray temp_msg;
            temp_msg.data = temperatures;
            temperature_pub_->publish(temp_msg);
        }

        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "KVMS voltage=%.1fV current=%.1fA soc=%.1f%% cells=%zu temperatures=%zu cycles=%u state=%u",
            voltage, ros_current, percentage * 100.0f, voltages.size(), temperatures.size(),
            cycle_count, charge_discharge_state);
    }

    void querySchedulerTick() {
        const auto now = std::chrono::steady_clock::now();
        if (!isSerialReady() || reconnect_requested_.load()) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(pending_query_mutex_);
            if (pending_query_.has_value()) {
                if (now - pending_query_->sent_at < 2s) {
                    return;
                }
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000,
                    "KVMS query timeout start=0x%04X count=%u",
                    pending_query_->start_address, pending_query_->register_count);
                pending_query_.reset();
                const int timeouts = consecutive_timeouts_.fetch_add(1) + 1;
                if (timeouts >= kMaxConsecutiveTimeouts) {
                    RCLCPP_WARN(
                        get_logger(),
                        "%d consecutive KVMS query timeouts, requesting serial reconnect",
                        timeouts);
                    consecutive_timeouts_.store(0);
                    reconnect_requested_.store(true);
                    return;
                }
            }
        }

        if (now - last_any_send_ < std::chrono::milliseconds(kMinQueryGapMs)) {
            return;
        }

        if (basic_info_rate_ > 0.0 &&
            now - last_basic_send_ >= std::chrono::duration<double>(1.0 / basic_info_rate_)) {
            sendReadCommand(kRealtimeStartAddress, kRealtimeRegisterCount);
            last_basic_send_ = now;
            last_any_send_ = now;
            return;
        }

        if (!device_info_received_ && now - last_device_info_send_ >= 5s) {
            sendReadCommand(kDeviceInfoStartAddress, kDeviceInfoRegisterCount);
            last_device_info_send_ = now;
            last_any_send_ = now;
            return;
        }

        if (extended_info_rate_ > 0.0 &&
            now - last_capacity_send_ >=
                std::chrono::duration<double>(1.0 / extended_info_rate_)) {
            sendReadCommand(kCapacityStartAddress, kCapacityRegisterCount);
            last_capacity_send_ = now;
            last_any_send_ = now;
        }
    }

    void sendReadCommand(uint16_t start_address, uint16_t register_count) {
        std::vector<uint8_t> frame = {
            kRequestAddress, kReadHoldingRegisters,
            static_cast<uint8_t>(start_address >> 8),
            static_cast<uint8_t>(start_address & 0xFF),
            static_cast<uint8_t>(register_count >> 8),
            static_cast<uint8_t>(register_count & 0xFF)
        };
        const auto checksum = calcChecksum(frame);
        frame.push_back(static_cast<uint8_t>(checksum & 0xFF));
        frame.push_back(static_cast<uint8_t>(checksum >> 8));
        {
            std::lock_guard<std::mutex> lock(pending_query_mutex_);
            pending_query_ = PendingQuery{
                start_address, register_count, std::chrono::steady_clock::now()};
        }
        sendCommand(frame);
    }

    void sendCommand(const std::vector<uint8_t> &cmd) {
        if (!isSerialReady()) {
            {
                std::lock_guard<std::mutex> lock(pending_query_mutex_);
                pending_query_.reset();
            }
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
            {
                std::lock_guard<std::mutex> lock(pending_query_mutex_);
                pending_query_.reset();
            }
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
        uint16_t crc = 0xFFFF;
        for (auto b : bytes) {
            crc ^= b;
            for (int bit = 0; bit < 8; ++bit) {
                if ((crc & 0x0001U) != 0U) {
                    crc = static_cast<uint16_t>((crc >> 1) ^ 0xA001U);
                } else {
                    crc = static_cast<uint16_t>(crc >> 1);
                }
            }
        }
        return crc;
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

    static constexpr uint8_t kRequestAddress = 0x81;
    static constexpr uint8_t kResponseAddress = 0x51;
    static constexpr uint8_t kReadHoldingRegisters = 0x03;
    static constexpr uint16_t kRealtimeStartAddress = 0x0000;
    static constexpr uint16_t kRealtimeRegisterCount = 0x007F;
    static constexpr uint16_t kCapacityStartAddress = 0x0109;
    static constexpr uint16_t kCapacityRegisterCount = 0x0004;
    static constexpr uint16_t kDeviceInfoStartAddress = 0x0178;
    static constexpr uint16_t kDeviceInfoRegisterCount = 0x0033;
    static constexpr size_t kMaxCellCount = 48;
    static constexpr size_t kMaxTemperatureCount = 8;
    static constexpr int kMinQueryGapMs = 400;

    std::string serial_port_;
    int baud_rate_ = 9600;
    double basic_info_rate_ = 1.0;
    double extended_info_rate_ = 0.02;
    std::string frame_id_;
    std::string battery_topic_;
    std::string cell_voltage_topic_;
    std::string temperature_topic_;
    std::string rated_capacity_topic_;
    std::string actual_capacity_topic_;
    std::string software_version_topic_;
    std::string hw_version_topic_;
    std::string platform_version_topic_;
    std::string serial_number_topic_;
    std::string machine_code_topic_;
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
    std::atomic<int> consecutive_timeouts_{0};

    static constexpr int kInitMaxAttempts = 5;
    static constexpr int kInitProbeTimeoutMs = 500;
    static constexpr int kMaxConsecutiveTimeouts = 5;

    rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr cell_voltage_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr temperature_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr rated_capacity_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr actual_capacity_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr software_version_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr hw_version_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr platform_version_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr serial_number_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr machine_code_pub_;

    rclcpp::TimerBase::SharedPtr query_timer_;

    static constexpr int kQueryTickMs = 50;
    std::chrono::steady_clock::time_point last_basic_send_;
    std::chrono::steady_clock::time_point last_capacity_send_;
    std::chrono::steady_clock::time_point last_device_info_send_;
    std::chrono::steady_clock::time_point last_any_send_;
    std::vector<uint8_t> rx_modbus_buffer_;
    std::mutex pending_query_mutex_;
    std::optional<PendingQuery> pending_query_;
    float rated_capacity_ah_ = NAN;
    float actual_capacity_ah_ = NAN;
    bool device_info_received_ = false;
    std::string software_version_;
    std::string hardware_version_;
    std::string platform_version_;
    std::string serial_number_;
    std::string machine_code_;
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
