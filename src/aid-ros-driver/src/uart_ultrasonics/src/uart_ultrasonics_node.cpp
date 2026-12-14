#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_srvs/srv/trigger.hpp"
#include <thread>
#include <mutex>
#include <atomic>
#include <vector>
#include <chrono>
#include <condition_variable>
#include <serial_driver/serial_driver.hpp>
#include <cstring>
#include <cstdlib>
#include <unistd.h>

using namespace std::chrono_literals;
using namespace drivers::serial_driver;

// 传感器型号枚举
enum class SensorModel {
    STANDARD,      // 原有的标准型号
    UETCH101_HEX,  // UETCH101DSB0900十六进制协议
    UETCH101_STR,  // UETCH101DSB0900字符串协议
    SR04T_A1,      // SR04T-A1超声波传感器（UART模式）
    DYP_ME007YS_TX // DYP-ME007YS-TX超声波传感器
};

class UARTUltrasonicsNode : public rclcpp::Node {
public:
    UARTUltrasonicsNode()
        : Node("uart_ultrasonics_node") {
        
        // 声明并获取参数
        this->declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
        this->declare_parameter<int>("baud_rate", 19200);
        this->declare_parameter<std::string>("flow_control", "none");
        this->declare_parameter<std::string>("parity", "none");
        this->declare_parameter<std::string>("stop_bits", "1");
        this->declare_parameter<int>("sensor_address", 1);
        this->declare_parameter<std::string>("trigger_mode", "single");
        this->declare_parameter<double>("publish_rate", 10.0);
        this->declare_parameter<std::string>("frame_id", "ultrasonic_link");
        this->declare_parameter<std::string>("range_topic", "ultrasonic/range");
        this->declare_parameter<double>("min_range", 0.02);
        this->declare_parameter<double>("max_range", 5.0);
        this->declare_parameter<double>("field_of_view", 0.5);
        this->declare_parameter<std::string>("sensor_model", "standard");
        this->declare_parameter<int>("uetch101_data_type", 3);
        this->declare_parameter<double>("rx_timeout_sec", 5.0);
        this->declare_parameter<double>("reconnect_retry_sec", 2.0);
        this->declare_parameter<double>("device_wait_sec", 30.0);
        
        serial_port_ = this->get_parameter("serial_port").as_string();
        baud_rate_ = this->get_parameter("baud_rate").as_int();
        sensor_address_ = this->get_parameter("sensor_address").as_int();
        trigger_mode_ = this->get_parameter("trigger_mode").as_string();
        publish_rate_ = this->get_parameter("publish_rate").as_double();
        frame_id_ = this->get_parameter("frame_id").as_string();
        range_topic_ = this->get_parameter("range_topic").as_string();
        min_range_ = this->get_parameter("min_range").as_double();
        max_range_ = this->get_parameter("max_range").as_double();
        field_of_view_ = this->get_parameter("field_of_view").as_double();
        rx_timeout_sec_ = this->get_parameter("rx_timeout_sec").as_double();
        reconnect_retry_sec_ = this->get_parameter("reconnect_retry_sec").as_double();
        device_wait_sec_ = this->get_parameter("device_wait_sec").as_double();
        serial_mutex_ = std::make_shared<std::mutex>();
        
        // 解析传感器型号
        std::string model_str = this->get_parameter("sensor_model").as_string();
        if (model_str == "standard") {
            sensor_model_ = SensorModel::STANDARD;
            RCLCPP_INFO(this->get_logger(), "Using STANDARD sensor model");
        } else if (model_str == "uetch101_hex") {
            sensor_model_ = SensorModel::UETCH101_HEX;
            uetch101_data_type_ = this->get_parameter("uetch101_data_type").as_int();
            RCLCPP_INFO(this->get_logger(), "Using UETCH101 HEX sensor model, data type: %d", uetch101_data_type_);
        } else if (model_str == "uetch101_str") {
            sensor_model_ = SensorModel::UETCH101_STR;
            RCLCPP_INFO(this->get_logger(), "Using UETCH101 STRING sensor model");
        } else if (model_str == "sr04t_a1") {
            sensor_model_ = SensorModel::SR04T_A1;
            RCLCPP_INFO(this->get_logger(), "Using SR04T-A1 sensor model");
        } else if (model_str == "dyp_me007ys_tx") {
            sensor_model_ = SensorModel::DYP_ME007YS_TX;
            RCLCPP_INFO(this->get_logger(), "Using DYP-ME007YS-TX sensor model");
        } else {
            RCLCPP_ERROR(this->get_logger(), "Unknown sensor model: %s", model_str.c_str());
            throw std::runtime_error("Unknown sensor model");
        }
        
        // 验证传感器地址（仅对标准型号）
        if (sensor_model_ == SensorModel::STANDARD) {
            if (sensor_address_ < 1 || sensor_address_ > 4) {
                RCLCPP_ERROR(this->get_logger(), "Invalid sensor address: %d. Must be 1-4.", sensor_address_);
                throw std::runtime_error("Invalid sensor address");
            }
        }
        
        // 初始化串口（失败时不退出，转由后台接收线程持续重连）
        initSerial();
        if (!rclcpp::ok()) {
            return;
        }
        
        // 设置传感器工作模式（仅对标准型号且串口已打开时）
        if (sensor_model_ == SensorModel::STANDARD && currentPort()) {
            if (changeTriggerMode(trigger_mode_)) {
                RCLCPP_INFO(this->get_logger(), "Trigger mode set to %s (will take effect after sensor reboot)", trigger_mode_.c_str());
            } else {
                RCLCPP_WARN(this->get_logger(), "Failed to set trigger mode to %s", trigger_mode_.c_str());
            }
            
            // 等待模式设置完成
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            
            // 清空串口接收缓冲区，避免配置命令的响应字节干扰数据流
            flushSerialBuffer();
        }
        
        // 创建发布者
        range_pub_ = this->create_publisher<sensor_msgs::msg::Range>(range_topic_, 10);
        
        // 创建服务 - 修改地址（仅对标准型号）
        if (sensor_model_ == SensorModel::STANDARD) {
            change_address_service_ = this->create_service<std_srvs::srv::Trigger>(
                "change_address",
                std::bind(&UARTUltrasonicsNode::changeAddressCallback, this,
                         std::placeholders::_1, std::placeholders::_2));
            
            // 创建服务 - 修改工作模式
            change_mode_service_ = this->create_service<std_srvs::srv::Trigger>(
                "change_mode",
                std::bind(&UARTUltrasonicsNode::changeModeCallback, this,
                         std::placeholders::_1, std::placeholders::_2));
        }
        
        // 创建定时器（如果是单次触发模式，用于定期发送查询命令）
        if (sensor_model_ == SensorModel::STANDARD && trigger_mode_ == "single") {
            auto timer_period = std::chrono::duration<double>(1.0 / publish_rate_);
            timer_ = this->create_wall_timer(
                std::chrono::duration_cast<std::chrono::milliseconds>(timer_period),
                std::bind(&UARTUltrasonicsNode::timerCallback, this));
        }

        // Firmware version service
        firmware_version_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "firmware_version/ultrasonics",
            std::bind(&UARTUltrasonicsNode::firmwareVersionCallback, this,
                     std::placeholders::_1, std::placeholders::_2));
        
        // 启动异步接收线程
        async_receive_message();
        
        RCLCPP_INFO(this->get_logger(), "UART Ultrasonics Node initialized");
        RCLCPP_INFO(this->get_logger(), "Serial Port: %s, Baud Rate: %d", serial_port_.c_str(), baud_rate_);
        RCLCPP_INFO(this->get_logger(), "Sensor Address: %d, Trigger Mode: %s", sensor_address_, trigger_mode_.c_str());
    }
    
    ~UARTUltrasonicsNode() {
        RCLCPP_INFO(this->get_logger(), "Shutting down UART Ultrasonics Node");
        
        stop_thread_ = true;
        stop_cv_.notify_all();
        
        if (rec_thread_.joinable()) {
            rec_thread_.join();
        }
        
        closeSerial();
    }

private:
    static int64_t nowNs() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    static bool deviceExists(const std::string &path) {
        return ::access(path.c_str(), F_OK) == 0;
    }

    bool waitForStop(std::chrono::milliseconds dur) {
        std::unique_lock<std::mutex> lk(stop_mutex_);
        return stop_cv_.wait_for(lk, dur, [this]() {
            return stop_thread_.load() || !rclcpp::ok();
        });
    }

    std::shared_ptr<SerialPort> currentPort() {
        std::lock_guard<std::mutex> lock(*serial_mutex_);
        if (serial_driver_ && serial_driver_->port() && serial_driver_->port()->is_open()) {
            return serial_driver_->port();
        }
        return nullptr;
    }

    void closeSerial() {
        std::lock_guard<std::mutex> lock(*serial_mutex_);
        try {
            if (serial_driver_ && serial_driver_->port() && serial_driver_->port()->is_open()) {
                serial_driver_->port()->close();
            }
        } catch (const std::exception &ex) {
            RCLCPP_WARN(this->get_logger(), "Error closing serial port: %s", ex.what());
        }
        serial_driver_.reset();
        io_context_.reset();
    }

    void resetParseState() {
        std_state_ = 0;
        std_cnt_ = 0;
        hex_state_ = 0;
        hex_cnt_ = 0;
        str_idx_ = 0;
        ff_state_ = 0;
        ff_cnt_ = 0;
        ver_frame_state_ = 0;
        ver_frame_buf_.clear();
    }

    bool openSerial(int max_attempts) {
        const auto fc = getFlowControl(this->get_parameter("flow_control").as_string());
        const auto pt = getParity(this->get_parameter("parity").as_string());
        const auto sb = getStopBits(this->get_parameter("stop_bits").as_string());
        SerialPortConfig serial_config(baud_rate_, fc, pt, sb);

        for (int i = 0; i < max_attempts; i++) {
            if (stop_thread_.load() || !rclcpp::ok()) {
                return false;
            }
            try {
                closeSerial();
                std::lock_guard<std::mutex> lock(*serial_mutex_);
                io_context_ = std::make_shared<IoContext>(1);
                serial_driver_ = std::make_unique<SerialDriver>(*io_context_);
                serial_driver_->init_port(serial_port_, serial_config);
                serial_driver_->port()->open();
                last_rx_ns_.store(nowNs());
                RCLCPP_INFO(get_logger(), "Initialized serial driver for %s", serial_port_.c_str());
                return true;
            } catch (const std::exception &e) {
                RCLCPP_WARN(get_logger(), "Serial open attempt %d/%d failed: %s", i + 1, max_attempts, e.what());
                closeSerial();
                if (i + 1 < max_attempts) {
                    waitForStop(std::chrono::seconds(1));
                }
            }
        }
        return false;
    }

    // 初始化串口
    void initSerial() {
        if (!deviceExists(serial_port_) && device_wait_sec_ > 0.0) {
            RCLCPP_WARN(this->get_logger(), "%s not found, waiting up to %.0f s",
                serial_port_.c_str(), device_wait_sec_);
            const auto deadline = std::chrono::steady_clock::now() +
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::duration<double>(device_wait_sec_));
            while (!deviceExists(serial_port_) &&
                   std::chrono::steady_clock::now() < deadline &&
                   !stop_thread_.load() && rclcpp::ok()) {
                waitForStop(std::chrono::milliseconds(200));
            }
        }
        if (!openSerial(3)) {
            markNeedReconnect("initial serial open failed");
        }
    }

    bool isRxTimeout() const {
        if (rx_timeout_sec_ <= 0.0) {
            return false;
        }
        const int64_t last = last_rx_ns_.load();
        if (last <= 0) {
            return false;
        }
        const double elapsed = static_cast<double>(nowNs() - last) * 1e-9;
        return elapsed > rx_timeout_sec_;
    }

    void markNeedReconnect(const std::string &reason) {
        std::lock_guard<std::mutex> lk(reconnect_reason_mutex_);
        if (!need_reconnect_.exchange(true)) {
            reconnect_reason_ = reason;
            RCLCPP_WARN(this->get_logger(), "Ultrasonics serial link lost: %s, reconnecting...", reason.c_str());
        }
    }

    bool reconnectSerial() {
        std::string reason;
        {
            std::lock_guard<std::mutex> lk(reconnect_reason_mutex_);
            reason = reconnect_reason_;
        }
        RCLCPP_WARN(this->get_logger(), "Ultrasonics reconnect start (reason: %s)", reason.c_str());
        closeSerial();
        resetParseState();

        int attempt = 0;
        const auto retry_ms = std::chrono::milliseconds(
            std::max(200, static_cast<int>(reconnect_retry_sec_ * 1000.0)));
        while (!stop_thread_.load() && rclcpp::ok()) {
            attempt++;
            if (!deviceExists(serial_port_)) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                    "Ultrasonics reconnect: %s not found", serial_port_.c_str());
                waitForStop(retry_ms);
                continue;
            }
            if (openSerial(1)) {
                need_reconnect_.store(false);
                reconnect_total_count_++;
                RCLCPP_INFO(this->get_logger(),
                    "Ultrasonics serial reconnected on attempt %d (total %d times), port %s",
                    attempt, reconnect_total_count_, serial_port_.c_str());
                if (sensor_model_ == SensorModel::STANDARD) {
                    flushSerialBuffer();
                }
                return true;
            }
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "Ultrasonics reconnect attempt %d failed: %s", attempt, serial_port_.c_str());
            waitForStop(retry_ms);
        }
        return false;
    }
    
    // 清空串口接收缓冲区
    void flushSerialBuffer() {
        if (!serial_driver_ || !serial_driver_->port()->is_open()) {
            return;
        }
        
        try {
            auto port = serial_driver_->port();
            std::vector<uint8_t> dummy_buffer;
            dummy_buffer.resize(1024);
            
            // 尝试读取所有待处理的数据并丢弃
            size_t total_flushed = 0;
            for (int i = 0; i < 10; i++) {  // 最多尝试10次
                auto bytes_read = port->receive(dummy_buffer);
                if (bytes_read == 0) {
                    break;  // 没有更多数据
                }
                total_flushed += bytes_read;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            
            if (total_flushed > 0) {
                RCLCPP_INFO(this->get_logger(), "Flushed %zu bytes from serial buffer", total_flushed);
            }
        } catch (const std::exception &e) {
            RCLCPP_WARN(this->get_logger(), "Error flushing serial buffer: %s", e.what());
        }
    }

    // Firmware version query callback - sends command, waits for read thread to parse response
    void firmwareVersionCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        if (!serial_driver_ || !serial_driver_->port()->is_open()) {
            response->success = false;
            response->message = "Serial port not open";
            return;
        }

        // Clear previous result and arm the version parser
        {
            std::lock_guard<std::mutex> lock(fw_mutex_);
            fw_version_result_.clear();
            fw_version_ready_ = false;
        }
        waiting_for_version_ = true;

        // Send version query command: 01 32 34 30 3B 44 3B 02 35 33 05 0A
        std::vector<uint8_t> cmd = {0x01, 0x32, 0x34, 0x30, 0x3B, 0x44, 0x3B, 0x02, 0x35, 0x33, 0x05, 0x0A};
        sendCommand(cmd);

        // Wait for the read thread to parse the version response
        std::unique_lock<std::mutex> lock(fw_mutex_);
        bool got_it = fw_cv_.wait_for(lock, std::chrono::seconds(3), [this]() {
            return fw_version_ready_;
        });

        waiting_for_version_ = false;

        if (got_it && !fw_version_result_.empty()) {
            response->success = true;
            response->message = fw_version_result_;
        } else {
            response->success = false;
            response->message = "Ultrasonics: no version response within timeout";
        }
    }
    
    // 异步接收数据
    void async_receive_message() {
        rec_thread_ = std::thread(&UARTUltrasonicsNode::get_data_thread, this);
    }
    
    // 数据接收线程
    void get_data_thread() {
        std::vector<uint8_t> data(1024);
        int consecutive_errors = 0;
        
        while (rclcpp::ok() && !stop_thread_) {
            if (need_reconnect_.load()) {
                reconnectSerial();
                consecutive_errors = 0;
                continue;
            }
            if (!deviceExists(serial_port_)) {
                markNeedReconnect("device disappeared");
                continue;
            }
            auto port = currentPort();
            if (!port) {
                markNeedReconnect("port closed");
                continue;
            }
            if (isRxTimeout()) {
                markNeedReconnect("rx timeout");
                continue;
            }
            try {
                auto size_data = port->receive(data);
                if (size_data > 0) {
                    consecutive_errors = 0;
                    last_rx_ns_.store(nowNs());
                    for (size_t i = 0; i < size_data; i++) {
                        data_receive_prepare(data[i]);
                    }
                }
            } catch (const std::exception &e) {
                consecutive_errors++;
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "Error receiving data (%d): %s", consecutive_errors, e.what());
                if (consecutive_errors >= 5) {
                    markNeedReconnect(std::to_string(consecutive_errors) + " consecutive receive errors");
                    consecutive_errors = 0;
                    continue;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    
    // 数据接收状态机
    void data_receive_prepare(uint8_t data) {
        // 版本帧解析: 03 [ASCII;...] 02 [chk_h] [chk_l] 05 0A
        if (waiting_for_version_) {
            if (ver_frame_state_ == 1) {
                ver_frame_buf_.push_back(data);
                if (ver_frame_buf_.size() > 128) {
                    ver_frame_state_ = 0;
                } else if (data == 0x0A && ver_frame_buf_.size() >= 3 && ver_frame_buf_[ver_frame_buf_.size() - 2] == 0x05) {
                    parseVersionFrame(ver_frame_buf_);
                    ver_frame_state_ = 0;
                }
                return;
            }
            if (data == 0x03) {
                ver_frame_buf_ = {data};
                ver_frame_state_ = 1;
                return;
            }
        }

        // 正常测量数据解析
        switch (sensor_model_) {
            case SensorModel::STANDARD:
                data_receive_standard(data);
                break;
            case SensorModel::UETCH101_HEX:
                data_receive_uetch101_hex(data);
                break;
            case SensorModel::SR04T_A1:
            case SensorModel::DYP_ME007YS_TX:
                // SR04T-A1 与 DYP-ME007YS-TX 协议一致（0xFF H L SUM），共用同一解析
                data_receive_4byte_ff(data);
                break;
            case SensorModel::UETCH101_STR:
                data_receive_uetch101_str(data);
                break;
        }
    }

    // 发布 Range 消息（统一封装，消除重复代码）
    void publishRange(double distance) {
        auto msg = sensor_msgs::msg::Range();
        msg.header.stamp = this->now();
        msg.header.frame_id = frame_id_;
        msg.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
        msg.field_of_view = field_of_view_;
        msg.min_range = min_range_;
        msg.max_range = max_range_;

        if (!std::isfinite(distance) ||
            distance >= msg.max_range) {
        // 无回波或超过测量范围
        msg.range = msg.max_range;
        }
        else if (distance <= msg.min_range) {
        msg.range = msg.min_range;
        }
        else {
        msg.range = distance;
        }

        range_pub_->publish(msg);
    }

    // 解析版本响应帧
    void parseVersionFrame(const std::vector<uint8_t>& frame) {
        // 帧格式: 03 [data;data;VERSION;] 02 [chk_h] [chk_l] 05 0A
        // 找到 0x02 分隔符
        int stx_pos = -1;
        for (size_t i = 1; i < frame.size(); i++) {
            if (frame[i] == 0x02) {
                stx_pos = (int)i;
                break;
            }
        }
        if (stx_pos < 2) return;

        // 提取数据段 (frame[1] ~ frame[stx_pos-1])，用分号分割
        std::string frame_data;
        for (int i = 1; i < stx_pos; i++) {
            frame_data += (char)frame[i];
        }

        // 找包含字母且长度>2的字段作为版本号
        std::string version;
        size_t pos = 0;
        while (pos < frame_data.size()) {
            size_t next = frame_data.find(';', pos);
            std::string field;
            if (next == std::string::npos) {
                field = frame_data.substr(pos);
                pos = frame_data.size();
            } else {
                field = frame_data.substr(pos, next - pos);
                pos = next + 1;
            }
            if (field.size() > 2) {
                bool has_alpha = false;
                for (char c : field) {
                    if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z')) {
                        has_alpha = true;
                        break;
                    }
                }
                if (has_alpha) {
                    version = field;
                }
            }
        }

        // 通知等待的服务回调
        {
            std::lock_guard<std::mutex> lock(fw_mutex_);
            fw_version_result_ = version.empty() ? frame_data : version;
            fw_version_ready_ = true;
        }
        fw_cv_.notify_one();
    }
    
    // 标准型号数据接收
    void data_receive_standard(uint8_t data) {
        auto &RxBuffer = std_buf_;
        auto &state = std_state_;
        auto &data_cnt = std_cnt_;
        
        // 状态机解析超声波数据协议
        // 返回数据: H8 L8 ID sum
        // H8 L8为16位tof时间uS的高低字节
        // sum = ~(H8 + L8 + ID) & 0xFF
        
        switch (state) {
            case 0:  // 等待接收第一个字节(H8)
                RxBuffer[0] = data;
                state = 1;
                data_cnt = 1;
                break;
                
            case 1:  // 接收第二个字节(L8)
                RxBuffer[1] = data;
                state = 2;
                data_cnt = 2;
                break;
                
            case 2:  // 接收第三个字节(ID)
                RxBuffer[2] = data;
                // 验证ID是否合理(1-4)
                if (data >= 1 && data <= 4) {
                    state = 3;
                    data_cnt = 3;
                } else {
                    // ID不合理，可能数据错位，重新开始
                    RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                        "Invalid ID received: %d, resetting state machine", data);
                    state = 0;
                }
                break;
                
            case 3:  // 接收第四个字节(checksum)
                RxBuffer[3] = data;
                data_cnt = 4;
                state = 0;  // 重置状态
                
                // 处理接收到的完整数据包
                processDistanceDataStandard(RxBuffer);
                break;
                
            default:
                state = 0;
                break;
        }
    }
    
    // UETCH101十六进制协议数据接收
    void data_receive_uetch101_hex(uint8_t data) {
        auto &RxBuffer = hex_buf_;
        auto &state = hex_state_;
        auto &data_cnt = hex_cnt_;
        
        // 协议: A5 5A 00 03 A0 00 24 18 00 DF
        // 帧头(2) 错误值(1) 数据类型(1) 距离(2) 振幅(2) 盲区标志(1) 校验位(1)
        
        switch (state) {
            case 0:  // 等待帧头第一字节 0xA5
                if (data == 0xA5) {
                    RxBuffer[0] = data;
                    state = 1;
                    data_cnt = 1;
                }
                break;
                
            case 1:  // 等待帧头第二字节 0x5A
                if (data == 0x5A) {
                    RxBuffer[1] = data;
                    state = 2;
                    data_cnt = 2;
                } else {
                    state = 0;  // 重新开始
                }
                break;
                
            case 2:  // 接收剩余8字节
                RxBuffer[data_cnt] = data;
                data_cnt++;
                
                if (data_cnt >= 10) {
                    // 接收完整，处理数据
                    processDistanceDataUETCH101Hex(RxBuffer);
                    state = 0;
                    data_cnt = 0;
                }
                break;
                
            default:
                state = 0;
                data_cnt = 0;
                break;
        }
    }
    
    // UETCH101字符串协议数据接收
    void data_receive_uetch101_str(uint8_t data) {
        auto &str_buffer = str_buf_;
        auto &str_idx = str_idx_;
        
        // 字符串版本格式: "Range: 120 mm Amplitude: 2000\r\n"
        
        if (data == '\n') {
            // 换行符，表示一帧数据结束
            str_buffer[str_idx] = '\0';
            processDistanceDataUETCH101Str(str_buffer);
            str_idx = 0;
        } else if (str_idx < 127) {
            str_buffer[str_idx++] = data;
        } else {
            // 缓冲区溢出，重置
            str_idx = 0;
        }
    }
    
    // 处理标准型号距离数据
    void processDistanceDataStandard(const uint8_t* buffer) {
        uint8_t h8 = buffer[0];
        uint8_t l8 = buffer[1];
        uint8_t id = buffer[2];
        uint8_t checksum = buffer[3];
        
        // 验证校验和: sum = ~(H8 + L8 + ID) & 0xFF
        uint8_t calculated_checksum = ~((h8 + l8 + id) & 0xFF);
        if (checksum != calculated_checksum) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "Checksum mismatch! Data[H8=0x%02X, L8=0x%02X, ID=%d, CS=0x%02X] Calculated: 0x%02X", 
                h8, l8, id, checksum, calculated_checksum);
            return;
        }
        
        // 验证ID (对于auto模式，接受任意ID；对于single模式，验证ID)
        if (trigger_mode_ == "single" && id != sensor_address_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "ID mismatch! Expected: %d, Received: %d", 
                sensor_address_, id);
            return;
        }
        
        // 计算距离
        // TOF时间(uS) = (H8 << 8) | L8
        uint16_t tof_us = (static_cast<uint16_t>(h8) << 8) | l8;
        
        // 转换为距离(米)
        // 假设声速为340m/s，距离 = (TOF * 声速) / 2
        // distance(m) = (tof_us * 1e-6 * 340) / 2 = tof_us * 0.00017
        double distance = tof_us * 0.00017;

        // 发布Range消息
        publishRange(distance);

        RCLCPP_DEBUG(this->get_logger(), "Distance: %.3f m (TOF: %d us)", distance, tof_us);
    }
    
    // 处理UETCH101十六进制协议距离数据
    void processDistanceDataUETCH101Hex(const uint8_t* buffer) {
        // 协议: A5 5A 00 03 A0 00 24 18 00 DF
        // 帧头(2) 错误值(1) 数据类型(1) 距离(2) 振幅(2) 盲区标志(1) 校验位(1)
        
        uint8_t error_code = buffer[2];
        // uint8_t data_type = buffer[3];  // 数据类型，当前未使用
        uint16_t distance_mm = (buffer[5] << 8) | buffer[4];  // 低位在前，高位在后
        uint16_t amplitude = (buffer[7] << 8) | buffer[6];
        uint8_t blind_zone_flag = buffer[8];
        uint8_t checksum = buffer[9];
        
        // 校验和验证
        uint8_t calculated_checksum = 0;
        for (int i = 2; i < 9; i++) {
            calculated_checksum += buffer[i];
        }
        calculated_checksum = calculated_checksum & 0xFF;
        
        if (checksum != calculated_checksum) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "UETCH101 Checksum mismatch! Received: 0x%02X, Calculated: 0x%02X", 
                checksum, calculated_checksum);
            return;
        }
        
        // 检查错误码
        if (error_code != 0) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "UETCH101 Error code: %d", error_code);
            return;
        }
        
        // 转换为距离(米)
        double distance = 0.0;
        if (distance_mm == 0xFFFF) {
            // 无目标
            distance = max_range_;
        } else {
            distance = distance_mm / 1000.0;
        }

        // 发布Range消息
        publishRange(distance);

        RCLCPP_DEBUG(this->get_logger(),
            "UETCH101 Distance: %.3f m (%d mm), Amplitude: %d, Blind zone: %d",
            distance, distance_mm, amplitude, blind_zone_flag);
    }
    
    // 处理UETCH101字符串协议距离数据
    void processDistanceDataUETCH101Str(const char* str_data) {
        // 字符串格式: "Range: 120 mm Amplitude: 2000\r\n" 或 "0\r\n"
        
        int range_mm = 0;
        int amplitude = 0;
        
        // 检查是否为简单的"0"格式
        if (str_data[0] == '0' && (str_data[1] == '\r' || str_data[1] == '\0')) {
            range_mm = 0;
            amplitude = 0;
        } else {
            // 解析 "Range: xxx mm Amplitude: xxxx" 格式
            const char* range_ptr = strstr(str_data, "Range:");
            const char* amplitude_ptr = strstr(str_data, "Amplitude:");
            
            if (range_ptr != nullptr && amplitude_ptr != nullptr) {
                // 找到range和amplitude的值的起始位置
                const char* range_start_ptr = range_ptr + strlen("Range:");
                const char* amplitude_start_ptr = amplitude_ptr + strlen("Amplitude:");
                
                // 从字符串中解析出range的值
                char* range_end_ptr;
                range_mm = (int)strtof(range_start_ptr, &range_end_ptr);
                
                // 从字符串中解析出amplitude的值
                char* amplitude_end_ptr;
                amplitude = (int)strtol(amplitude_start_ptr, &amplitude_end_ptr, 10);
            } else {
                // 解析失败
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "Failed to parse UETCH101 string: %s", str_data);
                return;
            }
        }
        
        // 转换为距离(米)
        double distance = range_mm / 1000.0;

        // 发布Range消息
        publishRange(distance);

        RCLCPP_DEBUG(this->get_logger(),
            "UETCH101 STR Distance: %.3f m (%d mm), Amplitude: %d",
            distance, range_mm, amplitude);
    }
    
    // 4字节 0xFF 帧头协议数据接收（SR04T-A1 与 DYP-ME007YS-TX 通用）
    // 协议: 0xFF Data_H Data_L SUM, SUM = (0xFF + Data_H + Data_L) & 0xFF
    void data_receive_4byte_ff(uint8_t data) {
        auto &RxBuffer = ff_buf_;
        auto &state = ff_state_;
        auto &data_cnt = ff_cnt_;

        switch (state) {
            case 0:  // 等待帧头 0xFF
                if (data == 0xFF) {
                    RxBuffer[0] = data;
                    state = 1;
                    data_cnt = 1;
                }
                break;
            case 1:  // 接收距离高字节
                RxBuffer[1] = data;
                state = 2;
                data_cnt = 2;
                break;
            case 2:  // 接收距离低字节
                RxBuffer[2] = data;
                state = 3;
                data_cnt = 3;
                break;
            case 3:  // 接收校验和
                RxBuffer[3] = data;
                data_cnt = 4;
                state = 0;  // 重置状态
                // 处理接收到的完整数据包
                processDistanceData4ByteFF(RxBuffer);
                break;
            default:
                state = 0;
                data_cnt = 0;
                break;
        }
    }

    // 处理4字节 0xFF 帧头协议距离数据（SR04T-A1 与 DYP-ME007YS-TX 通用）
    void processDistanceData4ByteFF(const uint8_t* buffer) {
        // 协议: 0xFF Data_H Data_L SUM
        uint8_t header = buffer[0];
        uint8_t data_h = buffer[1];
        uint8_t data_l = buffer[2];
        uint8_t checksum = buffer[3];

        // 校验和验证: SUM = (帧头 + Data_H + Data_L) & 0xFF
        uint8_t calculated_checksum = (header + data_h + data_l) & 0xFF;
        if (checksum != calculated_checksum) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "4Byte-FF Checksum mismatch! Data[FF=0x%02X, H=0x%02X, L=0x%02X, CS=0x%02X] Calculated: 0x%02X",
                header, data_h, data_l, checksum, calculated_checksum);
            return;
        }

        // 计算距离（毫米）: Distance = Data_H * 256 + Data_L
        uint16_t distance_mm = (static_cast<uint16_t>(data_h) << 8) | data_l;
        // 转换为距离(米)
        double distance = distance_mm / 1000.0;

        // 发布Range消息
        publishRange(distance);

        RCLCPP_DEBUG(this->get_logger(),
            "4Byte-FF Distance: %.3f m (%d mm)", distance, distance_mm);
    }
    
    // 发送命令
    void sendCommand(const std::vector<uint8_t> &cmd) {
        auto port = currentPort();
        if (!port) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "Serial port not open, cannot send command");
            return;
        }
        
        try {
            std::lock_guard<std::mutex> lock(*serial_mutex_);
            if (serial_driver_ && serial_driver_->port() && serial_driver_->port()->is_open()) {
                serial_driver_->port()->send(cmd);
            }
        } catch (const std::exception &e) {
            RCLCPP_ERROR(this->get_logger(), "Serial write error: %s", e.what());
            markNeedReconnect(std::string("serial write error: ") + e.what());
        }
    }
    
    // 发送距离查询命令（单次触发模式）
    void sendDistanceQuery() {
        // 协议: 00 55 1X 01 00
        // X为地址，可取1/2/3/4
        std::vector<uint8_t> cmd = {
            0x00, 0x55, 
            static_cast<uint8_t>(0x10 + sensor_address_), 
            0x01, 0x00
        };
        sendCommand(cmd);
    }
    
    // 修改传感器地址
    bool changeAddress(uint8_t new_address) {
        // 协议: 00 55 3X 00 0Y 00
        // X为当前地址，Y为新地址 重新上电后生效
        if (new_address < 1 || new_address > 4) {
            RCLCPP_ERROR(this->get_logger(), "Invalid new address: %d. Must be 1-4.", new_address);
            return false;
        }
        
        std::vector<uint8_t> cmd = {
            0x00, 0x55, 
            static_cast<uint8_t>(0x30 + sensor_address_), 
            0x00, 
            static_cast<uint8_t>(0x00 + new_address), 
            0x00
        };
        
        sendCommand(cmd);
        RCLCPP_INFO(this->get_logger(), "Address change command sent (effective after reboot)");
        return true;
    }
    
    // 修改触发模式
    bool changeTriggerMode(const std::string &mode) {
        // 协议: 
        // 自动触发: 00 55 3X 01 00 00
        // 单次触发: 00 55 3X 01 01 00
        uint8_t mode_byte = (mode == "auto") ? 0x00 : 0x01;
        
        std::vector<uint8_t> cmd = {
            0x00, 0x55, 
            static_cast<uint8_t>(0x30 + sensor_address_), 
            0x01, 
            mode_byte, 
            0x00
        };
        
        sendCommand(cmd);
        RCLCPP_INFO(this->get_logger(), "Trigger mode change command sent: %s (effective after reboot)", mode.c_str());
        return true;
    }
    
    // 定时器回调（单次触发模式）
    void timerCallback() {
        if (trigger_mode_ == "single") {
            sendDistanceQuery();
        }
    }
    
    // 修改地址服务回调
    void changeAddressCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        
        // 示例：修改到地址2，实际使用时应该从请求中获取
        uint8_t new_address = 2;
        
        if (changeAddress(new_address)) {
            response->success = true;
            response->message = "Address change command sent successfully. Reboot sensor to take effect.";
        } else {
            response->success = false;
            response->message = "Failed to change address.";
        }
    }
    
    // 修改模式服务回调
    void changeModeCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        
        // 切换模式
        std::string new_mode = (trigger_mode_ == "auto") ? "single" : "auto";
        
        if (changeTriggerMode(new_mode)) {
            response->success = true;
            response->message = "Trigger mode change command sent: " + new_mode + ". Reboot sensor to take effect.";
        } else {
            response->success = false;
            response->message = "Failed to change trigger mode.";
        }
    }
    
    // 辅助函数：获取流控制类型
    FlowControl getFlowControl(const std::string &flow_control_str) {
        if (flow_control_str == "none") return FlowControl::NONE;
        else if (flow_control_str == "hardware") return FlowControl::HARDWARE;
        else if (flow_control_str == "software") return FlowControl::SOFTWARE;
        throw std::invalid_argument("Invalid flow control");
    }
    
    // 辅助函数：获取校验位类型
    Parity getParity(const std::string &parity_str) {
        if (parity_str == "none") return Parity::NONE;
        else if (parity_str == "odd") return Parity::ODD;
        else if (parity_str == "even") return Parity::EVEN;
        throw std::invalid_argument("Invalid parity");
    }
    
    // 辅助函数：获取停止位类型
    StopBits getStopBits(const std::string &stop_bits_str) {
        if (stop_bits_str == "1") return StopBits::ONE;
        else if (stop_bits_str == "1.5") return StopBits::ONE_POINT_FIVE;
        else if (stop_bits_str == "2") return StopBits::TWO;
        throw std::invalid_argument("Invalid stop bits");
    }

    // 成员变量
    std::string serial_port_;
    int baud_rate_;
    int sensor_address_;
    std::string trigger_mode_;
    double publish_rate_;
    std::string frame_id_;
    std::string range_topic_;
    double min_range_;
    double max_range_;
    double field_of_view_;
    SensorModel sensor_model_;
    int uetch101_data_type_;  // UETCH101数据类型 (0/1/2/3)
    
    // 串口相关
    std::shared_ptr<IoContext> io_context_;
    std::unique_ptr<SerialDriver> serial_driver_;
    std::shared_ptr<std::mutex> serial_mutex_;
    
    // 线程相关
    std::thread rec_thread_;
    std::atomic<bool> stop_thread_{false};
    std::mutex stop_mutex_;
    std::condition_variable stop_cv_;

    // 断连重连相关
    double rx_timeout_sec_ = 5.0;
    double reconnect_retry_sec_ = 2.0;
    double device_wait_sec_ = 30.0;
    std::atomic<bool> need_reconnect_{false};
    std::atomic<int64_t> last_rx_ns_{0};
    std::mutex reconnect_reason_mutex_;
    std::string reconnect_reason_;
    int reconnect_total_count_ = 0;

    // 帧解析状态（便于重连时统一重置）
    uint8_t std_buf_[8]{};
    uint8_t std_state_ = 0;
    uint8_t std_cnt_ = 0;
    uint8_t hex_buf_[10]{};
    uint8_t hex_state_ = 0;
    uint8_t hex_cnt_ = 0;
    char str_buf_[128]{};
    int str_idx_ = 0;
    uint8_t ff_buf_[4]{};
    uint8_t ff_state_ = 0;
    uint8_t ff_cnt_ = 0;

    // 版本查询相关
    std::atomic<bool> waiting_for_version_{false};
    uint8_t ver_frame_state_ = 0;
    std::vector<uint8_t> ver_frame_buf_;
    std::mutex fw_mutex_;
    std::condition_variable fw_cv_;
    bool fw_version_ready_ = false;
    std::string fw_version_result_;
    
    // ROS相关
    rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr range_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr change_address_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr change_mode_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr firmware_version_srv_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    
    try {
        auto node = std::make_shared<UARTUltrasonicsNode>();
        rclcpp::spin(node);
    } catch (const std::exception &e) {
        RCLCPP_ERROR(rclcpp::get_logger("uart_ultrasonics"), "Exception: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    
    rclcpp::shutdown();
    return 0;
}
