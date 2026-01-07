#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_srvs/srv/trigger.hpp"
#include <thread>
#include <mutex>
#include <atomic>
#include <vector>
#include <chrono>
#include <serial_driver/serial_driver.hpp>

using namespace std::chrono_literals;
using namespace drivers::serial_driver;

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
        
        // 验证传感器地址
        if (sensor_address_ < 1 || sensor_address_ > 4) {
            RCLCPP_ERROR(this->get_logger(), "Invalid sensor address: %d. Must be 1-4.", sensor_address_);
            throw std::runtime_error("Invalid sensor address");
        }
        
        // 初始化串口
        initSerial();
        
        // 设置传感器工作模式
        if (changeTriggerMode(trigger_mode_)) {
            RCLCPP_INFO(this->get_logger(), "Trigger mode set to %s (will take effect after sensor reboot)", trigger_mode_.c_str());
        } else {
            RCLCPP_WARN(this->get_logger(), "Failed to set trigger mode to %s", trigger_mode_.c_str());
        }
        
        // 等待模式设置完成
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        
        // 清空串口接收缓冲区，避免配置命令的响应字节干扰数据流
        flushSerialBuffer();
        
        // 创建发布者
        range_pub_ = this->create_publisher<sensor_msgs::msg::Range>(range_topic_, 10);
        
        // 创建服务 - 修改地址
        change_address_service_ = this->create_service<std_srvs::srv::Trigger>(
            "change_address",
            std::bind(&UARTUltrasonicsNode::changeAddressCallback, this,
                     std::placeholders::_1, std::placeholders::_2));
        
        // 创建服务 - 修改工作模式
        change_mode_service_ = this->create_service<std_srvs::srv::Trigger>(
            "change_mode",
            std::bind(&UARTUltrasonicsNode::changeModeCallback, this,
                     std::placeholders::_1, std::placeholders::_2));
        
        // 创建定时器（如果是单次触发模式，用于定期发送查询命令）
        if (trigger_mode_ == "single") {
            auto timer_period = std::chrono::duration<double>(1.0 / publish_rate_);
            timer_ = this->create_wall_timer(
                std::chrono::duration_cast<std::chrono::milliseconds>(timer_period),
                std::bind(&UARTUltrasonicsNode::timerCallback, this));
        }
        
        // 启动异步接收线程
        async_receive_message();
        
        RCLCPP_INFO(this->get_logger(), "UART Ultrasonics Node initialized");
        RCLCPP_INFO(this->get_logger(), "Serial Port: %s, Baud Rate: %d", serial_port_.c_str(), baud_rate_);
        RCLCPP_INFO(this->get_logger(), "Sensor Address: %d, Trigger Mode: %s", sensor_address_, trigger_mode_.c_str());
    }
    
    ~UARTUltrasonicsNode() {
        RCLCPP_INFO(this->get_logger(), "Shutting down UART Ultrasonics Node");
        
        stop_thread_ = true;
        
        if (rec_thread_.joinable()) {
            rec_thread_.join();
        }
        
        if (serial_driver_) {
            try {
                std::lock_guard<std::mutex> lock(*serial_mutex_);
                serial_driver_->port()->close();
            } catch (const std::exception &ex) {
                RCLCPP_ERROR(this->get_logger(), "Error closing serial port: %s", ex.what());
            }
        }
    }

private:
    // 初始化串口
    void initSerial() {
        const auto fc = getFlowControl(this->get_parameter("flow_control").as_string());
        const auto pt = getParity(this->get_parameter("parity").as_string());
        const auto sb = getStopBits(this->get_parameter("stop_bits").as_string());
        SerialPortConfig serial_config(baud_rate_, fc, pt, sb);
        
        try {
            io_context_ = std::make_shared<IoContext>(1);
            serial_driver_ = std::make_unique<SerialDriver>(*io_context_);
            serial_driver_->init_port(serial_port_, serial_config);
            serial_driver_->port()->open();
            serial_mutex_ = std::make_shared<std::mutex>();
            RCLCPP_INFO(this->get_logger(), "Initialized serial driver for %s", serial_port_.c_str());
        } catch (const std::exception &ex) {
            RCLCPP_ERROR(this->get_logger(), "Error creating serial driver: %s", ex.what());
            throw;
        }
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
    
    // 异步接收数据
    void async_receive_message() {
        rec_thread_ = std::thread(&UARTUltrasonicsNode::get_data_thread, this);
    }
    
    // 数据接收线程
    void get_data_thread() {
        auto port = serial_driver_->port();
        std::vector<uint8_t> data;
        data.resize(1024);
        
        while (rclcpp::ok() && !stop_thread_) {
            try {
                auto size_data = port->receive(data);
                // RCLCPP_DEBUG(this->get_logger(),
                //     "Received %zu bytes", size_data);
                for (size_t i = 0; i < size_data; i++) {
                    data_receive_prepare(data[i]);
                }
            } catch (const std::exception &e) {
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "Error receiving data: %s", e.what());
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    
    // 数据接收状态机
    void data_receive_prepare(uint8_t data) {
        static uint8_t RxBuffer[8];
        static uint8_t state = 0;
        static uint8_t data_cnt = 0;
        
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
                processDistanceData(RxBuffer);
                break;
                
            default:
                state = 0;
                break;
        }
    }
    
    // 处理距离数据
    void processDistanceData(const uint8_t* buffer) {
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
        auto msg = sensor_msgs::msg::Range();
        msg.header.stamp = this->now();
        msg.header.frame_id = frame_id_;
        msg.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
        msg.field_of_view = field_of_view_;
        msg.min_range = min_range_;
        msg.max_range = max_range_;
        msg.range = distance;
        
        range_pub_->publish(msg);
        
        RCLCPP_DEBUG(this->get_logger(), "Distance: %.3f m (TOF: %d us)", distance, tof_us);
    }
    
    // 发送命令
    void sendCommand(const std::vector<uint8_t> &cmd) {
        if (!serial_driver_ || !serial_driver_->port()->is_open()) {
            RCLCPP_WARN(this->get_logger(), "Serial port not open, cannot send command");
            return;
        }
        
        try {
            std::lock_guard<std::mutex> lock(*serial_mutex_);
            serial_driver_->port()->send(cmd);
        } catch (const std::exception &e) {
            RCLCPP_ERROR(this->get_logger(), "Serial write error: %s", e.what());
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
    
    // 串口相关
    std::shared_ptr<IoContext> io_context_;
    std::unique_ptr<SerialDriver> serial_driver_;
    std::shared_ptr<std::mutex> serial_mutex_;
    
    // 线程相关
    std::thread rec_thread_;
    std::atomic<bool> stop_thread_{false};
    
    // ROS相关
    rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr range_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr change_address_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr change_mode_service_;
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
