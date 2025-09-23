#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/float32.hpp>
#include <serial_driver/serial_driver.hpp>
#include <memory>
#include <chrono>
#include <cmath>
#include <mutex>
#include <iomanip>
#include <atomic>

using namespace drivers::serial_driver;
using namespace std::chrono_literals;

class MotorController : public rclcpp::Node
{
public:
    MotorController() : Node("motor_controller"),
                        io_context_(std::make_shared<IoContext>(1)),
                        target_position_(0),
                        current_command_position_(0),
                        is_interpolating_(false),
                        limit_position_min_(0),
                        limit_position_max_(0),
                        limit_position_mid_(0)
    {
        if_first_ = true;
        is_calibrating_ = false;
        calib_status_ = 0;
        current_position_ = 0;
        
        // Mutex initialization
        position_mutex_ = std::make_shared<std::mutex>();
        serial_mutex_ = std::make_shared<std::mutex>();
        
        // 声明参数
        this->declare_parameter<std::string>("device_name", "/dev/ttyACM0");
        this->declare_parameter<int>("baud_rate", 115200);
        this->declare_parameter<std::string>("flow_control", "none");
        this->declare_parameter<std::string>("parity", "none");
        this->declare_parameter<std::string>("stop_bits", "1");
        this->declare_parameter<int>("interpolation_step_size", 100);  // 默认步长
        this->declare_parameter<int>("interpolation_interval_ms", 50); // 默认间隔(ms)

        // 获取参数
        const std::string device_name = this->get_parameter("device_name").as_string();
        const auto baud_rate = static_cast<uint32_t>(this->get_parameter("baud_rate").as_int());
        const auto fc = get_flow_control(this->get_parameter("flow_control").as_string());
        const auto pt = get_parity(this->get_parameter("parity").as_string());
        const auto sb = get_stop_bits(this->get_parameter("stop_bits").as_string());
        interpolation_step_size_ = this->get_parameter("interpolation_step_size").as_int();
        interpolation_interval_ms_ = this->get_parameter("interpolation_interval_ms").as_int();

        SerialPortConfig serial_config(baud_rate, fc, pt, sb);

        // 初始化串口驱动
        try
        {
            serial_driver_ = std::make_unique<SerialDriver>(*io_context_);
            serial_driver_->init_port(device_name, serial_config);
            serial_driver_->port()->open();
            RCLCPP_INFO(this->get_logger(), "Initialized serial driver for %s", device_name.c_str());
            RCLCPP_INFO(this->get_logger(), "Interpolation settings: step=%d, interval=%dms",
                        interpolation_step_size_, interpolation_interval_ms_);
        }
        catch (const std::exception &ex)
        {
            RCLCPP_ERROR(this->get_logger(), "Error creating serial driver: %s", ex.what());
            throw;
        }
        rclcpp::sleep_for(std::chrono::seconds(13));

        // 发布者
        speed_pub_ = this->create_publisher<std_msgs::msg::Int32>("motor_position", 10);

        // 订阅者
        speed_cmd_sub_ = this->create_subscription<std_msgs::msg::Int32>(
            "cmd_motor_position", 10,
            [this](const std_msgs::msg::Int32::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(*position_mutex_);
                if(is_calibrating_) {
                    return;
                }
                target_position_ = msg->data + limit_position_mid_;
                if(target_position_ < limit_position_min_) {
                    target_position_ = limit_position_min_;
                } else if(target_position_ > limit_position_max_) {
                    target_position_ = limit_position_max_;
                }
                is_interpolating_ = true;
                RCLCPP_INFO(this->get_logger(), "Received new target position: %d", target_position_);
            });

        start_stop_sub_ = this->create_subscription<std_msgs::msg::Int32>(
            "cmd_motor_start_stop", 10,
            [this](const std_msgs::msg::Int32::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(*serial_mutex_);
                // 1 = 启动, 0 = 停止
                if (msg->data == 1) {
                    sendCommand({0x23, 0x01, 0x01}); // 启动命令
                    RCLCPP_INFO(this->get_logger(), "Motor start command");
                } else {
                    sendCommand({0x23, 0x01, 0x02}); // 停止命令
                    RCLCPP_INFO(this->get_logger(), "Motor stop command");
                }
            });

        // 反馈读取定时器
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100), // 20Hz update rate
            [this]() {
                std::lock_guard<std::mutex> lock(*serial_mutex_);
                if (!serial_driver_ || !serial_driver_->port()->is_open()) {
                    RCLCPP_WARN(this->get_logger(), "Serial port not open, cannot read feedback");
                    return;
                }

                try {
                    // 读取位置 (命令 0x22 0x01 0x1E)
                    sendCommand({0x22, 0x01, 0x1E});
                } catch (const std::exception &e) {
                    RCLCPP_ERROR(this->get_logger(), "Feedback read error: %s", e.what());
                }
            });

        // 插值定时器
        interpolation_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(interpolation_interval_ms_),
            [this]() {
                

                
                if (!is_interpolating_) {
                    return;
                }

                // 计算移动方向和距离
                int32_t direction = (target_position_ > current_command_position_) ? 1 : -1;
                int32_t distance = std::abs(target_position_ - current_command_position_);

                // 如果距离小于步长，直接跳到目标位置
                if (distance <= interpolation_step_size_) {
                    current_command_position_ = target_position_;
                    is_interpolating_ = false;
                } else {
                    current_command_position_ += direction * interpolation_step_size_;
                }

                // 发送位置指令
                sendPositionCommand(current_command_position_);

                // 如果到达目标位置
                if (current_command_position_ == target_position_) {
                    RCLCPP_INFO(this->get_logger(), "Reached target position: %d", target_position_);
                    is_interpolating_ = false;
                }
            });

        async_receive_message();
    }

    void calibrationStep() {
        
        

        if(calib_status_ == 0) {
            //std::lock_guard<std::mutex> ser_lock(*serial_mutex_);
            std::lock_guard<std::mutex> pos_lock(*position_mutex_);
            sendCommand({0x23, 0x01, 0x01});
            target_position_ = current_position_ - 2000;
            is_interpolating_ = true;
            calib_status_ = 1;
        } else if(calib_status_ == 1) {
            std::lock_guard<std::mutex> pos_lock(*position_mutex_);
            static int count = 0;
            static int last_position = current_position_;
            count++;
            if(last_position - current_position_ > 20) {
                count = 0;
                last_position = current_position_;
            } 
            if(count > 20) {
                calib_status_ = 2;
                count = 0;
                last_position = current_position_;
                limit_position_min_ = current_position_ + 30;
                RCLCPP_INFO(this->get_logger(), "limit_position_min %d", limit_position_min_);
            }
        } else if(calib_status_ == 2) {
            std::lock_guard<std::mutex> pos_lock(*position_mutex_);
            target_position_ = current_position_ + 5000;
            is_interpolating_ = true;
            calib_status_ = 3;
        } else if(calib_status_ == 3) {
            std::lock_guard<std::mutex> pos_lock(*position_mutex_);
            static int count = 0;
            static int last_position = current_position_;
            count++;
            if(current_position_ - last_position > 20) {
                count = 0;
                last_position = current_position_;
            } 
            if(count > 20) {
                calib_status_ = 4;
                count = 0;
                last_position = current_position_;
                limit_position_max_ = current_position_ - 30;
                limit_position_mid_ = (limit_position_min_ + limit_position_max_) / 2;
                RCLCPP_INFO(this->get_logger(), "limit_position_max_ %d", limit_position_max_);
                if(abs(limit_position_min_ - limit_position_max_) < 1000) {
                    calib_status_ = 0;
                    RCLCPP_INFO(this->get_logger(), "Calib error,retry");
                }
            }
        } else if(calib_status_ == 4) {
            
            target_position_ = limit_position_mid_;
            is_interpolating_ = true;
            calib_status_ = 0;
            is_calibrating_ = false;
            calibration_timer_->cancel();
        }
    }

    ~MotorController()
    {
        if (serial_driver_)
        {
            try
            {
                std::lock_guard<std::mutex> lock(*serial_mutex_);
                serial_driver_->port()->close();
            }
            catch (const std::exception &ex)
            {
                RCLCPP_ERROR(this->get_logger(), "Error closing serial port: %s", ex.what());
            }
        }
    }

    void printHex(const std::vector<uint8_t> &response, size_t size)
    {
        std::cout << std::hex << std::setfill('0');
        for (uint8_t i = 0; i < size; i++)
        {
            std::cout << std::setw(2) << static_cast<int>(response[i]) << " ";
        }
        std::cout << std::dec << "\n" << std::endl;
    }

private:
    std::unique_ptr<SerialDriver> serial_driver_;
    std::shared_ptr<IoContext> io_context_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr speed_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr position_pub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr speed_cmd_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr start_stop_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    // 插值相关成员
    int32_t target_position_;
    int32_t current_command_position_;
    bool is_interpolating_;
    int32_t interpolation_step_size_;
    int interpolation_interval_ms_;
    rclcpp::TimerBase::SharedPtr interpolation_timer_;
    rclcpp::TimerBase::SharedPtr calibration_timer_;
    int32_t limit_position_min_;
    int32_t limit_position_max_;
    int32_t limit_position_mid_;

    bool if_first_;
    bool is_calibrating_;
    int32_t calib_status_;
    int32_t current_position_;

    // Mutexes for thread safety
    std::shared_ptr<std::mutex> position_mutex_;
    std::shared_ptr<std::mutex> serial_mutex_;

    // 协议常量
    static constexpr float FACTOR_RAD_ROUND = 6.283185f; // Radians to revolutions

    void async_receive_message()
    {
        auto port = serial_driver_->port();
        port->async_receive([this](const std::vector<uint8_t> &data, const size_t &size)
                            {
            std::lock_guard<std::mutex> pos_lock(*position_mutex_);
            std::lock_guard<std::mutex> ser_lock(*serial_mutex_);
            
            if (size > 0) {
                auto received_message = readResponse(data, size);   
                if(data[0]==0xf0) {
                    if (!received_message.empty()) {
                        int32_t position = parsePosition(received_message);
                        if(position==0){
                            async_receive_message();
                            return;
                        }
                            
                        auto speed_msg = std_msgs::msg::Int32();
                        speed_msg.data = position - limit_position_mid_;
                        current_position_ = position;
                        this->speed_pub_->publish(speed_msg);
                        
                        if(this->if_first_) {
                            this->if_first_ = false;
                            this->current_command_position_ = position;
                            is_calibrating_ = true;
                            
                            calibration_timer_ = this->create_wall_timer(
                                std::chrono::milliseconds(100),
                                [this]() {

                                    this->calibrationStep();
                                });
                            RCLCPP_INFO(this->get_logger(), "start calib");
                        }
                    }
                }
                async_receive_message();
            }
        });
    }

    FlowControl get_flow_control(const std::string &flow_control_str)
    {
        if (flow_control_str == "none")
        {
            return FlowControl::NONE;
        }
        else if (flow_control_str == "hardware")
        {
            return FlowControl::HARDWARE;
        }
        else if (flow_control_str == "software")
        {
            return FlowControl::SOFTWARE;
        }

        throw std::invalid_argument("Invalid flow control");
    }

    Parity get_parity(const std::string &parity_str)
    {
        if (parity_str == "none")
        {
            return Parity::NONE;
        }
        else if (parity_str == "odd")
        {
            return Parity::ODD;
        }
        else if (parity_str == "even")
        {
            return Parity::EVEN;
        }

        throw std::invalid_argument("Invalid parity");
    }

    StopBits get_stop_bits(const std::string &stop_bits_str)
    {
        if (stop_bits_str == "1")
        {
            return StopBits::ONE;
        }
        else if (stop_bits_str == "1.5")
        {
            return StopBits::ONE_POINT_FIVE;
        }
        else if (stop_bits_str == "2")
        {
            return StopBits::TWO;
        }

        throw std::invalid_argument("Invalid stop bits");
    }

    void sendCommand(const std::vector<uint8_t> &cmd)
    {
        if (!serial_driver_ || !serial_driver_->port()->is_open())
        {
            RCLCPP_WARN(this->get_logger(), "Serial port not open, cannot send command");
            return;
        }

        try
        {
            // 计算并添加CRC
            std::vector<uint8_t> full_cmd = cmd;
            uint8_t crc = calculateCRC(full_cmd);
            full_cmd.push_back(crc);

            serial_driver_->port()->send(full_cmd);
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "Serial write error: %s", e.what());
        }
    }

    void sendPositionCommand(int32_t position)
    {
        // 命令格式: 0x21 0x05 0x5B [位置4字节]
        std::vector<uint8_t> cmd = {0x21, 0x05, 0x5B};

        cmd.push_back(position & 0xFF);
        cmd.push_back((position >> 8) & 0xFF);
        cmd.push_back((position >> 16) & 0xFF);
        cmd.push_back((position >> 24) & 0xFF);

        sendCommand(cmd);
        RCLCPP_DEBUG(this->get_logger(), "Set position to: %d", position);
    }

    uint8_t calculateCRC(const std::vector<uint8_t> &data)
    {
        uint16_t sum = 0;
        for (auto byte : data)
        {
            sum += byte;
        }
        sum = ((sum & 0xFF00) >> 8) + (sum & 0x00FF);
        return static_cast<uint8_t>(sum);
    }

    std::vector<uint8_t> readResponse(std::vector<uint8_t> response, size_t data_size)
    {
        response.resize(data_size);
        try
        {
            // 如果有至少3个字节，验证CRC
            if (data_size >= 3)
            {
                uint8_t received_crc = response.back();
                uint8_t calculated_crc = calculateCRC(
                    std::vector<uint8_t>(response.begin(), response.end() - 1));

                if (received_crc != calculated_crc)
                {
                    RCLCPP_WARN(this->get_logger(), "CRC mismatch in response");
                    return {};
                }
            }
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "Serial read error: %s", e.what());
            return {};
        }

        return response;
    }

    int32_t parsePosition(const std::vector<uint8_t> &data)
    {
        if (data.size() < 7)
            return 0;
        return (data[5] << 24) | (data[4] << 16) | (data[3] << 8) | data[2];
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MotorController>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}