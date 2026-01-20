#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include <serial_driver/serial_driver.hpp>

#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>
#include <vector>
#include <string>
#include <sstream>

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

        initSerial();
        // flushSerialBuffer();

        battery_pub_ = create_publisher<sensor_msgs::msg::BatteryState>(battery_topic_, 10);
        cell_voltage_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(cell_voltage_topic_, 10);
        temperature_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(temperature_topic_, 10);
        hw_version_pub_ = create_publisher<std_msgs::msg::String>(hw_version_topic_, 10);

        if (basic_info_rate_ > 0.0) {
            auto period = std::chrono::duration<double>(1.0 / basic_info_rate_);
            basic_timer_ = create_wall_timer(
                std::chrono::duration_cast<std::chrono::milliseconds>(period),
                std::bind(&UartBmsNode::queryBasicInfo, this));
        }

        if (cell_voltage_rate_ > 0.0) {
            auto period = std::chrono::duration<double>(1.0 / cell_voltage_rate_);
            cell_timer_ = create_wall_timer(
                std::chrono::duration_cast<std::chrono::milliseconds>(period),
                std::bind(&UartBmsNode::queryCellVoltages, this));
        }

        if (hw_version_rate_ > 0.0) {
            auto period = std::chrono::duration<double>(1.0 / hw_version_rate_);
            hw_timer_ = create_wall_timer(
                std::chrono::duration_cast<std::chrono::milliseconds>(period),
                std::bind(&UartBmsNode::queryHardwareVersion, this));
        }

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

        if (serial_driver_) {
            try {
                std::lock_guard<std::mutex> lock(*serial_mutex_);
                serial_driver_->port()->close();
            } catch (const std::exception &ex) {
                RCLCPP_ERROR(get_logger(), "Error closing serial port: %s", ex.what());
            }
        }
    }

private:
    void initSerial() {
        const auto fc = getFlowControl(get_parameter("flow_control").as_string());
        const auto pt = getParity(get_parameter("parity").as_string());
        const auto sb = getStopBits(get_parameter("stop_bits").as_string());
        SerialPortConfig serial_config(baud_rate_, fc, pt, sb);

        try {
            io_context_ = std::make_shared<IoContext>(1);
            serial_driver_ = std::make_unique<SerialDriver>(*io_context_);
            serial_driver_->init_port(serial_port_, serial_config);
            serial_driver_->port()->open();
            serial_mutex_ = std::make_shared<std::mutex>();
            RCLCPP_INFO(get_logger(), "Initialized serial driver for %s", serial_port_.c_str());
        } catch (const std::exception &ex) {
            RCLCPP_ERROR(get_logger(), "Error creating serial driver: %s", ex.what());
            throw;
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

    void async_receive_message() {
        rec_thread_ = std::thread(&UartBmsNode::get_data_thread, this);
    }

    void get_data_thread() {
        auto port = serial_driver_->port();
        std::vector<uint8_t> data(1024);

        while (rclcpp::ok() && !stop_thread_) {
            try {
                auto size_data = port->receive(data);
                for (size_t i = 0; i < size_data; i++) {
                    data_receive_prepare(data[i]);
                }
                RCLCPP_DEBUG(get_logger(), "Received Hex Data: %s",
                    [&data, size_data]() {
                        std::ostringstream oss;
                        for (size_t i = 0; i < size_data; i++) {
                            oss << "0x" << std::hex << static_cast<int>(data[i]) << " ";
                        }
                        return oss.str();
                    }().c_str()); 
            } catch (const std::exception &e) {
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                    "Error receiving data: %s", e.what());
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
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

        msg.power_supply_status = current > 0.05f
            ? sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING
            : (current < -0.05f
                ? sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING
                : sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_NOT_CHARGING);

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
        if (!serial_driver_ || !serial_driver_->port()->is_open()) {
            RCLCPP_WARN(get_logger(), "Serial port not open, cannot send command");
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
            serial_driver_->port()->send(cmd);
        } catch (const std::exception &e) {
            RCLCPP_ERROR(get_logger(), "Serial write error: %s", e.what());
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

    std::shared_ptr<IoContext> io_context_;
    std::unique_ptr<SerialDriver> serial_driver_;
    std::shared_ptr<std::mutex> serial_mutex_;

    std::thread rec_thread_;
    std::atomic<bool> stop_thread_{false};

    rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr cell_voltage_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr temperature_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr hw_version_pub_;

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr mos_clear_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr mos_charge_off_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr mos_discharge_off_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr mos_both_off_service_;

    rclcpp::TimerBase::SharedPtr basic_timer_;
    rclcpp::TimerBase::SharedPtr cell_timer_;
    rclcpp::TimerBase::SharedPtr hw_timer_;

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
