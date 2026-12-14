#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "can_msgs/msg/frame.hpp"
#include <chrono>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cstring>
#include <thread>
#include "filter_factory.h"
using namespace std::chrono_literals;

class UltrasonicCanNode : public rclcpp::Node {
public:
    UltrasonicCanNode()
        : Node("ultrasonic_can_node") {
        // 参数声明
        this->declare_parameter<int>("can_id", 0x521);
        this->declare_parameter<int>("request_rate", 10);
        this->declare_parameter<std::string>("frame_id", "ultrasonic_front_link");
        this->declare_parameter<std::string>("can_interface", "can1");
        this->declare_parameter<std::string>("range_topic", "ultrasonic/range");
        this->declare_parameter<float>("min_range", 0.02);
        this->declare_parameter<float>("max_range", 5.0);
        this->declare_parameter<float>("field_of_view", 0.5);

        can_id_ = this->get_parameter("can_id").as_int();
        frame_id_ = this->get_parameter("frame_id").as_string();
        range_topic_ = this->get_parameter("range_topic").as_string();
        min_range_ = this->get_parameter("min_range").as_double();
        max_range_ = this->get_parameter("max_range").as_double();
        fov_ = this->get_parameter("field_of_view").as_double();
        can_interface_ = this->get_parameter("can_interface").as_string();
        request_rate_ = this->get_parameter("request_rate").as_int();
        auto custom_qos = rclcpp::QoS(rclcpp::KeepLast(20)) 
            .reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE)
            .durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
        ultrasonic_pub_ = 
            this->create_publisher<sensor_msgs::msg::Range>(
            range_topic_, custom_qos);

        // 初始化物理 CAN socket
        if (!initCAN()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to initialize CAN interface %s", can_interface_.c_str());
            return;
        }

        // 启动发送请求定时器
        int interval_ms = 1000 / request_rate_;
        timer_ = this->create_wall_timer(std::chrono::milliseconds(interval_ms),
                                         std::bind(&UltrasonicCanNode::sendRequest, this));

        // 启动接收线程
        can_receive_thread_ = std::thread(&UltrasonicCanNode::receiveLoop, this);
        angular_vel_filter_ = aidlux::createFilter(aidlux::FilterStrategy::TRIMMED_MEAN, 10);
        RCLCPP_INFO(this->get_logger(), "Ultrasonic CAN node started on %s (rate: %d Hz)",
                    can_interface_.c_str(), request_rate_);
    }

    ~UltrasonicCanNode() {
        running_ = false;
        if (can_receive_thread_.joinable()) can_receive_thread_.join();
        if (can_sock_ >= 0) close(can_sock_);
    }

private:
    bool initCAN() {
        can_sock_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (can_sock_ < 0) {
            perror("socket");
            return false;
        }

        struct ifreq ifr;
        strcpy(ifr.ifr_name, can_interface_.c_str());
        if (ioctl(can_sock_, SIOCGIFINDEX, &ifr) < 0) {
            perror("ioctl");
            return false;
        }

        struct sockaddr_can addr{};
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;

        if (bind(can_sock_, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
            perror("bind");
            return false;
        }

        running_ = true;
        return true;
    }

    void sendRequest() {
        struct can_frame frame{};
        frame.can_id = can_id_;
        frame.can_dlc = 6;
        frame.data[0] = 0x01;  // 设备地址
        frame.data[1] = 0x03;  // 功能码
        frame.data[2] = 0x01;  // 寄存器高字节
        frame.data[3] = 0x01;  // 寄存器低字节
        frame.data[4] = 0x00;  // 数量高字节
        frame.data[5] = 0x01;  // 数量低字节

        int nbytes = write(can_sock_, &frame, sizeof(struct can_frame));
        if (nbytes != sizeof(struct can_frame)) {
            perror("write");
        } /*else {
            RCLCPP_INFO(this->get_logger(),
                        "Sent CAN frame: id=0x%X, data=[%02X %02X %02X %02X %02X %02X]",
                        frame.can_id,
                        frame.data[0], frame.data[1], frame.data[2],
                        frame.data[3], frame.data[4], frame.data[5]);
        }*/
    }

    void receiveLoop() {
        struct can_frame frame{};
        while (running_) {
            int nbytes = read(can_sock_, &frame, sizeof(struct can_frame));
            if (nbytes < 0) {
                perror("read");
                continue;
            }
            if (frame.can_id != can_id_ || frame.can_dlc < 5) continue;

            uint8_t func_code = frame.data[1];
            if (func_code == 0x83 && frame.data[2] == 0x02) {
                uint16_t raw_mm = (frame.data[3] << 8) | frame.data[4];
                auto range_msg = sensor_msgs::msg::Range();
                range_msg.header.stamp = this->now();
                range_msg.header.frame_id = frame_id_;
                range_msg.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
                range_msg.field_of_view = fov_;
                range_msg.min_range = min_range_;
                range_msg.max_range = max_range_;
                angular_vel_filter_->push(raw_mm / 1000.0f);
                range_msg.range = angular_vel_filter_->apply();
                if (raw_mm == 0xFFFD || raw_mm == 0xFFFE) {
                    range_msg.range = max_range_;  // 超出范围或错误读取
                    // RCLCPP_WARN(this->get_logger(),
                    //     "Ultrasonic sensor returned out of range/error value: 0x%X",raw_mm);
                }
                ultrasonic_pub_->publish(range_msg);
            }
        }
    }

    rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr ultrasonic_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::thread can_receive_thread_;
    int can_sock_{-1};
    bool running_{false};

    uint16_t can_id_;
    int request_rate_;
    std::string frame_id_;
    std::string range_topic_;
    std::string can_interface_;
    float min_range_;
    float max_range_;
    float fov_;
    std::unique_ptr<aidlux::Filter> angular_vel_filter_;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<UltrasonicCanNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
