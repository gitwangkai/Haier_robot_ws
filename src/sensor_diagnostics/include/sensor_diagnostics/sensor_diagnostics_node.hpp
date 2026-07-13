#ifndef SENSOR_DIAGNOSTICS_NODE_HPP
#define SENSOR_DIAGNOSTICS_NODE_HPP

#include <rclcpp/rclcpp.hpp>
#include <aid_robot_msgs/srv/sensor_diagnostics.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <aid_robot_msgs/msg/bool_sensor.hpp>
#include <aid_robot_msgs/msg/power_board_telemetry.hpp>
#include "aid_robot_msgs/srv/set_string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <unordered_map>
#include <cstdio>
#include <array>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <chrono>
#include "can_msgs/msg/frame.hpp"
#include <string>
namespace sensor_diagnostics {

struct VersionMsg {
    uint32_t SEND_ID;
    uint32_t RECV_ID;
};

class SensorDiagnosticsNode : public rclcpp::Node
{
public:
    SensorDiagnosticsNode();

private:
    // 话题回调
    void ultrasonic_callback(const sensor_msgs::msg::Range::SharedPtr msg);
    void lidar_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
    void gyroscope_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
    void rear_camera_callback(const sensor_msgs::msg::Image::SharedPtr msg);
    void rgbd_aurora1_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void rgbd_aurora2_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void cliff_fl_callback(const aid_robot_msgs::msg::BoolSensor::SharedPtr msg);
    void cliff_fr_callback(const aid_robot_msgs::msg::BoolSensor::SharedPtr msg);
    void cliff_rl_callback(const aid_robot_msgs::msg::BoolSensor::SharedPtr msg);
    void cliff_rr_callback(const aid_robot_msgs::msg::BoolSensor::SharedPtr msg);
    void upperLimitCallback(const std_msgs::msg::Float32::SharedPtr msg);
    void lowwerLimitCallback(const std_msgs::msg::Float32::SharedPtr msg);
    // 定时器回调：评估各传感器频率
    void timer_callback();
    void motionTimer();
    void initEmergencyStopStatus();
    bool runCommand(const char* cmd, std::string& output);
    void handlePowerBoardFrame(const can_msgs::msg::Frame & msg, uint32_t raw_id);
    void handlePowerBoardCurrentFrame(const can_msgs::msg::Frame & msg);
    void handlePowerBoardVoltageFrame(const can_msgs::msg::Frame & msg);
    void updatePowerBoardIoStatus(uint8_t io_status_mask);
    // 服务回调
    void service_callback(
        const std::shared_ptr<aid_robot_msgs::srv::SensorDiagnostics::Request> request,
        std::shared_ptr<aid_robot_msgs::srv::SensorDiagnostics::Response> response);
    void upHeaderCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response>response);
    void downHeaderCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response>response);

    void motorDetectCallback(
        const std::shared_ptr<aid_robot_msgs::srv::SetString::Request> request,
        std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response);
    void getRomVersionCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void getHaierApkVersionCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void getSelfCheckApkVersionCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void getRosOtaVersionCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void getHubVersionCallback(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void getEmbeddedVersion(
        const std::shared_ptr<aid_robot_msgs::srv::SetString::Request> request,
        std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response);
    // 订阅者
    rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr        ultrasonic_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr    lidar_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr          gyroscope_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr        rear_camera_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr  rgbd_aurora1_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr  rgbd_aurora2_sub_;
    rclcpp::Subscription<aid_robot_msgs::msg::BoolSensor>::SharedPtr cliff_fl_sub_;
    rclcpp::Subscription<aid_robot_msgs::msg::BoolSensor>::SharedPtr cliff_fr_sub_;
    rclcpp::Subscription<aid_robot_msgs::msg::BoolSensor>::SharedPtr cliff_rl_sub_;
    rclcpp::Subscription<aid_robot_msgs::msg::BoolSensor>::SharedPtr cliff_rr_sub_;

    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr upper_limit_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr lowwer_limit_sub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr head_pose_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
    rclcpp::Publisher<aid_robot_msgs::msg::PowerBoardTelemetry>::SharedPtr power_board_current_pub_;
    rclcpp::Publisher<aid_robot_msgs::msg::PowerBoardTelemetry>::SharedPtr power_board_voltage_pub_;
    // 定时器
    rclcpp::TimerBase::SharedPtr eval_timer_;
    rclcpp::TimerBase::SharedPtr motion_timer_;
    // 服务
    rclcpp::Service<aid_robot_msgs::srv::SensorDiagnostics>::SharedPtr service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr header_up_srv_; 
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr header_down_srv_;
    rclcpp::Service<aid_robot_msgs::srv::SetString>::SharedPtr motor_control_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr rom_version_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr haier_apk_version_srv_;

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr selfcheck_apk_version_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr ros_ota_version_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr hub_version_srv_;
    rclcpp::Service<aid_robot_msgs::srv::SetString>::SharedPtr get_embedded_version_;
    // MCU版本查询：CAN topic 收发
    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can3_transmit_pub_;
    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can3_receive_sub_;
    rclcpp::CallbackGroup::SharedPtr mcu_cb_group_;
    std::mutex mcu_resp_mutex_;
    std::condition_variable mcu_resp_cv_;
    bool mcu_resp_ready_ = false;
    uint32_t mcu_wait_id_ = 0;
    can_msgs::msg::Frame mcu_resp_frame_;
    std::mutex power_board_mutex_;
    aid_robot_msgs::msg::PowerBoardTelemetry power_board_telemetry_;
    std::unordered_map<std::string,VersionMsg> version_map_;
    // 每个传感器的消息计数（评估周期内累积）
    size_t ultrasonic_count_   = 0;
    size_t lidar_count_        = 0;
    size_t gyroscope_count_    = 0;
    size_t rear_camera_count_  = 0;
    size_t rgbd_aurora1_count_ = 0;
    size_t rgbd_aurora2_count_ = 0;
    size_t cliff_fl_count_     = 0;
    size_t cliff_fr_count_     = 0;
    size_t cliff_rl_count_     = 0;
    size_t cliff_rr_count_     = 0;

    // 每个传感器的当前状态（true=通过，false=不通过）
    bool ultrasonic_ok_   = false;
    bool lidar_ok_        = false;
    bool gyroscope_ok_    = false;
    bool rear_camera_ok_  = false;
    bool rgbd_aurora1_ok_ = false;
    bool rgbd_aurora2_ok_ = false;
    bool cliff_fl_ok_     = false;
    bool cliff_fr_ok_     = false;
    bool cliff_rl_ok_     = false;
    bool cliff_rr_ok_     = false;

    // 每个传感器上一轮评估的频率值
    double ultrasonic_hz_   = 0.0;
    double lidar_hz_        = 0.0;
    double gyroscope_hz_    = 0.0;
    double rear_camera_hz_  = 0.0;
    double rgbd_aurora1_hz_ = 0.0;
    double rgbd_aurora2_hz_ = 0.0;
    double cliff_fl_hz_     = 0.0;
    double cliff_fr_hz_     = 0.0;
    double cliff_rl_hz_     = 0.0;
    double cliff_rr_hz_     = 0.0;

    // 参数
    double eval_period_sec_      = 10.0;   // 评估周期（秒）
    double default_threshold_hz_ = 1.0;   // 默认最低频率阈值
    double rgbd_threshold_hz_    = 1.0;   // RGBD 最低频率阈值
    double upper_limit_ = -100.0;
    double lower_limit_ = -100.0;
    std::unordered_map<std::string, geometry_msgs::msg::Twist> motion_mode_map_;
    geometry_msgs::msg::Twist vel_msg_;
    bool active_ = false;
    rclcpp::Time end_time_;
};

}  // namespace sensor_diagnostics

#endif  // SENSOR_DIAGNOSTICS_NODE_HPP
