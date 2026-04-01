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

namespace sensor_diagnostics {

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

    // 定时器回调：评估各传感器频率
    void timer_callback();

    // 服务回调
    void service_callback(
        const std::shared_ptr<aid_robot_msgs::srv::SensorDiagnostics::Request> request,
        std::shared_ptr<aid_robot_msgs::srv::SensorDiagnostics::Response> response);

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

    // 定时器
    rclcpp::TimerBase::SharedPtr eval_timer_;

    // 服务
    rclcpp::Service<aid_robot_msgs::srv::SensorDiagnostics>::SharedPtr service_;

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
    double eval_period_sec_      = 3.0;   // 评估周期（秒）
    double default_threshold_hz_ = 1.0;   // 默认最低频率阈值
    double rgbd_threshold_hz_    = 1.0;   // RGBD 最低频率阈值
};

}  // namespace sensor_diagnostics

#endif  // SENSOR_DIAGNOSTICS_NODE_HPP
