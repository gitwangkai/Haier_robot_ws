#include "sensor_diagnostics/sensor_diagnostics_node.hpp"

using std::placeholders::_1;
using std::placeholders::_2;

namespace sensor_diagnostics {

SensorDiagnosticsNode::SensorDiagnosticsNode()
    : Node("sensor_diagnostics_node")
{
    auto qos = rclcpp::SensorDataQoS();

    // 超声波
    ultrasonic_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
        "/ultrasonic/range", qos,
        std::bind(&SensorDiagnosticsNode::ultrasonic_callback, this, _1));

    // 激光雷达
    lidar_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", qos,
        std::bind(&SensorDiagnosticsNode::lidar_callback, this, _1));

    // 陀螺仪
    gyroscope_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
        "/imu/data", qos,
        std::bind(&SensorDiagnosticsNode::gyroscope_callback, this, _1));

    // 后置摄像头
    rear_camera_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/rear_camera/image_raw", qos,
        std::bind(&SensorDiagnosticsNode::rear_camera_callback, this, _1));

    // RGBD 点云 1
    rgbd_aurora1_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/aurora_1/points2", qos,
        std::bind(&SensorDiagnosticsNode::rgbd_aurora1_callback, this, _1));

    // RGBD 点云 2
    rgbd_aurora2_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/aurora_2/points2", qos,
        std::bind(&SensorDiagnosticsNode::rgbd_aurora2_callback, this, _1));

    // 悬崖-前左
    cliff_fl_sub_ = this->create_subscription<aid_robot_msgs::msg::BoolSensor>(
        "/cliff_front_left", qos,
        std::bind(&SensorDiagnosticsNode::cliff_fl_callback, this, _1));

    // 悬崖-前右
    cliff_fr_sub_ = this->create_subscription<aid_robot_msgs::msg::BoolSensor>(
        "/cliff_front_right", qos,
        std::bind(&SensorDiagnosticsNode::cliff_fr_callback, this, _1));

    // 悬崖-后左
    cliff_rl_sub_ = this->create_subscription<aid_robot_msgs::msg::BoolSensor>(
        "/cliff_rear_left", qos,
        std::bind(&SensorDiagnosticsNode::cliff_rl_callback, this, _1));

    // 悬崖-后右
    cliff_rr_sub_ = this->create_subscription<aid_robot_msgs::msg::BoolSensor>(
        "/cliff_rear_right", qos,
        std::bind(&SensorDiagnosticsNode::cliff_rr_callback, this, _1));

    // 定时器：周期性评估频率
    eval_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(eval_period_sec_),
        std::bind(&SensorDiagnosticsNode::timer_callback, this));

    // 服务
    service_ = this->create_service<aid_robot_msgs::srv::SensorDiagnostics>(
        "sensor_diagnostics",
        std::bind(&SensorDiagnosticsNode::service_callback, this, _1, _2));

    RCLCPP_INFO(this->get_logger(),
        "Sensor diagnostics node started "
        "(eval_period=%.1fs, default_threshold=%.1fHz, rgbd_threshold=%.1fHz)",
        eval_period_sec_, default_threshold_hz_, rgbd_threshold_hz_);
}

// ==================== 话题回调 ====================

void SensorDiagnosticsNode::ultrasonic_callback(
    const sensor_msgs::msg::Range::SharedPtr /*msg*/)
{
    ultrasonic_count_++;
}

void SensorDiagnosticsNode::lidar_callback(
    const sensor_msgs::msg::LaserScan::SharedPtr /*msg*/)
{
    lidar_count_++;
}

void SensorDiagnosticsNode::gyroscope_callback(
    const sensor_msgs::msg::Imu::SharedPtr /*msg*/)
{
    gyroscope_count_++;
}

void SensorDiagnosticsNode::rear_camera_callback(
    const sensor_msgs::msg::Image::SharedPtr /*msg*/)
{
    rear_camera_count_++;
}

void SensorDiagnosticsNode::rgbd_aurora1_callback(
    const sensor_msgs::msg::PointCloud2::SharedPtr /*msg*/)
{
    rgbd_aurora1_count_++;
}

void SensorDiagnosticsNode::rgbd_aurora2_callback(
    const sensor_msgs::msg::PointCloud2::SharedPtr /*msg*/)
{
    rgbd_aurora2_count_++;
}

void SensorDiagnosticsNode::cliff_fl_callback(
    const aid_robot_msgs::msg::BoolSensor::SharedPtr /*msg*/)
{
    cliff_fl_count_++;
}

void SensorDiagnosticsNode::cliff_fr_callback(
    const aid_robot_msgs::msg::BoolSensor::SharedPtr /*msg*/)
{
    cliff_fr_count_++;
}

void SensorDiagnosticsNode::cliff_rl_callback(
    const aid_robot_msgs::msg::BoolSensor::SharedPtr /*msg*/)
{
    cliff_rl_count_++;
}

void SensorDiagnosticsNode::cliff_rr_callback(
    const aid_robot_msgs::msg::BoolSensor::SharedPtr /*msg*/)
{
    cliff_rr_count_++;
}

// ==================== 定时器回调 ====================

void SensorDiagnosticsNode::timer_callback()
{
    // 计算频率
    ultrasonic_hz_   = static_cast<double>(ultrasonic_count_)   / eval_period_sec_;
    lidar_hz_        = static_cast<double>(lidar_count_)        / eval_period_sec_;
    gyroscope_hz_    = static_cast<double>(gyroscope_count_)    / eval_period_sec_;
    rear_camera_hz_  = static_cast<double>(rear_camera_count_)  / eval_period_sec_;
    rgbd_aurora1_hz_ = static_cast<double>(rgbd_aurora1_count_) / eval_period_sec_;
    rgbd_aurora2_hz_ = static_cast<double>(rgbd_aurora2_count_) / eval_period_sec_;
    cliff_fl_hz_     = static_cast<double>(cliff_fl_count_)     / eval_period_sec_;
    cliff_fr_hz_     = static_cast<double>(cliff_fr_count_)     / eval_period_sec_;
    cliff_rl_hz_     = static_cast<double>(cliff_rl_count_)     / eval_period_sec_;
    cliff_rr_hz_     = static_cast<double>(cliff_rr_count_)     / eval_period_sec_;

    // 判定通过/失败
    ultrasonic_ok_   = (ultrasonic_hz_   >= default_threshold_hz_);
    lidar_ok_        = (lidar_hz_        >= default_threshold_hz_);
    gyroscope_ok_    = (gyroscope_hz_    >= default_threshold_hz_);
    rear_camera_ok_  = (rear_camera_hz_  >= default_threshold_hz_);
    rgbd_aurora1_ok_ = (rgbd_aurora1_hz_ >= rgbd_threshold_hz_);
    rgbd_aurora2_ok_ = (rgbd_aurora2_hz_ >= rgbd_threshold_hz_);
    cliff_fl_ok_     = (cliff_fl_hz_     >= default_threshold_hz_);
    cliff_fr_ok_     = (cliff_fr_hz_     >= default_threshold_hz_);
    cliff_rl_ok_     = (cliff_rl_hz_     >= default_threshold_hz_);
    cliff_rr_ok_     = (cliff_rr_hz_     >= default_threshold_hz_);

    // 清零计数器
    ultrasonic_count_   = 0;
    lidar_count_        = 0;
    gyroscope_count_    = 0;
    rear_camera_count_  = 0;
    rgbd_aurora1_count_ = 0;
    rgbd_aurora2_count_ = 0;
    cliff_fl_count_     = 0;
    cliff_fr_count_     = 0;
    cliff_rl_count_     = 0;
    cliff_rr_count_     = 0;
}

// ==================== 服务回调 ====================

void SensorDiagnosticsNode::service_callback(
    const std::shared_ptr<aid_robot_msgs::srv::SensorDiagnostics::Request> /*request*/,
    std::shared_ptr<aid_robot_msgs::srv::SensorDiagnostics::Response> response)
{
    RCLCPP_INFO(this->get_logger(), "=== Sensor diagnostics requested ===");

    response->ultrasonic                = ultrasonic_ok_;
    response->lidar                     = lidar_ok_;
    response->gyroscope                 = gyroscope_ok_;
    response->rear_camera               = rear_camera_ok_;
    response->rgbd_aurora1_pointcloud   = rgbd_aurora1_ok_;
    response->rgbd_aurora2_pointcloud   = rgbd_aurora2_ok_;
    response->cliff_front_left          = cliff_fl_ok_;
    response->cliff_front_right         = cliff_fr_ok_;
    response->cliff_rear_left           = cliff_rl_ok_;
    response->cliff_rear_right          = cliff_rr_ok_;

    RCLCPP_INFO(this->get_logger(), "Result: %s",
                (ultrasonic_ok_ && lidar_ok_ && gyroscope_ok_ && rear_camera_ok_ &&
                 rgbd_aurora1_ok_ && rgbd_aurora2_ok_ && cliff_fl_ok_ &&
                 cliff_fr_ok_ && cliff_rl_ok_ && cliff_rr_ok_)
                ? "ALL PASSED" : "SOME FAILED");
}

}  // namespace sensor_diagnostics
