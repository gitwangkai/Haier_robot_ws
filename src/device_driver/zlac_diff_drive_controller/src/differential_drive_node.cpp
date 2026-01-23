#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "zlac8015d_sdk.hpp"

class DiffDriveController : public rclcpp::Node {
 public:
  DiffDriveController() : Node("diff_drive_controller") {
    // 参数
    this->declare_parameter("can_interface", "can0");
    this->declare_parameter("node_id", 1);
    this->declare_parameter("wheelbase", 0.5);
    this->declare_parameter("wheel_radius", 0.1);
    this->declare_parameter("max_rpm", 300.0);
    this->declare_parameter("max_acceleration_time", 1000);
    this->declare_parameter("use_imu_for_yaw", true);
    this->declare_parameter("imu_topic", "imu/data");
    this->declare_parameter("max_accel_lin", 0.50);       // m/s^2
    this->declare_parameter("max_accel_ang", 1.0);       // rad/s^2
    this->declare_parameter("remote_cmd_timeout", 2.0);  // s
    this->declare_parameter("control_period", 0.05);     // s
    this->declare_parameter("remote_linear_x_limit", 0.3); // m/s
    this->declare_parameter("remote_angular_z_limit", 0.5); // rad/s

    std::string can_interface =
        this->get_parameter("can_interface").as_string();
    uint8_t node_id =
        static_cast<uint8_t>(this->get_parameter("node_id").as_int());
    wheelbase_length_ = this->get_parameter("wheelbase").as_double();
    wheel_radius_ = this->get_parameter("wheel_radius").as_double();
    max_rpm_ = this->get_parameter("max_rpm").as_double();
    max_acceleration_time_ = this->get_parameter("max_acceleration_time").as_int();
    use_imu_for_yaw_ = this->get_parameter("use_imu_for_yaw").as_bool();
    imu_topic_ = this->get_parameter("imu_topic").as_string();
    max_accel_lin_ = this->get_parameter("max_accel_lin").as_double();
    max_accel_ang_ = this->get_parameter("max_accel_ang").as_double();
    remote_cmd_timeout_ = this->get_parameter("remote_cmd_timeout").as_double();
    control_period_ = this->get_parameter("control_period").as_double();
    remote_linear_x_limit_ = this->get_parameter("remote_linear_x_limit").as_double();
    remote_angular_z_limit_ = this->get_parameter("remote_angular_z_limit").as_double();

    // 初始化IMU数据标志
    imu_data_received_ = false;
        // 创建cmd_vel订阅器
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10,
        std::bind(&DiffDriveController::cmdVelCallback, this,
                  std::placeholders::_1));
    remote_cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel_remote_ctrl_safe", 10,
        std::bind(&DiffDriveController::remoteCmdVelCallback, this,
                  std::placeholders::_1));
    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    // 创建IMU订阅器
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, 10,
        std::bind(&DiffDriveController::imuCallback, this,
                  std::placeholders::_1));

    // 创建odom发布器
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", 10);

    // 创建TF广播器
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // 初始化电机控制器
    motor_controller_ =
        std::make_unique<ZLAC8015D>(this, can_interface, node_id, std::bind(&DiffDriveController::publishOdometry, this));

    motor_controller_->set_velocity_auto_feedback(50);  // 设置自动反馈时间50ms
    motor_controller_->set_torque_auto_feedback(50);
    if (!motor_controller_->connect()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to connect to motor controller");
      rclcpp::shutdown();
      return;
    }
    rclcpp::sleep_for(std::chrono::milliseconds(100));

    if (!motor_controller_->enable()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to enable motors");
      rclcpp::shutdown();
      return;
    }



    // 创建定时器发布odom
    // timer_ = this->create_wall_timer(
    //     std::chrono::milliseconds(50),
    //     std::bind(&DiffDriveController::publishOdometry, this));
    last_set_speed_time_ = this->now().seconds();
    

    last_remote_control_time_ = this->get_clock()->now();
    control_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(control_period_),
        std::bind(&DiffDriveController::controlLoop, this));
    RCLCPP_INFO(this->get_logger(), "DiffDriveController initialized, IMU usage: %s", 
                use_imu_for_yaw_ ? "enabled" : "disabled");
  }
  ~DiffDriveController() {
    // 节点销毁时安全停止
    timer_->cancel();              // 先停止定时器
    control_timer_->cancel();
    motor_controller_->disable();  // 安全禁用电机
  }

 private:
  void setSpeed(double linear_x, double angular_z) {
        // 差分驱动运动学模型
    double left_speed =
        (linear_x - angular_z * wheelbase_length_ / 2.0) / wheel_radius_;
    double right_speed =
        (linear_x + angular_z * wheelbase_length_ / 2.0) / wheel_radius_;

    // 转换为RPM (根据手册4.1节速度单位为RPM)
    double left_rpm = (left_speed * 60.0) / (2.0 * M_PI);
    double right_rpm = (right_speed * 60.0) / (2.0 * M_PI);

    // 限制最大转速
    left_rpm = std::clamp(left_rpm, -max_rpm_, max_rpm_);
    right_rpm = std::clamp(right_rpm, -max_rpm_, max_rpm_);

    // 设置电机速度
    motor_controller_->set_velocity(static_cast<int16_t>(left_rpm),
                                    static_cast<int16_t>(right_rpm));
    last_set_speed_time_= this->now().seconds();
  }

  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    // 根据手册4.1节速度模式控制
    double linear = msg->linear.x;
    double angular = msg->angular.z;

    if ((this->get_clock()->now() - last_remote_control_time_).seconds() >
    remote_cmd_timeout_) {
      setSpeed(linear, angular);
    }
    

  }
  void controlLoop() {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    rclcpp::Time now = this->get_clock()->now();

    float target_vx = 0.0f;
    float target_vy = 0.0f;
    float target_omega = 0.0f;

    if ((now - last_remote_control_time_).seconds() < remote_cmd_timeout_ / 2) {
      target_vx = target_cmd_.linear.x;
      target_vy = target_cmd_.linear.y;
      target_omega = target_cmd_.angular.z;
    } else {
      target_vx = 0.0f;
      target_vy = 0.0f;
      target_omega = 0.0f;
    }

    float max_delta_lin = max_accel_lin_ * control_period_;
    float max_delta_ang = max_accel_ang_ * control_period_;

    current_vx_ = limitRate(current_vx_, target_vx, max_delta_lin);
    current_vy_ = limitRate(current_vy_, target_vy, max_delta_lin);
    current_omega_ = limitRate(current_omega_, target_omega, max_delta_ang);

    if ((now - last_remote_control_time_).seconds() < remote_cmd_timeout_) {
      setSpeed(current_vx_, current_omega_);
    }
  }
  float limitRate(float current, float target, float max_delta) {
    float delta = target - current;
    if (delta > max_delta)
      delta = max_delta;
    else if (delta < -max_delta)
      delta = -max_delta;
    return current + delta;
  }

  void remoteCmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    geometry_msgs::msg::Twist limited_msg = *msg;
    auto linear_x = std::clamp(limited_msg.linear.x, -remote_linear_x_limit_, remote_linear_x_limit_);
    auto angular_z = std::clamp(limited_msg.angular.z, -remote_angular_z_limit_, remote_angular_z_limit_);

    limited_msg.linear.x = linear_x;
    limited_msg.linear.y = 0.0;
    limited_msg.linear.z = 0.0;
    limited_msg.angular.x = 0.0;
    limited_msg.angular.y = 0.0;
    limited_msg.angular.z = angular_z;
    target_cmd_ = limited_msg;
    last_remote_control_time_ = this->get_clock()->now();
  }
  void pubJointState(std::string joint_name, double position, double velocity, double effort) {
    sensor_msgs::msg::JointState joint;
    joint.header.stamp = this->now();
    joint.name = {joint_name};
    joint.position = {position};
    joint.velocity = {velocity};
    joint.effort = {effort};
    joint_state_pub_->publish(joint);
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    // 保存最新的IMU数据
    std::lock_guard<std::mutex> lock(imu_mutex_);
    last_imu_msg_ = *msg;
    imu_data_received_ = true;
    
    // 从IMU四元数中提取偏航角
    tf2::Quaternion imu_quat(
        msg->orientation.x,
        msg->orientation.y,
        msg->orientation.z,
        msg->orientation.w);
    
    double roll, pitch, yaw;
    tf2::Matrix3x3(imu_quat).getRPY(roll, pitch, yaw);
    
    imu_yaw_ = yaw;
  }

  void publishOdometry() {
    // 获取轮子位置和速度
    double left_pos, right_pos, left_vel, right_vel, left_torque, right_torque;
    rclcpp::Time last_feedback_time;
    motor_controller_->get_wheel_info(left_pos, right_pos, left_vel,
                                      right_vel, left_torque, right_torque,
                                    last_feedback_time);
    
    pubJointState("wheel_right_joint", right_pos, right_vel, right_torque);
    pubJointState("wheel_left_joint", left_pos, left_vel, left_torque);

    // 计算线速度和角速度
    double linear = (right_vel + left_vel) * 0.5;
    double angular = (right_vel - left_vel)  / wheelbase_length_;

    // 更新时间间隔
    auto current_time = last_feedback_time;
    double dt = (current_time - last_time_).seconds();
    if (dt <= 0.0) {
      dt = 0.05;  // 默认50ms
    }
    last_time_ = current_time;

    // 更新位置 - 使用IMU数据或轮式里程计数据
    double delta_x = linear * cos(theta_) * dt;
    double delta_y = linear * sin(theta_) * dt;
    double delta_theta = angular * dt;

    x_ += delta_x;
    y_ += delta_y;
    
    // 选择偏航角来源
    if (use_imu_for_yaw_ && imu_data_received_) {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      // 使用IMU的偏航角，但保持位置的连续性
      theta_ = imu_yaw_;
    } else {
      // 使用轮式里程计的积分
      theta_ += delta_theta;
      
      // 保持角度在[-π, π]范围内
      if (theta_ > M_PI) theta_ -= 2.0 * M_PI;
      if (theta_ < -M_PI) theta_ += 2.0 * M_PI;
    }

    // 创建并发布odom消息
    auto odom_msg = std::make_unique<nav_msgs::msg::Odometry>();
    odom_msg->header.stamp = current_time;
    odom_msg->header.frame_id = "odom";
    odom_msg->child_frame_id = "base_footprint";

    // 设置位置
    odom_msg->pose.pose.position.x = x_;
    odom_msg->pose.pose.position.y = y_;
    odom_msg->pose.pose.position.z = 0.0;
    
    tf2::Quaternion q;
    q.setRPY(0, 0, theta_);
    odom_msg->pose.pose.orientation.x = q.x();
    odom_msg->pose.pose.orientation.y = q.y();
    odom_msg->pose.pose.orientation.z = q.z();
    odom_msg->pose.pose.orientation.w = q.w();

    // 设置协方差（可根据需要调整）
    odom_msg->pose.covariance[0] = 0.01;  // x
    odom_msg->pose.covariance[7] = 0.01;  // y
    odom_msg->pose.covariance[35] = use_imu_for_yaw_ ? 0.01 : 0.1;  // yaw

    // 设置速度
    odom_msg->twist.twist.linear.x = linear;
    odom_msg->twist.twist.linear.y = 0.0;
    {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      odom_msg->twist.twist.angular.x = last_imu_msg_.angular_velocity.x;
      odom_msg->twist.twist.angular.y = last_imu_msg_.angular_velocity.y;
      odom_msg->twist.twist.angular.z = last_imu_msg_.angular_velocity.z;
    }

    // 速度协方差
    odom_msg->twist.covariance[0] = 0.1;  // linear x
    odom_msg->twist.covariance[35] = 0.1; // angular z

    // 广播TF变换
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = odom_msg->header.stamp;
    transform.header.frame_id = "odom";
    transform.child_frame_id = "base_footprint";
    transform.transform.translation.x = x_;
    transform.transform.translation.y = y_;
    transform.transform.translation.z = 0.0;
    transform.transform.rotation = odom_msg->pose.pose.orientation;
    tf_broadcaster_->sendTransform(transform);
    
    odom_pub_->publish(std::move(odom_msg));
    
    // 安全停止检查
  if (this->now().seconds() - last_set_speed_time_ > 1.0 && 
      this->now().seconds() - last_set_speed_time_ < 2.0) {
      motor_controller_->set_velocity(0, 0);
    }
  }

  std::unique_ptr<ZLAC8015D> motor_controller_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr remote_cmd_vel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::Time last_remote_control_time_;
  std::mutex cmd_mutex_;

  // 机器人位姿
  double x_ = 0.0;
  double y_ = 0.0;
  double theta_ = 0.0;

  // IMU相关变量
  sensor_msgs::msg::Imu last_imu_msg_;
  double imu_yaw_ = 0.0;
  bool imu_data_received_ = false;
  std::mutex imu_mutex_;
  bool use_imu_for_yaw_;
  std::string imu_topic_;

  // 机器人参数
  double wheelbase_length_;
  double wheel_radius_;
  double max_rpm_;
  double last_set_speed_time_;
  int max_acceleration_time_;
  double max_accel_lin_;
  double max_accel_ang_;
  double remote_cmd_timeout_;
  double control_period_;
  double remote_linear_x_limit_;
  double remote_angular_z_limit_;

  geometry_msgs::msg::Twist target_cmd_;
  float current_vx_ = 0.0f;
  float current_vy_ = 0.0f;
  float current_omega_ = 0.0f;
  
  // 时间跟踪
  rclcpp::Time last_time_ = this->now();
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DiffDriveController>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}