#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>

#include <yaml-cpp/yaml.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/int32.hpp>
#include "aid_robot_msgs/srv/set_string.hpp"

#include "zlac8015d_sdk.hpp"
#include "zlac_diff_drive_controller/chassis_command_gate.hpp"

// Adapts the vendor SDK to the narrow interface the emergency-stop gate
// needs. This is the only place the gate can reach real hardware, which
// is what lets the gate itself be tested with a recording mock.
class ZlacMotorPort : public zlac_diff_drive::MotorPort {
 public:
  using ModeSwitcher = std::function<bool(uint8_t)>;

  ZlacMotorPort(ZLAC8015D & sdk, ModeSwitcher set_mode)
      : sdk_(sdk), set_mode_(std::move(set_mode)) {}

  bool set_mode(uint8_t mode) override {return set_mode_(mode);}
  bool enable() override {return sdk_.enable();}
  bool disable() override {return sdk_.disable();}
  bool set_velocity(int16_t left, int16_t right) override {
    return sdk_.set_velocity(left, right);
  }

 private:
  ZLAC8015D & sdk_;
  ModeSwitcher set_mode_;
};

class DiffDriveController : public rclcpp::Node {
 public:
  DiffDriveController()
      : Node("diff_drive_controller"),
        current_motor_mode_(ZLAC_MODE_VELOCITY) {
    // 参数
    this->declare_parameter("can_interface", "can0");
    this->declare_parameter("node_id", 1);
    this->declare_parameter("wheelbase", 0.5);
    this->declare_parameter("wheel_radius", 0.1);
    this->declare_parameter("calibration_file", "");
    this->declare_parameter("max_rpm", 300.0);
    this->declare_parameter("max_acceleration_time", 1000);
    this->declare_parameter("driver_offline_protection_time", 1.0);
    this->declare_parameter("use_imu_for_yaw", true);
    this->declare_parameter("imu_topic", "imu/data");
    this->declare_parameter("max_accel_lin", 0.50);       // m/s^2
    this->declare_parameter("max_accel_ang", 1.0);       // rad/s^2
    this->declare_parameter("remote_cmd_timeout", 2.0);  // s
    this->declare_parameter("control_period", 0.05);     // s
    this->declare_parameter("remote_linear_x_limit", 0.3); // m/s
    this->declare_parameter("remote_angular_z_limit", 0.5); // rad/s
    this->declare_parameter("min_executable_linear_x", 0.01); // m/s
    this->declare_parameter("min_executable_angular_z", 0.05); // rad/s
    this->declare_parameter("estop_brake_duration", 1.0); // s
    this->declare_parameter("park_hold_kp", 60.0);        // RPM/rad
    this->declare_parameter("park_hold_deadband_rad", 0.015); // rad (~1.5mm at 0.1m wheel radius)
    this->declare_parameter("park_hold_max_rpm", 8.0);    // RPM safety cap

    std::string can_interface =
        this->get_parameter("can_interface").as_string();
    uint8_t node_id =
        static_cast<uint8_t>(this->get_parameter("node_id").as_int());
    wheelbase_length_ = this->get_parameter("wheelbase").as_double();
    wheel_radius_ = this->get_parameter("wheel_radius").as_double();
    left_wheel_radius_ = wheel_radius_;
    right_wheel_radius_ = wheel_radius_;
    calibration_file_ = this->get_parameter("calibration_file").as_string();
    if (calibration_file_.empty()) {
      calibration_file_ = getDefaultConfigPath("odom_laser_calibration.yaml");
    }
    loadCalibrationFile(calibration_file_);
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
    min_executable_linear_x_ = this->get_parameter("min_executable_linear_x").as_double();
    min_executable_angular_z_ = this->get_parameter("min_executable_angular_z").as_double();
    estop_brake_duration_ = this->get_parameter("estop_brake_duration").as_double();
    park_hold_kp_ = this->get_parameter("park_hold_kp").as_double();
    park_hold_deadband_rad_ = this->get_parameter("park_hold_deadband_rad").as_double();
    park_hold_max_rpm_ = this->get_parameter("park_hold_max_rpm").as_double();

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
    e_stop_sub_ = this->create_subscription<std_msgs::msg::Int32>(
      "/e_stop", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
      std::bind(&DiffDriveController::eStopCallback, this,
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

    // P0 fix: build the safety gate BEFORE any SDK call that may spin_some().
    // ZLAC8015D::send_sdo() spins this node while waiting for an SDO reply; a
    // TPDO1 velocity frame arriving in that window invokes publishOdometry(),
    // which consults the gate. Creating the gate afterwards left gate_ null in
    // that window and crashed every real-CAN startup with SIGSEGV at
    // CommandGate::motion_allowed(). See P0_ROOT_CAUSE_20261106.md.
    motor_port_ = std::make_unique<ZlacMotorPort>(
        *motor_controller_,
        [this](uint8_t mode) {return this->setMotorMode(mode);});
    gate_ = std::make_unique<zlac_diff_drive::CommandGate>(
        *motor_port_, estop_brake_duration_);
    gate_->note_current_mode(current_motor_mode_);

    motor_controller_->set_velocity_auto_feedback(50);  // 设置自动反馈时间50ms
    motor_controller_->set_torque_auto_feedback(50);
    if (!motor_controller_->connect()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to connect to motor controller");
      rclcpp::shutdown();
      return;
    }
    rclcpp::sleep_for(std::chrono::milliseconds(100));

    // Startup is unknown, not released. Clear any retained velocity and keep
    // the drive disabled until a real, explicit release sample is received.
    const bool startup_zeroed = motor_controller_->set_velocity(0, 0);
    const bool startup_disabled = motor_controller_->disable();
    if (!startup_zeroed || !startup_disabled) {
      RCLCPP_ERROR(this->get_logger(), "Failed to establish stopped startup state");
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

    // 创建电机模式控制服务
    motor_mode_service_ = this->create_service<aid_robot_msgs::srv::SetString>(
        "set_motor_mode",
        std::bind(&DiffDriveController::setMotorModeCallback, this,
                  std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(this->get_logger(), "DiffDriveController initialized, IMU usage: %s", 
                use_imu_for_yaw_ ? "enabled" : "disabled");
  }
  ~DiffDriveController() {
    // 节点销毁时安全停止
    if (timer_) {
      timer_->cancel();              // 先停止定时器
    }
    if (control_timer_) {
      control_timer_->cancel();
    }
    if (motor_controller_) {
      motor_controller_->disable();  // 安全禁用电机
    }
  }

 private:
  static std::string getDefaultConfigPath(const std::string& filename) {
    const char *colcon_prefix_path = std::getenv("COLCON_PREFIX_PATH");
    if (colcon_prefix_path != nullptr) {
      std::string first_path(colcon_prefix_path);
      auto separator_pos = first_path.find(':');
      if (separator_pos != std::string::npos) {
        first_path = first_path.substr(0, separator_pos);
      }
      std::filesystem::path install_path(first_path);
      if (!install_path.empty()) {
        std::filesystem::path path = install_path;
        while (!path.empty() && path.filename() != "install") {
          auto parent = path.parent_path();
          if (parent == path) {
            break;
          }
          path = parent;
        }
        if (!path.empty() && path.filename() == "install") {
          return (path.parent_path() / "config" / filename).string();
        }
        return (install_path.parent_path() / "config" / filename).string();
      }
    }
    return std::string("/home/dongfang/code/haier-robot-ws/config/") + filename;
  }

  void loadCalibrationFile(const std::string& path) {
    if (!std::filesystem::exists(path)) {
      RCLCPP_INFO(this->get_logger(),
                  "Calibration file not found: %s. Using default wheel parameters.",
                  path.c_str());
      return;
    }

    try {
      YAML::Node root = YAML::LoadFile(path);
      YAML::Node odom = root["odom"];
      if (!odom) {
        RCLCPP_WARN(this->get_logger(),
                    "Calibration file %s has no odom section. Using default wheel parameters.",
                    path.c_str());
        return;
      }

      const double left_radius = odom["wheel_radius_left"].as<double>(left_wheel_radius_);
      const double right_radius = odom["wheel_radius_right"].as<double>(right_wheel_radius_);
      const double wheel_separation = odom["wheel_separation"].as<double>(wheelbase_length_);
      if (left_radius <= 0.0 || right_radius <= 0.0 || wheel_separation <= 0.0) {
        RCLCPP_WARN(this->get_logger(),
                    "Calibration file %s contains invalid wheel parameters. Using defaults.",
                    path.c_str());
        return;
      }

      left_wheel_radius_ = left_radius;
      right_wheel_radius_ = right_radius;
      wheelbase_length_ = wheel_separation;
      wheel_radius_ = 0.5 * (left_wheel_radius_ + right_wheel_radius_);
      RCLCPP_INFO(this->get_logger(),
                  "Loaded odom calibration: left_radius=%.6f right_radius=%.6f wheelbase=%.6f from %s",
                  left_wheel_radius_, right_wheel_radius_, wheelbase_length_, path.c_str());
    } catch (const std::exception& e) {
      RCLCPP_WARN(this->get_logger(),
                  "Failed to load calibration file %s: %s. Using default wheel parameters.",
                  path.c_str(), e.what());
    }
  }

  bool setMotorMode(uint8_t mode) {
    const bool motor_released = gate_ ? gate_->motor_released() : false;
    if (mode != current_motor_mode_ || motor_released) {
      // CiA 402: 操作模式(0x6060)只能在驱动器未处于 "Operation Enabled" 状态时修改。
      // 运行时驱动器已使能，直接写 0x6060 会被忽略，必须先 disable 再改模式再 enable。
      // torque/velocity 模式切换后都重新 enable；从 release 状态恢复时也走此路径。
      RCLCPP_INFO(this->get_logger(),
                  "Switching motor mode %u -> %u (disable->set_mode->enable)",
                  current_motor_mode_, mode);
      if (!motor_controller_->disable()) {
        RCLCPP_ERROR(this->get_logger(),
                     "Failed to disable motor before mode switch to %u", mode);
        return false;
      }
      rclcpp::sleep_for(std::chrono::milliseconds(50));

      if (!motor_controller_->set_mode(mode, false)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to set motor mode to %u", mode);
        motor_controller_->enable();  // 尝试恢复使能
        return false;
      }
      rclcpp::sleep_for(std::chrono::milliseconds(50));

      if (!motor_controller_->enable()) {
        RCLCPP_ERROR(this->get_logger(),
                     "Failed to re-enable motor after mode switch to %u", mode);
        return false;
      }
      if (gate_) {
        gate_->clear_motor_released();
      }
      RCLCPP_INFO(this->get_logger(), "Motor mode switched to %u successfully", mode);
    }

    if ((mode == ZLAC_MODE_VELOCITY || mode == ZLAC_MODE_TORQUE) &&
        control_timer_) {
      control_timer_->reset();
    }

    current_motor_mode_ = mode;
    if (gate_) {
      gate_->note_current_mode(mode);
    }
    return true;
  }

  void resetCommandState() {
    target_cmd_ = geometry_msgs::msg::Twist();
    current_vx_ = 0.0f;
    current_vy_ = 0.0f;
    current_omega_ = 0.0f;
    park_hold_active_ = false;
  }

  int16_t computeParkHoldRpm(double err_rad) const {
    if (std::abs(err_rad) <= park_hold_deadband_rad_) {
      return 0;
    }
    double rpm = park_hold_kp_ * err_rad;
    rpm = std::clamp(rpm, -park_hold_max_rpm_, park_hold_max_rpm_);
    int16_t cmd = static_cast<int16_t>(std::lround(rpm));
    if (cmd == 0) {
      cmd = (err_rad > 0.0) ? 1 : -1;
    }
    return cmd;
  }

  void eStopCallback(const std_msgs::msg::Int32::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(cmd_mutex_);

    // Any value at all proves the upstream safety publisher is alive.
    estop_msg_received_ = true;

    if (msg->data < 0) {
      // -1 == the upstream node has no trustworthy MCU report yet. Treated as
      // pressed by the gate, but kept diagnosable on its own.
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "chassis_stop reports 'unknown'; holding the "
                           "chassis stopped until a real state arrives");
    }

    // Fail closed if a report somehow arrives before the gate is constructed.
    if (!gate_) {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                            "e-stop report ignored: safety gate not ready");
      return;
    }
    const auto event = gate_->on_report(
        static_cast<int32_t>(msg->data), this->get_clock()->now().seconds());

    switch (event) {
      case zlac_diff_drive::GateEvent::kNone:
      case zlac_diff_drive::GateEvent::kBrakingTick:
      case zlac_diff_drive::GateEvent::kMotorReleasedByTimeout:
        return;

      case zlac_diff_drive::GateEvent::kPressIgnoredAlreadyActive:
        return;

      case zlac_diff_drive::GateEvent::kPressWhileReleased:
        resetCommandState();
        last_set_speed_time_ = this->now().seconds();
        RCLCPP_WARN(this->get_logger(),
                    "Emergency stop activated (motor already released)");
        return;

      case zlac_diff_drive::GateEvent::kBrakingStarted:
        resetCommandState();
        last_set_speed_time_ = this->now().seconds();
        RCLCPP_WARN(this->get_logger(),
                    "Emergency stop activated, braking before motor release");
        return;

      case zlac_diff_drive::GateEvent::kModeSwitchFailed:
        resetCommandState();
        if (control_timer_) {
          control_timer_->cancel();
        }
        RCLCPP_ERROR(this->get_logger(),
                     "Failed to switch motor to velocity mode during e-stop braking");
        return;

      case zlac_diff_drive::GateEvent::kReleaseWhileMotorReleased:
        resetCommandState();
        if (control_timer_) {
          control_timer_->cancel();
        }
        RCLCPP_INFO(this->get_logger(),
                    "Emergency stop released, motor stays released");
        return;

      case zlac_diff_drive::GateEvent::kReleased:
        resetCommandState();
        if (control_timer_) {
          control_timer_->cancel();
        }
        last_set_speed_time_ = this->now().seconds();
        if (control_timer_) {
          control_timer_->reset();
        }
        RCLCPP_INFO(this->get_logger(),
                    "Emergency stop released, restored previous motor mode");
        return;

      case zlac_diff_drive::GateEvent::kRestoreModeFailed:
        resetCommandState();
        if (control_timer_) {
          control_timer_->cancel();
        }
        RCLCPP_ERROR(this->get_logger(),
                     "Failed to restore motor mode after e-stop release");
        return;

      case zlac_diff_drive::GateEvent::kRestoreEnableFailed:
        resetCommandState();
        if (control_timer_) {
          control_timer_->cancel();
        }
        RCLCPP_ERROR(this->get_logger(),
                     "Failed to enable motor after e-stop release");
        return;
    }
  }

  void setSpeed(double linear_x, double angular_z) {
    if (!gate_->motion_allowed()) {
      return;
    }

    if (current_motor_mode_ != ZLAC_MODE_VELOCITY) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           "setSpeed blocked: motor not in velocity mode (mode=%u)",
                           current_motor_mode_);
      return;
    }

    linear_x = applyMinimumExecutableVelocity(linear_x, min_executable_linear_x_);
    angular_z = applyMinimumExecutableVelocity(angular_z, min_executable_angular_z_);

        // 差分驱动运动学模型
    double left_speed =
        (linear_x - angular_z * wheelbase_length_ / 2.0) / left_wheel_radius_;
    double right_speed =
        (linear_x + angular_z * wheelbase_length_ / 2.0) / right_wheel_radius_;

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
    if (!gate_->motion_allowed()) {
      return;
    }

    if (current_motor_mode_ != ZLAC_MODE_VELOCITY) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           "cmd_vel ignored: motor not in velocity mode (mode=%u)",
                           current_motor_mode_);
      return;
    }

    // 根据手册4.1节速度模式控制
    double linear = msg->linear.x;
    double angular = msg->angular.z;

    if (park_hold_active_) {
      if (std::abs(linear) > 1e-4 || std::abs(angular) > 1e-4) {
        park_hold_active_ = false;
        RCLCPP_INFO(this->get_logger(),
                    "Park hold released by non-zero cmd_vel (linear=%.3f, angular=%.3f)",
                    linear, angular);
      } else {
        return;
      }
    }

    if ((this->get_clock()->now() - last_remote_control_time_).seconds() >
    remote_cmd_timeout_) {
      setSpeed(linear, angular);
    }
    

  }
  void controlLoop() {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    rclcpp::Time now = this->get_clock()->now();

    if (!estop_msg_received_) {
      // The subscription is remapped to /chassis_stop by
      // chassis_driver.launch.py. Silence here means either the upstream
      // publisher is missing or the remap target has no producer -- in both
      // cases motion stays blocked, which is correct but invisible.
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
                           "No chassis_stop message received since start-up; "
                           "motion stays blocked (fail-safe)");
    }

    switch (gate_->tick(now.seconds())) {
      case zlac_diff_drive::GateEvent::kBrakingTick:
        // 刹车阶段：持续发零速，达到刹车时长后 disable 电机
        last_set_speed_time_ = now.seconds();
        return;

      case zlac_diff_drive::GateEvent::kMotorReleasedByTimeout:
        last_set_speed_time_ = now.seconds();
        if (control_timer_) {
          control_timer_->cancel();
        }
        RCLCPP_WARN(this->get_logger(),
                    "Emergency stop braking complete, motor released");
        return;

      default:
        break;
    }

    if (!gate_->motion_allowed()) {
      return;
    }

    if (current_motor_mode_ == ZLAC_MODE_TORQUE) {
      // motor_controller_->set_torque(0, 0);
      return;
    }

    if (current_motor_mode_ != ZLAC_MODE_VELOCITY) {
      return;
    }

    if (park_hold_active_) {
      double left_pos = 0.0, right_pos = 0.0;
      double left_vel = 0.0, right_vel = 0.0;
      double left_torque = 0.0, right_torque = 0.0;
      rclcpp::Time last_feedback_time;
      motor_controller_->get_wheel_info(left_pos, right_pos, left_vel,
                                        right_vel, left_torque, right_torque,
                                        last_feedback_time);
      const int16_t left_rpm = computeParkHoldRpm(lock_left_pos_ - left_pos);
      const int16_t right_rpm = computeParkHoldRpm(lock_right_pos_ - right_pos);
      motor_controller_->set_velocity(left_rpm, right_rpm);
      last_set_speed_time_ = now.seconds();
      return;
    }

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

  double applyMinimumExecutableVelocity(double velocity, double min_velocity) const {
    if (velocity == 0.0 || min_velocity <= 0.0) {
      return velocity;
    }

    if (std::abs(velocity) < min_velocity) {
      return std::copysign(min_velocity, velocity);
    }

    return velocity;
  }

  void remoteCmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    if (gate_->estop_active()) {
      return;
    }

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
    if (park_hold_active_ &&
        (std::abs(linear_x) > 1e-4 || std::abs(angular_z) > 1e-4)) {
      park_hold_active_ = false;
      RCLCPP_INFO(this->get_logger(),
                  "Park hold released by non-zero remote_cmd_vel");
    }
    last_remote_control_time_ = this->get_clock()->now();
  }

  void setMotorModeCallback(
      const std::shared_ptr<aid_robot_msgs::srv::SetString::Request> request,
      std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response) {
    std::lock_guard<std::mutex> lock(cmd_mutex_);

    if (gate_->estop_active() && request->data != "release") {
      response->success = false;
      response->message = "Emergency stop is active or unknown; only release mode is allowed";
      RCLCPP_WARN(this->get_logger(),
                  "Rejected velocity mode request while emergency stop is active");
      return;
    }

    if (request->data == "velocity") {
      // 切换到速度模式（若已在速度模式且仅解除 park_hold，避免不必要地掉使能）
      if (park_hold_active_ && current_motor_mode_ == ZLAC_MODE_VELOCITY &&
          gate_->motion_allowed()) {
        park_hold_active_ = false;
        motor_controller_->set_velocity(0, 0);
        last_set_speed_time_ = this->now().seconds();
        response->success = true;
        response->message = "Park hold released; motor remains in velocity mode";
        RCLCPP_INFO(this->get_logger(), "Park hold released; motor remains in velocity mode");
      } else if (setMotorMode(ZLAC_MODE_VELOCITY)) {
        park_hold_active_ = false;
        response->success = true;
        response->message = "Motor mode set to velocity";
        RCLCPP_INFO(this->get_logger(), "Motor mode set to velocity");
      } else {
        response->success = false;
        response->message = "Failed to set motor mode to velocity";
        RCLCPP_ERROR(this->get_logger(), "Failed to set motor mode to velocity");
      }
    } else if (request->data == "park_hold") {
      // 软件驻车位置锁：保持速度环使能不掉力，锁存当前轮角并在 controlLoop 闭环抗推
      if (current_motor_mode_ != ZLAC_MODE_VELOCITY || !gate_->motion_allowed()) {
        if (!setMotorMode(ZLAC_MODE_VELOCITY)) {
          response->success = false;
          response->message = "Failed to enter velocity mode for park_hold";
          RCLCPP_ERROR(this->get_logger(), "Failed to enter velocity mode for park_hold");
          return;
        }
      }
      resetCommandState();
      double left_vel = 0.0, right_vel = 0.0, left_torque = 0.0, right_torque = 0.0;
      rclcpp::Time last_feedback_time;
      motor_controller_->get_wheel_info(lock_left_pos_, lock_right_pos_, left_vel,
                                        right_vel, left_torque, right_torque,
                                        last_feedback_time);
      park_hold_active_ = true;
      motor_controller_->set_velocity(0, 0);
      last_set_speed_time_ = this->now().seconds();
      response->success = true;
      response->message = "Park hold enabled (software wheel position lock)";
      RCLCPP_INFO(this->get_logger(),
                  "Park hold enabled at wheel pos (L=%.4f rad, R=%.4f rad, deadband=%.4f rad, kp=%.1f, max_rpm=%.1f)",
                  lock_left_pos_, lock_right_pos_, park_hold_deadband_rad_, park_hold_kp_, park_hold_max_rpm_);
    } else if (request->data == "torque") {
      park_hold_active_ = false;
      if (setMotorMode(ZLAC_MODE_TORQUE)) {
        RCLCPP_INFO(this->get_logger(), "Motor mode set to torque mode");
      } else {
        response->success = false;
        response->message = "Failed to set motor mode to torque";
        RCLCPP_ERROR(this->get_logger(), "Failed to set motor mode to torque");
        return;
      }
      response->success = true;
      response->message = "Motor mode set to torque successfully";
      RCLCPP_INFO(this->get_logger(), "Motor mode set to torque successfully");
    } else if (request->data == "release") {
      // 释放模式：仅 disable 电机，轴可自由转动（便于推车），不切换驱动器模式
      park_hold_active_ = false;
      if (!motor_controller_->disable()) {
        response->success = false;
        response->message = "Failed to release motor (disable failed)";
        RCLCPP_ERROR(this->get_logger(), "Failed to release motor");
        return;
      }
      resetCommandState();
      gate_->force_motor_released();
      last_set_speed_time_ = this->now().seconds();
      response->success = true;
      response->message = "Motor released (disabled, shaft free)";
      RCLCPP_INFO(this->get_logger(), "Motor released (disabled, shaft free)");
    } else {
      response->success = false;
      response->message = "Invalid mode: " + request->data + ". Valid modes are 'velocity', 'park_hold', 'torque' or 'release'";
      RCLCPP_ERROR(this->get_logger(), "Invalid motor mode requested: %s", request->data.c_str());
    }
  }
  void pubJointState(
      double left_position, double left_velocity, double left_effort,
      double right_position, double right_velocity, double right_effort) {
    sensor_msgs::msg::JointState joint;
    joint.header.stamp = this->now();
    joint.name = {"wheel_left_joint", "wheel_right_joint"};
    joint.position = {left_position, right_position};
    joint.velocity = {left_velocity, right_velocity};  // rad/s
    joint.effort = {left_effort, right_effort};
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
    // 获取轮子位置(rad)和角速度(rad/s)
    double left_pos, right_pos, left_vel, right_vel, left_torque, right_torque;
    rclcpp::Time last_feedback_time;
    motor_controller_->get_wheel_info(left_pos, right_pos, left_vel,
                                      right_vel, left_torque, right_torque,
                                    last_feedback_time);
    
    const double right_vel_rad_s = right_vel;
    const double left_vel_rad_s = left_vel;
    pubJointState(left_pos, left_vel_rad_s, left_torque,
                  right_pos, right_vel_rad_s, right_torque);

    // 计算线速度和角速度
    double left_linear = left_wheel_radius_ * left_vel_rad_s;
    double right_linear = right_wheel_radius_ * right_vel_rad_s;
    double linear = (right_linear + left_linear) * 0.5;
    double angular = (right_linear - left_linear) / wheelbase_length_;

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
    
    // 安全停止检查，仅在速度模式且未急停/未释放时发送停机速度，避免把torque模式拉回velocity。
  if (gate_ && gate_->motion_allowed() && current_motor_mode_ == ZLAC_MODE_VELOCITY &&
      this->now().seconds() - last_set_speed_time_ > 1.0 && 
      this->now().seconds() - last_set_speed_time_ < 2.0) {
      motor_controller_->set_velocity(0, 0);
    }
  }

  std::unique_ptr<ZLAC8015D> motor_controller_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr remote_cmd_vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr e_stop_sub_;
  bool estop_msg_received_{false};  // guards the /chassis_stop contract
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Service<aid_robot_msgs::srv::SetString>::SharedPtr motor_mode_service_;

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
  double left_wheel_radius_;
  double right_wheel_radius_;
  std::string calibration_file_;
  double max_rpm_;
  double last_set_speed_time_;
  int max_acceleration_time_;
  double max_accel_lin_;
  double max_accel_ang_;
  double remote_cmd_timeout_;
  double control_period_;
  double remote_linear_x_limit_;
  double remote_angular_z_limit_;
  double min_executable_linear_x_;
  double min_executable_angular_z_;
  double estop_brake_duration_;
  double park_hold_kp_{60.0};
  double park_hold_deadband_rad_{0.015};
  double park_hold_max_rpm_{8.0};
  bool park_hold_active_{false};
  double lock_left_pos_{0.0};
  double lock_right_pos_{0.0};

  geometry_msgs::msg::Twist target_cmd_;
  float current_vx_ = 0.0f;
  float current_vy_ = 0.0f;
  float current_omega_ = 0.0f;
  uint8_t current_motor_mode_;
  std::unique_ptr<ZlacMotorPort> motor_port_;
  std::unique_ptr<zlac_diff_drive::CommandGate> gate_;
  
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
