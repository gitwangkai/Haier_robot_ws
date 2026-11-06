
#include <algorithm>
#include <cmath>

#include "can_msgs/msg/frame.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"  // 电池状态
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/range.hpp"  // 超声波距离
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "robot_bringup/thread_waker.hpp"
#include "aid_robot_msgs/msg/bool_sensor.hpp"
#include "filter_factory.h"
#include "robot_bringup/can_frame_guard.hpp"
#include "robot_bringup/estop_state.hpp"

static rclcpp::Logger LOGGER = rclcpp::get_logger("can_sensor");

// Minimum payload lengths required before the safety bytes may be read.
// 0x104 carries the emergency-stop byte at index 3; 0x109 carries the
// wired-charging voltage at 0..1.
static constexpr uint8_t kEstopMinDlc = 4;
static constexpr uint8_t kWiredMinDlc = 2;

enum class ControlState: int{
	kIdleStatus = 0,
	kPoweroffStart,
	kWaitPowerFinish,
	kVolumeDownPress,
	kVolumeDownRelease,
	kVolumeUpPress,
	kVolumeUpRelease,
};

struct CommandResult {
    int exit_code;
    std::string output;  
    bool success;
    std::string error;  
};

std::string escape_shell_arg(const std::string &arg) {
    bool need_quote = false;
    for (char c : arg) {
        if (isspace((unsigned char)c) || c == '"' || c == '\\') {
            need_quote = true;
            break;
        }
    }

    if (!need_quote) {
        return arg;  // 无需加引号
    }

    std::string escaped = "\"";
    for (char c : arg) {
        if (c == '"' || c == '\\') {
            escaped += '\\'; // 转义 " 和 
        }
        escaped += c;
    }
    escaped += "\"";
    return escaped;
}

// 通用执行函数，捕获 stdout + stderr
CommandResult run_command(const std::string &cmd, const std::vector<std::string>& args = {}) {
    CommandResult result;
    result.exit_code = -1;
    result.success = false;

    // 构建完整命令，安全拼接参数，并将 stderr 重定向到 stdout
    std::ostringstream full_cmd;
    full_cmd << cmd;
    for (const auto &arg : args) {
        full_cmd << " " << escape_shell_arg(arg);
    }
    full_cmd << " 2>&1";  // 捕获 stderr
    std::array<char, 256> buffer{};
    FILE *pipe = popen(full_cmd.str().c_str(), "r");
    if (!pipe) {
        result.error = "popen() failed: " + std::string(strerror(errno));
        return result;
    }
    std::stringstream output;
    try {
        while (fgets(buffer.data(), buffer.size(), pipe) != nullptr) {
            output << buffer.data();
        }
    } catch (...) {
        pclose(pipe);
        result.error = "Exception while reading command output.";
        return result;
    }

    int ret_code = pclose(pipe);
    if (WIFEXITED(ret_code)) {
        result.exit_code = WEXITSTATUS(ret_code);
        result.success = (result.exit_code == 0);
    } else {
        result.exit_code = -1;
        result.success = false;
        result.error = "Process did not exit normally.";
    }

    result.output = output.str();
    return result;
}

class CANSensorNode : public rclcpp::Node {
	public:
	CANSensorNode() : Node("can_sensor_node") {

		this->declare_parameter("is_pub_ultrasonic",true);
		this->declare_parameter("is_pub_battery_state",true);
		this->declare_parameter<std::string>("can_socket_interface", "can0");
		this->declare_parameter("poweroff_timeout",5);
		this->declare_parameter("poweroff_delaytime",2);
		this->declare_parameter("poweroff_checktime",5);
		this->declare_parameter("target_battery",18.0);
		this->get_parameter("poweroff_timeout",poweroff_timeout_);
		this->get_parameter("poweroff_checktime",poweroff_checktime_);
		this->get_parameter("poweroff_delaytime",poweroff_delaytime_);
		this->get_parameter("target_battery",target_battery_);
		this->get_parameter("is_pub_battery_state",is_pub_battery_state_);
		this->get_parameter("is_pub_ultrasonic",is_pub_ultrasonic_);
		can_socket_interface_ = this->get_parameter("can_socket_interface").as_string();
		topicname_receive_ << "CAN/" << can_socket_interface_ << "/" << "receive";
		topicname_transmit_ << "CAN/" << can_socket_interface_ << "/" << "transmit";

		current_battery_.store(0.0);
		// CAN数据订阅
		auto keep_last_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
		button_pub_ = this->create_publisher<std_msgs::msg::Int32>("button", keep_last_qos);
		light_intensity_pub_ = this->create_publisher<std_msgs::msg::Int32>(
			"light_intensity", 10);
		e_stop_pub_ = this->create_publisher<std_msgs::msg::Int32>(
			"e_stop", keep_last_qos);
		auto init_e_stop = std_msgs::msg::Int32();
		init_e_stop.data = -1;  // unknown until an actual MCU stop frame arrives
		e_stop_pub_->publish(init_e_stop);

		// /chassis_stop is what the chassis driver actually subscribes to:
		// chassis_driver.launch.py remaps the driver's /e_stop subscription onto
		// it. The aggregator that produced it was lost in the v1.0.50 source
		// sync, which left the driver on its fail-safe default (blocked) for
		// ever -- see docs/estop_chain.md and the fix note 2026-11-06.
		// The pre-v1.0.50 binary ORed wired charging into chassis_stop. That
		// protection is part of the contract, so it stays ON by default; the
		// parameter only exists as a field escape hatch. NOTE: the 0x109
		// voltage semantics and the >200 threshold are taken from the old
		// binary and are NOT confirmed by a protocol document -- see the
		// blocked items in the rework report.
		this->declare_parameter("enable_wired_charging_interlock", true);
		this->declare_parameter("wired_charging_voltage_threshold", 200);
		wired_interlock_enabled_ =
			this->get_parameter("enable_wired_charging_interlock").as_bool();
		wired_voltage_threshold_ = static_cast<int32_t>(
			this->get_parameter("wired_charging_voltage_threshold").as_int());
		chassis_stop_pub_ = this->create_publisher<std_msgs::msg::Int32>(
			"chassis_stop", keep_last_qos);
		wired_charging_pub_ = this->create_publisher<std_msgs::msg::Int32>(
			"wired_charging", keep_last_qos);
		// Publish the fail-safe unknown state immediately. Subscribers use
		// transient_local, so a chassis driver started later must still see -1
		// rather than nothing at all.
		estop_agg_.force_next_publish();
		publish_chassis_stop();

		cliff_front_right_pub_ = this->create_publisher<aid_robot_msgs::msg::BoolSensor>(
			"cliff_front_right", keep_last_qos);
		cliff_front_left_pub_ = this->create_publisher<aid_robot_msgs::msg::BoolSensor>(
			"cliff_front_left", keep_last_qos);
		cliff_rear_right_pub_ = this->create_publisher<aid_robot_msgs::msg::BoolSensor>(
			"cliff_rear_right", keep_last_qos);
		cliff_rear_left_pub_ = this->create_publisher<aid_robot_msgs::msg::BoolSensor>(
			"cliff_rear_left", keep_last_qos);

		can_pub_ =
			this->create_publisher<can_msgs::msg::Frame>(topicname_transmit_.str(), 10);
		// 创建各种传感器数据发布者
		if(is_pub_battery_state_){
			battery_state_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>(
				"battery_state", 10);
		}
		if(is_pub_ultrasonic_){
		ultrasonic_rear_left_ = this->create_publisher<sensor_msgs::msg::Range>(
			"ultrasonic_rear_left", 10);
		ultrasonic_front_ =
			this->create_publisher<sensor_msgs::msg::Range>("ultrasonic_front", 10);
		ultrasonic_rear_right_ = this->create_publisher<sensor_msgs::msg::Range>(
			"ultrasonic_rear_right", 10);
		infrared_left_pub_ =
			this->create_publisher<sensor_msgs::msg::Range>("infrared_left", 10);
		infrared_right_pub_ =
			this->create_publisher<sensor_msgs::msg::Range>("infrared_right", 10);
		
		infrared_clout_left_pub_ =
			this->create_publisher<sensor_msgs::msg::PointCloud2>(
				"infrared_cloud_left", 10);
		infrared_clout_right_pub_ =
			this->create_publisher<sensor_msgs::msg::PointCloud2>(
				"infrared_cloud_right", 10);
		}

		imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu_data", 10);
		device_status_pub_ =
			this->create_publisher<std_msgs::msg::Int32>("device_status", 10);
		can_sub_ = this->create_subscription<can_msgs::msg::Frame>(
			topicname_receive_.str(), 10,
			std::bind(&CANSensorNode::can_callback, this, std::placeholders::_1));
		voltage_filter_ = aidlux::createFilter(aidlux::FilterStrategy::TRIMMED_MEAN, 10);
		// power_on();
		// ptz_power_switch();
	}
	void InitSystem(void){
		voice_thread_info_ = std::move(std::thread(&CANSensorNode::ManagerVoiceThread,this));
		RCLCPP_INFO(LOGGER,"init can sensor poweroff_timeout:%ld",poweroff_timeout_);
		poweroff_status_sub_ = this->create_subscription<std_msgs::msg::Bool>(
			"robot/soft_shutdown", 10,
			std::bind(&CANSensorNode::RobotSoftWareCallback, this, std::placeholders::_1));
		battery_state_sub_ = this->create_subscription<sensor_msgs::msg::BatteryState>(
			"battery_state", 10,
			std::bind(&CANSensorNode::batteryStateCallback, this, std::placeholders::_1));
	}

	void ExitSystem(void){
		if(voice_thread_info_.joinable()){
			voice_thread_info_.join();
		}
	}
private:
	// Edge-triggered: publishes only when the aggregated value changed.
	void publish_chassis_stop()
	{
		if (!chassis_stop_pub_ || !estop_agg_.take_change()) {
			return;
		}
		std_msgs::msg::Int32 out;
		out.data = estop_agg_.value();
		chassis_stop_pub_->publish(out);
		RCLCPP_INFO(LOGGER, "chassis_stop: %d (mcu_estop=%d wired_charging=%d)",
			static_cast<int>(out.data),
			static_cast<int>(estop_agg_.mcu_report()),
			estop_agg_.wired_charging() ? 1 : 0);
	}

	void rangeCloudPub(const rclcpp::Publisher<
							sensor_msgs::msg::PointCloud2>::SharedPtr publisher,
						const sensor_msgs::msg::Range &range_msg) {
		auto cloud_msg = std::make_shared<sensor_msgs::msg::PointCloud2>();

		if(range_msg.range < range_msg.min_range ||
			range_msg.range > range_msg.max_range) {
			// RCLCPP_WARN(this->get_logger(),
			//             "Range out of bounds: %f (min: %f, max: %f)", range_msg.range,
			//             range_msg.min_range, range_msg.max_range);
			return;
		}

		cloud_msg->header = range_msg.header;
		cloud_msg->height = 1;
		cloud_msg->width = 1;

		sensor_msgs::PointCloud2Modifier modifier(*cloud_msg);
		modifier.setPointCloud2FieldsByString(1, "xyz");

		sensor_msgs::PointCloud2Iterator<float> iter_x(*cloud_msg, "x");
		sensor_msgs::PointCloud2Iterator<float> iter_y(*cloud_msg, "y");
		sensor_msgs::PointCloud2Iterator<float> iter_z(*cloud_msg, "z");

		// 假设传感器沿z轴测量距离
		*iter_z = 0.0f;
		*iter_y = 0.0f;
		*iter_x = range_msg.range;

		publisher->publish(*cloud_msg);
	}

	void power_on() {
		auto can_data = can_msgs::msg::Frame();
		can_data.id = 0x301;
		can_data.dlc = 6;
		can_data.data[0] = 1;
		can_data.data[1] = 1;
		can_data.data[2] = 1;
		can_data.data[3] = 1;
		can_data.data[4] = 1;
		can_data.data[5] = 1;
		can_pub_->publish(can_data);
		rclcpp::spin_some(this->get_node_base_interface());
		rclcpp::sleep_for(std::chrono::seconds(1));
	}
	void ptz_power_switch() {
		auto can_data = can_msgs::msg::Frame();
		can_data.id = 0x301;
		can_data.dlc = 6;
		can_data.data[0] = 1;
		can_data.data[1] = 1;
		can_data.data[2] = 0;
		can_data.data[3] = 1;
		can_data.data[4] = 1;
		can_data.data[5] = 1;
		rclcpp::sleep_for(std::chrono::seconds(5));
		can_pub_->publish(can_data);
		can_data.data[2] = 1;
		rclcpp::spin_some(this->get_node_base_interface());
		rclcpp::sleep_for(std::chrono::seconds(5));
		can_pub_->publish(can_data);
		rclcpp::spin_some(this->get_node_base_interface());
	}

	void SystemPowerOff(void) {
		auto can_data = can_msgs::msg::Frame();
		can_data.id = 0x306;
		can_data.dlc = 6;
		std::fill(can_data.data.begin(),can_data.data.end(),0);
		can_pub_->publish(can_data);
	}

	void cliff_sensor_pub(const std::array<uint8_t, 8>& data) {
		auto cliff_msg = aid_robot_msgs::msg::BoolSensor();
		cliff_msg.header.stamp = this->now();
		cliff_msg.triggered = aid_robot_msgs::msg::BoolSensor::TRIGGERED;
		cliff_msg.header.frame_id = "cliff_front_left_link";
		cliff_msg.data = (data[0] << 8) | data[1];
		cliffDataHandler(cliff_msg.data,cliff_msg.triggered);
		cliff_front_left_pub_->publish(cliff_msg);

		cliff_msg.header.frame_id = "cliff_rear_left_link";
		cliff_msg.data = (data[2] << 8) | data[3];
		cliffDataHandler(cliff_msg.data,cliff_msg.triggered);
		cliff_rear_left_pub_->publish(cliff_msg);

		cliff_msg.header.frame_id = "cliff_front_right_link";
		cliff_msg.data = (data[4] << 8) | data[5];
		cliffDataHandler(cliff_msg.data,cliff_msg.triggered);
		cliff_front_right_pub_->publish(cliff_msg);

		cliff_msg.header.frame_id = "cliff_rear_right_link";
		cliff_msg.data = (data[6] << 8) | data[7];
		cliffDataHandler(cliff_msg.data,cliff_msg.triggered);
		cliff_rear_right_pub_->publish(cliff_msg);
	}
	void cliffDataHandler(float &data, int8_t &triggered) {
		triggered = aid_robot_msgs::msg::BoolSensor::TRIGGERED;
		if (data >= 1000 && data <= 2600) {
			triggered = aid_robot_msgs::msg::BoolSensor::NOT_TRIGGERED;
		} else if (data <= 500) {
			triggered = aid_robot_msgs::msg::BoolSensor::UNKNOWN;
		}
	}
	int volPercent(float voltage) {
		constexpr float kMaxV = 24.5f;
		constexpr float kMinV = 20.5f;
		constexpr float kRange = kMaxV - kMinV;

		// 1) 计算百分比（0~100）
		float p = (voltage - kMinV) * (100.0f / kRange);
		p = std::clamp(p, 0.0f, 100.0f);

		// 2) 轻量低通（EMA）来减少瞬时抖动
		constexpr float kAlpha = 0.1f; // EMA系数，越小越平滑
		static bool inited = false;
		static float p_filt = 0.0f;
		if (!inited) { p_filt = p; inited = true; }
		p_filt = kAlpha * p + (1.0f - kAlpha) * p_filt;

		// 3) 设置滞回机制：只有越过一个阈值才更新值
		static int y = -1; // 当前“粘性”整数值
		if (y < 0) y = static_cast<int>(std::lround(p_filt));

		constexpr float kHys = 0.7f; // 滞回值，设置滞回量（可以调整）
		if (p_filt >= (y + 0.5f + kHys)) {
			y += 1;
		} else if (p_filt <= (y - 0.5f - kHys)) {
			y -= 1;
		}

		return std::clamp(y, 0, 100); // 保证返回的值在 0~100 范围内
	}
	void can_callback(const can_msgs::msg::Frame::SharedPtr msg) {
		uint32_t std_id = msg->id;
		auto data = msg->data;

		// 解析电池数据 (ID: 0x100)
		if (std_id == 0x100 && msg->dlc >= 8 && is_pub_battery_state_) {
			auto battery_msg = sensor_msgs::msg::BatteryState();
			battery_msg.voltage =
				static_cast<float>((data[0] << 8) | data[1]) / 1000.0f;  // mV转V
			voltage_filter_->push(battery_msg.voltage);
			battery_msg.voltage = voltage_filter_->apply();
			float percentage = volPercent(battery_msg.voltage) / 100.0f;
			// 平滑处理
			battert_vector_.push_back(percentage);
			if(battert_vector_.size() > 5){
				battert_vector_.erase(battert_vector_.begin());
			}
			for(auto val : battert_vector_){
				percentage += val;
			}
			percentage /= static_cast<float>(battert_vector_.size());
			// 限制百分比在 0~1 之间
		  	battery_msg.percentage = std::min(std::max(percentage, 0.0f), 1.0f);
			battery_msg.current =
				static_cast<float>((data[2] << 8) | data[3]) / 1000.0f;  // mA转A
			current_battery_.store(battery_msg.voltage);
			// battery_msg.charge = static_cast<float>((data[4] << 8) | data[5]) / 1000.0f;
			
			battery_msg.charge = static_cast<float>((data[6] << 8) | data[7]) / 1000.0f;
			if(battery_msg.charge > 10.0){
				battery_msg.charge = 0;
			}

	      battery_msg.power_supply_status =
	          sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_NOT_CHARGING;
	      if (std::fabs(battery_msg.charge) > 1e-1f) {
	        battery_msg.power_supply_status =
	            sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING;
				if (battery_msg.percentage >= 0.99) {
					battery_msg.power_supply_status =
						sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_FULL;
				}	
	      } 

			battery_state_pub_->publish(battery_msg);
		}
		// 解析超声波数据 (ID: 0x101)
		else if (std_id == 0x101 && msg->dlc >= 7 && is_pub_ultrasonic_) {
			auto range_msg = sensor_msgs::msg::Range();
			range_msg.range =
				static_cast<float>((data[1] << 8) | data[2]) / 1000.0f;  // mm转m
			range_msg.min_range = 0.02f;  // 最小检测距离20mm
			range_msg.max_range = 4.0f;   // 最大检测距离4m
			range_msg.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
			range_msg.field_of_view = 0.5;
			range_msg.header.stamp = this->now();
			range_msg.header.frame_id = "ultrasonic_rear_left_link";
			if ((data[0] & 1) == 0) ultrasonic_rear_left_->publish(range_msg);
			range_msg.header.frame_id = "ultrasonic_front_link";
			range_msg.range = static_cast<float>((data[3] << 8) | data[4]) / 1000.0f;
			if ((data[0] & 2) == 0) ultrasonic_front_->publish(range_msg);
			range_msg.header.frame_id = "ultrasonic_rear_right_link";
			range_msg.range = static_cast<float>((data[5] << 8) | data[6]) / 1000.0f;
			if ((data[0] & 4) == 0) ultrasonic_rear_right_->publish(range_msg);


		}
		// 解析IMU数据 (ID: 0x102)
		else if (std_id == 0x102 && msg->dlc >= 6) {
			auto imu_msg = sensor_msgs::msg::Imu();
			imu_msg.header.stamp = this->now();
			imu_msg.header.frame_id = "imu_frame";
			// 加速度 (m/s²)
			imu_msg.linear_acceleration.x =
				static_cast<float>((int16_t)((data[0] << 8) | data[1])) / 32768.0f *
				2;
			imu_msg.linear_acceleration.y =
				static_cast<float>((int16_t)((data[2] << 8) | data[3])) / 32768.0f *
				2;
			imu_msg.linear_acceleration.z =
				static_cast<float>((int16_t)((data[4] << 8) | data[5])) / 32768.0f *
				2;

			imu_data_.linear_acceleration = imu_msg.linear_acceleration;
			imu_data_.header = imu_msg.header;
			imu_pub_->publish(imu_data_);
		} else if (std_id == 0x103 && msg->dlc >= 6) {
			// 角速度 (rad/s)
			static double yaw = 0;
			auto current_time = this->now();
			static double bias = 0;
			if (last_gyro_time_.seconds() > 0) {
				double dt = (current_time - last_gyro_time_).seconds();
				auto imu_msg = sensor_msgs::msg::Imu();
				imu_msg.header.stamp = this->now();
				imu_msg.header.frame_id = "imu_frame";
				float gyro_x = static_cast<float>((int16_t)((data[0] << 8) | data[1])) /
							32768.0f * 2000 / 180 * 3.14159;
				float gyro_y = static_cast<float>((int16_t)((data[2] << 8) | data[3])) /
							32768.0f * 2000 / 180 * 3.14159;
				float gyro_z = static_cast<float>((int16_t)((data[4] << 8) | data[5])) /
							32768.0f * 2000 / 180 * 3.14159;
				yaw += (gyro_z - bias) * dt;
				// std::cout << "gyro_z: " << gyro_z << std::endl;

				imu_msg.angular_velocity.x = gyro_x;
				imu_msg.angular_velocity.y = gyro_y;
				imu_msg.angular_velocity.z = gyro_z;
				imu_msg.orientation.x = 0;
				imu_msg.orientation.y = 0;
				// yaw = tf2::normalizeAngle(yaw);
				imu_msg.orientation.z = sin(yaw / 2);
				imu_msg.orientation.w = cos(yaw / 2);
				imu_data_.orientation = imu_msg.orientation;

				imu_data_.angular_velocity = imu_msg.angular_velocity;
				imu_data_.header = imu_msg.header;
				if (gyro_z > 0.01) bias = bias * 0.95 + 0.5 * gyro_z;
			}
			last_gyro_time_ = current_time;
			imu_pub_->publish(imu_data_);
		} else if (std_id == 0x104) {
			// Only a standard-id data frame of the agreed length may move the
			// safety state. A remote-request or truncated frame leaves the
			// unused payload bytes at zero, which would otherwise read as a
			// perfectly valid "released".
			const robot_bringup::FrameVerdict verdict =
				robot_bringup::accept_data_frame(
					msg->id, 0x104, msg->is_rtr, msg->is_error, msg->is_extended,
					msg->dlc, kEstopMinDlc);
			if (!verdict.accepted) {
				RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
					"Rejected CAN 0x104 frame (%s); emergency state unchanged",
					robot_bringup::to_string(verdict.reason));
				return;
			}
			auto button_status_msg = std_msgs::msg::Int32();
			button_status_msg.data = data[0];
			button_pub_->publish(button_status_msg);
			// Keep the raw MCU report on /e_stop so existing consumers
			// (controller_server, rosbridge_websocket) keep their semantics.
			auto e_stop_msg = std_msgs::msg::Int32();
			e_stop_msg.data = data[3];
			e_stop_pub_->publish(e_stop_msg);
			// ...and aggregate it into /chassis_stop, which the chassis reads.
			estop_agg_.set_mcu_report(static_cast<int32_t>(data[3]));
			publish_chassis_stop();
			RCLCPP_INFO(this->get_logger(), "receive s_stop data is: %d", e_stop_msg.data);
		} else if (std_id == 0x109) {
			const robot_bringup::FrameVerdict verdict =
				robot_bringup::accept_data_frame(
					msg->id, 0x109, msg->is_rtr, msg->is_error, msg->is_extended,
					msg->dlc, kWiredMinDlc);
			if (!verdict.accepted) {
				RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
					"Rejected CAN 0x109 frame (%s); wired-charging state unchanged",
					robot_bringup::to_string(verdict.reason));
				return;
			}
			if (!wired_interlock_enabled_) {
				return;
			}
			// Wired-charging interlock, recovered from the pre-v1.0.50 binary
			// (CANSensorNode::updateWiredCharging): big-endian int16 on
			// data[0..1] compared against a voltage threshold. The threshold
			// and the unit are unverified -- see the blocked items.
			const int32_t raw_voltage =
				static_cast<int32_t>(data[0]) * 256 + static_cast<int32_t>(data[1]);
			const bool charging = raw_voltage > wired_voltage_threshold_;
			auto wired_msg = std_msgs::msg::Int32();
			wired_msg.data = charging ? 1 : 0;
			wired_charging_pub_->publish(wired_msg);
			estop_agg_.set_wired_charging(charging);
			publish_chassis_stop();
		}else if (std_id == 0x202 && msg->dlc == 8 && is_pub_ultrasonic_) {
			auto range_msg = sensor_msgs::msg::Range();
			range_msg.range =
				static_cast<float>((data[2] << 16) | (data[1] << 8) | data[0]) /
				1000.0f;                  // mm转m
			range_msg.min_range = 0.15f;  // 最小检测距离20mm
			range_msg.max_range = 2.0f;   // 最大检测距离2m
			range_msg.field_of_view = 0.02;
			range_msg.radiation_type = sensor_msgs::msg::Range::INFRARED;
			range_msg.header.stamp = this->now();
			range_msg.header.frame_id = "laser_left_link";
			if (data[3] == 0) {
				rangeCloudPub(infrared_clout_left_pub_, range_msg);
				infrared_left_pub_->publish(range_msg);
			}

		} else if (std_id == 0x201 && msg->dlc == 8 && is_pub_ultrasonic_) {
			auto range_msg = sensor_msgs::msg::Range();
			range_msg.range =
				static_cast<float>((data[2] << 16) | (data[1] << 8) | data[0]) /
				1000.0f;                  // mm转m
			range_msg.min_range = 0.15f;  // 最小检测距离20mm
			range_msg.max_range = 2.0f;   // 最大检测距离2m
			range_msg.field_of_view = 0.02;
			range_msg.radiation_type = sensor_msgs::msg::Range::INFRARED;
			range_msg.header.stamp = this->now();
			range_msg.header.frame_id = "laser_right_link";
			if (data[3] == 0) {
				rangeCloudPub(infrared_clout_right_pub_, range_msg);
				infrared_right_pub_->publish(range_msg);
			}
		} else if (std_id == 0x400 && msg->dlc >= 2) {
			auto light_intensity_msg = std_msgs::msg::Int32();
			light_intensity_msg.data = (data[0] << 8) | data[1];
			light_intensity_pub_->publish(light_intensity_msg);
		} else if (std_id == 0x105 && msg->dlc >= 1) { //button volume
			int type = data[0];
			if(type != 0 &&type >=1 && type<=4){
				auto current = control_state_.load(std::memory_order_acquire);
				if(current != ControlState::kPoweroffStart && current != ControlState::kWaitPowerFinish){
					auto target_state = NumToState(type);
					if(target_state == current){
						return;
					}
					if(control_state_.compare_exchange_strong(current,target_state,std::memory_order_acq_rel,std::memory_order_acquire)){
						RCLCPP_INFO(LOGGER,"volume can store %d success",static_cast<int>(target_state));
						waker_.wake_all();
					}else{
						RCLCPP_INFO(LOGGER,"volume can store %d failed",static_cast<int>(target_state));
					}
				}
			}
		} else if (std_id == 0x107 && msg->dlc >= 8) {
			cliff_sensor_pub(data);
		} 
	}

	ControlState NumToState(int type){
		ControlState state = ControlState::kIdleStatus;
		switch (type){
			case 1:
				state = ControlState::kVolumeDownPress;
				break;
			case 2:
				state = ControlState::kVolumeDownRelease;
				break;
			case 3:
				state = ControlState::kVolumeUpPress;
				break;
			default:
				state = ControlState::kVolumeUpRelease;
				break;
		}
		return state;
	}

	void ManagerVoiceThread(void){
		CommandResult command_result;
		rclcpp::Duration duration(0,0);//and -s "input keyevent 24
		while (rclcpp::ok()){
			waker_.wait_for(200);
			auto control_state = control_state_.load();
			switch (control_state)
			{
				case ControlState::kIdleStatus:
					break;
				case ControlState::kPoweroffStart:
					duration = this->now() - start_time_;
					if (duration.seconds() <= poweroff_delaytime_) {
						RCLCPP_INFO(LOGGER,"start power off delay: %.5f",duration.seconds());
						break;
					}
					RCLCPP_INFO(LOGGER,"start power off command");
					SystemPowerOff();
					control_state_.store(ControlState::kWaitPowerFinish);
					RCLCPP_INFO(LOGGER,"exec power off command success go wait finish");
					start_time_ = this->now();
					break;
				case ControlState::kWaitPowerFinish:
					duration = this->now() - start_time_;
					if (duration.seconds() >= poweroff_timeout_) {
						control_state_.store(ControlState::kIdleStatus);
						RCLCPP_INFO(LOGGER,"exec power off command timeout go idle: %ld",poweroff_timeout_);
					}
					break;
				case ControlState::kVolumeUpPress:
					RCLCPP_INFO(LOGGER,"start volume up command");
					command_result = run_command("and",{"-s","cmd media_session volume --show --stream 3 --adj raise"});
					
					if(command_result.exit_code == 0 && command_result.success){
						RCLCPP_INFO(LOGGER,"exec volume up command success");
					}else{
						RCLCPP_INFO(LOGGER,"exec volume up command failed %s",command_result.output.c_str());
					}
					break;
				case ControlState::kVolumeUpRelease:
					RCLCPP_INFO(LOGGER,"volume up button release");
					control_state_.store(ControlState::kIdleStatus);
					waker_.wake_all();
					break;
				case ControlState::kVolumeDownPress:
					RCLCPP_INFO(LOGGER,"start volume down command");
					command_result = run_command("and",{"-s","cmd media_session volume --show --stream 3 --adj lower"});

					// command_result = run_command("and",{"-s","input keyevent 25"});
					if(command_result.exit_code == 0 && command_result.success){
						RCLCPP_INFO(LOGGER,"exec volume down command success");
					}else{
						RCLCPP_INFO(LOGGER,"exec volume down command failed %s",command_result.output.c_str());
					}
					break;
				case ControlState::kVolumeDownRelease:
					RCLCPP_INFO(LOGGER,"volume down button release");
					control_state_.store(ControlState::kIdleStatus);
					waker_.wake_all();
					break;
				default:
					break;
			}
			// JudgeRobotBatteryStatus();
		}
		
	}

	void batteryStateCallback(const sensor_msgs::msg::BatteryState::SharedPtr msg) {
		can_msgs::msg::Frame can_data;
		can_data.id = 0x401;  // 发送电池状态给mcu
		can_data.dlc = 8;
		std::fill(can_data.data.begin(), can_data.data.end(), 0);
		const uint8_t status = msg->power_supply_status;
		if (status == sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING ||
			status == sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_FULL) {
			can_data.data[0] = 1;
		}
		can_pub_->publish(can_data);
	}

	void RobotSoftWareCallback(const std_msgs::msg::Bool::SharedPtr msg){
		if(msg->data == true){
			auto current = control_state_.load(std::memory_order_acquire);
			if (current != ControlState::kPoweroffStart && current != ControlState::kWaitPowerFinish) {
				if(control_state_.compare_exchange_strong(current,ControlState::kPoweroffStart,std::memory_order_acq_rel,std::memory_order_acquire)){
					RCLCPP_INFO(LOGGER,"power off can store success");
					start_time_ = this->now();
					waker_.wake_all();
				}else{
					RCLCPP_INFO(LOGGER,"power off can store failed");
				}
			}
		}
	}
	void JudgeRobotBatteryStatus(void){
		if(fabsf(current_battery_.load()) > 1.0){
			if(current_battery_.load() < target_battery_){
				auto current = control_state_.load(std::memory_order_acquire);
				if (current != ControlState::kPoweroffStart && current != ControlState::kWaitPowerFinish) {
					if(control_state_.compare_exchange_strong(current,ControlState::kPoweroffStart,std::memory_order_acq_rel,std::memory_order_acquire)){
						RCLCPP_INFO(LOGGER,"power battery :%.4f is low target:%.4f",current_battery_.load(),target_battery_);
						start_time_ = this->now();
						waker_.wake_all();
					}else{
						RCLCPP_INFO(LOGGER,"power battery low store failed");
					}
				}
			}
		}
	}
	// 订阅和发布者声明
	rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_sub_;
	rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr
		battery_state_pub_;
	rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr ultrasonic_rear_left_;
	rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr ultrasonic_front_;
	rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr ultrasonic_rear_right_;
	rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr infrared_left_pub_;
	rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr infrared_right_pub_;

	rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
		infrared_clout_right_pub_;
	rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
		infrared_clout_left_pub_;
	rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
	rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr device_status_pub_;
	rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_pub_;
	rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr button_pub_;
	rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr e_stop_pub_;
	rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr chassis_stop_pub_;
	rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr wired_charging_pub_;
	robot_bringup::EstopAggregator estop_agg_;
	bool wired_interlock_enabled_{false};
	int32_t wired_voltage_threshold_{200};
	rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr light_intensity_pub_;
	rclcpp::Publisher<aid_robot_msgs::msg::BoolSensor>::SharedPtr cliff_front_right_pub_;
	rclcpp::Publisher<aid_robot_msgs::msg::BoolSensor>::SharedPtr cliff_front_left_pub_;
	rclcpp::Publisher<aid_robot_msgs::msg::BoolSensor>::SharedPtr cliff_rear_right_pub_;
	rclcpp::Publisher<aid_robot_msgs::msg::BoolSensor>::SharedPtr cliff_rear_left_pub_;
	
	sensor_msgs::msg::Imu imu_data_;
	rclcpp::Time last_gyro_time_;

  	std::thread voice_thread_info_;
	std::atomic<ControlState> control_state_;
	ThreadWaker waker_;
	int64_t poweroff_timeout_,poweroff_checktime_,poweroff_delaytime_;
	rclcpp::Time start_time_;
	rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr poweroff_status_sub_;
	rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_state_sub_;
	std::atomic<double> current_battery_;
	double target_battery_;
	std::vector<float> battert_vector_;
	std::unique_ptr<aidlux::Filter> voltage_filter_;
	bool is_pub_battery_state_;
	bool is_pub_ultrasonic_;
	std::string can_socket_interface_;
	std::ostringstream topicname_receive_,topicname_transmit_;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CANSensorNode>();
  node->InitSystem();
  rclcpp::spin(node);
  rclcpp::shutdown();
  node->ExitSystem();
  return 0;
}
