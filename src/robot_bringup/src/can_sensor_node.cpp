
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
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"

class CANSensorNode : public rclcpp::Node {
 public:
  CANSensorNode() : Node("can_sensor_node") {
    // CAN数据订阅
    auto keep_last_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    button_pub_ = this->create_publisher<std_msgs::msg::Int32>("button", keep_last_qos);
    light_intensity_pub_ = this->create_publisher<std_msgs::msg::Int32>(
        "light_intensity", 10);
    e_stop_pub_ = this->create_publisher<std_msgs::msg::Int32>(
        "e_stop", keep_last_qos);

    cliff_detection_pub_ = this->create_publisher<std_msgs::msg::Int32>(
        "cliff_detection", 10);

    can_pub_ =
        this->create_publisher<can_msgs::msg::Frame>("/CAN/can1/transmit", 10);
    // 创建各种传感器数据发布者
    battery_state_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>(
        "battery_state", 10);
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

    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu_data", 10);
    device_status_pub_ =
        this->create_publisher<std_msgs::msg::Int32>("device_status", 10);
    can_sub_ = this->create_subscription<can_msgs::msg::Frame>(
        "/CAN/can1/receive", 10,
        std::bind(&CANSensorNode::can_callback, this, std::placeholders::_1));
    // power_on();
    // ptz_power_switch();
    
  }

 private:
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
  void can_callback(const can_msgs::msg::Frame::SharedPtr msg) {
    uint32_t std_id = msg->id;
    auto data = msg->data;

    // 解析电池数据 (ID: 0x100)
    if (std_id == 0x100 && data.size() >= 8) {
      auto battery_msg = sensor_msgs::msg::BatteryState();
      battery_msg.voltage =
          static_cast<float>((data[0] << 8) | data[1]) / 1000.0f;  // mV转V
      constexpr float kMaxVoltage = 24.0f;
      constexpr float kMinVoltage = 19.5f;
      const float voltage_range = kMaxVoltage - kMinVoltage;
      float percentage = 0.0f;
      percentage = (battery_msg.voltage - kMinVoltage) / voltage_range;  // 电压映射到0~1
      percentage = std::min(std::max(percentage, 0.0f), 1.0f);           // 限制百分比区间

      battery_msg.percentage = percentage;
      battery_msg.current =
          static_cast<float>((data[2] << 8) | data[3]) / 1000.0f;  // mA转A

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
      }

      battery_state_pub_->publish(battery_msg);
    }
    // 解析超声波数据 (ID: 0x101)
    else if (std_id == 0x101 && data.size() >= 4) {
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
      auto cliff_detection_msg = std_msgs::msg::Int32();
      cliff_detection_msg.data = data[7];
      cliff_detection_pub_->publish(cliff_detection_msg);
    }
    // 解析IMU数据 (ID: 0x102)
    else if (std_id == 0x102) {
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
    } else if (std_id == 0x103) {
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
    } else if (std_id == 0x104 && data.size() >= 2) {
      auto button_status_msg = std_msgs::msg::Int32();
      button_status_msg.data = data[0];
      button_pub_->publish(button_status_msg);
      auto e_stop_msg = std_msgs::msg::Int32();
      e_stop_msg.data = data[3];
      e_stop_pub_->publish(e_stop_msg);
    }
    else if (std_id == 0x202 && data.size() == 8) {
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

    } else if (std_id == 0x201 && data.size() == 8) {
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
    } else if (std_id == 0x400) {
      auto light_intensity_msg = std_msgs::msg::Int32();
      light_intensity_msg.data = (data[0] << 8) | data[1];
      light_intensity_pub_->publish(light_intensity_msg);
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
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr light_intensity_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr cliff_detection_pub_;
  sensor_msgs::msg::Imu imu_data_;
  rclcpp::Time last_gyro_time_;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CANSensorNode>());
  rclcpp::shutdown();
  return 0;
}
