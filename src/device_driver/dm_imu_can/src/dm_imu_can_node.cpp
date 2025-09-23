#include <tf2/LinearMath/Quaternion.h>
#include <fstream>
#include <iostream>
#include <vector>
#include <Eigen/Dense>

#include <can_msgs/msg/frame.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/trigger.hpp>

#define ACCEL_CAN_MAX (58.8f)
#define ACCEL_CAN_MIN (-58.8f)
#define GYRO_CAN_MAX (34.88f)
#define GYRO_CAN_MIN (-34.88f)
#define PITCH_CAN_MAX (90.0f)
#define PITCH_CAN_MIN (-90.0f)
#define ROLL_CAN_MAX (180.0f)
#define ROLL_CAN_MIN (-180.0f)
#define YAW_CAN_MAX (180.0f)
#define YAW_CAN_MIN (-180.0f)
#define TEMP_MIN (0.0f)
#define TEMP_MAX (60.0f)
#define Quaternion_MIN (-1.0f)
#define Quaternion_MAX (1.0f)

class DMImuCanNode : public rclcpp::Node {
 public:
  DMImuCanNode() : Node("dm_imu_can_node") {
    this->declare_parameter<int>("can_id", 1);
    this->declare_parameter<int>("request_rate", 100);
    this->declare_parameter<bool>("use_quaternion", false);
    this->declare_parameter<std::string>("frame_id", "imu_link");
    this->declare_parameter<std::string>("can_socket_interface", "can0");
    this->declare_parameter<int>("mst_id", 1);
    this->declare_parameter<std::string>("imu_topic_name", "imu/data");
    this->declare_parameter<std::string>("covariance_file", "imu_covariance.csv");
    this->declare_parameter<int>("calibration_samples", 1000);

    can_socket_interface_ =
        this->get_parameter("can_socket_interface").as_string();
    std::cout << "can_socket_interface_: " << can_socket_interface_.c_str()
              << std::endl;
    topicname_receive_ << "CAN/" << can_socket_interface_ << "/" << "receive";
    topicname_transmit_ << "CAN/" << can_socket_interface_ << "/" << "transmit";

    can_id_ = this->get_parameter("can_id").as_int();
    frame_id_ = this->get_parameter("frame_id").as_string();
    use_quaternion_ = this->get_parameter("use_quaternion").as_bool();
    mst_id_ = this->get_parameter("mst_id").as_int();
    imu_topic_name_ = this->get_parameter("imu_topic_name").as_string();
    covariance_file_ = this->get_parameter("covariance_file").as_string();
    calibration_samples_ = this->get_parameter("calibration_samples").as_int();

    // Initialize covariance matrices
    accel_covariance_.setZero();
    gyro_covariance_.setZero();
    orientation_covariance_.setZero();

    // Load covariance data if available
    loadCovarianceData();

    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(imu_topic_name_, 10);
    can_sub_ = this->create_subscription<can_msgs::msg::Frame>(
        topicname_receive_.str(), 100,
        std::bind(&DMImuCanNode::canCallback, this, std::placeholders::_1));
    can_pub_ = this->create_publisher<can_msgs::msg::Frame>(
        topicname_transmit_.str(), 10);
    
    // Create service for calibration
    calibrate_service_ = this->create_service<std_srvs::srv::Trigger>(
        "calibrate_imu",
        std::bind(&DMImuCanNode::handleCalibration, this,
                 std::placeholders::_1, std::placeholders::_2));

    while (rclcpp::ok() && can_pub_->get_subscription_count() == 0) {
      rclcpp::sleep_for(std::chrono::milliseconds(100));  // 每隔 100ms 检查一次
    }
    // 定时发送请求
    int interval_ms = 1000 / this->get_parameter("request_rate").as_int();
    timer_ =
        this->create_wall_timer(std::chrono::milliseconds(interval_ms),
                                std::bind(&DMImuCanNode::requestAll, this));
  }

 private:
  void requestAll() {
    requestData(0x01);  // 加速度
    requestData(0x02);  // 角速度
    if (use_quaternion_) {
      requestData(0x04);  // 四元数
    } else {
      requestData(0x03);  // 欧拉角
    }
  }

  void requestData(uint8_t reg) {
    can_msgs::msg::Frame frame;
    frame.id = 0x6FF;
    frame.is_extended = false;
    frame.is_rtr = false;
    frame.dlc = 4;

    frame.data[0] = (uint8_t)(can_id_ & 0xFF);
    frame.data[1] = (uint8_t)((can_id_ >> 8) & 0xFF);
    frame.data[2] = reg;
    frame.data[3] = 0xCC;

    can_pub_->publish(frame);
  }

  void canCallback(const can_msgs::msg::Frame::SharedPtr msg) {
    can_msgs::msg::Frame get_msg = *msg;
    if (get_msg.id != mst_id_ || get_msg.is_extended == true) return;

    uint8_t reg = get_msg.data[0];
    std::vector<uint8_t> msg_data;
    msg_data.resize(get_msg.dlc);
    for (int i = 0; i < (int)get_msg.dlc; i++) {
      msg_data[i] = get_msg.data[i];
    }

    switch (reg) {
      case 1:
        parseAccel(msg_data);
        break;
      case 2:
        parseGyro(msg_data);
        break;
      case 3:
        parseEuler(msg_data);
        break;
      case 4:
        parseQuaternion(msg_data);
        break;
    }
  }

  void parseAccel(const std::vector<uint8_t> &pData) {
    uint16_t accel[3];
    accel[0] = pData[3] << 8 | pData[2];
    accel[1] = pData[5] << 8 | pData[4];
    accel[2] = pData[7] << 8 | pData[6];
    
    float ax = uint_to_float(accel[0], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    float ay = uint_to_float(accel[1], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    float az = uint_to_float(accel[2], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    
    last_imu_.linear_acceleration.x = ax;
    last_imu_.linear_acceleration.y = ay;
    last_imu_.linear_acceleration.z = az;

    // Collect data for calibration
    if (is_calibrating_) {
      Eigen::Vector3f accel_vec(ax, ay, az);
      accel_calibration_data_.push_back(accel_vec);
    }
  }

  void parseGyro(const std::vector<uint8_t> &pData) {
    uint16_t gyro[3];
    gyro[0] = pData[3] << 8 | pData[2];
    gyro[1] = pData[5] << 8 | pData[4];
    gyro[2] = pData[7] << 8 | pData[6];
    
    float gx = uint_to_float(gyro[0], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    float gy = uint_to_float(gyro[1], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    float gz = uint_to_float(gyro[2], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    
    last_imu_.angular_velocity.x = gx;
    last_imu_.angular_velocity.y = gy;
    last_imu_.angular_velocity.z = gz;

    // Collect data for calibration
    if (is_calibrating_) {
      Eigen::Vector3f gyro_vec(gx, gy, gz);
      gyro_calibration_data_.push_back(gyro_vec);
      if(accel_calibration_data_.size() > calibration_samples_ &&
              gyro_calibration_data_.size() > calibration_samples_) {
        is_calibrating_ = false;
        
        // Calculate covariance
        calculateCovariance();
        
        // Save covariance data
        saveCovarianceData();
      }
    }
  }

  void parseEuler(const std::vector<uint8_t> &d) {
    int16_t pitch = d[2] | (d[3] << 8);
    int16_t yaw = d[4] | (d[5] << 8);
    int16_t roll = d[6] | (d[7] << 8);

    double pitch_deg = uint_to_float(pitch, -90.0f, 90.0f, 16);
    double yaw_deg = uint_to_float(yaw, -180.0f, 180.0f, 16);
    double roll_deg = uint_to_float(roll, -180.0f, 180.0f, 16);

    tf2::Quaternion q;
    q.setRPY(roll_deg * M_PI / 180.0, pitch_deg * M_PI / 180.0,
             yaw_deg * M_PI / 180.0);
    last_imu_.orientation.x = q.x();
    last_imu_.orientation.y = q.y();
    last_imu_.orientation.z = q.z();
    last_imu_.orientation.w = q.w();

    publishImu();
  }

  void parseQuaternion(const std::vector<uint8_t> &pData) {
    int w = pData[1] << 6 | ((pData[2] & 0xF8) >> 2);
    int x =
        (pData[2] & 0x03) << 12 | (pData[3] << 4) | ((pData[4] & 0xF0) >> 4);
    int y = (pData[4] & 0x0F) << 10 | (pData[5] << 2) | (pData[6] & 0xC0) >> 6;
    int z = (pData[6] & 0x3F) << 8 | pData[7];

    last_imu_.orientation.w =
        uint_to_float(w, Quaternion_MIN, Quaternion_MAX, 14);
    last_imu_.orientation.x =
        uint_to_float(x, Quaternion_MIN, Quaternion_MAX, 14);
    last_imu_.orientation.y =
        uint_to_float(y, Quaternion_MIN, Quaternion_MAX, 14);
    last_imu_.orientation.z =
        uint_to_float(z, Quaternion_MIN, Quaternion_MAX, 14);

    publishImu();
  }

  void publishImu() {
    last_imu_.header.stamp = this->now();
    last_imu_.header.frame_id = frame_id_;
    
    // Apply covariance matrices
    for (int i = 0; i < 9; i++) {
      last_imu_.linear_acceleration_covariance[i] = accel_covariance_(i);
      last_imu_.angular_velocity_covariance[i] = gyro_covariance_(i);
      last_imu_.orientation_covariance[i] = orientation_covariance_(i);
    }
    last_imu_.orientation_covariance[8] = 100000000;
    
    imu_pub_->publish(last_imu_);
  }

  void handleCalibration(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    (void)request;  // Unused parameter
    
    RCLCPP_INFO(this->get_logger(), "Starting IMU calibration...");
    
    // Reset calibration data
    accel_calibration_data_.clear();
    gyro_calibration_data_.clear();
    is_calibrating_ = true;
    
    response->success = true;
    response->message = "IMU calibration completed successfully";
    RCLCPP_INFO(this->get_logger(), "IMU calibration completed");
  }

  void calculateCovariance() {
    // Calculate acceleration covariance
    if (accel_calibration_data_.size() > 1) {
      Eigen::MatrixXf accel_matrix(accel_calibration_data_.size(), 3);
      for (size_t i = 0; i < accel_calibration_data_.size(); i++) {
        accel_matrix.row(i) = accel_calibration_data_[i];
      }
      
      Eigen::Vector3f accel_mean = accel_matrix.colwise().mean();
      Eigen::MatrixXf centered = accel_matrix.rowwise() - accel_mean.transpose();
      accel_covariance_ = (centered.adjoint() * centered) / float(accel_calibration_data_.size() - 1);
    }
    
    // Calculate gyro covariance
    if (gyro_calibration_data_.size() > 1) {
      Eigen::MatrixXf gyro_matrix(gyro_calibration_data_.size(), 3);
      for (size_t i = 0; i < gyro_calibration_data_.size(); i++) {
        gyro_matrix.row(i) = gyro_calibration_data_[i];
      }
      
      Eigen::Vector3f gyro_mean = gyro_matrix.colwise().mean();
      Eigen::MatrixXf centered = gyro_matrix.rowwise() - gyro_mean.transpose();
      gyro_covariance_ = (centered.adjoint() * centered) / float(gyro_calibration_data_.size() - 1);
    }
    
    // Set orientation covariance (typically larger values as orientation is less precise)
    orientation_covariance_.setIdentity();
    orientation_covariance_ *= 0.01;  // Default orientation covariance
  }

  void saveCovarianceData() {
    std::ofstream file(covariance_file_);
    if (!file.is_open()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to open covariance file for writing: %s", 
                   covariance_file_.c_str());
      return;
    }
    
    // Save acceleration covariance
    for (int i = 0; i < 9; i++) {
      file << accel_covariance_(i);
      if (i < 8) file << ",";
    }
    file << "\n";
    
    // Save gyro covariance
    for (int i = 0; i < 9; i++) {
      file << gyro_covariance_(i);
      if (i < 8) file << ",";
    }
    file << "\n";
    
    // Save orientation covariance
    for (int i = 0; i < 9; i++) {
      file << orientation_covariance_(i);
      if (i < 8) file << ",";
    }
    file << "\n";
    
    file.close();
    RCLCPP_INFO(this->get_logger(), "Covariance data saved to: %s", covariance_file_.c_str());
  }

  void loadCovarianceData() {
    std::ifstream file(covariance_file_);
    if (!file.is_open()) {
      RCLCPP_WARN(this->get_logger(), "No covariance file found: %s. Using default values.", 
                  covariance_file_.c_str());
      setDefaultCovariance();
      return;
    }
    
    std::string line;
    int matrix_index = 0;
    
    while (std::getline(file, line)) {
      std::stringstream ss(line);
      std::string value;
      int i = 0;
      
      while (std::getline(ss, value, ',')) {
        float cov_value = std::stof(value);
        if (matrix_index == 0) {
          accel_covariance_(i) = cov_value;
        } else if (matrix_index == 1) {
          gyro_covariance_(i) = cov_value;
        } else if (matrix_index == 2) {
          orientation_covariance_(i) = cov_value;
        }
        i++;
      }
      
      matrix_index++;
      if (matrix_index >= 3) break;
    }
    
    file.close();
    RCLCPP_INFO(this->get_logger(), "Covariance data loaded from: %s", covariance_file_.c_str());
  }

  void setDefaultCovariance() {
    // Set default covariance values
    accel_covariance_.setIdentity();
    accel_covariance_ *= 0.01;  // Default acceleration covariance
    
    gyro_covariance_.setIdentity();
    gyro_covariance_ *= 0.01;   // Default gyro covariance
    
    orientation_covariance_.setIdentity();
    orientation_covariance_ *= 0.01;  // Default orientation covariance

  }

  float uint_to_float(int x_int, float x_min, float x_max, int bits) {
    /* converts unsigned int to float, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
  }

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_pub_;
  rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calibrate_service_;

  sensor_msgs::msg::Imu last_imu_;
  uint16_t can_id_;
  uint16_t mst_id_;
  bool use_quaternion_;
  std::string frame_id_;
  std::string can_socket_interface_;
  std::string imu_topic_name_;
  std::string covariance_file_;
  int calibration_samples_;
  std::stringstream topicname_receive_;
  std::stringstream topicname_transmit_;

  // Covariance matrices
  Eigen::Matrix<float, 3, 3> accel_covariance_;
  Eigen::Matrix<float, 3, 3> gyro_covariance_;
  Eigen::Matrix<float, 3, 3> orientation_covariance_;

  // Calibration data
  std::vector<Eigen::Vector3f> accel_calibration_data_;
  std::vector<Eigen::Vector3f> gyro_calibration_data_;
  bool is_calibrating_ = false;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DMImuCanNode>());
  rclcpp::shutdown();
  return 0;
}