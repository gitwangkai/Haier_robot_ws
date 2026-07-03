#include <cmath>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sys/stat.h>
#include <rclcpp/rclcpp.hpp>
#include <aid_robot_msgs/msg/aid_task_status.hpp>
#include <aid_robot_msgs/srv/end_calibration.hpp>
#include <aid_robot_msgs/srv/start_calibration.hpp>
#include <io.h>
#include <scan_match.h>
#include <solver.h>

class OnlineCalibrationNode : public rclcpp::Node
{
public:
  OnlineCalibrationNode()
  : Node("online_odom_laser_calib")
  {
    laser_topic_ = declare_parameter<std::string>("laser_topic", "/scan");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/joint_states");
    left_wheel_joint_name_ = declare_parameter<std::string>("left_wheel_joint_name", "wheel_left_joint");
    right_wheel_joint_name_ = declare_parameter<std::string>("right_wheel_joint_name", "wheel_right_joint");
    min_scan_count_ = declare_parameter<int>("min_scan_count", 100);
    min_odom_count_ = declare_parameter<int>("min_odom_count", 100);
    max_scan_count_ = declare_parameter<int>("max_scan_count", 1000);
    max_odom_count_ = declare_parameter<int>("max_odom_count", 5000);
    motion_velocity_threshold_ = declare_parameter<double>("motion_velocity_threshold", 0.01);
    outliers_iterations_ = declare_parameter<int>("outliers_iterations", 4);
    start_service_name_ = declare_parameter<std::string>("start_service_name", "start_calibration");
    end_service_name_ = declare_parameter<std::string>("end_service_name", "end_calibration");
    status_topic_ = declare_parameter<std::string>("status_topic", "odom_laser_calibration_status");
    output_file_ = declare_parameter<std::string>("output_file", "");
    if (output_file_.empty()) {
      output_file_ = getDefaultConfigPath("odom_laser_calibration.yaml");
    }

    status_pub_ = create_publisher<aid_robot_msgs::msg::AidTaskStatus>(status_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
    publishStatus(TASK_IDLE);

    start_service_ = create_service<aid_robot_msgs::srv::StartCalibration>(
      start_service_name_,
      std::bind(&OnlineCalibrationNode::startCalibrationCallback, this,
                std::placeholders::_1, std::placeholders::_2));
    end_service_ = create_service<aid_robot_msgs::srv::EndCalibration>(
      end_service_name_,
      std::bind(&OnlineCalibrationNode::endCalibrationCallback, this,
                std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(get_logger(),
                "Odom laser calibration services ready. start_service=%s end_service=%s laser_topic=%s odom_topic=%s",
                start_service_name_.c_str(), end_service_name_.c_str(),
                laser_topic_.c_str(), odom_topic_.c_str());
  }

private:
  static constexpr int TASK_IDLE = 0;
  static constexpr int TASK_WORKING = 1;
  static constexpr int TASK_SUCCESS = 2;
  static constexpr int TASK_FAILED = 3;
  static constexpr int TASK_POINT = 0;

  static std::string getDefaultConfigPath(const std::string& filename)
  {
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

  void publishStatus(int status)
  {
    aid_robot_msgs::msg::AidTaskStatus msg;
    msg.status = status;
    msg.task_type = TASK_POINT;
    status_pub_->publish(msg);
  }

  void startSubscriptions()
  {
    if (!laser_sub_) {
      laser_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        laser_topic_, rclcpp::SensorDataQoS(),
        std::bind(&OnlineCalibrationNode::laserCallback, this, std::placeholders::_1));
    }
    if (!odom_sub_) {
      odom_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        odom_topic_, 100,
        std::bind(&OnlineCalibrationNode::odomCallback, this, std::placeholders::_1));
    }
  }

  void stopSubscriptions()
  {
    laser_sub_.reset();
    odom_sub_.reset();
  }

  void laserCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    messageIO::laserScanData data;
    data.ranges = msg->ranges;
    data.scan_time = msg->scan_time;
    data.time_increment = msg->time_increment;
    data.timestamp = rclcpp::Time(msg->header.stamp);
    data.angle_increment = msg->angle_increment;
    data.max_angle = msg->angle_max;
    data.min_angle = msg->angle_min;
    data.max_range = msg->range_max;
    data.min_range = msg->range_min;

    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!calibration_active_ || !collecting_data_) {
      return;
    }

    laser_data_.push_back(data);
    if (static_cast<int>(laser_data_.size()) > max_scan_count_) {
      laser_data_.erase(laser_data_.begin(), laser_data_.begin() + (laser_data_.size() - max_scan_count_));
    }
  }

  void odomCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    bool has_left = false;
    bool has_right = false;
    double left_angular_velocity = 0.0;
    double right_angular_velocity = 0.0;

    for (size_t i = 0; i < msg->name.size() && i < msg->velocity.size(); i++) {
      if (msg->name[i] == left_wheel_joint_name_) {
        left_angular_velocity = msg->velocity[i];
        has_left = true;
      } else if (msg->name[i] == right_wheel_joint_name_) {
        right_angular_velocity = msg->velocity[i];
        has_right = true;
      }
    }

    std::lock_guard<std::mutex> lock(data_mutex_);
    if (has_left) {
      last_left_angular_velocity_ = left_angular_velocity;
      last_left_stamp_ = rclcpp::Time(msg->header.stamp);
      has_last_left_ = true;
      left_updated_since_emit_ = true;
    }
    if (has_right) {
      last_right_angular_velocity_ = right_angular_velocity;
      last_right_stamp_ = rclcpp::Time(msg->header.stamp);
      has_last_right_ = true;
      right_updated_since_emit_ = true;
    }

    if (!has_last_left_ || !has_last_right_ ||
        !left_updated_since_emit_ || !right_updated_since_emit_) {
      return;
    }

    messageIO::odometerData data;
    data.timestamp = last_left_stamp_ > last_right_stamp_ ? last_left_stamp_ : last_right_stamp_;
    data.v_l = last_left_angular_velocity_;
    data.v_r = last_right_angular_velocity_;
    left_updated_since_emit_ = false;
    right_updated_since_emit_ = false;

    if (!calibration_active_) {
      return;
    }

    if (!collecting_data_) {
      if (std::abs(data.v_l) < motion_velocity_threshold_ &&
          std::abs(data.v_r) < motion_velocity_threshold_) {
        return;
      }
      collecting_data_ = true;
      laser_data_.clear();
      odom_data_.clear();
      RCLCPP_INFO(get_logger(), "Robot motion detected; collecting calibration data.");
    }

    odom_data_.push_back(data);
    if (static_cast<int>(odom_data_.size()) > max_odom_count_) {
      odom_data_.erase(odom_data_.begin(), odom_data_.begin() + (odom_data_.size() - max_odom_count_));
    }
  }

  void startCalibrationCallback(
    const std::shared_ptr<aid_robot_msgs::srv::StartCalibration::Request>,
    std::shared_ptr<aid_robot_msgs::srv::StartCalibration::Response> response)
  {
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      laser_data_.clear();
      odom_data_.clear();
      has_last_left_ = false;
      has_last_right_ = false;
      left_updated_since_emit_ = false;
      right_updated_since_emit_ = false;
      calibration_active_ = true;
      collecting_data_ = false;
    }
    startSubscriptions();
    publishStatus(TASK_WORKING);

    response->success = true;
    response->message = "Calibration started; waiting for robot motion.";
    RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
  }

  void endCalibrationCallback(
    const std::shared_ptr<aid_robot_msgs::srv::EndCalibration::Request>,
    std::shared_ptr<aid_robot_msgs::srv::EndCalibration::Response> response)
  {
    stopSubscriptions();

    std::vector<messageIO::laserScanData> laser_data;
    std::vector<messageIO::odometerData> odom_data;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      if (!calibration_active_) {
        publishStatus(TASK_FAILED);
        response->success = false;
        response->message = "Calibration has not been started.";
        return;
      }
      if (!collecting_data_) {
        calibration_active_ = false;
        publishStatus(TASK_FAILED);
        response->success = false;
        response->message = "Robot motion has not been detected; no calibration data collected.";
        return;
      }
      laser_data = laser_data_;
      odom_data = odom_data_;
      calibration_active_ = false;
      collecting_data_ = false;
    }

    if (static_cast<int>(laser_data.size()) < min_scan_count_ ||
        static_cast<int>(odom_data.size()) < min_odom_count_) {
      publishStatus(TASK_FAILED);
      response->success = false;
      response->message = "Insufficient calibration data.";
      RCLCPP_WARN(get_logger(), "Insufficient calibration data: scans=%zu/%d odom=%zu/%d",
                  laser_data.size(), min_scan_count_, odom_data.size(), min_odom_count_);
      return;
    }

    cSolver::calib_result result;
    size_t sample_count = 0;
    std::string error_message;
    if (!runCalibration(laser_data, odom_data, result, sample_count, error_message)) {
      publishStatus(TASK_FAILED);
      response->success = false;
      response->message = error_message;
      return;
    }

    if (!saveCalibrationResult(result, sample_count)) {
      publishStatus(TASK_FAILED);
      response->success = false;
      response->message = "Calibration succeeded but failed to save result file.";
      return;
    }

    publishStatus(TASK_SUCCESS);
    response->success = true;
    response->message = "Calibration finished.";
    response->wheel_radius_left = result.radius_l;
    response->wheel_radius_right = result.radius_r;
    response->wheel_separation = result.axle;
    response->laser_x = result.l[0];
    response->laser_y = result.l[1];
    response->laser_yaw = result.l[2];
    response->sample_count = sample_count;
    response->output_file = output_file_;
    RCLCPP_INFO(get_logger(), "Calibration result saved to %s", output_file_.c_str());
  }

  bool runCalibration(const std::vector<messageIO::laserScanData> &laser_data,
                      const std::vector<messageIO::odometerData> &odom_data,
                      cSolver::calib_result &result,
                      size_t &sample_count,
                      std::string &error_message)
  {
    RCLCPP_INFO(get_logger(), "Running calibration with scans=%zu odom=%zu",
                laser_data.size(), odom_data.size());

    std::vector<cScanMatch::csm_odom> scan_odom;
    std::vector<LDP> ldp;
    std::vector<cScanMatch::csm_results> match_results;
    std::vector<cSynchronizer::sync_data> sync_results;

    cScanMatch scan_match;
    cSynchronizer synchronizer;
    cSolver solver;

    scan_match.scanToLDP(laser_data, ldp);
    scan_match.match(laser_data, ldp, scan_odom, match_results);

    for (LDP data : ldp) {
      ld_free(data);
    }

    if (match_results.empty()) {
      error_message = "No scan match results generated.";
      RCLCPP_WARN(get_logger(), "%s", error_message.c_str());
      return false;
    }

    synchronizer.synchronizeLaserOdom(odom_data, match_results, sync_results);
    if (sync_results.empty()) {
      error_message = "No synchronized laser/odom data generated.";
      RCLCPP_WARN(get_logger(), "%s", error_message.c_str());
      return false;
    }

    if (!solver.calib(sync_results, outliers_iterations_, &result)) {
      error_message = "Calibration failed.";
      RCLCPP_WARN(get_logger(), "%s", error_message.c_str());
      return false;
    }

    sample_count = sync_results.size();
    return true;
  }

  bool ensureDirectory(const std::string &directory)
  {
    if (directory.empty()) {
      return true;
    }

    std::string current;
    if (directory[0] == '/') {
      current = "/";
    }

    size_t start = directory[0] == '/' ? 1 : 0;
    while (start < directory.size()) {
      size_t end = directory.find('/', start);
      std::string part = directory.substr(start, end - start);
      if (!part.empty()) {
        if (!current.empty() && current.back() != '/') {
          current += "/";
        }
        current += part;
        if (mkdir(current.c_str(), 0755) != 0 && errno != EEXIST) {
          RCLCPP_ERROR(get_logger(), "Failed to create directory %s: %s", current.c_str(), strerror(errno));
          return false;
        }
      }
      if (end == std::string::npos) {
        break;
      }
      start = end + 1;
    }
    return true;
  }

  bool ensureParentDirectory(const std::string &file_path)
  {
    size_t pos = file_path.find_last_of('/');
    if (pos == std::string::npos) {
      return true;
    }
    return ensureDirectory(file_path.substr(0, pos));
  }

  bool saveCalibrationResult(const cSolver::calib_result &result, size_t sample_count)
  {
    if (!ensureParentDirectory(output_file_)) {
      return false;
    }

    std::ofstream fout(output_file_);
    if (!fout.is_open()) {
      RCLCPP_ERROR(get_logger(), "Failed to open calibration output file: %s", output_file_.c_str());
      return false;
    }

    fout << std::setprecision(16);
    fout << "odom:\n";
    fout << "  wheel_radius_left: " << result.radius_l << "\n";
    fout << "  wheel_radius_right: " << result.radius_r << "\n";
    fout << "  wheel_separation: " << result.axle << "\n";
    fout << "laser_to_odom:\n";
    fout << "  x: " << result.l[0] << "\n";
    fout << "  y: " << result.l[1] << "\n";
    fout << "  yaw: " << result.l[2] << "\n";
    fout << "metadata:\n";
    fout << "  stamp_sec: " << now().seconds() << "\n";
    fout << "  sample_count: " << sample_count << "\n";
    fout << "  laser_topic: " << laser_topic_ << "\n";
    fout << "  odom_topic: " << odom_topic_ << "\n";
    fout << "  wheel_velocity_unit: rad/s\n";
    fout << "  left_wheel_joint_name: " << left_wheel_joint_name_ << "\n";
    fout << "  right_wheel_joint_name: " << right_wheel_joint_name_ << "\n";
    return true;
  }

  std::string laser_topic_;
  std::string odom_topic_;
  std::string left_wheel_joint_name_;
  std::string right_wheel_joint_name_;
  std::string start_service_name_;
  std::string end_service_name_;
  std::string status_topic_;
  std::string output_file_;
  int min_scan_count_;
  int min_odom_count_;
  int max_scan_count_;
  int max_odom_count_;
  double motion_velocity_threshold_;
  int outliers_iterations_;

  std::mutex data_mutex_;
  std::vector<messageIO::laserScanData> laser_data_;
  std::vector<messageIO::odometerData> odom_data_;
  bool calibration_active_ = false;
  bool collecting_data_ = false;
  bool has_last_left_ = false;
  bool has_last_right_ = false;
  bool left_updated_since_emit_ = false;
  bool right_updated_since_emit_ = false;
  double last_left_angular_velocity_ = 0.0;
  double last_right_angular_velocity_ = 0.0;
  rclcpp::Time last_left_stamp_;
  rclcpp::Time last_right_stamp_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr odom_sub_;
  rclcpp::Publisher<aid_robot_msgs::msg::AidTaskStatus>::SharedPtr status_pub_;
  rclcpp::Service<aid_robot_msgs::srv::StartCalibration>::SharedPtr start_service_;
  rclcpp::Service<aid_robot_msgs::srv::EndCalibration>::SharedPtr end_service_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OnlineCalibrationNode>());
  rclcpp::shutdown();
  return 0;
}
