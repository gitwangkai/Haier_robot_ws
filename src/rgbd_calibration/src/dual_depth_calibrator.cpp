#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/common/point_tests.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/icp.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

#include "rgbd_calibration/v_corner_locator.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <deque>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <system_error>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

namespace {
constexpr double kPi = 3.14159265358979323846;
using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;

Eigen::Vector2d xy(const Point& point)
{
  return {point.x, point.y};
}

bool isInsideVRegion(
  const Point& point,
  const Eigen::Vector2d& vertex,
  const std::array<rgbd_calibration::EdgeLine, 2>& lines,
  double radius,
  double edge_margin)
{
  if (!pcl::isFinite(point)) {
    return false;
  }
  const Eigen::Vector2d point_xy = xy(point);
  if ((point_xy - vertex).squaredNorm() > radius * radius) {
    return false;
  }
  for (const auto& line : lines) {
    const Eigen::Vector2d normal(-line.direction.y(), line.direction.x());
    if (std::abs(normal.dot(point_xy - line.point)) <= edge_margin) {
      return false;
    }
  }
  return true;
}

std::string normalizeFrame(std::string frame)
{
  while (!frame.empty() && frame.front() == '/') {
    frame.erase(frame.begin());
  }
  return frame;
}
}  // namespace

class DualDepthCalibrator : public rclcpp::Node {
public:
  DualDepthCalibrator()
  : Node("dual_depth_calibrator"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    cam1_points_topic_ = declare_parameter<std::string>("cam1_points", "/aurora_2/points2");
    cam2_points_topic_ = declare_parameter<std::string>("cam2_points", "/aurora_1/points2");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    cam1_frame_ = declare_parameter<std::string>("cam1_frame", "depth_camera_link_2");
    cam2_frame_ = declare_parameter<std::string>("cam2_frame", "depth_camera_link");
    z_min_ = declare_parameter<double>("z_min", 0.4);
    z_max_ = declare_parameter<double>("z_max", 0.8);
    voxel_leaf_ = declare_parameter<double>("voxel_leaf", 0.005);
    max_corr_dist_ = declare_parameter<double>("icp_max_corr", 0.01);
    icp_iter_ = declare_parameter<int>("icp_iter", 100);
    fitness_threshold_ = declare_parameter<double>("fitness_threshold", 0.02);

    yaw_params_.grid_cell = declare_parameter<double>("yaw_grid_cell", 0.02);
    yaw_params_.min_cell_points = declare_parameter<int>("yaw_min_cell_points", 2);
    yaw_params_.line_inlier_distance = declare_parameter<double>("yaw_line_inlier_dist", 0.02);
    yaw_params_.end_trim = declare_parameter<double>("yaw_end_trim", 0.02);
    yaw_params_.min_line_inliers = static_cast<std::size_t>(
      std::max<std::int64_t>(2, declare_parameter<int>("yaw_min_line_inliers", 15)));
    yaw_params_.min_line_length = declare_parameter<double>("yaw_min_line_length", 0.2);
    yaw_params_.max_lines = declare_parameter<int>("yaw_max_lines", 4);
    yaw_params_.ransac_iterations = declare_parameter<int>("yaw_ransac_iterations", 300);
    yaw_params_.min_total_inliers = static_cast<std::size_t>(
      std::max<std::int64_t>(2, declare_parameter<int>("yaw_min_total_inliers", 25)));
    yaw_params_.expected_corner_angle_deg = declare_parameter<double>("yaw_expected_corner_deg", 90.0);
    yaw_params_.corner_tolerance_deg = declare_parameter<double>("yaw_corner_tolerance_deg", 12.0);
    yaw_params_.v_pair_spread_deg = declare_parameter<double>("yaw_v_pair_spread_deg", 5.0);
    yaw_params_.max_v_line_residual = declare_parameter<double>("yaw_max_v_line_residual", 0.05);
    yaw_params_.max_correction_deg = declare_parameter<double>("yaw_max_correction_deg", 15.0);

    accumulation_frames_ = declare_parameter<int>("icp_accumulation_frames", 10);
    v_circle_crop_ = declare_parameter<bool>("icp_v_circle_crop", true);
    v_circle_radius_ = declare_parameter<double>("icp_v_circle_radius", 0.4);
    refine_iterations_ = declare_parameter<int>("icp_refine_iterations", 6);
    inner_epsilon_ = declare_parameter<double>("icp_inner_epsilon", 1e-8);
    coarse_max_corr_ = declare_parameter<double>("icp_coarse_max_corr", 0.15);

    convergence_translation_ = declare_parameter<double>("icp_convergence_translation", 0.002);
    convergence_rotation_deg_ = declare_parameter<double>("icp_convergence_rotation_deg", 0.2);
    save_yaml_path_ = declare_parameter<std::string>(
      "save_yaml", getDefaultConfigPath("down_rgbd2_extrinsic.yaml"));
    publish_static_tf_ = declare_parameter<bool>("publish_static_tf", false);
    auto_restart_tf_ = declare_parameter<bool>("auto_restart_tf", true);
    tf_restart_script_ = declare_parameter<std::string>(
      "tf_restart_script", getDefaultScriptPath("restart_tf_loader.sh"));

    const auto qos = rclcpp::SensorDataQoS();
    sub1_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      cam1_points_topic_, qos,
      std::bind(&DualDepthCalibrator::cam1Cb, this, std::placeholders::_1));
    sub2_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      cam2_points_topic_, qos,
      std::bind(&DualDepthCalibrator::cam2Cb, this, std::placeholders::_1));
    srv_ = create_service<std_srvs::srv::Trigger>(
      "calibrate_down_rgbd",
      std::bind(&DualDepthCalibrator::onCalibrate, this,
        std::placeholders::_1, std::placeholders::_2));

    if (publish_static_tf_) {
      static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
      if (!save_yaml_path_.empty() && loadYamlAndPublish(save_yaml_path_)) {
        RCLCPP_INFO(get_logger(), "Loaded calibration from %s", save_yaml_path_.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "No valid calibration file at %s", save_yaml_path_.c_str());
      }
    }
    RCLCPP_INFO(get_logger(), "dual_depth_calibrator started. Waiting for point clouds...");
  }

private:
  static std::string getDefaultConfigPath(const std::string& filename)
  {
    try {
      return (std::filesystem::path(
        ament_index_cpp::get_package_share_directory("rgbd_calibration")) /
        "config" / filename).string();
    } catch (const std::exception&) {
      return (std::filesystem::path("config") / filename).string();
    }
  }

  static std::string getDefaultScriptPath(const std::string& filename)
  {
    try {
      const auto prefix = std::filesystem::path(
        ament_index_cpp::get_package_prefix("rgbd_calibration"));
      const auto installed = prefix / "lib" / "rgbd_calibration" / filename;
      std::error_code error;
      if (std::filesystem::exists(installed, error) && !error) {
        return installed.string();
      }
    } catch (const std::exception&) {
      // Fall through to the workspace-relative location below.
    }
    // Workspace-relative fallback. The previous code hard-coded the factory tree
    // (/home/aidlux/Haier_robot_ws/install/...), which stops existing once the
    // legacy workspace is isolated. Site values are in config/site_paths.yaml.
    if (const char *ws = std::getenv("HAIER_WS"); ws != nullptr && *ws != '\0') {
      return (std::filesystem::path(ws) / "install" / "lib" / "rgbd_calibration" /
        filename).string();
    }
    return (std::filesystem::path("lib") / "rgbd_calibration" / filename).string();
  }

  void cam1Cb(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    cam1_frames_.push_back(*msg);
    trimFrameQueue(cam1_frames_);
  }

  void cam2Cb(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    cam2_frames_.push_back(*msg);
    trimFrameQueue(cam2_frames_);
  }

  void trimFrameQueue(std::deque<sensor_msgs::msg::PointCloud2>& queue) const
  {
    const std::size_t limit = static_cast<std::size_t>(std::max(2, accumulation_frames_ * 3));
    while (queue.size() > limit) {
      queue.pop_front();
    }
  }

  bool loadYamlAndPublish(const std::string& path)
  {
    if (!static_broadcaster_) {
      return false;
    }
    try {
      const YAML::Node node = YAML::LoadFile(path);
      if (!node["translation"] || !node["rotation_xyzw"]) {
        return false;
      }
      const auto translation = node["translation"].as<std::vector<double>>();
      const auto rotation = node["rotation_xyzw"].as<std::vector<double>>();
      if (translation.size() != 3 || rotation.size() != 4) {
        return false;
      }

      geometry_msgs::msg::TransformStamped transform;
      transform.header.stamp = now();
      transform.header.frame_id = node["base_frame"].as<std::string>(base_frame_);
      transform.child_frame_id = node["child_frame_calibrated"].as<std::string>("rgbd_camera_link");
      transform.transform.translation.x = translation[0];
      transform.transform.translation.y = translation[1];
      transform.transform.translation.z = translation[2];
      transform.transform.rotation.x = rotation[0];
      transform.transform.rotation.y = rotation[1];
      transform.transform.rotation.z = rotation[2];
      transform.transform.rotation.w = rotation[3];
      static_broadcaster_->sendTransform(transform);
      return true;
    } catch (const std::exception& error) {
      RCLCPP_ERROR(get_logger(), "Failed to load calibration yaml: %s", error.what());
      return false;
    }
  }

  bool getTF(
    const std::string& target,
    const std::string& source,
    geometry_msgs::msg::TransformStamped& output)
  {
    try {
      output = tf_buffer_.lookupTransform(target, source, tf2::TimePointZero);
      return true;
    } catch (const tf2::TransformException& error) {
      RCLCPP_WARN(get_logger(), "TF lookup failed %s->%s: %s",
        target.c_str(), source.c_str(), error.what());
      return false;
    }
  }

  Cloud::Ptr cropByZ(const sensor_msgs::msg::PointCloud2& input_in_base) const
  {
    Cloud::Ptr cloud(new Cloud());
    pcl::fromROSMsg(input_in_base, *cloud);

    pcl::PassThrough<Point> pass;
    pass.setInputCloud(cloud);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(z_min_, z_max_);
    Cloud::Ptr cropped(new Cloud());
    pass.filter(*cropped);

    pcl::VoxelGrid<Point> voxel;
    voxel.setInputCloud(cropped);
    voxel.setLeafSize(voxel_leaf_, voxel_leaf_, voxel_leaf_);
    Cloud::Ptr downsampled(new Cloud());
    voxel.filter(*downsampled);
    return downsampled;
  }

  static std::array<rgbd_calibration::EdgeLine, 2> transformLines(
    const std::array<rgbd_calibration::EdgeLine, 2>& input,
    const Eigen::Isometry3d& transform)
  {
    auto output = input;
    for (auto& line : output) {
      const Eigen::Vector3d point = transform * Eigen::Vector3d(line.point.x(), line.point.y(), 0.0);
      const Eigen::Vector3d start = transform * Eigen::Vector3d(line.start.x(), line.start.y(), 0.0);
      const Eigen::Vector3d end = transform * Eigen::Vector3d(line.end.x(), line.end.y(), 0.0);
      line.point = point.head<2>();
      line.start = start.head<2>();
      line.end = end.head<2>();
      const Eigen::Vector2d direction = line.end - line.start;
      if (direction.squaredNorm() > 1e-12) {
        line.direction = direction.normalized();
        if (line.direction.x() < 0.0) {
          line.direction = -line.direction;
        }
      }
      line.angle_rad = std::atan2(line.direction.y(), line.direction.x());
    }
    return output;
  }

  static Eigen::Vector3d rpyFromRotation(const Eigen::Matrix3d& rotation)
  {
    const double pitch = std::atan2(-rotation(2, 0),
      std::hypot(rotation(0, 0), rotation(1, 0)));
    double roll = 0.0;
    double yaw = 0.0;
    if (std::hypot(rotation(0, 0), rotation(1, 0)) > 1e-9) {
      roll = std::atan2(rotation(2, 1), rotation(2, 2));
      yaw = std::atan2(rotation(1, 0), rotation(0, 0));
    } else {
      roll = std::atan2(-rotation(1, 2), rotation(1, 1));
    }
    return {roll, pitch, yaw};
  }

  bool processActive(const std::string& process_name) const
  {
    std::error_code error;
    std::filesystem::directory_iterator current("/proc", error);
    const std::filesystem::directory_iterator end;
    while (!error && current != end) {
      const auto entry = *current;
      current.increment(error);
      if (error || !entry.is_directory(error)) {
        continue;
      }
      const std::string pid = entry.path().filename().string();
      if (pid.empty() || !std::all_of(pid.begin(), pid.end(), [](unsigned char ch) {
            return std::isdigit(ch) != 0;
          }))
      {
        continue;
      }
      std::ifstream command_line(entry.path() / "cmdline", std::ios::binary);
      std::string command((std::istreambuf_iterator<char>(command_line)),
        std::istreambuf_iterator<char>());
      if (command.find(process_name) != std::string::npos) {
        return true;
      }
    }
    return false;
  }

  std::string reloadTfLoader()
  {
    std::error_code file_error;
    if (tf_restart_script_.empty() ||
        !std::filesystem::exists(tf_restart_script_, file_error) || file_error)
    {
      RCLCPP_ERROR(get_logger(), "TF restart script not found: %s", tf_restart_script_.c_str());
      return "tf_reload=failed: script not found";
    }
    const pid_t child = fork();
    if (child < 0) {
      return "tf_reload=failed: fork failed";
    }
    if (child == 0) {
      execl(tf_restart_script_.c_str(), tf_restart_script_.c_str(), static_cast<char*>(nullptr));
      _exit(127);
    }
    int status = 0;
    if (waitpid(child, &status, 0) < 0) {
      return "tf_reload=failed: waitpid failed";
    }
    if (!WIFEXITED(status)) {
      return "tf_reload=failed (script terminated by signal)";
    }
    if (WEXITSTATUS(status) != 0) {
      return "tf_reload=failed (exit=" + std::to_string(WEXITSTATUS(status)) + ")";
    }
    for (int retry = 0; retry < 30; ++retry) {
      if (processActive("robot_state_publisher")) {
        RCLCPP_INFO(get_logger(), "robot_state_publisher reloaded, %s is now active",
          tf_restart_script_.c_str());
        return "tf_reload=ok";
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return "tf_reload=failed: robot_state_publisher not active";
  }

  bool saveYaml(
    const std::string& path,
    const Eigen::Isometry3d& transform,
    double fitness,
    const std::string& calibrated_child_frame) const
  {
    std::ofstream output(path, std::ios::trunc);
    if (!output) {
      return false;
    }
    output << std::setprecision(12);
    const Eigen::Quaterniond quaternion(transform.rotation());
    const Eigen::Vector3d rpy = rpyFromRotation(transform.rotation());
    output << "base_frame: " << base_frame_ << "\n";
    output << "child_frame: " << cam2_frame_ << "\n";
    output << "child_frame_calibrated: " << calibrated_child_frame << "\n";
    output << "translation: [" << transform.translation().x() << ", "
           << transform.translation().y() << ", " << transform.translation().z() << "]\n";
    output << "rotation_xyzw: [" << quaternion.x() << ", " << quaternion.y() << ", "
           << quaternion.z() << ", " << quaternion.w() << "]\n";
    output << "rpy: [" << rpy.x() << ", " << rpy.y() << ", " << rpy.z() << "]\n";
    output << "icp_fitness: " << fitness << "\n";
    output.flush();
    return output.good();
  }

  void onCalibrate(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    const auto started = std::chrono::steady_clock::now();
    const std::size_t requested_frames = static_cast<std::size_t>(std::max(1, accumulation_frames_));
    std::vector<sensor_msgs::msg::PointCloud2> cam1_samples;
    std::vector<sensor_msgs::msg::PointCloud2> cam2_samples;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (cam1_frames_.size() < requested_frames || cam2_frames_.size() < requested_frames) {
        response->success = false;
        response->message = "Point clouds not received yet: waiting for accumulation frames";
        return;
      }
      cam1_samples.assign(cam1_frames_.end() - static_cast<std::ptrdiff_t>(requested_frames),
        cam1_frames_.end());
      cam2_samples.assign(cam2_frames_.end() - static_cast<std::ptrdiff_t>(requested_frames),
        cam2_frames_.end());
    }

    for (const auto& message : cam1_samples) {
      if (normalizeFrame(message.header.frame_id) != normalizeFrame(cam1_frame_)) {
        response->success = false;
        response->message = "Point cloud frame mismatch";
        return;
      }
    }
    for (const auto& message : cam2_samples) {
      if (normalizeFrame(message.header.frame_id) != normalizeFrame(cam2_frame_)) {
        response->success = false;
        response->message = "Point cloud frame mismatch";
        return;
      }
    }

    geometry_msgs::msg::TransformStamped T_base_cam1_msg;
    geometry_msgs::msg::TransformStamped T_base_cam2_msg;
    if (!getTF(base_frame_, cam1_frame_, T_base_cam1_msg) ||
        !getTF(base_frame_, cam2_frame_, T_base_cam2_msg))
    {
      response->success = false;
      response->message = "TF not available";
      return;
    }
    const Eigen::Isometry3d T_base_cam1 = tf2::transformToEigen(T_base_cam1_msg);
    const Eigen::Isometry3d T_base_cam2 = tf2::transformToEigen(T_base_cam2_msg);

    Cloud::Ptr cloud1(new Cloud());
    Cloud::Ptr cloud2(new Cloud());
    std::vector<Eigen::Vector2d> source_xy;
    std::vector<Eigen::Vector2d> target_xy;
    std::size_t source_raw_points = 0;
    std::size_t target_raw_points = 0;
    for (std::size_t index = 0; index < requested_frames; ++index) {
      Cloud local_cam1;
      Cloud local_cam2;
      pcl::fromROSMsg(cam1_samples[index], local_cam1);
      pcl::fromROSMsg(cam2_samples[index], local_cam2);
      target_xy.reserve(target_xy.size() + local_cam1.size());
      source_xy.reserve(source_xy.size() + local_cam2.size());
      for (const auto& point : local_cam1.points) {
        if (pcl::isFinite(point)) {
          target_xy.push_back(xy(point));
        }
      }
      for (const auto& point : local_cam2.points) {
        if (pcl::isFinite(point)) {
          source_xy.push_back(xy(point));
        }
      }

      sensor_msgs::msg::PointCloud2 cam1_in_base;
      sensor_msgs::msg::PointCloud2 cam2_in_base;
      try {
        tf2::doTransform(cam1_samples[index], cam1_in_base, T_base_cam1_msg);
        tf2::doTransform(cam2_samples[index], cam2_in_base, T_base_cam2_msg);
      } catch (const std::exception& error) {
        response->success = false;
        response->message = std::string("Transform point cloud failed: ") + error.what();
        return;
      }

      const auto target_frame = cropByZ(cam1_in_base);
      const auto source_frame = cropByZ(cam2_in_base);
      target_raw_points += static_cast<std::size_t>(cam1_samples[index].width) *
        cam1_samples[index].height;
      source_raw_points += static_cast<std::size_t>(cam2_samples[index].width) *
        cam2_samples[index].height;
      *cloud1 += *target_frame;
      *cloud2 += *source_frame;
    }
    RCLCPP_INFO(get_logger(),
      "accumulate %zu frames: %zu -> %zu / %zu -> %zu points, %.0f ms (leaf=%.3f m)",
      requested_frames, target_raw_points, cloud1->size(), source_raw_points, cloud2->size(),
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count(),
      voxel_leaf_);
    if (cloud1->empty() || cloud2->empty()) {
      response->success = false;
      response->message = "Cropped/downsampled clouds are empty. Adjust z_min/z_max or ensure scene overlap.";
      return;
    }

    std::vector<Eigen::Vector2d> source_base_xy;
    std::vector<Eigen::Vector2d> target_base_xy;
    source_base_xy.reserve(cloud2->size());
    target_base_xy.reserve(cloud1->size());
    for (const auto& point : cloud2->points) {
      if (pcl::isFinite(point)) {
        source_base_xy.push_back(xy(point));
      }
    }
    for (const auto& point : cloud1->points) {
      if (pcl::isFinite(point)) {
        target_base_xy.push_back(xy(point));
      }
    }

    Eigen::Matrix4f initial_guess = Eigen::Matrix4f::Identity();
    Eigen::Vector2d source_vertex = Eigen::Vector2d::Zero();
    Eigen::Vector2d target_vertex = Eigen::Vector2d::Zero();
    std::array<rgbd_calibration::EdgeLine, 2> source_lines{};
    std::array<rgbd_calibration::EdgeLine, 2> target_lines{};
    bool have_v_corner = false;
    if (v_circle_crop_ && yaw_params_.expected_corner_angle_deg > 0.0) {
      const unsigned int seed = static_cast<unsigned int>(
        std::chrono::steady_clock::now().time_since_epoch().count());
      const auto corner = rgbd_calibration::locateVCorner(source_xy, target_xy, yaw_params_, seed);
      if (corner.valid) {
        source_lines = transformLines(corner.source_lines, T_base_cam2);
        target_lines = transformLines(corner.target_lines, T_base_cam1);
        if (rgbd_calibration::intersectLines(source_lines[0], source_lines[1], source_vertex) &&
            rgbd_calibration::intersectLines(target_lines[0], target_lines[1], target_vertex))
        {
          const double delta0 = rgbd_calibration::wrapLineAngle(
            target_lines[0].angle_rad - source_lines[0].angle_rad);
          const double delta1 = rgbd_calibration::wrapLineAngle(
            target_lines[1].angle_rad - source_lines[1].angle_rad);
          const double yaw_correction = rgbd_calibration::wrapLineAngle(
            delta0 + 0.5 * rgbd_calibration::wrapLineAngle(delta1 - delta0));
          const double pair_spread = std::abs(
            rgbd_calibration::wrapLineAngle(delta0 - delta1)) * 180.0 / kPi;
          if (pair_spread <= yaw_params_.v_pair_spread_deg &&
              std::abs(yaw_correction) <= yaw_params_.max_correction_deg * kPi / 180.0)
          {
            const Eigen::Matrix2d rotation = Eigen::Rotation2Dd(yaw_correction).toRotationMatrix();
            initial_guess.block<2, 2>(0, 0) = rotation.cast<float>();
            initial_guess(0, 3) = static_cast<float>(target_vertex.x() -
              (rotation * source_vertex).x());
            initial_guess(1, 3) = static_cast<float>(target_vertex.y() -
              (rotation * source_vertex).y());
            have_v_corner = true;
          } else {
            RCLCPP_WARN(get_logger(),
              "V corner yaw correction exceeds configured limits (spread=%.3f deg, yaw=%.3f deg)",
              pair_spread, yaw_correction * 180.0 / kPi);
          }
        } else {
          RCLCPP_WARN(get_logger(), "V corner lines are parallel, vertex undefined");
        }
      } else {
        RCLCPP_WARN(get_logger(), "Cannot locate V vertices for circular ICP crop: source=%zu target=%zu",
          source_xy.size(), target_xy.size());
        if (!corner.diagnostic.empty()) {
          RCLCPP_DEBUG(get_logger(), "%s", corner.diagnostic.c_str());
        }
      }
    } else if (yaw_params_.expected_corner_angle_deg <= 0.0) {
      RCLCPP_INFO(get_logger(), "V corner detection is disabled (expected_corner_angle <= 0)");
    }

    Cloud::Ptr icp_source(new Cloud(*cloud2));
    Cloud::Ptr icp_target(new Cloud(*cloud1));
    if (v_circle_crop_ && have_v_corner) {
      const auto source_circle = rgbd_calibration::cropAroundVertex(
        source_base_xy, source_vertex, v_circle_radius_);
      const auto target_circle = rgbd_calibration::cropAroundVertex(
        target_base_xy, target_vertex, v_circle_radius_);
      const auto source_without_edges = rgbd_calibration::excludeVLines(
        source_circle, source_lines, yaw_params_.line_inlier_distance);
      const auto target_without_edges = rgbd_calibration::excludeVLines(
        target_circle, target_lines, yaw_params_.line_inlier_distance);
      if (source_without_edges.empty()) {
        RCLCPP_ERROR(get_logger(), "Source cloud empty during ICP refinement");
        response->success = false;
        response->message = "Source cloud empty during ICP refinement";
        return;
      }
      if (target_without_edges.empty()) {
        RCLCPP_ERROR(get_logger(), "V-circle cropped target cloud is empty");
        response->success = false;
        response->message = "V-circle cropped target cloud is empty";
        return;
      }

      Cloud::Ptr cropped_source(new Cloud());
      Cloud::Ptr cropped_target(new Cloud());
      for (const auto& point : cloud2->points) {
        if (isInsideVRegion(point, source_vertex, source_lines, v_circle_radius_,
                            yaw_params_.line_inlier_distance))
        {
          cropped_source->push_back(point);
        }
      }
      for (const auto& point : cloud1->points) {
        if (isInsideVRegion(point, target_vertex, target_lines, v_circle_radius_,
                            yaw_params_.line_inlier_distance))
        {
          cropped_target->push_back(point);
        }
      }
      if (cropped_target->empty()) {
        RCLCPP_ERROR(get_logger(), "V-circle cropped target cloud is empty");
        response->success = false;
        response->message = "V-circle cropped target cloud is empty";
        return;
      }
      if (cropped_source->empty()) {
        RCLCPP_ERROR(get_logger(), "Source cloud empty during ICP refinement");
        response->success = false;
        response->message = "Source cloud empty during ICP refinement";
        return;
      }
      icp_source = cropped_source;
      icp_target = cropped_target;
      RCLCPP_INFO(get_logger(), "ICP circle crop around V vertices, radius=%.3f m, target=%zu; V edge points excluded",
        v_circle_radius_, icp_target->size());
    }

    if (icp_source->empty()) {
      RCLCPP_ERROR(get_logger(), "Source cloud empty during ICP refinement");
      response->success = false;
      response->message = "Source cloud empty during ICP refinement";
      return;
    }

    pcl::IterativeClosestPoint<Point, Point> icp;
    icp.setInputSource(icp_source);
    icp.setInputTarget(icp_target);
    icp.setMaximumIterations(std::max(1, icp_iter_));
    icp.setTransformationEpsilon(inner_epsilon_);
    icp.setEuclideanFitnessEpsilon(inner_epsilon_);

    Eigen::Matrix4f total_transform = initial_guess;
    double fitness = std::numeric_limits<double>::infinity();
    int completed_refinements = 0;
    const auto icp_started = std::chrono::steady_clock::now();
    const int refine_count = std::max(1, refine_iterations_);
    for (int refinement = 0; refinement < refine_count; ++refinement) {
      const double fraction = static_cast<double>(refinement + 1) / refine_count;
      const double correspondence = coarse_max_corr_ +
        fraction * (max_corr_dist_ - coarse_max_corr_);
      icp.setMaxCorrespondenceDistance(std::max(0.001, correspondence));
      Cloud aligned;
      icp.align(aligned, total_transform);
      if (!icp.hasConverged()) {
        response->success = false;
        response->message = "ICP did not converge.";
        return;
      }

      const Eigen::Matrix4f next_transform = icp.getFinalTransformation();
      const Eigen::Matrix4f delta = next_transform * total_transform.inverse();
      total_transform = next_transform;
      fitness = icp.getFitnessScore();
      completed_refinements = refinement + 1;
      const double translation_step = delta.block<3, 1>(0, 3).norm();
      const Eigen::AngleAxisf rotation_step(delta.block<3, 3>(0, 0));
      const double rotation_step_deg = rotation_step.angle() * 180.0 / kPi;
      RCLCPP_INFO(get_logger(),
        "ICP refine %d/%d: corr=%.4f m, step=%.4f m / %.3f deg, fitness=%.6f, source=%zu, %.0f ms",
        refinement + 1, refine_count, correspondence, translation_step, rotation_step_deg,
        fitness, icp_source->size(),
        std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - icp_started).count());
      if (translation_step <= convergence_translation_ &&
          rotation_step_deg <= convergence_rotation_deg_)
      {
        break;
      }
    }
    if (!std::isfinite(fitness)) {
      response->success = false;
      response->message = "ICP did not converge.";
      return;
    }
    RCLCPP_INFO(get_logger(),
      "ICP converged using %zu frames / %d refine iterations. fitness=%.6f, icp=%.0f ms",
      requested_frames, completed_refinements, fitness,
      std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - icp_started).count());
    if (fitness > fitness_threshold_) {
      RCLCPP_WARN(get_logger(), "Fitness %.6f worse than threshold %.6f — result may be unreliable.",
        fitness, fitness_threshold_);
    }

    const Eigen::Isometry3d T_icp_base(total_transform.cast<double>());
    const Eigen::Isometry3d T_base_cam2_corrected = T_icp_base * T_base_cam2;
    geometry_msgs::msg::TransformStamped T_rgbd_cam2;
    if (!getTF("rgbd_camera_link", cam2_frame_, T_rgbd_cam2)) {
      response->success = false;
      response->message = "TF base->rgbd_link1 not available";
      return;
    }
    const Eigen::Isometry3d T_rgbd_cam2_eigen = tf2::transformToEigen(T_rgbd_cam2);
    const Eigen::Isometry3d T_base_rgbd_camera =
      T_base_cam2_corrected * T_rgbd_cam2_eigen.inverse();
    const Eigen::Vector3d translation = T_base_rgbd_camera.translation();
    const Eigen::Vector3d rpy = rpyFromRotation(T_base_rgbd_camera.rotation());

    std::ostringstream urdf_joint;
    urdf_joint << "<joint name=\"depth_down_camera_chassis_joint\" type=\"fixed\">\n";
    urdf_joint << "  <parent link=\"" << base_frame_ << "\"/>\n";
    urdf_joint << "  <child link=\"rgbd_camera_link\"/>\n";
    urdf_joint << "  <origin xyz=\"" << translation.x() << " " << translation.y() << " "
      << translation.z() << "\" rpy=\"" << rpy.x() << " " << rpy.y() << " " << rpy.z()
      << "\"/>\n</joint>\n<link name=\"rgbd_camera_link\"/>\n";
    RCLCPP_INFO(get_logger(), "Generated URDF joint: \n%s", urdf_joint.str().c_str());

    geometry_msgs::msg::TransformStamped output_tf;
    output_tf.header.stamp = now();
    output_tf.header.frame_id = base_frame_;
    output_tf.child_frame_id = "rgbd_camera_link";
    output_tf.transform = tf2::eigenToTransform(T_base_rgbd_camera).transform;

    const bool saved = !save_yaml_path_.empty() &&
      saveYaml(save_yaml_path_, T_base_rgbd_camera, fitness, output_tf.child_frame_id);
    if (!saved) {
      response->success = false;
      response->message = "Calibration result could not be saved; tf_reload=skipped (not saved)";
      return;
    }
    if (publish_static_tf_) {
      static_broadcaster_->sendTransform(output_tf);
      RCLCPP_INFO(get_logger(), "Published corrected TF: %s -> %s",
        base_frame_.c_str(), output_tf.child_frame_id.c_str());
    }

    std::string reload_status;
    if (!auto_restart_tf_) {
      reload_status = "tf_reload=skipped (auto_restart_tf=false)";
    } else {
      reload_status = reloadTfLoader();
    }

    response->success = true;
    std::ostringstream message;
    message << "Done. fitness=" << fitness << ", corrected child='" << output_tf.child_frame_id
      << "', iters=" << completed_refinements << ", icp_ms="
      << std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - icp_started).count() << ", " << reload_status;
    response->message = message.str();
  }

  std::string cam1_points_topic_;
  std::string cam2_points_topic_;
  std::string base_frame_;
  std::string cam1_frame_;
  std::string cam2_frame_;
  std::string save_yaml_path_;
  std::string tf_restart_script_;
  double z_min_{0.4};
  double z_max_{0.8};
  double voxel_leaf_{0.005};
  double max_corr_dist_{0.01};
  double fitness_threshold_{0.02};
  double coarse_max_corr_{0.15};
  double inner_epsilon_{1e-8};
  double convergence_translation_{0.002};
  double convergence_rotation_deg_{0.2};
  double v_circle_radius_{0.4};
  int icp_iter_{100};
  int accumulation_frames_{10};
  int refine_iterations_{6};
  bool v_circle_crop_{true};
  bool publish_static_tf_{false};
  bool auto_restart_tf_{true};
  rgbd_calibration::VCornerParams yaw_params_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub1_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub2_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
  std::mutex mutex_;
  std::deque<sensor_msgs::msg::PointCloud2> cam1_frames_;
  std::deque<sensor_msgs::msg::PointCloud2> cam2_frames_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DualDepthCalibrator>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
