#include "robot_bringup/dock_precheck_policy.hpp"
#include "robot_bringup/dock_relocalization_core.hpp"
#include "robot_bringup/map_utils.hpp"
#include "robot_bringup/undock_result_policy.hpp"
#include "aid_robot_msgs/msg/localization_confidence.hpp"
#include "aid_robot_msgs/srv/get_dock_pose.hpp"
#include "aid_robot_msgs/srv/set_dock_pose.hpp"
#include "aid_robot_msgs/srv/set_string.hpp"
#include "opennav_docking_msgs/action/dock_robot.hpp"
#include "opennav_docking_msgs/action/undock_robot.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <mutex>
#include <cmath>
#include <vector>

namespace robot_bringup {

class DockServiceServer : public rclcpp::Node {
 public:
  using Dock = opennav_docking_msgs::action::DockRobot;
  using UndockRobot = opennav_docking_msgs::action::UndockRobot;
  using GoalHandleDock = rclcpp_action::ClientGoalHandle<Dock>;

  explicit DockServiceServer(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : Node("dock_service_server", options) {
    // Initialize TF buffer and listener
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    
    // Declare parameters
    this->declare_parameter<double>("tf_timeout", 1.0);
    this->declare_parameter<double>("service_timeout", 5.0);
    this->declare_parameter<double>("action_timeout", 30.0);
    this->declare_parameter<double>("charging_threshold", 0.01);
    this->declare_parameter<double>("charging_undock_debounce_sec", 10.0);
    this->declare_parameter<int>("charging_undock_confirm_count", 10);
    this->declare_parameter<double>("full_charge_hold_percentage", 0.90);
    this->declare_parameter<double>("rear_charging_contact_offset", 0.235);
    this->declare_parameter<std::string>("detected_dock_pose_topic", "detected_dock_pose");

    // Dock-based conservative auto-relocalization parameters (all hot-updatable)
    this->declare_parameter<bool>("enable_dock_auto_relocalize", true);
    this->declare_parameter<bool>("reloc_enable_in_localization", true);
    this->declare_parameter<bool>("reloc_enable_during_docking", true);
    this->declare_parameter<bool>("reloc_enable_after_docked", true);
    this->declare_parameter<bool>("reloc_verify_with_scan_map", true);
    this->declare_parameter<double>("reloc_lost_score_threshold", 0.15);
    this->declare_parameter<double>("reloc_min_candidate_score", 0.14);
    this->declare_parameter<double>("reloc_ondock_min_candidate_score", 0.07);
    this->declare_parameter<double>("reloc_min_score_gain", 0.08);
    this->declare_parameter<std::string>(
        "last_docked_pose_file", "/home/aidlux/.ros/s01_last_docked_pose.json");
    this->declare_parameter<double>("reloc_idle_xy_threshold", 0.25);
    this->declare_parameter<double>("reloc_idle_yaw_threshold_deg", 8.0);
    this->declare_parameter<double>("reloc_docking_xy_threshold", 0.08);
    this->declare_parameter<double>("reloc_docking_yaw_threshold_deg", 3.5);
    this->declare_parameter<double>("reloc_docked_xy_threshold", 0.06);
    this->declare_parameter<double>("reloc_docked_yaw_threshold_deg", 3.0);
    this->declare_parameter<double>("reloc_valid_dist_min", 0.25);
    this->declare_parameter<double>("reloc_valid_dist_max", 2.00);
    this->declare_parameter<double>("reloc_max_view_angle_deg", 40.0);
    this->declare_parameter<int>("reloc_stationary_frames", 6);
    this->declare_parameter<int>("reloc_scan_eval_frames", 3);
    this->declare_parameter<double>("reloc_cooldown_sec", 15.0);
    this->declare_parameter<std::string>("reloc_scan_topic", "/scan");
    this->declare_parameter<std::string>("reloc_map_topic", "/map");
    this->declare_parameter<std::string>("reloc_odom_topic", "/odom");
    this->declare_parameter<std::string>("reloc_initialpose_topic", "/initialpose");

    // Pre-dock localization gate (Strategy B) parameters
    this->declare_parameter<double>("precheck_quality_threshold", 0.32);
    this->declare_parameter<double>("precheck_lidar_max_dist", 2.40);
    this->declare_parameter<double>("precheck_reloc_timeout_sec", 90.0);
    this->declare_parameter<std::string>(
        "precheck_quality_topic", "/global_relocalization/quality");
    this->declare_parameter<std::string>(
        "precheck_rotate_trigger_topic", "/global_relocalization/rotate_trigger");
    this->declare_parameter<std::string>(
        "precheck_rotate_status_topic", "/global_relocalization/rotate_status");
    this->declare_parameter<std::string>("dock_feedback_topic", "dock_feedback");
    this->declare_parameter<double>("dock_watchdog_timeout_sec", 375.0);
    this->declare_parameter<double>("last_docked_pose_max_age_sec", 604800.0);

    charging_threshold_ = this->get_parameter("charging_threshold").as_double();
    charging_undock_debounce_sec_ = std::max(
        0.0, this->get_parameter("charging_undock_debounce_sec").as_double());
    charging_undock_confirm_count_ = std::max(
        1, static_cast<int>(this->get_parameter("charging_undock_confirm_count").as_int()));
    full_charge_hold_percentage_ = std::clamp(
        this->get_parameter("full_charge_hold_percentage").as_double(), 0.50, 1.0);
    rear_charging_contact_offset_ = this->get_parameter("rear_charging_contact_offset").as_double();
    std::string detected_dock_pose_topic = this->get_parameter("detected_dock_pose_topic").as_string();
    last_docked_pose_file_ = this->get_parameter("last_docked_pose_file").as_string();
    dock_watchdog_timeout_sec_ = std::max(
        10.0, this->get_parameter("dock_watchdog_timeout_sec").as_double());
    last_docked_pose_max_age_sec_ = std::max(
        0.0, this->get_parameter("last_docked_pose_max_age_sec").as_double());
    precheck_cfg_.quality_threshold =
        this->get_parameter("precheck_quality_threshold").as_double();
    precheck_cfg_.lidar_dock_max_dist =
        this->get_parameter("precheck_lidar_max_dist").as_double();
    precheck_cfg_.reloc_timeout_sec =
        this->get_parameter("precheck_reloc_timeout_sec").as_double();
    const std::string precheck_quality_topic =
        this->get_parameter("precheck_quality_topic").as_string();
    const std::string precheck_rotate_trigger_topic =
        this->get_parameter("precheck_rotate_trigger_topic").as_string();
    const std::string precheck_rotate_status_topic =
        this->get_parameter("precheck_rotate_status_topic").as_string();
    const std::string dock_feedback_topic =
        this->get_parameter("dock_feedback_topic").as_string();
    loadLastDockedPoseFromDisk();
    loadRelocParams();

    // Register dynamic parameter callback so all relocalization params support ros2 param set
    dyn_params_cb_handle_ = this->add_on_set_parameters_callback(
        std::bind(&DockServiceServer::onParametersChanged, this, std::placeholders::_1));
    
    // Create service servers
    dock_service_ = create_service<aid_robot_msgs::srv::SetString>(
        "cmd_dock", std::bind(&DockServiceServer::handleCmdDockService, this,
                              std::placeholders::_1, std::placeholders::_2));
    loc_confidence_sub_ = this->create_subscription<aid_robot_msgs::msg::LocalizationConfidence>(
      "localization_confidence", rclcpp::QoS(10),
      [this](const aid_robot_msgs::msg::LocalizationConfidence::SharedPtr msg) {
        localization_trusted_ = msg->trusted;
      });
    battery_state_sub_ = this->create_subscription<sensor_msgs::msg::BatteryState>(
      "battery_state", 1,
      [this](const sensor_msgs::msg::BatteryState::SharedPtr state) {
        is_charging_ = state->charge > charging_threshold_;
        
        if (is_charging_) {
          is_docked_ = true;
        }
        const rclcpp::Time now_t = this->now();
        if (is_charging_) {
          non_charging_streak_ = 0;
          has_non_charging_since_ = false;
        }
        // Update current_status_ based on battery state
        if (is_charging_ && current_status_ != "goto_dock_pose") {
          // If charging detected and not actively docking, update status to charging
          if (current_status_ == "undock" || current_status_ == "charging") {
            current_status_ = "charging";
          }
        } else if (!is_charging_ && current_status_ == "charging") {
          const double pct = (state->percentage > 1.0f)
              ? (static_cast<double>(state->percentage) / 100.0)
              : static_cast<double>(state->percentage);
          const bool chassis_still = isChassisStationaryLocked(0.0);
          if (is_docked_ && chassis_still && pct >= full_charge_hold_percentage_) {
            // Physically docked, stationary, and full: keep 'charging' so downstream
            // nodes (aging_control, global_relocalization) do not treat full-charge
            // cutoff as undocked.
            non_charging_streak_ = 0;
            has_non_charging_since_ = false;
            RCLCPP_INFO_THROTTLE(
                this->get_logger(), *this->get_clock(), 60000,
                "Full-charge hold on dock (pct=%.1f%% >= %.1f%%, is_docked=true, stationary); "
                "keeping dock_state='charging'",
                pct * 100.0, full_charge_hold_percentage_ * 100.0);
          } else {
            // Debounce charging -> undock to avoid transient BMS float/contact flicker
            if (!has_non_charging_since_) {
              non_charging_since_ = now_t;
              has_non_charging_since_ = true;
              non_charging_streak_ = 1;
            } else {
              ++non_charging_streak_;
            }
            const double non_charging_elapsed = (now_t - non_charging_since_).seconds();
            if (non_charging_elapsed >= charging_undock_debounce_sec_ &&
                non_charging_streak_ >= charging_undock_confirm_count_) {
              RCLCPP_INFO(
                  this->get_logger(),
                  "Battery non-charging persisted for %.1fs (%d frames, charge=%.3f <= %.3f, pct=%.1f%%, still=%s); "
                  "switching dock status charging -> undock",
                  non_charging_elapsed, non_charging_streak_,
                  state->charge, charging_threshold_, pct * 100.0,
                  chassis_still ? "true" : "false");
              current_status_ = "undock";
              if (!chassis_still) {
                is_docked_ = false;
              }
              non_charging_streak_ = 0;
              has_non_charging_since_ = false;
            }
          }
        } else if (!is_charging_) {
          if (is_docked_ && !isChassisStationaryLocked(0.0)) {
            is_docked_ = false;
          }
          non_charging_streak_ = 0;
          has_non_charging_since_ = false;
        }
      });  
    set_dock_pose_service_ = create_service<aid_robot_msgs::srv::SetString>(
        "detect_set_dock_pose",
        std::bind(&DockServiceServer::handleSetDockPoseService, this,
                  std::placeholders::_1, std::placeholders::_2));
    set_robot_action_client_ =
        this->create_client<aid_robot_msgs::srv::SetString>("set_action_srv");

    detected_dock_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        detected_dock_pose_topic, 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(detected_pose_mutex_);
          latest_detected_dock_pose_ = *msg;
          last_detected_time_ = this->now();
          has_detected_dock_pose_ = true;
          if (detected_poses_history_.size() >= 25) {
            detected_poses_history_.pop_front();
          }
          detected_poses_history_.push_back(*msg);

          if (isChassisStationaryLocked(0.0)) {
            if (stationary_dock_samples_.size() >= 12) {
              stationary_dock_samples_.pop_front();
            }
            stationary_dock_samples_.push_back(*msg);
          } else if (!stationary_dock_samples_.empty()) {
            stationary_dock_samples_.clear();
          }
        });

    // Zero-copy lightweight listeners for conservative dock-based auto-relocalization
    const std::string reloc_scan_topic = this->get_parameter("reloc_scan_topic").as_string();
    const std::string reloc_map_topic = this->get_parameter("reloc_map_topic").as_string();
    const std::string reloc_odom_topic = this->get_parameter("reloc_odom_topic").as_string();
    const std::string reloc_initialpose_topic = this->get_parameter("reloc_initialpose_topic").as_string();

    robot_status_sub_ = this->create_subscription<std_msgs::msg::String>(
        "robot_status", 10,
        [this](const std_msgs::msg::String::SharedPtr msg) {
          has_robot_status_.store(true);
          // Format from robot_status_manager: "<slam_status>+<control_model>"
          // Strictly allow auto-relocalization ONLY in localization mode (block mapping/fault/idle).
          const bool is_loc = (msg->data.rfind("localization+", 0) == 0);
          is_localization_mode_.store(is_loc);
        });

    docking_phase_sub_ = this->create_subscription<std_msgs::msg::String>(
        "docking_phase_event", 10,
        [this](const std_msgs::msg::String::SharedPtr msg) {
          if (msg->data == "pre_dock_settled" || msg->data == "initial_perception_locked") {
            pending_docking_phase_reloc_.store(true);
            RCLCPP_DEBUG(this->get_logger(), "[DockReloc] Received docking phase event: %s",
                         msg->data.c_str());
          }
        });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        reloc_odom_topic, rclcpp::SensorDataQoS(),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          const double vx = msg->twist.twist.linear.x;
          const double vy = msg->twist.twist.linear.y;
          const double wz = msg->twist.twist.angular.z;
          const bool still = (std::hypot(vx, vy) < 0.02 && std::fabs(wz) < 0.02);
          const rclcpp::Time now_t = this->now();
          std::lock_guard<std::mutex> lock(motion_mutex_);
          has_odom_ = true;
          last_odom_time_ = now_t;
          if (still) {
            if (!chassis_stationary_) {
              chassis_stationary_ = true;
              stationary_since_ = now_t;
            }
          } else {
            chassis_stationary_ = false;
            stationary_since_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
          }
        });

    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        reloc_map_topic, rclcpp::QoS(1).transient_local().reliable(),
        [this](const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(map_mutex_);
          const bool meta_changed =
              (!latest_map_ ||
               latest_map_->info.width != msg->info.width ||
               latest_map_->info.height != msg->info.height ||
               std::fabs(latest_map_->info.origin.position.x - msg->info.origin.position.x) > 1e-3 ||
               std::fabs(latest_map_->info.origin.position.y - msg->info.origin.position.y) > 1e-3);
          latest_map_ = msg;
          if (meta_changed) {
            db_dock_cache_dirty_.store(true);
          }
        });

    // Zero-copy shared_ptr ring buffer (~3-5 pointers); zero math in 10Hz callback.
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        reloc_scan_topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(scan_mutex_);
          const size_t cap = static_cast<size_t>(std::max(5, reloc_scan_eval_frames_.load() + 2));
          while (recent_scans_.size() >= cap) {
            recent_scans_.pop_front();
          }
          recent_scans_.push_back(msg);
        });

    initialpose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        reloc_initialpose_topic, rclcpp::QoS(1).reliable());
    reloc_status_pub_ = this->create_publisher<std_msgs::msg::String>("dock_reloc_status", 10);

    // Separate callback group for 2Hz relocalization gate so one-time DB lookup never blocks status_timer_.
    reloc_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    reloc_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(500),
        std::bind(&DockServiceServer::relocTimerCallback, this),
        reloc_cb_group_);

    // Create action and service clients
    dock_action_client_ =
        rclcpp_action::create_client<Dock>(this, "dock_robot");

    // 持久化内部辅助节点与持久 client：避免每次 getDockPose / setDockPose / Undock
    // 临时新建 rclcpp::Node 触发全网 600+ 服务的重复 DDS 发现（每次白卡 3~5 秒）
    helper_node_ = std::make_shared<rclcpp::Node>(
        "auto_docking_helper_client_node",
        rclcpp::NodeOptions().use_global_arguments(false));
    get_current_map_id_client_ =
        helper_node_->create_client<aid_robot_msgs::srv::GetCurrentMap>("get_current_map_id");
    get_dock_pose_client_ =
        helper_node_->create_client<aid_robot_msgs::srv::GetDockPose>("get_dock_pose");
    set_dock_pose_client_ =
        helper_node_->create_client<aid_robot_msgs::srv::SetDockPose>("set_dock_pose");
    undock_action_client_ =
        rclcpp_action::create_client<UndockRobot>(helper_node_, "undock_robot");

    status_publisher_ =
        this->create_publisher<std_msgs::msg::String>("dock_state", 10);
    is_docked_publisher_ =
        this->create_publisher<std_msgs::msg::Bool>("is_docked", 10);
    result_publisher_ =
        this->create_publisher<std_msgs::msg::String>("dock_result", 10);
    feedback_publisher_ =
        this->create_publisher<std_msgs::msg::String>(dock_feedback_topic, 10);
    rotate_trigger_pub_ =
        this->create_publisher<std_msgs::msg::Bool>(precheck_rotate_trigger_topic, 10);
    quality_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        precheck_quality_topic, 10,
        [this](const std_msgs::msg::Float32::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(precheck_mutex_);
          latest_map_quality_ = static_cast<double>(msg->data);
          last_quality_time_ = this->now();
          has_map_quality_ = true;
        });
    rotate_status_sub_ = this->create_subscription<std_msgs::msg::String>(
        precheck_rotate_status_topic, 10,
        std::bind(&DockServiceServer::onRotateStatusCallback, this, std::placeholders::_1));
    status_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&DockServiceServer::timer_publish, this));

    current_status_ = "undock";
    last_status_ = "undock";

    dock_result_ = "";
    last_dock_result_ = "";
  }

 private:
  // ROS interfaces
  rclcpp::Service<aid_robot_msgs::srv::SetString>::SharedPtr dock_service_;
  rclcpp::Client<aid_robot_msgs::srv::SetString>::SharedPtr
      set_robot_action_client_;
  rclcpp::Service<aid_robot_msgs::srv::SetString>::SharedPtr
      set_dock_pose_service_;
  rclcpp_action::Client<Dock>::SharedPtr dock_action_client_;
  std::mutex helper_node_mutex_;
  rclcpp::Node::SharedPtr helper_node_;
  rclcpp::Client<aid_robot_msgs::srv::GetCurrentMap>::SharedPtr get_current_map_id_client_;
  rclcpp::Client<aid_robot_msgs::srv::GetDockPose>::SharedPtr get_dock_pose_client_;
  rclcpp::Client<aid_robot_msgs::srv::SetDockPose>::SharedPtr set_dock_pose_client_;
  rclcpp_action::Client<UndockRobot>::SharedPtr undock_action_client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr result_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr feedback_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr rotate_trigger_pub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr quality_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr rotate_status_sub_;

  // Pre-dock localization gate (Strategy B) state
  dock_precheck::Config precheck_cfg_;
  std::mutex precheck_mutex_;
  bool has_map_quality_ = false;
  double latest_map_quality_ = -1.0;
  rclcpp::Time last_quality_time_{0, 0, RCL_ROS_TIME};
  std::atomic<bool> relocalizing_before_dock_{false};
  std::atomic<bool> pending_start_dock_after_reloc_{false};
  rclcpp::Time reloc_before_dock_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr
        battery_state_sub_;
  rclcpp::Subscription<aid_robot_msgs::msg::LocalizationConfidence>::SharedPtr
        loc_confidence_sub_;
  GoalHandleDock::SharedPtr goal_handle_;
  rclcpp::Time dock_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::TimerBase::SharedPtr status_timer_;
  std::string current_status_;
  std::string last_status_;

  std::string dock_result_;
  std::string last_dock_result_;

  // TF related members
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  uint8_t last_sub_status_cnt_ = 0;
  bool is_charging_ = false;
  double charging_threshold_ = 0.01;
  double charging_undock_debounce_sec_ = 10.0;
  int charging_undock_confirm_count_ = 10;
  double full_charge_hold_percentage_ = 0.90;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr is_docked_publisher_;
  int non_charging_streak_ = 0;
  bool has_non_charging_since_ = false;
  rclcpp::Time non_charging_since_{0, 0, RCL_ROS_TIME};
  bool localization_trusted_ = false;
  // Tracks whether the robot is physically on the dock since the last
  // successful dock. Set true on dock success, cleared only when an undock
  // action actually completes. Not affected by transient battery state flips,
  // so undock remains callable while the robot is still on the dock.
  bool is_docked_ = false;

  double rear_charging_contact_offset_ = 0.235;
  std::mutex detected_pose_mutex_;
  geometry_msgs::msg::PoseStamped latest_detected_dock_pose_;
  rclcpp::Time last_detected_time_{0, 0, RCL_ROS_TIME};
  bool has_detected_dock_pose_ = false;
  std::deque<geometry_msgs::msg::PoseStamped> detected_poses_history_;
  std::deque<geometry_msgs::msg::PoseStamped> stationary_dock_samples_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr detected_dock_pose_sub_;

  // Dock-based auto-relocalization members & hot-updatable config
  struct RelocConfig {
    bool enable{true};
    bool enable_in_localization{true};
    bool enable_during_docking{true};
    bool enable_after_docked{true};
    bool verify_with_scan_map{true};
    double lost_score_threshold{0.15};
    double min_candidate_score{0.14};
    double ondock_min_candidate_score{0.07};
    double min_score_gain{0.08};
    double idle_xy_threshold{0.25};
    double idle_yaw_threshold_deg{8.0};
    double docking_xy_threshold{0.08};
    double docking_yaw_threshold_deg{3.5};
    double docked_xy_threshold{0.06};
    double docked_yaw_threshold_deg{3.0};
    double valid_dist_min{0.25};
    double valid_dist_max{2.00};
    double max_view_angle_deg{40.0};
    int stationary_frames{6};
    int scan_eval_frames{3};
    double cooldown_sec{15.0};
  };

  std::mutex reloc_cfg_mutex_;

  struct PersistedDockPose {
    bool valid{false};
    dock_reloc::Pose2D robot_pose;
    double db_dock_x{0.0};
    double db_dock_y{0.0};
    uint32_t map_id{0};
    int64_t timestamp_sec{0};
  };
  std::string last_docked_pose_file_{"/home/aidlux/.ros/s01_last_docked_pose.json"};
  std::mutex last_docked_pose_mutex_;
  PersistedDockPose last_docked_pose_;
  std::atomic<uint32_t> current_map_id_{0};
  double dock_watchdog_timeout_sec_{375.0};
  double last_docked_pose_max_age_sec_{604800.0};

  static bool extractJsonNumber(const std::string& json, const char* key, double& out_val) {
    const std::string quoted_key = std::string("\"") + key + "\"";
    size_t pos = json.find(quoted_key);
    if (pos == std::string::npos) {
      return false;
    }
    pos = json.find(':', pos + quoted_key.size());
    if (pos == std::string::npos) {
      return false;
    }
    const char* start = json.c_str() + pos + 1;
    char* end = nullptr;
    const double val = std::strtod(start, &end);
    if (end == start || !std::isfinite(val)) {
      return false;
    }
    out_val = val;
    return true;
  }

  static bool extractJsonInt64(const std::string& json, const char* key, int64_t& out_val) {
    const std::string quoted_key = std::string("\"") + key + "\"";
    size_t pos = json.find(quoted_key);
    if (pos == std::string::npos) {
      return false;
    }
    pos = json.find(':', pos + quoted_key.size());
    if (pos == std::string::npos) {
      return false;
    }
    const char* start = json.c_str() + pos + 1;
    char* end = nullptr;
    const long long val = std::strtoll(start, &end, 10);
    if (end == start) {
      return false;
    }
    out_val = static_cast<int64_t>(val);
    return true;
  }

  void loadLastDockedPoseFromDisk() {
    std::lock_guard<std::mutex> lock(last_docked_pose_mutex_);
    std::ifstream ifs(last_docked_pose_file_);
    if (!ifs.is_open()) {
      return;
    }
    std::string content((std::istreambuf_iterator<char>(ifs)),
                        std::istreambuf_iterator<char>());
    double rx = 0.0, ry = 0.0, ryaw = 0.0, dx = 0.0, dy = 0.0;
    if (extractJsonNumber(content, "x", rx) &&
        extractJsonNumber(content, "y", ry) &&
        extractJsonNumber(content, "yaw", ryaw) &&
        extractJsonNumber(content, "db_x", dx) &&
        extractJsonNumber(content, "db_y", dy)) {
      int64_t parsed_map_id = 0;
      int64_t parsed_ts = 0;
      const uint32_t map_id =
          (extractJsonInt64(content, "map_id", parsed_map_id) && parsed_map_id >= 0)
              ? static_cast<uint32_t>(parsed_map_id)
              : 0u;
      const int64_t ts_sec =
          (extractJsonInt64(content, "ts", parsed_ts) && parsed_ts > 0)
              ? parsed_ts
              : 0;
      last_docked_pose_.robot_pose = {rx, ry, ryaw};
      last_docked_pose_.db_dock_x = dx;
      last_docked_pose_.db_dock_y = dy;
      last_docked_pose_.map_id = map_id;
      last_docked_pose_.timestamp_sec = ts_sec;
      last_docked_pose_.valid = true;
      RCLCPP_INFO(
          this->get_logger(),
          "[DockReloc] Loaded persisted last_docked_pose=(%.3f, %.3f, %.1fdeg) for db_dock=(%.3f, %.3f) map_id=%u ts=%lld",
          rx, ry, ryaw * 180.0 / M_PI, dx, dy, map_id, static_cast<long long>(ts_sec));
    }
  }

  void saveLastDockedPose(const dock_reloc::Pose2D& robot_pose,
                          const dock_reloc::Pose2D& db_dock) {
    if (std::hypot(robot_pose.x - db_dock.x, robot_pose.y - db_dock.y) > 1.2) {
      RCLCPP_WARN(
          this->get_logger(),
          "[DockReloc] Skip persisting last_docked_pose=(%.3f, %.3f): >1.2m from db_dock=(%.3f, %.3f)",
          robot_pose.x, robot_pose.y, db_dock.x, db_dock.y);
      return;
    }
    const uint32_t map_id = current_map_id_.load();
    const int64_t ts_sec = static_cast<int64_t>(
        std::chrono::duration_cast<std::chrono::seconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
    {
      std::lock_guard<std::mutex> lock(last_docked_pose_mutex_);
      last_docked_pose_.robot_pose = robot_pose;
      last_docked_pose_.db_dock_x = db_dock.x;
      last_docked_pose_.db_dock_y = db_dock.y;
      last_docked_pose_.map_id = map_id;
      last_docked_pose_.timestamp_sec = ts_sec;
      last_docked_pose_.valid = true;
    }
    const std::string tmp_path = last_docked_pose_file_ + ".tmp";
    std::ofstream ofs(tmp_path, std::ios::trunc);
    if (!ofs.is_open()) {
      RCLCPP_WARN(this->get_logger(),
                  "[DockReloc] Failed to write %s", tmp_path.c_str());
      return;
    }
    char buf[384];
    std::snprintf(
        buf, sizeof(buf),
        "{\"x\":%.6f,\"y\":%.6f,\"yaw\":%.6f,\"db_x\":%.6f,\"db_y\":%.6f,\"map_id\":%u,\"ts\":%lld}\n",
        robot_pose.x, robot_pose.y, robot_pose.yaw, db_dock.x, db_dock.y,
        map_id, static_cast<long long>(ts_sec));
    ofs << buf;
    ofs.close();
    std::rename(tmp_path.c_str(), last_docked_pose_file_.c_str());
    RCLCPP_INFO(
        this->get_logger(),
        "[DockReloc] Persisted last_docked_pose=(%.3f, %.3f, %.1fdeg) map_id=%u ts=%lld to %s",
        robot_pose.x, robot_pose.y, robot_pose.yaw * 180.0 / M_PI,
        map_id, static_cast<long long>(ts_sec), last_docked_pose_file_.c_str());
  }

  bool getMatchingLastDockedPose(const dock_reloc::Pose2D& db_dock,
                                 dock_reloc::Pose2D& out_pose) {
    std::lock_guard<std::mutex> lock(last_docked_pose_mutex_);
    if (!last_docked_pose_.valid) {
      return false;
    }
    const uint32_t cur_map_id = current_map_id_.load();
    if (last_docked_pose_.map_id != 0 && cur_map_id != 0 &&
        last_docked_pose_.map_id != cur_map_id) {
      RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 30000,
          "[DockReloc] Ignoring persisted last_docked_pose: map_id mismatch (%u != %u)",
          last_docked_pose_.map_id, cur_map_id);
      return false;
    }
    if (last_docked_pose_.timestamp_sec > 0 && last_docked_pose_max_age_sec_ > 0.0) {
      const int64_t now_sec = static_cast<int64_t>(
          std::chrono::duration_cast<std::chrono::seconds>(
              std::chrono::system_clock::now().time_since_epoch()).count());
      const int64_t age_sec = now_sec - last_docked_pose_.timestamp_sec;
      if (age_sec > static_cast<int64_t>(last_docked_pose_max_age_sec_)) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 30000,
            "[DockReloc] Ignoring persisted last_docked_pose: expired (age=%llds > %.0fs)",
            static_cast<long long>(age_sec), last_docked_pose_max_age_sec_);
        return false;
      }
    }
    if (std::hypot(last_docked_pose_.db_dock_x - db_dock.x,
                   last_docked_pose_.db_dock_y - db_dock.y) > 1.0) {
      return false;
    }
    out_pose = last_docked_pose_.robot_pose;
    return true;
  }
  RelocConfig reloc_cfg_;
  std::atomic<int> reloc_scan_eval_frames_{3};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr dyn_params_cb_handle_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr docking_phase_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialpose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr reloc_status_pub_;
  rclcpp::CallbackGroup::SharedPtr reloc_cb_group_;
  rclcpp::TimerBase::SharedPtr reloc_timer_;

  std::atomic<bool> has_robot_status_{false};
  std::atomic<bool> is_localization_mode_{false};
  std::atomic<bool> is_setting_dock_pose_{false};
  std::atomic<bool> pending_docking_phase_reloc_{false};
  std::atomic<bool> pending_post_dock_reloc_{false};
  std::atomic<bool> db_dock_cache_dirty_{true};
  std::atomic<bool> relocalized_this_dock_session_{false};

  std::mutex motion_mutex_;
  bool has_odom_{false};
  bool chassis_stationary_{false};
  rclcpp::Time last_odom_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time stationary_since_{0, 0, RCL_ROS_TIME};

  std::mutex map_mutex_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr latest_map_;

  std::mutex scan_mutex_;
  std::deque<sensor_msgs::msg::LaserScan::ConstSharedPtr> recent_scans_;

  std::mutex db_cache_mutex_;
  bool cached_db_dock_valid_{false};
  dock_reloc::Pose2D cached_db_dock_pose_;
  rclcpp::Time last_db_query_attempt_{0, 0, RCL_ROS_TIME};

  rclcpp::Time last_reloc_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time dock_succeeded_time_{0, 0, RCL_ROS_TIME};
  bool boot_on_dock_checked_{false};
  bool boot_prior_checked_{false};

  void loadRelocParams() {
    std::lock_guard<std::mutex> lock(reloc_cfg_mutex_);
    reloc_cfg_.enable = this->get_parameter("enable_dock_auto_relocalize").as_bool();
    reloc_cfg_.enable_in_localization = this->get_parameter("reloc_enable_in_localization").as_bool();
    reloc_cfg_.enable_during_docking = this->get_parameter("reloc_enable_during_docking").as_bool();
    reloc_cfg_.enable_after_docked = this->get_parameter("reloc_enable_after_docked").as_bool();
    reloc_cfg_.verify_with_scan_map = this->get_parameter("reloc_verify_with_scan_map").as_bool();
    reloc_cfg_.lost_score_threshold = this->get_parameter("reloc_lost_score_threshold").as_double();
    reloc_cfg_.min_candidate_score = this->get_parameter("reloc_min_candidate_score").as_double();
    reloc_cfg_.ondock_min_candidate_score = this->get_parameter("reloc_ondock_min_candidate_score").as_double();
    reloc_cfg_.min_score_gain = this->get_parameter("reloc_min_score_gain").as_double();
    reloc_cfg_.idle_xy_threshold = this->get_parameter("reloc_idle_xy_threshold").as_double();
    reloc_cfg_.idle_yaw_threshold_deg = this->get_parameter("reloc_idle_yaw_threshold_deg").as_double();
    reloc_cfg_.docking_xy_threshold = this->get_parameter("reloc_docking_xy_threshold").as_double();
    reloc_cfg_.docking_yaw_threshold_deg = this->get_parameter("reloc_docking_yaw_threshold_deg").as_double();
    reloc_cfg_.docked_xy_threshold = this->get_parameter("reloc_docked_xy_threshold").as_double();
    reloc_cfg_.docked_yaw_threshold_deg = this->get_parameter("reloc_docked_yaw_threshold_deg").as_double();
    reloc_cfg_.valid_dist_min = this->get_parameter("reloc_valid_dist_min").as_double();
    reloc_cfg_.valid_dist_max = this->get_parameter("reloc_valid_dist_max").as_double();
    reloc_cfg_.max_view_angle_deg = this->get_parameter("reloc_max_view_angle_deg").as_double();
    reloc_cfg_.stationary_frames = std::max(1, static_cast<int>(this->get_parameter("reloc_stationary_frames").as_int()));
    reloc_cfg_.scan_eval_frames = std::clamp(static_cast<int>(this->get_parameter("reloc_scan_eval_frames").as_int()), 1, 9);
    reloc_cfg_.cooldown_sec = std::max(1.0, this->get_parameter("reloc_cooldown_sec").as_double());
    reloc_scan_eval_frames_.store(reloc_cfg_.scan_eval_frames);
  }

  rcl_interfaces::msg::SetParametersResult onParametersChanged(
      const std::vector<rclcpp::Parameter>& params) {
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;
    std::lock_guard<std::mutex> lock(reloc_cfg_mutex_);
    for (const auto& p : params) {
      const auto& name = p.get_name();
      if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE && !std::isfinite(p.as_double())) {
        res.successful = false;
        res.reason = "Non-finite parameter value for " + name;
        return res;
      }
      if (name == "enable_dock_auto_relocalize") reloc_cfg_.enable = p.as_bool();
      else if (name == "reloc_enable_in_localization") reloc_cfg_.enable_in_localization = p.as_bool();
      else if (name == "reloc_enable_during_docking") reloc_cfg_.enable_during_docking = p.as_bool();
      else if (name == "reloc_enable_after_docked") reloc_cfg_.enable_after_docked = p.as_bool();
      else if (name == "reloc_verify_with_scan_map") reloc_cfg_.verify_with_scan_map = p.as_bool();
      else if (name == "reloc_lost_score_threshold") reloc_cfg_.lost_score_threshold = std::clamp(p.as_double(), 0.0, 1.0);
      else if (name == "reloc_min_candidate_score") reloc_cfg_.min_candidate_score = std::clamp(p.as_double(), 0.0, 1.0);
      else if (name == "reloc_ondock_min_candidate_score") reloc_cfg_.ondock_min_candidate_score = std::clamp(p.as_double(), 0.0, 1.0);
      else if (name == "reloc_min_score_gain") reloc_cfg_.min_score_gain = std::clamp(p.as_double(), 0.0, 1.0);
      else if (name == "reloc_idle_xy_threshold") reloc_cfg_.idle_xy_threshold = std::max(0.01, p.as_double());
      else if (name == "reloc_idle_yaw_threshold_deg") reloc_cfg_.idle_yaw_threshold_deg = std::max(0.5, p.as_double());
      else if (name == "reloc_docking_xy_threshold") reloc_cfg_.docking_xy_threshold = std::max(0.01, p.as_double());
      else if (name == "reloc_docking_yaw_threshold_deg") reloc_cfg_.docking_yaw_threshold_deg = std::max(0.5, p.as_double());
      else if (name == "reloc_docked_xy_threshold") reloc_cfg_.docked_xy_threshold = std::max(0.01, p.as_double());
      else if (name == "reloc_docked_yaw_threshold_deg") reloc_cfg_.docked_yaw_threshold_deg = std::max(0.5, p.as_double());
      else if (name == "reloc_valid_dist_min") reloc_cfg_.valid_dist_min = std::max(0.10, p.as_double());
      else if (name == "reloc_valid_dist_max") reloc_cfg_.valid_dist_max = std::max(0.50, p.as_double());
      else if (name == "reloc_max_view_angle_deg") reloc_cfg_.max_view_angle_deg = std::clamp(p.as_double(), 5.0, 80.0);
      else if (name == "reloc_stationary_frames") reloc_cfg_.stationary_frames = std::max(1, static_cast<int>(p.as_int()));
      else if (name == "reloc_scan_eval_frames") {
        reloc_cfg_.scan_eval_frames = std::clamp(static_cast<int>(p.as_int()), 1, 9);
        reloc_scan_eval_frames_.store(reloc_cfg_.scan_eval_frames);
      }
      else if (name == "reloc_cooldown_sec") reloc_cfg_.cooldown_sec = std::max(1.0, p.as_double());
      else if (name == "charging_undock_debounce_sec") charging_undock_debounce_sec_ = std::max(0.0, p.as_double());
      else if (name == "charging_undock_confirm_count") charging_undock_confirm_count_ = std::max(1, static_cast<int>(p.as_int()));
      else if (name == "full_charge_hold_percentage") full_charge_hold_percentage_ = std::clamp(p.as_double(), 0.50, 1.0);
      else if (name == "rear_charging_contact_offset") rear_charging_contact_offset_ = p.as_double();
      else if (name == "dock_watchdog_timeout_sec") dock_watchdog_timeout_sec_ = std::max(10.0, p.as_double());
      else if (name == "last_docked_pose_max_age_sec") last_docked_pose_max_age_sec_ = std::max(0.0, p.as_double());
    }
    return res;
  }

  bool isChassisStationaryLocked(double min_duration_sec) {
    std::lock_guard<std::mutex> lock(motion_mutex_);
    if (!has_odom_ || !chassis_stationary_) {
      return false;
    }
    const rclcpp::Time now_t = this->now();
    if ((now_t - last_odom_time_).seconds() > 1.0) {
      return false;
    }
    if (min_duration_sec <= 0.0) {
      return true;
    }
    return stationary_since_.nanoseconds() > 0 &&
           (now_t - stationary_since_).seconds() >= min_duration_sec;
  }

  void updateDbDockCache(const geometry_msgs::msg::Pose& pose) {
    std::lock_guard<std::mutex> lock(db_cache_mutex_);
    cached_db_dock_pose_.x = pose.position.x;
    cached_db_dock_pose_.y = pose.position.y;
    cached_db_dock_pose_.yaw = tf2::getYaw(pose.orientation);
    cached_db_dock_valid_ = true;
    db_dock_cache_dirty_.store(false);
  }

  bool ensureDbDockPoseCached(dock_reloc::Pose2D& out_dock) {
    {
      std::lock_guard<std::mutex> lock(db_cache_mutex_);
      if (cached_db_dock_valid_ && !db_dock_cache_dirty_.load()) {
        out_dock = cached_db_dock_pose_;
        return true;
      }
      const rclcpp::Time now_t = this->now();
      if (last_db_query_attempt_.nanoseconds() > 0 &&
          (now_t - last_db_query_attempt_).seconds() < 10.0) {
        if (cached_db_dock_valid_) {
          out_dock = cached_db_dock_pose_;
          return true;
        }
        return false;
      }
      last_db_query_attempt_ = now_t;
    }

    geometry_msgs::msg::PoseStamped db_pose;
    if (!getDockPose(db_pose)) {
      std::lock_guard<std::mutex> lock(db_cache_mutex_);
      if (cached_db_dock_valid_) {
        out_dock = cached_db_dock_pose_;
        return true;
      }
      return false;
    }
    updateDbDockCache(db_pose.pose);
    out_dock = {db_pose.pose.position.x, db_pose.pose.position.y,
                tf2::getYaw(db_pose.pose.orientation)};
    return true;
  }

  bool computeStableLidarDockInBase(const RelocConfig& cfg,
                                    dock_reloc::StabilityResult& stability_out) {
    std::vector<geometry_msgs::msg::PoseStamped> raw_samples;
    {
      std::lock_guard<std::mutex> lock(detected_pose_mutex_);
      if (static_cast<int>(stationary_dock_samples_.size()) < cfg.stationary_frames) {
        return false;
      }
      const rclcpp::Time now_t = this->now();
      for (const auto& s : stationary_dock_samples_) {
        if ((now_t - rclcpp::Time(s.header.stamp, now_t.get_clock_type())).seconds() <= 1.5) {
          raw_samples.push_back(s);
        }
      }
    }
    if (static_cast<int>(raw_samples.size()) < cfg.stationary_frames) {
      return false;
    }

    geometry_msgs::msg::TransformStamped tf_base_sensor;
    try {
      tf_base_sensor = tf_buffer_->lookupTransform(
          "base_link", raw_samples.back().header.frame_id, rclcpp::Time(0),
          rclcpp::Duration::from_seconds(0.1));
    } catch (const tf2::TransformException&) {
      return false;
    }

    std::vector<dock_reloc::Pose2D> base_samples;
    base_samples.reserve(raw_samples.size());
    for (const auto& s : raw_samples) {
      geometry_msgs::msg::PoseStamped p_base;
      tf2::doTransform(s, p_base, tf_base_sensor);
      base_samples.push_back({p_base.pose.position.x, p_base.pose.position.y,
                              tf2::getYaw(p_base.pose.orientation)});
    }

    stability_out = dock_reloc::EvaluateDockSamples(
        base_samples, cfg.stationary_frames,
        cfg.valid_dist_min, cfg.valid_dist_max, cfg.max_view_angle_deg);
    return stability_out.stable;
  }

  void publishRelocInitialPose(const dock_reloc::Pose2D& pose_map,
                               const std::string& stage_label,
                               const dock_reloc::RelocDecisionResult& dec) {
    geometry_msgs::msg::PoseWithCovarianceStamped init_msg;
    init_msg.header.stamp = this->now();
    init_msg.header.frame_id = "map";
    init_msg.pose.pose.position.x = pose_map.x;
    init_msg.pose.pose.position.y = pose_map.y;
    init_msg.pose.pose.position.z = 0.0;
    init_msg.pose.pose.orientation.x = 0.0;
    init_msg.pose.pose.orientation.y = 0.0;
    init_msg.pose.pose.orientation.z = std::sin(pose_map.yaw * 0.5);
    init_msg.pose.pose.orientation.w = std::cos(pose_map.yaw * 0.5);
    init_msg.pose.covariance[0] = 0.25;
    init_msg.pose.covariance[7] = 0.25;
    init_msg.pose.covariance[35] = 0.06853891909124548;

    initialpose_pub_->publish(init_msg);
    last_reloc_time_ = this->now();
    {
      std::lock_guard<std::mutex> lock(detected_pose_mutex_);
      stationary_dock_samples_.clear();
    }

    char buf[320];
    std::snprintf(
        buf, sizeof(buf),
        "[%s] PUBLISHED /initialpose=(%.3f, %.3f, %.1fdeg) reason=%s "
        "dxy=%.3fm dyaw=%.1fdeg S_curr=%.3f S_cand=%.3f gain=%+.3f (%d/%d frames)",
        stage_label.c_str(), pose_map.x, pose_map.y, pose_map.yaw * 180.0 / M_PI,
        dock_reloc::DecisionCodeToString(dec.code),
        dec.delta_xy, dec.delta_yaw_deg,
        dec.median_curr_score, dec.median_cand_score, dec.median_gain,
        dec.passed_frames, dec.valid_frames);
    RCLCPP_WARN(this->get_logger(), "[DockReloc] %s", buf);

    std_msgs::msg::String st_msg;
    st_msg.data = buf;
    reloc_status_pub_->publish(st_msg);
  }

  dock_reloc::RelocDecisionCode evaluateAndMaybeRelocalize(const std::string& stage_label,
                                  const dock_reloc::Pose2D& cand_robot_map,
                                  const dock_reloc::Pose2D& db_dock_map,
                                  double xy_threshold,
                                  double yaw_threshold_deg,
                                  const RelocConfig& cfg) {
    // 1. Lookup current robot pose in map (microsecond-level TF read)
    geometry_msgs::msg::PoseStamped curr_pose_msg;
    if (!getRobotPose(curr_pose_msg)) {
      return dock_reloc::RelocDecisionCode::kRejectInsufficientData;
    }
    const dock_reloc::Pose2D curr_robot_map{
        curr_pose_msg.pose.position.x,
        curr_pose_msg.pose.position.y,
        tf2::getYaw(curr_pose_msg.pose.orientation)};

    // 2. Zero-cost geometric gate BEFORE touching /map or /scan
    const auto delta = dock_reloc::ComputePoseDelta(curr_robot_map, cand_robot_map);
    if (delta.xy < xy_threshold && delta.yaw_deg < yaw_threshold_deg) {
      return dock_reloc::RelocDecisionCode::kRejectBelowThreshold;
    }

    // 3. Lazy snapshot of /map pointer and last K fresh /scan pointers (zero copy)
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_snap;
    {
      std::lock_guard<std::mutex> lock(map_mutex_);
      map_snap = latest_map_;
    }

    std::vector<sensor_msgs::msg::LaserScan::ConstSharedPtr> scan_snaps;
    const rclcpp::Time now_t = this->now();
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      const int want = std::max(1, cfg.scan_eval_frames);
      for (auto it = recent_scans_.rbegin();
           it != recent_scans_.rend() && static_cast<int>(scan_snaps.size()) < want; ++it) {
        if ((now_t - rclcpp::Time((*it)->header.stamp, now_t.get_clock_type())).seconds() <= 1.2) {
          scan_snaps.push_back(*it);
        }
      }
    }

    dock_reloc::MapGridView map_view;
    if (map_snap && !map_snap->data.empty()) {
      map_view.width = map_snap->info.width;
      map_view.height = map_snap->info.height;
      map_view.resolution = map_snap->info.resolution;
      map_view.origin_x = map_snap->info.origin.position.x;
      map_view.origin_y = map_snap->info.origin.position.y;
      map_view.origin_yaw = tf2::getYaw(map_snap->info.origin.orientation);
      map_view.data = map_snap->data.data();
    }

    dock_reloc::Pose2D laser_in_base{0.0, 0.0, 0.0};
    std::vector<dock_reloc::ScanFrameView> scan_views;
    if (!scan_snaps.empty()) {
      try {
        auto tf_bl = tf_buffer_->lookupTransform(
            "base_link", scan_snaps.front()->header.frame_id, rclcpp::Time(0),
            rclcpp::Duration::from_seconds(0.1));
        laser_in_base.x = tf_bl.transform.translation.x;
        laser_in_base.y = tf_bl.transform.translation.y;
        laser_in_base.yaw = tf2::getYaw(tf_bl.transform.rotation);
      } catch (const tf2::TransformException&) {
        scan_snaps.clear();
      }
      scan_views.reserve(scan_snaps.size());
      for (const auto& s : scan_snaps) {
        dock_reloc::ScanFrameView v;
        v.angle_min = s->angle_min;
        v.angle_increment = s->angle_increment;
        v.ranges = s->ranges.data();
        v.count = s->ranges.size();
        scan_views.push_back(v);
      }
    }

    dock_reloc::RelocDecisionPolicy policy;
    policy.verify_with_scan_map = cfg.verify_with_scan_map;
    policy.xy_threshold = xy_threshold;
    policy.yaw_threshold_deg = yaw_threshold_deg;
    policy.lost_score_threshold = cfg.lost_score_threshold;
    policy.min_candidate_score = cfg.min_candidate_score;
    policy.min_score_gain = cfg.min_score_gain;
    policy.min_required_frames = std::clamp(cfg.scan_eval_frames, 1, 9);

    const auto decision = dock_reloc::DecideRelocalization(
        curr_robot_map, cand_robot_map, map_view, scan_views,
        laser_in_base, db_dock_map, policy);

    if (decision.should_relocalize) {
      publishRelocInitialPose(cand_robot_map, stage_label, decision);
      if (stage_label == "Stage2-Docking") {
        relocalized_this_dock_session_.store(true);
      }
    } else if (decision.code != dock_reloc::RelocDecisionCode::kRejectBelowThreshold) {
      RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000,
          "[DockReloc][%s] SKIP (%s): dxy=%.3fm dyaw=%.1fdeg | "
          "S_curr=%.3f S_cand=%.3f gain=%+.3f (%d frames)",
          stage_label.c_str(), dock_reloc::DecisionCodeToString(decision.code),
          decision.delta_xy, decision.delta_yaw_deg,
          decision.median_curr_score, decision.median_cand_score, decision.median_gain,
          decision.valid_frames);
    }
    return decision.code;
  }

  void relocTimerCallback() {
    if (pending_start_dock_after_reloc_.exchange(false)) {
      if (!sendDockGoal(true)) {
        RCLCPP_ERROR(this->get_logger(),
                     "[PreDockReloc] Failed to start docking after relocalization");
        current_status_ = is_charging_ ? "charging" : "undock";
        dock_result_ = "dock_failed";
      }
      return;
    }
    if (relocalizing_before_dock_.load()) {
      return;
    }

    RelocConfig cfg;
    {
      std::lock_guard<std::mutex> lock(reloc_cfg_mutex_);
      cfg = reloc_cfg_;
    }
    if (!cfg.enable || is_setting_dock_pose_.load()) {
      return;
    }
    // Strictly disable during mapping / continue_mapping / fault / idle
    if (has_robot_status_.load() && !is_localization_mode_.load()) {
      return;
    }
    if (initialpose_pub_->get_subscription_count() == 0) {
      return;
    }
    if (!isChassisStationaryLocked(0.4)) {
      return;
    }

    const rclcpp::Time now_t = this->now();
    const bool cooldown_ok =
        (last_reloc_time_.nanoseconds() == 0) ||
        ((now_t - last_reloc_time_).seconds() >= cfg.cooldown_sec);

    // Stage 3: Post-dock charging terminal calibration (one-shot after contacts & holding settle)
    if (cfg.enable_after_docked && pending_post_dock_reloc_.load()) {
      if (current_status_ != "charging" && !is_charging_) {
        pending_post_dock_reloc_.store(false);
        return;
      }
      if (is_charging_ &&
          dock_succeeded_time_.nanoseconds() > 0 &&
          (now_t - dock_succeeded_time_).seconds() >= 1.8 &&
          isChassisStationaryLocked(0.6)) {
        pending_post_dock_reloc_.store(false);
        dock_reloc::Pose2D db_dock;
        if (ensureDbDockPoseCached(db_dock)) {
          geometry_msgs::msg::PoseStamped settled_pose_msg;
          const bool has_settled = getRobotPose(settled_pose_msg);
          const auto cand = dock_reloc::ComputeRobotPoseWhenDocked(
              db_dock, rear_charging_contact_offset_);
          RelocConfig ondock_cfg = cfg;
          ondock_cfg.min_candidate_score = cfg.ondock_min_candidate_score;
          const auto code = evaluateAndMaybeRelocalize(
              "Stage3-Docked", cand, db_dock,
              cfg.docked_xy_threshold, cfg.docked_yaw_threshold_deg, ondock_cfg);
          if (code == dock_reloc::RelocDecisionCode::kAcceptLostRecovery ||
              code == dock_reloc::RelocDecisionCode::kAcceptDriftConfirmed ||
              code == dock_reloc::RelocDecisionCode::kAcceptWithoutVerify) {
            saveLastDockedPose(cand, db_dock);
          } else if (has_settled &&
                     (code == dock_reloc::RelocDecisionCode::kRejectBelowThreshold ||
                      code == dock_reloc::RelocDecisionCode::kRejectLikelyDockMoved)) {
            dock_reloc::Pose2D settled_pose{
                settled_pose_msg.pose.position.x,
                settled_pose_msg.pose.position.y,
                tf2::getYaw(settled_pose_msg.pose.orientation)};
            saveLastDockedPose(settled_pose, db_dock);
          }
        }
      }
      return;
    }

    // Stage 2: During docking at stationary LiDAR-lock window (Pre-Dock / Initial Perception)
    if (current_status_ == "goto_dock_pose") {
      if (!cfg.enable_during_docking || !cooldown_ok) {
        return;
      }
      const bool phase_triggered = pending_docking_phase_reloc_.exchange(false);
      if (!phase_triggered && relocalized_this_dock_session_.load()) {
        return;
      }
      dock_reloc::StabilityResult stab;
      if (!computeStableLidarDockInBase(cfg, stab)) {
        return;
      }
      dock_reloc::Pose2D db_dock;
      if (!ensureDbDockPoseCached(db_dock)) {
        return;
      }
      const auto cand = dock_reloc::ComputeRobotPoseFromLidarDock(db_dock, stab.mean_pose);
      evaluateAndMaybeRelocalize(
          "Stage2-Docking", cand, db_dock,
          cfg.docking_xy_threshold, cfg.docking_yaw_threshold_deg, cfg);
      return;
    }

    // Stage 1: Routine localization / boot-on-dock / idle reflector landmark correction
    if (!cfg.enable_in_localization || !cooldown_ok) {
      return;
    }

    if (is_charging_ || is_docked_) {
      // Stage 1A: Boot-on-dock, full-charge-on-dock, or drift while parked on charger (zero motion)
      if (!isChassisStationaryLocked(1.5)) {
        return;
      }
      dock_reloc::Pose2D db_dock;
      if (!ensureDbDockPoseCached(db_dock)) {
        return;
      }
      const bool use_boot_tight_thresh = (!boot_on_dock_checked_ || !localization_trusted_);
      boot_on_dock_checked_ = true;
      const double xy_th = use_boot_tight_thresh
          ? std::min(cfg.idle_xy_threshold, 0.08)
          : cfg.idle_xy_threshold;
      const double yaw_th = use_boot_tight_thresh
          ? std::min(cfg.idle_yaw_threshold_deg, 3.5)
          : cfg.idle_yaw_threshold_deg;

      RelocConfig ondock_cfg = cfg;
      ondock_cfg.min_candidate_score = cfg.ondock_min_candidate_score;

      // Priority 1: Prefer persisted last_docked_pose (accurate even after slight dock shift / reboot)
      dock_reloc::Pose2D last_pose;
      if (getMatchingLastDockedPose(db_dock, last_pose)) {
        const auto code = evaluateAndMaybeRelocalize(
            "Stage1A-OnDock-LastPose", last_pose, db_dock, xy_th, yaw_th, ondock_cfg);
        if (code == dock_reloc::RelocDecisionCode::kAcceptLostRecovery ||
            code == dock_reloc::RelocDecisionCode::kAcceptDriftConfirmed ||
            code == dock_reloc::RelocDecisionCode::kRejectBelowThreshold) {
          return;
        }
        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "[DockReloc][Stage1A-OnDock] Persisted last_docked_pose rejected (%s); falling back to DB dock pose",
            dock_reloc::DecisionCodeToString(code));
      }

      // Priority 2: Fallback to database nominal dock pose
      const auto cand = dock_reloc::ComputeRobotPoseWhenDocked(
          db_dock, rear_charging_contact_offset_);
      evaluateAndMaybeRelocalize("Stage1A-OnDock-DbDock", cand, db_dock, xy_th, yaw_th, ondock_cfg);
      boot_prior_checked_ = true;
      return;
    }

    // Boot one-shot zero-motion prior check even when charging contact opened after reboot/spring pushback
    if (!boot_prior_checked_ && isChassisStationaryLocked(1.5)) {
      dock_reloc::Pose2D db_dock;
      if (ensureDbDockPoseCached(db_dock)) {
        const double xy_th = std::min(cfg.idle_xy_threshold, 0.08);
        const double yaw_th = std::min(cfg.idle_yaw_threshold_deg, 3.5);
        RelocConfig ondock_cfg = cfg;
        ondock_cfg.min_candidate_score = cfg.ondock_min_candidate_score;

        bool evaluated = false;
        dock_reloc::Pose2D last_pose;
        if (getMatchingLastDockedPose(db_dock, last_pose)) {
          const auto code = evaluateAndMaybeRelocalize(
              "Stage1A-BootPrior-LastPose", last_pose, db_dock, xy_th, yaw_th, ondock_cfg);
          if (code != dock_reloc::RelocDecisionCode::kRejectInsufficientData) {
            evaluated = true;
          }
          if (code == dock_reloc::RelocDecisionCode::kAcceptLostRecovery ||
              code == dock_reloc::RelocDecisionCode::kAcceptDriftConfirmed ||
              code == dock_reloc::RelocDecisionCode::kRejectBelowThreshold) {
            boot_prior_checked_ = true;
            return;
          }
        }
        const auto cand = dock_reloc::ComputeRobotPoseWhenDocked(
            db_dock, rear_charging_contact_offset_);
        const auto db_code = evaluateAndMaybeRelocalize(
            "Stage1A-BootPrior-DbDock", cand, db_dock, xy_th, yaw_th, ondock_cfg);
        if (db_code != dock_reloc::RelocDecisionCode::kRejectInsufficientData) {
          evaluated = true;
        }
        if (evaluated) {
          boot_prior_checked_ = true;
        }
        if (db_code == dock_reloc::RelocDecisionCode::kAcceptLostRecovery ||
            db_code == dock_reloc::RelocDecisionCode::kAcceptDriftConfirmed) {
          return;
        }
      }
    }

    // Stage 1B: Idle / patrol stationary in front of dock reflectors
    dock_reloc::StabilityResult stab;
    if (!computeStableLidarDockInBase(cfg, stab)) {
      return;
    }
    dock_reloc::Pose2D db_dock;
    if (!ensureDbDockPoseCached(db_dock)) {
      return;
    }
    const auto cand = dock_reloc::ComputeRobotPoseFromLidarDock(db_dock, stab.mean_pose);
    evaluateAndMaybeRelocalize(
        "Stage1B-IdleLidar", cand, db_dock,
        cfg.idle_xy_threshold, cfg.idle_yaw_threshold_deg, cfg);
  }
  
  void evaluateDockWatchdog() {
    if (relocalizing_before_dock_.load()) {
      const double reloc_elapsed =
          (reloc_before_dock_start_time_.nanoseconds() > 0)
              ? (this->now() - reloc_before_dock_start_time_).seconds()
              : 0.0;
      if (reloc_elapsed > precheck_cfg_.reloc_timeout_sec) {
        RCLCPP_WARN(
            this->get_logger(),
            "[PreDockReloc] Timed out after %.1fs (> %.1fs); evaluating Strategy B outcome",
            reloc_elapsed, precheck_cfg_.reloc_timeout_sec);
        publishRotateTrigger(false);
        handlePreDockRelocTerminal("", true);
      }
      return;
    }

    if (current_status_ != "goto_dock_pose") {
      return;
    }
    const double elapsed =
        (dock_start_time_.nanoseconds() > 0)
            ? (this->now() - dock_start_time_).seconds()
            : 0.0;

    if (!goal_handle_) {
      if (elapsed > 10.0) {
        RCLCPP_WARN(
            this->get_logger(),
            "[DockWatchdog] Stale goto_dock_pose with null goal_handle for %.1fs; auto-recovering",
            elapsed);
        current_status_ = is_charging_ ? "charging" : "undock";
        dock_result_ = "dock_failed";
      }
      return;
    }

    const auto st = goal_handle_->get_status();
    const bool terminal =
        (st == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED ||
         st == action_msgs::msg::GoalStatus::STATUS_CANCELED ||
         st == action_msgs::msg::GoalStatus::STATUS_ABORTED);
    if (terminal || elapsed > dock_watchdog_timeout_sec_) {
      RCLCPP_WARN(
          this->get_logger(),
          "[DockWatchdog] Docking goal %s (status=%d, elapsed=%.1fs, timeout=%.1fs); auto-recovering state",
          terminal ? "already terminal" : "exceeded watchdog timeout",
          static_cast<int>(st), elapsed, dock_watchdog_timeout_sec_);
      if (!terminal && dock_action_client_) {
        try {
          auto future_cancel = dock_action_client_->async_cancel_goal(goal_handle_);
          (void)future_cancel;
          RCLCPP_INFO(this->get_logger(),
                      "[DockWatchdog] Sent async_cancel_goal to docking_server");
        } catch (const rclcpp_action::exceptions::UnknownGoalHandleError&) {
          RCLCPP_WARN(
              this->get_logger(),
              "[DockWatchdog] Docking goal already terminal during cancel");
        }
      }
      goal_handle_.reset();
      current_status_ = is_charging_ ? "charging" : "undock";
      if (!is_charging_ && dock_result_.empty()) {
        dock_result_ = "dock_failed";
      }
    }
  }

  void timer_publish() {
    evaluateDockWatchdog();
    auto msg = std_msgs::msg::String();
    msg.data = current_status_;
    status_publisher_->publish(msg);

    auto docked_msg = std_msgs::msg::Bool();
    docked_msg.data = is_docked_;
    is_docked_publisher_->publish(docked_msg);

    // if (status_publisher_->get_subscription_count() != last_sub_status_cnt_) {
    //   last_sub_status_cnt_ = status_publisher_->get_subscription_count();
    //   RCLCPP_INFO(this->get_logger(), "Publisher has %d subscribers",
    //               last_sub_status_cnt_);
    //   status_publisher_->publish(msg);
    // }
    // if (current_status_ != last_status_) {
    //   last_status_ = current_status_;
    //   RCLCPP_INFO(this->get_logger(), "Status updated to %s",
    //               current_status_.c_str());
    //   status_publisher_->publish(msg);
    // }

    if (dock_result_ != last_dock_result_) {
      last_dock_result_ = dock_result_;
      auto result_msg = std_msgs::msg::String();
      result_msg.data = dock_result_;
      
      RCLCPP_INFO(this->get_logger(), "Docking result: %s",
                  dock_result_.c_str());
      if(dock_result_.size() > 0)
        result_publisher_->publish(result_msg);
    }
  }
  bool setRobotAction(const std::string action) {
    auto request = std::make_shared<aid_robot_msgs::srv::SetString::Request>();
    request->data = action;
    auto response_callback =
        [action, this](
            rclcpp::Client<aid_robot_msgs::srv::SetString>::SharedFuture future) {
          try {
            auto nested_response = future.get();
            if (nested_response->success) {
              RCLCPP_INFO(this->get_logger(), "Action set to %s",
                          action.c_str());
            } else {
              RCLCPP_ERROR(this->get_logger(), "Failed to set action");
            }
          } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), " : %s", e.what());
          }
        };

    auto result_future = set_robot_action_client_->async_send_request(
        request, response_callback);

    return true;
  }

  bool getRobotPose(geometry_msgs::msg::PoseStamped& pose_out) {
    try {
      const double tf_timeout = this->get_parameter("tf_timeout").as_double();
      auto transform = tf_buffer_->lookupTransform(
          "map", "base_link", this->now(),
          rclcpp::Duration::from_seconds(tf_timeout));

      pose_out.header.frame_id = "map";
      pose_out.header.stamp = this->now();
      pose_out.pose.position.x = transform.transform.translation.x;
      pose_out.pose.position.y = transform.transform.translation.y;
      pose_out.pose.position.z = transform.transform.translation.z;
      pose_out.pose.orientation = transform.transform.rotation;
      return true;
    } catch (const tf2::TransformException& ex) {
      RCLCPP_ERROR(this->get_logger(), "TF lookup failed: %s", ex.what());
      return false;
    }
  }

  bool getCurrentMapIdFastLocked(uint32_t& map_id) {
    auto request = std::make_shared<aid_robot_msgs::srv::GetCurrentMap::Request>();
    if (!get_current_map_id_client_->wait_for_service(std::chrono::duration<double>(
            this->get_parameter("service_timeout").as_double()))) {
      RCLCPP_ERROR(this->get_logger(), "Service get_current_map_id not available");
      return false;
    }
    auto future = get_current_map_id_client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(helper_node_, future,
                                           std::chrono::seconds(5)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(this->get_logger(), "Service get_current_map_id call failed");
      return false;
    }
    auto res = future.get();
    if (!res->success) {
      RCLCPP_ERROR(this->get_logger(), "Service get_current_map_id returned false");
      return false;
    }
    map_id = res->map_id;
    current_map_id_.store(map_id);
    return true;
  }

  void publishDockFeedback(
      const std::string& code,
      const std::string& state,
      double map_match_score,
      bool lidar_dock_visible,
      double lidar_dock_dist,
      const std::string& message) {
    if (!feedback_publisher_) {
      return;
    }
    std_msgs::msg::String fb;
    fb.data = dock_precheck::formatDockFeedbackJson(
        code, state, map_match_score, precheck_cfg_.quality_threshold,
        lidar_dock_visible, lidar_dock_dist, message);
    feedback_publisher_->publish(fb);
    RCLCPP_INFO(this->get_logger(), "[DockFeedback] %s", fb.data.c_str());
  }

  void publishRotateTrigger(bool enable) {
    if (!rotate_trigger_pub_) {
      return;
    }
    std_msgs::msg::Bool msg;
    msg.data = enable;
    rotate_trigger_pub_->publish(msg);
  }

  void getLatestQuality(bool& valid_out, double& score_out) {
    std::lock_guard<std::mutex> lock(precheck_mutex_);
    if (!has_map_quality_) {
      valid_out = false;
      score_out = -1.0;
      return;
    }
    const double age = (this->now() - last_quality_time_).seconds();
    if (age < 0.0 || age > 5.0 || !std::isfinite(latest_map_quality_) || latest_map_quality_ < 0.0) {
      valid_out = false;
      score_out = -1.0;
      return;
    }
    valid_out = true;
    score_out = latest_map_quality_;
  }

  bool getFreshLidarDockDistance(double& dist_out) {
    geometry_msgs::msg::PoseStamped pose_snap;
    {
      std::lock_guard<std::mutex> lock(detected_pose_mutex_);
      if (!has_detected_dock_pose_) {
        dist_out = -1.0;
        return false;
      }
      const double age = (this->now() - last_detected_time_).seconds();
      if (age < 0.0 || age > 2.0) {
        dist_out = -1.0;
        return false;
      }
      pose_snap = latest_detected_dock_pose_;
    }

    const std::string& f = pose_snap.header.frame_id;
    if (f == "base_link" || f == "base_footprint" || f == "laser" || f == "base_scan") {
      dist_out = std::hypot(pose_snap.pose.position.x, pose_snap.pose.position.y);
      return std::isfinite(dist_out) && dist_out <= precheck_cfg_.lidar_dock_max_dist;
    }
    try {
      pose_snap.header.stamp = rclcpp::Time(0);
      auto in_base = tf_buffer_->transform(pose_snap, "base_link", tf2::durationFromSec(0.2));
      dist_out = std::hypot(in_base.pose.position.x, in_base.pose.position.y);
      return std::isfinite(dist_out) && dist_out <= precheck_cfg_.lidar_dock_max_dist;
    } catch (const tf2::TransformException&) {
      dist_out = -1.0;
      return false;
    }
  }

  void handlePreDockRelocTerminal(const std::string& rotate_status, bool timed_out) {
    if (!relocalizing_before_dock_.exchange(false)) {
      return;
    }
    bool quality_valid = false;
    double quality_score = -1.0;
    getLatestQuality(quality_valid, quality_score);
    (void)quality_valid;
    double lidar_dist = -1.0;
    const bool lidar_visible = getFreshLidarDockDistance(lidar_dist);

    const auto outcome = dock_precheck::evaluateRelocOutcome(
        rotate_status, timed_out, quality_score, lidar_visible, lidar_dist, precheck_cfg_);

    if (outcome.action == dock_precheck::RelocOutcomeAction::WAIT) {
      relocalizing_before_dock_.store(true);
      return;
    }

    if (outcome.action == dock_precheck::RelocOutcomeAction::START_DOCK_NORMAL ||
        outcome.action == dock_precheck::RelocOutcomeAction::START_DOCK_FALLBACK_LIDAR) {
      publishDockFeedback(
          outcome.code, outcome.state, quality_score, lidar_visible, lidar_dist, outcome.message);
      pending_start_dock_after_reloc_.store(true);
      return;
    }

    current_status_ = is_charging_ ? "charging" : "undock";
    dock_result_ = outcome.dock_result;
    publishDockFeedback(
        outcome.code, current_status_, quality_score, lidar_visible, lidar_dist, outcome.message);
  }

  void onRotateStatusCallback(const std_msgs::msg::String::SharedPtr msg) {
    if (!relocalizing_before_dock_.load()) {
      return;
    }
    const std::string& st = msg->data;
    if (st == "succeeded" || st == "failed_no_match" || st == "canceled" ||
        st == "rejected_docked" || st == "rejected_estop" ||
        st == "rejected_no_map" || st == "rejected_no_obs") {
      handlePreDockRelocTerminal(st, false);
    }
  }

  bool getDockPoseDetailed(geometry_msgs::msg::PoseStamped& pose, bool& has_map_out) {
    std::lock_guard<std::mutex> lock(helper_node_mutex_);
    uint32_t map_id;
    if (!getCurrentMapIdFastLocked(map_id)) {
      has_map_out = false;
      RCLCPP_ERROR(this->get_logger(), "Failed to get current map ID");
      return false;
    }
    has_map_out = true;

    auto request = std::make_shared<aid_robot_msgs::srv::GetDockPose::Request>();
    request->map_id = map_id;

    if (!get_dock_pose_client_->wait_for_service(std::chrono::duration<double>(
            this->get_parameter("service_timeout").as_double()))) {
      RCLCPP_ERROR(this->get_logger(), "Service get_dock_pose not available");
      return false;
    }

    auto future = get_dock_pose_client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(helper_node_, future,
                                           std::chrono::seconds(5)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(this->get_logger(), "Service get_dock_pose call failed");
      return false;
    }
    auto result = future.get();
    if (!result->success) {
      RCLCPP_ERROR(this->get_logger(), "Service returned failure: %s",
                   result->message.c_str());
      return false;
    }

    pose.pose = result->point;
    pose.header.frame_id = "map";
    return true;
  }

  bool getDockPose(geometry_msgs::msg::PoseStamped& pose) {
    bool has_map = false;
    return getDockPoseDetailed(pose, has_map);
  }

  bool setDockPose(const geometry_msgs::msg::PoseStamped& pose) {
    std::lock_guard<std::mutex> lock(helper_node_mutex_);
    uint32_t map_id;
    if (!getCurrentMapIdFastLocked(map_id)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to get current map ID");
      return false;
    }
    RCLCPP_INFO(this->get_logger(), "Setting dock pose for map %d",
                map_id);

    auto request = std::make_shared<aid_robot_msgs::srv::SetDockPose::Request>();
    request->map_id = map_id;
    request->point = pose.pose;

    if (!set_dock_pose_client_->wait_for_service(std::chrono::duration<double>(
            this->get_parameter("service_timeout").as_double()))) {
      RCLCPP_ERROR(this->get_logger(), "Service set_dock_pose not available");
      return false;
    }

    auto future = set_dock_pose_client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(helper_node_, future,
                                           std::chrono::seconds(5)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(this->get_logger(), "Service set_dock_pose call failed");
      return false;
    }
    auto result = future.get();
    if (!result->success) {
      RCLCPP_ERROR(this->get_logger(), "Service set_dock_pose returned failure: %s",
                   result->message.c_str());
      return false;
    }

    RCLCPP_INFO(this->get_logger(),
                "Successfully saved dock pose for map %d to database: (x=%.4f, y=%.4f, yaw=%.4f rad)",
                map_id, pose.pose.position.x, pose.pose.position.y,
                tf2::getYaw(pose.pose.orientation));
    updateDbDockCache(pose.pose);

    return true;
  }

  bool sendDockGoal(bool allow_charge_recovery_retry) {
    auto goal_msg = std::make_shared<Dock::Goal>();
    if (!getDockPose(goal_msg->dock_pose)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to get dock pose");
      return false;
    }
    updateDbDockCache(goal_msg->dock_pose.pose);
    pending_docking_phase_reloc_.store(false);
    pending_post_dock_reloc_.store(false);
    relocalized_this_dock_session_.store(false);

    goal_msg->navigate_to_staging_pose = true;
    goal_msg->use_dock_id = false;

    current_status_ = "goto_dock_pose";
    dock_start_time_ = this->now();

    auto send_goal_options = rclcpp_action::Client<Dock>::SendGoalOptions();
    send_goal_options.goal_response_callback =
        [this](const GoalHandleDock::SharedPtr& goal_handle) {
          if (!goal_handle) {
            RCLCPP_ERROR(get_logger(), "Goal was rejected by server");
            this->dock_result_ = "dock_failed";
            this->current_status_ = "undock";
          } else {
            RCLCPP_INFO(get_logger(), "Goal accepted by server");
            goal_handle_ = goal_handle;
          }
        };

    send_goal_options.result_callback =
        [this, allow_charge_recovery_retry](
            const GoalHandleDock::WrappedResult& result) {
          if (!goal_handle_ || goal_handle_->get_goal_id() != result.goal_id) {
            if (!goal_handle_ && current_status_ == "goto_dock_pose") {
              RCLCPP_WARN(this->get_logger(),
                          "Result arrived while goal_handle_ was null; resetting goto_dock_pose");
              current_status_ = is_charging_ ? "charging" : "undock";
              dock_result_ = is_charging_ ? "dock_succeeded" : "dock_failed";
            } else {
              RCLCPP_WARN(this->get_logger(),
                          "Ignoring result from a stale docking goal");
            }
            return;
          }

          if (result.code == rclcpp_action::ResultCode::SUCCEEDED &&
              result.result != nullptr && !result.result->success &&
              result.result->error_code == Dock::Result::FAILED_TO_CHARGE &&
              !is_charging_ && allow_charge_recovery_retry) {
            RCLCPP_WARN(
                this->get_logger(),
                "Dock finished without charging, clearing stale dock state and retrying once");
            goal_handle_.reset();
            current_status_ = "undock";

            if (!Undock()) {
              RCLCPP_ERROR(this->get_logger(),
                           "Failed to clear stale dock state before retry");
              this->dock_result_ = "dock_failed";
              return;
            }

            if (!sendDockGoal(false)) {
              this->current_status_ = "undock";
              this->dock_result_ = "dock_failed";
            }
            return;
          }

          if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
            this->dock_result_ = "dock_failed";
            this->current_status_ = "undock";
            goal_handle_.reset();
            return;
          }
          if (result.result == nullptr) {
            this->dock_result_ = "dock_failed";
            this->current_status_ = "undock";
            goal_handle_.reset();
            return;
          }

          if (result.result->success == false) {
            this->current_status_ = "undock";
            if (result.result->error_code ==
                Dock::Result::FAILED_TO_DETECT_DOCK) {
              this->dock_result_ = "detect_dock_failed";
            } else {
              this->dock_result_ = "dock_failed";
            }
            goal_handle_.reset();
            return;
          }
          this->dock_result_ = "dock_succeeded";
          this->current_status_ = "charging";
          this->is_docked_ = true;
          this->dock_succeeded_time_ = this->now();
          this->pending_post_dock_reloc_.store(true);
          goal_handle_.reset();
        };

    dock_action_client_->async_send_goal(*goal_msg, send_goal_options);
    return true;
  }

  void handleSetDockPoseService(
      const std::shared_ptr<aid_robot_msgs::srv::SetString::Request> request,
      std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response) {
    struct ScopeReset {
      std::atomic<bool>& flag;
      explicit ScopeReset(std::atomic<bool>& f) : flag(f) { flag.store(true); }
      ~ScopeReset() { flag.store(false); }
    } setting_guard(is_setting_dock_pose_);

    if (goal_handle_ || current_status_ == "goto_dock_pose") {
      response->success = false;
      response->message = "Another docking request is already active";
      return;
    }

    last_dock_result_ = "";
    dock_result_ = "";

    const std::string req_cmd = (request != nullptr) ? request->data : "";
    const bool force_lidar = (req_cmd == "set_dock_pose_lidar");
    const bool force_charging = (req_cmd == "set_dock_pose_charging");
    const bool currently_charging = is_charging_ || (current_status_ == "charging");

    // Case 1: Robot is physically on dock charging (or forced charging mode)
    if ((currently_charging && !force_lidar) || force_charging) {
      RCLCPP_INFO(this->get_logger(),
                  "[SetDockPose] Mode: ON-DOCK CHARGING. Robot is currently on charger (L_rear=%.3fm)",
                  rear_charging_contact_offset_);
      geometry_msgs::msg::PoseStamped current_robot_pose;
      if (!getRobotPose(current_robot_pose)) {
        response->success = false;
        response->message = "Failed to get current robot pose in map frame";
        this->dock_result_ = "set_dock_pose_failed";
        return;
      }

      const double yaw_r = tf2::getYaw(current_robot_pose.pose.orientation);
      double yaw_dock = yaw_r + M_PI;
      while (yaw_dock > M_PI) yaw_dock -= 2.0 * M_PI;
      while (yaw_dock < -M_PI) yaw_dock += 2.0 * M_PI;

      geometry_msgs::msg::PoseStamped dock_pose_map;
      dock_pose_map.header.frame_id = "map";
      dock_pose_map.header.stamp = this->now();
      dock_pose_map.pose.position.x = current_robot_pose.pose.position.x - rear_charging_contact_offset_ * std::cos(yaw_r);
      dock_pose_map.pose.position.y = current_robot_pose.pose.position.y - rear_charging_contact_offset_ * std::sin(yaw_r);
      dock_pose_map.pose.position.z = current_robot_pose.pose.position.z;
      dock_pose_map.pose.orientation.x = 0.0;
      dock_pose_map.pose.orientation.y = 0.0;
      dock_pose_map.pose.orientation.z = std::sin(yaw_dock * 0.5);
      dock_pose_map.pose.orientation.w = std::cos(yaw_dock * 0.5);

      if (!setDockPose(dock_pose_map)) {
        response->success = false;
        response->message = "Failed to save dock pose to database";
        this->dock_result_ = "set_dock_pose_failed";
        return;
      }

      this->dock_result_ = "set_dock_pose_succeeded";
      this->current_status_ = "charging";
      this->is_docked_ = true;
      response->success = true;
      response->message = "Successfully set dock pose from on-dock charging robot: (x=" +
        std::to_string(dock_pose_map.pose.position.x) + ", y=" +
        std::to_string(dock_pose_map.pose.position.y) + ", yaw=" +
        std::to_string(yaw_dock) + " rad)";
      RCLCPP_INFO(this->get_logger(), "[SetDockPose] %s", response->message.c_str());
      return;
    }

    // Case 2: Robot is in front of dock, calibrate using 2D LiDAR reflector detection
    RCLCPP_INFO(this->get_logger(),
                "[SetDockPose] Mode: 2D LIDAR REFLECTOR DETECTION. Checking detection samples...");

    std::vector<geometry_msgs::msg::PoseStamped> valid_samples;
    {
      std::lock_guard<std::mutex> lock(detected_pose_mutex_);
      rclcpp::Time now_t = this->now();
      for (const auto& p : detected_poses_history_) {
        if ((now_t - p.header.stamp).seconds() < 2.0) {
          valid_samples.push_back(p);
        }
      }
    }

    // If history does not yet have enough fresh samples, wait briefly (up to 1.0s)
    if (valid_samples.size() < 3) {
      rclcpp::Time start_wait = this->now();
      while ((this->now() - start_wait).seconds() < 1.0) {
        {
          std::lock_guard<std::mutex> lock(detected_pose_mutex_);
          if (has_detected_dock_pose_ && (this->now() - last_detected_time_).seconds() < 0.6 && detected_poses_history_.size() >= 3) {
            break;
          }
        }
        rclcpp::sleep_for(std::chrono::milliseconds(30));
      }
      valid_samples.clear();
      {
        std::lock_guard<std::mutex> lock(detected_pose_mutex_);
        rclcpp::Time now_t = this->now();
        for (const auto& p : detected_poses_history_) {
          if ((now_t - p.header.stamp).seconds() < 2.0) {
            valid_samples.push_back(p);
          }
        }
      }
    }

    if (valid_samples.empty()) {
      RCLCPP_ERROR(this->get_logger(),
                   "[SetDockPose] Failed: Robot is not charging and LiDAR does not detect dock reflectors");
      response->success = false;
      response->message = "Failed: Robot is not charging and LiDAR does not detect dock reflectors (ensure robot faces dock within 0.3~2.5m)";
      this->dock_result_ = "set_dock_pose_failed";
      return;
    }

    // Look up TF from sensor frame to map ONCE (instant, <1ms)
    geometry_msgs::msg::TransformStamped tf_stamped;
    try {
      tf_stamped = tf_buffer_->lookupTransform(
          "map", valid_samples.back().header.frame_id, rclcpp::Time(0),
          rclcpp::Duration::from_seconds(0.2));
    } catch (const tf2::TransformException& ex) {
      RCLCPP_ERROR(this->get_logger(), "[SetDockPose] Failed: TF transform from %s to map failed: %s",
                   valid_samples.back().header.frame_id.c_str(), ex.what());
      response->success = false;
      response->message = "Failed: TF transform from " + valid_samples.back().header.frame_id + " to map failed";
      this->dock_result_ = "set_dock_pose_failed";
      return;
    }

    std::vector<geometry_msgs::msg::PoseStamped> map_samples;
    for (const auto& sample : valid_samples) {
      geometry_msgs::msg::PoseStamped p_map;
      tf2::doTransform(sample, p_map, tf_stamped);
      map_samples.push_back(p_map);
    }

    if (map_samples.empty()) {
      RCLCPP_ERROR(this->get_logger(), "[SetDockPose] Failed: TF transform from %s to map failed",
                   valid_samples[0].header.frame_id.c_str());
      response->success = false;
      response->message = "Failed: TF transform from " + valid_samples[0].header.frame_id + " to map failed";
      this->dock_result_ = "set_dock_pose_failed";
      return;
    }

    // Average position and circular average for yaw
    double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
    double sum_sin = 0.0, sum_cos = 0.0;
    for (const auto& p : map_samples) {
      sum_x += p.pose.position.x;
      sum_y += p.pose.position.y;
      sum_z += p.pose.position.z;
      const double yaw_i = tf2::getYaw(p.pose.orientation);
      sum_sin += std::sin(yaw_i);
      sum_cos += std::cos(yaw_i);
    }
    const double cnt = static_cast<double>(map_samples.size());
    geometry_msgs::msg::PoseStamped averaged_dock_pose;
    averaged_dock_pose.header.frame_id = "map";
    averaged_dock_pose.header.stamp = this->now();
    averaged_dock_pose.pose.position.x = sum_x / cnt;
    averaged_dock_pose.pose.position.y = sum_y / cnt;
    averaged_dock_pose.pose.position.z = sum_z / cnt;
    const double avg_yaw = std::atan2(sum_sin, sum_cos);
    averaged_dock_pose.pose.orientation.x = 0.0;
    averaged_dock_pose.pose.orientation.y = 0.0;
    averaged_dock_pose.pose.orientation.z = std::sin(avg_yaw * 0.5);
    averaged_dock_pose.pose.orientation.w = std::cos(avg_yaw * 0.5);

    if (!setDockPose(averaged_dock_pose)) {
      response->success = false;
      response->message = "Failed to save detected dock pose to database";
      this->dock_result_ = "set_dock_pose_failed";
      return;
    }

    this->dock_result_ = "set_dock_pose_succeeded";
    response->success = true;
    response->message = "Successfully set dock pose from LiDAR reflector detection (x=" +
      std::to_string(averaged_dock_pose.pose.position.x) + ", y=" +
      std::to_string(averaged_dock_pose.pose.position.y) + ", yaw=" +
      std::to_string(avg_yaw) + " rad, " + std::to_string(map_samples.size()) + " frames averaged)";
    RCLCPP_INFO(this->get_logger(), "[SetDockPose] %s", response->message.c_str());
  }

  void handleUndockService(
      const std::shared_ptr<aid_robot_msgs::srv::SetString::Request>,
      std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response) {
    if (!is_docked_ && !is_charging_) {
      RCLCPP_WARN(this->get_logger(),
                  "Undock requested while robot is not registered as docked (status: %s, is_charging: %d), proceeding anyway per explicit command",
                  current_status_.c_str(), is_charging_);
    }
    if (relocalizing_before_dock_.exchange(false)) {
      publishRotateTrigger(false);
    }
    pending_start_dock_after_reloc_.store(false);
    if (goal_handle_) {
      try {
        auto future_cancel = dock_action_client_->async_cancel_goal(goal_handle_);
        (void)future_cancel;
      } catch (const rclcpp_action::exceptions::UnknownGoalHandleError&) {
        RCLCPP_WARN(get_logger(),
                    "Docking goal already reached a terminal state before undocking");
      }
      goal_handle_.reset();
    }
    response->success = Undock();
    if (response->success) {
      is_docked_ = false;
      current_status_ = "undock";
      response->message = "Undocked successfully";
    } else {
      response->message = "Undock failed or timed out";
    }

  }

  void handleCancelDockService(
      std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response) {
    if (relocalizing_before_dock_.exchange(false)) {
      pending_start_dock_after_reloc_.store(false);
      publishRotateTrigger(false);
      current_status_ = is_charging_ ? "charging" : "undock";
      dock_result_ = "dock_canceled";
      bool q_valid = false;
      double q_score = -1.0;
      getLatestQuality(q_valid, q_score);
      (void)q_valid;
      publishDockFeedback("CANCELED", current_status_, q_score, false, -1.0,
                          "CANCELED: 已取消回充前重定位");
      response->success = true;
      response->message = "Pre-dock relocalization canceled";
      return;
    }

    if (!goal_handle_) {
      if (current_status_ == "goto_dock_pose") {
        RCLCPP_WARN(get_logger(), "Clearing stale goto_dock_pose state with null goal_handle");
        current_status_ = is_charging_ ? "charging" : "undock";
        dock_result_ = "dock_canceled";
        response->success = true;
        response->message = "Cleared stale docking state";
        return;
      }
      response->success = false;
      response->message = "No active docking goal";
      return;
    }

    try {
      auto future_cancel = dock_action_client_->async_cancel_goal(goal_handle_);
      (void)future_cancel;
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError&) {
      RCLCPP_WARN(get_logger(), "Docking goal already reached a terminal state");
    }

    goal_handle_.reset();
    response->success = true;
    response->message = "Docking canceled";
    current_status_ = "undock";
  }

  void handleDockService(
      std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response) {
    const bool busy =
        (goal_handle_ != nullptr) ||
        (current_status_ == "goto_dock_pose") ||
        relocalizing_before_dock_.load() ||
        pending_start_dock_after_reloc_.load();

    bool has_map = false;
    bool has_dock_pose = false;
    if (!busy) {
      geometry_msgs::msg::PoseStamped probe_pose;
      has_dock_pose = getDockPoseDetailed(probe_pose, has_map);
    }

    bool quality_valid = false;
    double quality_score = -1.0;
    getLatestQuality(quality_valid, quality_score);
    double lidar_dist = -1.0;
    const bool lidar_visible = getFreshLidarDockDistance(lidar_dist);

    dock_precheck::Input pre_in;
    pre_in.has_map = has_map;
    pre_in.has_dock_pose = has_dock_pose;
    pre_in.is_busy = busy;
    pre_in.quality_valid = quality_valid;
    pre_in.quality_score = quality_score;
    pre_in.lidar_dock_visible = lidar_visible;
    pre_in.lidar_dock_dist = lidar_dist;

    const auto decision = dock_precheck::evaluateDockPrecheck(pre_in, precheck_cfg_);
    if (!decision.service_success) {
      publishDockFeedback(
          decision.code, decision.state, quality_score, lidar_visible, lidar_dist,
          decision.message);
      response->success = false;
      response->message = decision.message;
      return;
    }

    if (!dock_action_client_->wait_for_action_server(std::chrono::seconds(5))) {
      response->success = false;
      response->message = "Dock action server not available";
      return;
    }

    if (decision.action == dock_precheck::Action::START_RELOCALIZATION) {
      relocalizing_before_dock_.store(true);
      reloc_before_dock_start_time_ = this->now();
      current_status_ = "relocalizing_before_dock";
      publishDockFeedback(
          decision.code, decision.state, quality_score, lidar_visible, lidar_dist,
          decision.message);
      publishRotateTrigger(true);
      response->success = true;
      response->message = decision.message;
      return;
    }

    publishDockFeedback(
        decision.code, decision.state, quality_score, lidar_visible, lidar_dist,
        decision.message);

    if (!sendDockGoal(true)) {
      response->success = false;
      response->message = "Failed to send docking goal";
      return;
    }

    response->success = true;
    response->message = decision.message;
  }

  bool Undock() {
    std::lock_guard<std::mutex> lock(helper_node_mutex_);
    namespace dp = robot_bringup::dock_policy;

    // Every branch below is decided by dp::ClassifyUndockCall, so the pass/fail
    // and "must cancel" rules are exercised by tests/regression/
    // test_dock_outcome_policy.cpp instead of only by review.
    const bool server_available = undock_action_client_->wait_for_action_server(std::chrono::seconds(5));

    bool goal_send_answered = false;
    bool goal_accepted = false;
    bool result_answered = false;
    dp::UndockResultView view{false, false, false};
    rclcpp_action::ClientGoalHandle<UndockRobot>::SharedPtr goal_handle;

    if (server_available) {
      auto goal_msg = UndockRobot::Goal();
      goal_msg.dock_type = "";
      auto future_goal_handle = undock_action_client_->async_send_goal(goal_msg);
      goal_send_answered = rclcpp::spin_until_future_complete(
        helper_node_, future_goal_handle, std::chrono::seconds(5)) ==
        rclcpp::FutureReturnCode::SUCCESS;
      if (goal_send_answered) {
        goal_handle = future_goal_handle.get();
        goal_accepted = goal_handle != nullptr;
      }
      if (goal_accepted) {
        auto future_result = undock_action_client_->async_get_result(goal_handle);
        result_answered = rclcpp::spin_until_future_complete(
          helper_node_, future_result, std::chrono::seconds(35)) ==
          rclcpp::FutureReturnCode::SUCCESS;
        if (result_answered) {
          auto wrapped_result = future_result.get();
          const bool has_result = wrapped_result.result != nullptr;
          view = dp::UndockResultView{
            wrapped_result.code == rclcpp_action::ResultCode::SUCCEEDED,
            has_result,
            has_result && wrapped_result.result->success};
        }
      }
    }

    const dp::UndockDecision decision = dp::ClassifyUndockCall(dp::UndockCallView{
      server_available, goal_send_answered, goal_accepted, result_answered, view});

    // "We stopped waiting" is not "the robot stopped undocking". If a goal is
    // live when we give up, cancel it explicitly before reporting failure.
    if (decision.cancel_goal && goal_handle) {
      auto future_cancel = undock_action_client_->async_cancel_goal(goal_handle);
      const auto cancel_rc = rclcpp::spin_until_future_complete(
        helper_node_, future_cancel, std::chrono::seconds(2));
      RCLCPP_WARN(helper_node_->get_logger(),
        "Undock %s: goal still live, cancel requested (%s)",
        dp::UndockStageLabel(decision.stage),
        cancel_rc == rclcpp::FutureReturnCode::SUCCESS ? "answered" : "no answer");
    }

    if (decision.success) {
      RCLCPP_INFO(helper_node_->get_logger(), "Undock succeeded (%s)",
        dp::UndockStageLabel(decision.stage));
      current_status_ = "undock";
      return true;
    }
    RCLCPP_WARN(helper_node_->get_logger(), "Undock failed (stage=%s)",
      dp::UndockStageLabel(decision.stage));
    return false;
  }

  void handleCmdDockService(
      const std::shared_ptr<aid_robot_msgs::srv::SetString::Request> request,
      std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response) {
      // // 等待定位可信，最多重试 10 次，每次间隔 100ms
      // for (int i = 0; i < 10; i++) {
      //   if (localization_trusted_) break;
      //   usleep(1e5);
      // }
      // if (!localization_trusted_) {
      //   response->success = false;
      //   response->message = "502 Current localization is not trusted";
      //   return;
      // }
    dock_result_ = "";
    if (request->data == "set_dock_pose" || request->data == "detect_set_dock_pose" ||
        request->data == "set_dock_pose_charging" || request->data == "set_dock_pose_lidar") {
      handleSetDockPoseService(request, response);
      return;
    } else if (request->data == "dock" || request->data == "home_dock" || request->data == "auto_dock") {
      handleDockService(response);
      return;
    } else if (request->data == "undock") {
      handleUndockService(nullptr, response);
      return;
    } else if (request->data == "cancel_dock") {
      handleCancelDockService(response);
      return;
    } else {
      response->success = false;
      response->message = "Invalid command";
      return;
    }
  }
};

}  // namespace robot_bringup

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robot_bringup::DockServiceServer>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
