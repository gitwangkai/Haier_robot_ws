#include "robot_bringup/map_utils.hpp"
#include "aid_robot_msgs/msg/localization_confidence.hpp"
#include "aid_robot_msgs/srv/get_dock_pose.hpp"
#include "aid_robot_msgs/srv/relocalize.hpp"
#include "aid_robot_msgs/srv/set_dock_pose.hpp"
#include "aid_robot_msgs/srv/set_string.hpp"
#include "opennav_docking_msgs/action/dock_robot.hpp"
#include "opennav_docking_msgs/action/undock_robot.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"

#include <deque>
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
    this->declare_parameter<double>("rear_charging_contact_offset", 0.20);
    this->declare_parameter<std::string>("detected_dock_pose_topic", "detected_dock_pose");
    this->declare_parameter<bool>("dock_anchor_enabled", true);
    this->declare_parameter<double>("dock_anchor_stable_sec", 2.0);
    this->declare_parameter<double>("dock_anchor_dist_threshold", 0.15);
    this->declare_parameter<double>("dock_anchor_yaw_threshold_deg", 5.0);

    charging_threshold_ = this->get_parameter("charging_threshold").as_double();
    rear_charging_contact_offset_ = this->get_parameter("rear_charging_contact_offset").as_double();
    std::string detected_dock_pose_topic = this->get_parameter("detected_dock_pose_topic").as_string();
    dock_anchor_enabled_ = this->get_parameter("dock_anchor_enabled").as_bool();
    dock_anchor_stable_sec_ = this->get_parameter("dock_anchor_stable_sec").as_double();
    dock_anchor_dist_threshold_ = this->get_parameter("dock_anchor_dist_threshold").as_double();
    dock_anchor_yaw_threshold_rad_ =
        this->get_parameter("dock_anchor_yaw_threshold_deg").as_double() * M_PI / 180.0;
    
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
        static bool if_first_battery_state = true;
        is_charging_ = state->charge > charging_threshold_;
        
        if(is_charging_ && if_first_battery_state) {
          is_docked_ = true;
          if_first_battery_state = false;
        }
        // Update current_status_ based on battery state
        if (is_charging_ && current_status_ != "goto_dock_pose") {
          // If charging detected and not actively docking, update status to charging
          if (current_status_ == "undock" || current_status_ == "charging") {
            current_status_ = "charging";
          }
        } else if (!is_charging_ && current_status_ == "charging") {
          // If not charging but status is charging, update to undock
          current_status_ = "undock";
        }
      });  
    set_dock_pose_service_ = create_service<aid_robot_msgs::srv::SetString>(
        "detect_set_dock_pose",
        std::bind(&DockServiceServer::handleSetDockPoseService, this,
                  std::placeholders::_1, std::placeholders::_2));
    set_robot_action_client_ =
        this->create_client<aid_robot_msgs::srv::SetString>("set_action_srv");
    relocalize_client_ =
        this->create_client<aid_robot_msgs::srv::Relocalize>("relocalize");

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
        });

    // Create action and service clients
    dock_action_client_ =
        rclcpp_action::create_client<Dock>(this, "dock_robot");
    // undock_action_client_ =
    //     rclcpp_action::create_client<Undock>(this, "undock_robot");
    status_publisher_ =
        this->create_publisher<std_msgs::msg::String>("dock_state", 10);
    result_publisher_ =
        this->create_publisher<std_msgs::msg::String>("dock_result", 10);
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
  rclcpp::Client<aid_robot_msgs::srv::Relocalize>::SharedPtr relocalize_client_;
  bool dock_anchor_enabled_ = true;
  double dock_anchor_stable_sec_ = 2.0;
  double dock_anchor_dist_threshold_ = 0.15;
  double dock_anchor_yaw_threshold_rad_ = 5.0 * M_PI / 180.0;
  bool dock_anchor_done_this_charge_ = false;
  rclcpp::Time charging_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time uncharged_since_{0, 0, RCL_ROS_TIME};
  bool charging_timer_active_ = false;
  bool uncharged_timer_active_ = false;
  rclcpp::Service<aid_robot_msgs::srv::SetString>::SharedPtr
      set_dock_pose_service_;
  rclcpp_action::Client<Dock>::SharedPtr dock_action_client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr result_publisher_;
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
  bool localization_trusted_ = false;
  // Tracks whether the robot is physically on the dock since the last
  // successful dock. Set true on dock success, cleared only when an undock
  // action actually completes. Not affected by transient battery state flips,
  // so undock remains callable while the robot is still on the dock.
  bool is_docked_ = false;

  double rear_charging_contact_offset_ = 0.20;
  std::mutex detected_pose_mutex_;
  geometry_msgs::msg::PoseStamped latest_detected_dock_pose_;
  rclcpp::Time last_detected_time_{0, 0, RCL_ROS_TIME};
  bool has_detected_dock_pose_ = false;
  std::deque<geometry_msgs::msg::PoseStamped> detected_poses_history_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr detected_dock_pose_sub_;
  
  void evaluateDockWatchdog() {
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
    if (terminal || elapsed > 270.0) {
      RCLCPP_WARN(
          this->get_logger(),
          "[DockWatchdog] Docking goal %s (status=%d, elapsed=%.1fs); auto-recovering state",
          terminal ? "already terminal" : "exceeded 270s watchdog",
          static_cast<int>(st), elapsed);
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

    evaluateDockAnchorCalibration();
  }

  // 第三层：充电桩天然锚点校准 —— 每次稳定入桩充电后检查定位偏差，超阈值自动归零累积漂移
  void evaluateDockAnchorCalibration() {
    if (!dock_anchor_enabled_) {
      return;
    }
    const auto now = this->now();
    if (is_charging_ && current_status_ != "goto_dock_pose") {
      uncharged_timer_active_ = false;
      if (!charging_timer_active_) {
        charging_since_ = now;
        charging_timer_active_ = true;
      }
      if (!dock_anchor_done_this_charge_ &&
          (now - charging_since_).seconds() >= dock_anchor_stable_sec_) {
        dock_anchor_done_this_charge_ = true;

        geometry_msgs::msg::PoseStamped dock_pose;
        if (!getDockPose(dock_pose)) {
          RCLCPP_WARN(this->get_logger(),
                      "[DockAnchor] On charger but no saved dock_pose; skipping anchor calibration");
          return;
        }

        const double yaw_dock = tf2::getYaw(dock_pose.pose.orientation);
        double expected_yaw = yaw_dock + M_PI;
        while (expected_yaw > M_PI) expected_yaw -= 2.0 * M_PI;
        while (expected_yaw < -M_PI) expected_yaw += 2.0 * M_PI;
        const double expected_x =
            dock_pose.pose.position.x + rear_charging_contact_offset_ * std::cos(expected_yaw);
        const double expected_y =
            dock_pose.pose.position.y + rear_charging_contact_offset_ * std::sin(expected_yaw);

        bool need_anchor = !localization_trusted_;
        double dist_err = 0.0;
        double yaw_err = 0.0;
        geometry_msgs::msg::PoseStamped cur_pose;
        if (getRobotPose(cur_pose)) {
          dist_err = std::hypot(cur_pose.pose.position.x - expected_x,
                                cur_pose.pose.position.y - expected_y);
          yaw_err = tf2::getYaw(cur_pose.pose.orientation) - expected_yaw;
          while (yaw_err > M_PI) yaw_err -= 2.0 * M_PI;
          while (yaw_err < -M_PI) yaw_err += 2.0 * M_PI;
          if (dist_err > dock_anchor_dist_threshold_ ||
              std::abs(yaw_err) > dock_anchor_yaw_threshold_rad_) {
            need_anchor = true;
          }
        } else {
          need_anchor = true;
        }

        if (!need_anchor) {
          RCLCPP_INFO(this->get_logger(),
                      "[DockAnchor] Localization within tolerance on dock (dist=%.3fm, yaw=%.1fdeg)",
                      dist_err, yaw_err * 180.0 / M_PI);
          return;
        }

        if (!relocalize_client_->service_is_ready()) {
          RCLCPP_WARN(this->get_logger(),
                      "[DockAnchor] /relocalize service not ready; cannot calibrate on dock");
          return;
        }

        auto req = std::make_shared<aid_robot_msgs::srv::Relocalize::Request>();
        req->mode = aid_robot_msgs::srv::Relocalize::Request::MODE_DOCK_ANCHOR;
        req->allow_spin = false;
        req->blocking = false;
        RCLCPP_WARN(this->get_logger(),
                    "[DockAnchor] Drift detected on charger (trusted=%s, dist=%.3fm, yaw=%.1fdeg); "
                    "triggering /relocalize MODE_DOCK_ANCHOR",
                    localization_trusted_ ? "true" : "false",
                    dist_err, yaw_err * 180.0 / M_PI);
        relocalize_client_->async_send_request(
            req,
            [this](rclcpp::Client<aid_robot_msgs::srv::Relocalize>::SharedFuture fut) {
              try {
                const auto resp = fut.get();
                RCLCPP_INFO(this->get_logger(),
                            "[DockAnchor] /relocalize response: success=%s code=%u msg=%s",
                            resp->success ? "true" : "false",
                            resp->result_code, resp->message.c_str());
              } catch (const std::exception &e) {
                RCLCPP_WARN(this->get_logger(),
                            "[DockAnchor] /relocalize call error: %s", e.what());
              }
            });
      }
    } else if (!is_charging_) {
      charging_timer_active_ = false;
      if (!uncharged_timer_active_) {
        uncharged_since_ = now;
        uncharged_timer_active_ = true;
      }
      if (dock_anchor_done_this_charge_ &&
          (now - uncharged_since_).seconds() >= 3.0) {
        dock_anchor_done_this_charge_ = false;
      }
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

  bool getDockPose(geometry_msgs::msg::PoseStamped& pose) {
    uint32_t map_id;
    if (!GetCurrentMapId(map_id)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to get current map ID");
      return false;
    }
    auto node = std::make_shared<rclcpp::Node>("get_dock_pose_client_node");
    auto get_dock_pose_client =
        node->create_client<aid_robot_msgs::srv::GetDockPose>("get_dock_pose");

    auto request = std::make_shared<aid_robot_msgs::srv::GetDockPose::Request>();
    request->map_id = map_id;

    if (!get_dock_pose_client->wait_for_service(std::chrono::duration<double>(
            this->get_parameter("service_timeout").as_double()))) {
      RCLCPP_ERROR(this->get_logger(), "Service not available");
      return false;
    }

    auto future = get_dock_pose_client->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node, future,
                                           std::chrono::seconds(5)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(this->get_logger(), "Service call failed");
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

  bool setDockPose(const geometry_msgs::msg::PoseStamped& pose) {
    uint32_t map_id;
    if (!GetCurrentMapId(map_id)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to get current map ID");
      return false;
    }
    RCLCPP_INFO(this->get_logger(), "Setting dock pose for map %d",
                map_id);
    auto node = std::make_shared<rclcpp::Node>("set_dock_pose_client_node");
    auto set_dock_pose_client =
        node->create_client<aid_robot_msgs::srv::SetDockPose>("set_dock_pose");

    auto request = std::make_shared<aid_robot_msgs::srv::SetDockPose::Request>();
    request->map_id = map_id;
    request->point = pose.pose;

    if (!set_dock_pose_client->wait_for_service(std::chrono::duration<double>(
            this->get_parameter("service_timeout").as_double()))) {
      RCLCPP_ERROR(this->get_logger(), "Service set_dock_pose not available");
      return false;
    }

    auto future = set_dock_pose_client->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node, future,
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

    return true;
  }

  bool sendDockGoal(bool allow_charge_recovery_retry) {
    auto goal_msg = std::make_shared<Dock::Goal>();
    if (!getDockPose(goal_msg->dock_pose)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to get dock pose");
      return false;
    }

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
          goal_handle_.reset();
        };

    dock_action_client_->async_send_goal(*goal_msg, send_goal_options);
    return true;
  }

  void handleSetDockPoseService(
      const std::shared_ptr<aid_robot_msgs::srv::SetString::Request> request,
      std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response) {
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
    // P0-2：脱桩前立即切换并发布 dock_state="undocking"，让重定位状态机感知脱桩互斥
    const std::string prev_status = current_status_;
    current_status_ = "undocking";
    {
      std_msgs::msg::String state_msg;
      state_msg.data = current_status_;
      status_publisher_->publish(state_msg);
    }

    response->success = Undock();
    if (response->success) {
      is_docked_ = false;
      current_status_ = "undock";
      response->message = "Undocked successfully";
    } else {
      current_status_ = is_charging_ ? "charging" : prev_status;
      response->message = "Undock failed or timed out";
    }
    {
      std_msgs::msg::String state_msg;
      state_msg.data = current_status_;
      status_publisher_->publish(state_msg);
    }

  }

  void handleCancelDockService(
      std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response) {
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
    if (goal_handle_ || current_status_ == "goto_dock_pose") {
      response->success = false;
      response->message = "Docking request is already active";
      return;
    }

    if (!dock_action_client_->wait_for_action_server(std::chrono::seconds(5))) {
      response->success = false;
      response->message = "Dock action server not available";
      return;
    }

    geometry_msgs::msg::PoseStamped dock_pose;
    if (!getDockPose(dock_pose)) {
      response->success = false;
      response->message = "Failed to get dock pose";
      return;
    }

    if (!sendDockGoal(true)) {
      response->success = false;
      response->message = "Failed to send docking goal";
      return;
    }

    response->success = true;
    response->message = "Docking initiated";
  }

  bool Undock() {
    auto node2 = std::make_shared<rclcpp::Node>("client_node");
    auto client = rclcpp_action::create_client<UndockRobot>(node2, "undock_robot");
    if (!client->wait_for_action_server(std::chrono::seconds(5))) {
      RCLCPP_ERROR(node2->get_logger(), "Action server not available after waiting");
      return false;
    }
    auto goal_msg = UndockRobot::Goal();
    goal_msg.dock_type = "";
    auto future_goal_handle = client->async_send_goal(goal_msg);
    if (rclcpp::spin_until_future_complete(
        node2, future_goal_handle, std::chrono::seconds(5)) == rclcpp::FutureReturnCode::SUCCESS)
    {
      auto goal_handle = future_goal_handle.get();
      if (!goal_handle) {
        RCLCPP_ERROR(node2->get_logger(), "Undock goal rejected by server");
        return false;
      }
      auto future_result = client->async_get_result(goal_handle);
      if (rclcpp::spin_until_future_complete(
          node2, future_result, std::chrono::seconds(35)) == rclcpp::FutureReturnCode::SUCCESS)
      {
        auto wrapped_result = future_result.get();
        if (wrapped_result.code == rclcpp_action::ResultCode::SUCCEEDED &&
            wrapped_result.result != nullptr && wrapped_result.result->success)
        {
          RCLCPP_INFO(node2->get_logger(), "Undock succeeded");
          current_status_ = "undock";
          return true;
        } else {
          RCLCPP_WARN(node2->get_logger(), "Undock failed or returned false");
          return false;
        }
      } else {
        RCLCPP_WARN(node2->get_logger(), "Undock timed out waiting for action result");
        return false;
      }
    } else {
      return false;
    }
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
