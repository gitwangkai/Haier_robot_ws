#include "robot_bringup/map_utils.hpp"
#include "aid_robot_msgs/msg/localization_confidence.hpp"
#include "aid_robot_msgs/srv/get_dock_pose.hpp"
#include "aid_robot_msgs/srv/set_dock_pose.hpp"
#include "aid_robot_msgs/srv/set_string.hpp"
#include "opennav_docking_msgs/action/dock_robot.hpp"
#include "opennav_docking_msgs/action/undock_robot.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/utils.h"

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
    
    charging_threshold_ = this->get_parameter("charging_threshold").as_double();
    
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
  
  void timer_publish() {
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

    geometry_msgs::msg::PoseStamped set_pose = pose;
    const double backward_projection = 0.5;
    const double yaw = tf2::getYaw(pose.pose.orientation);
    set_pose.pose.position.x += cos(yaw) * backward_projection;
    set_pose.pose.position.y += sin(yaw) * backward_projection;

    request->point = set_pose.pose;

    if (!set_dock_pose_client->wait_for_service(std::chrono::duration<double>(
            this->get_parameter("service_timeout").as_double()))) {
      RCLCPP_ERROR(this->get_logger(), "Service not available");
      return false;
    }

    auto future = set_dock_pose_client->async_send_request(request);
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
            RCLCPP_WARN(this->get_logger(),
                        "Ignoring result from a stale docking goal");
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
      const std::shared_ptr<aid_robot_msgs::srv::SetString::Request>,
      std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response) {
    if (goal_handle_ || current_status_ == "goto_dock_pose") {
      response->success = false;
      response->message = "Another docking request is already active";
      return;
    }

    geometry_msgs::msg::PoseStamped current_pose;
    last_dock_result_ = "";
    dock_result_ = "";
    if (getRobotPose(current_pose) == false) {
      response->success = false;
      response->message = "Failed to get current robot pose";
      return;
    }
    if (!dock_action_client_->wait_for_action_server(std::chrono::seconds(5))) {
      response->success = false;
      response->message = "Action server not available";
      return;
    }
    current_status_ = "goto_dock_pose";

    auto goal_msg = Dock::Goal();
    goal_msg.dock_pose = current_pose;
    goal_msg.navigate_to_staging_pose = false;
    goal_msg.use_dock_id = false;

    auto send_goal_options = rclcpp_action::Client<Dock>::SendGoalOptions();

    send_goal_options.goal_response_callback =
        [this](const GoalHandleDock::SharedPtr& goal_handle) {
          if (!goal_handle) {
            RCLCPP_ERROR(get_logger(), "Goal was rejected by server");
            this->dock_result_ = "set_dock_pose_failed";
            this->current_status_ = "undock";
          } else {
            RCLCPP_INFO(get_logger(), "Goal accepted by server");
            goal_handle_ = goal_handle;
          }
        };

    send_goal_options.result_callback =
        [this](const GoalHandleDock::WrappedResult& result) {
          if (!goal_handle_ || goal_handle_->get_goal_id() != result.goal_id) {
            RCLCPP_WARN(this->get_logger(),
                        "Ignoring result from a stale set-dock-pose goal");
            return;
          }

          std_msgs::msg::String result_topic_msg;
          if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            geometry_msgs::msg::PoseStamped current_pose;
            if (!getRobotPose(current_pose)) {
              this->dock_result_ = "set_dock_pose_failed";
              this->current_status_ = "undock";
              goal_handle_.reset();
              return;
            }
            if (!setDockPose(current_pose)) {
              this->dock_result_ = "set_dock_pose_failed";
              this->current_status_ = "undock";
              goal_handle_.reset();
              return;
            }
            this->dock_result_ = "set_dock_pose_succeeded";
            this->current_status_ = "charging";
            this->is_docked_ = true;
          } else {
            this->dock_result_ = "set_dock_pose_failed";
            this->current_status_ = "undock";
          }
          goal_handle_.reset();
        };

    dock_action_client_->async_send_goal(goal_msg, send_goal_options);
    response->success = true;
    response->message = "Docking request sent";
  }

  void handleUndockService(
      const std::shared_ptr<aid_robot_msgs::srv::SetString::Request>,
      std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response) {
    if (!is_docked_ && !is_charging_) {
      RCLCPP_WARN(this->get_logger(),
                  "Undock rejected: robot is not on the dock (current status: %s, is_charging: %d)",
                  current_status_.c_str(), is_charging_);
      response->success = false;
      response->message = "Robot is not on the dock, undock not allowed";
      return;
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
    response->success = Undock();
    if (response->success) {
      is_docked_ = false;
      response->message = "Undocked successfully";
    } else {
      response->message = "Undock failed or timed out";
    }

  }

  void handleCancelDockService(
      std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response) {
    if (!goal_handle_) {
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
    if (request->data == "set_dock_pose") {
      handleSetDockPoseService(nullptr, response);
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
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
