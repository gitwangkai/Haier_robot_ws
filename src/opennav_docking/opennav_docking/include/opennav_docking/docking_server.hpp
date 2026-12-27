// Copyright (c) 2024 Open Navigation LLC
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef OPENNAV_DOCKING__DOCKING_SERVER_HPP_
#define OPENNAV_DOCKING__DOCKING_SERVER_HPP_

#include <atomic>
#include <vector>
#include <memory>
#include <string>
#include <mutex>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/simple_action_server.hpp"
#include "nav_2d_utils/odom_subscriber.hpp"
#include "opennav_docking/controller.hpp"
#include "opennav_docking/utils.hpp"
#include "opennav_docking/types.hpp"
#include "opennav_docking/dock_database.hpp"
#include "opennav_docking/navigator.hpp"
#include "opennav_docking_core/charging_dock.hpp"
#include "tf2_ros/transform_listener.h"
#include "std_srvs/srv/trigger.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "aid_robot_msgs/srv/set_string.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "opennav_docking/motion_safety.hpp"
#include "opennav_docking/battery_state_policy.hpp"
#include "action_msgs/msg/goal_status_array.hpp"
#include "opennav_docking/hold_ownership.hpp"
#include "opennav_docking/near_dock_policy.hpp"

namespace opennav_docking
{
/**
 * @class opennav_docking::DockingServer
 * @brief An action server which implements charger docking node for AMRs
 */
class DockingServer : public nav2_util::LifecycleNode
{
public:
  using DockingActionServer = nav2_util::SimpleActionServer<DockRobot>;
  using UndockingActionServer = nav2_util::SimpleActionServer<UndockRobot>;

  /**
   * @brief A constructor for opennav_docking::DockingServer
   * @param options Additional options to control creation of the node.
   */
  explicit DockingServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /**
   * @brief A destructor for opennav_docking::DockingServer
   */
  ~DockingServer() = default;

  /**
   * @brief Called at the conclusion of docking actions. Saves relevant
   *        docking data for later undocking action.
   */
  void stashDockData(bool use_dock_id, Dock * dock, bool successful);

  /**
   * @brief Publish feedback from a docking action.
   * @param state Current state - should be one of those defined in message.
   */
  void publishDockingFeedback(uint16_t state);

  /**
   * @brief Generate a dock from action goal
   * @param goal Action goal
   * @return Raw dock pointer to manage;
   */
  Dock * generateGoalDock(std::shared_ptr<const DockRobot::Goal> goal);

  /**
   * @brief Do initial perception, up to a timeout.
   * @param dock Dock instance, gets queried for refined pose.
   * @param dock_pose Initial dock pose, will be refined by perception.
   */
  void doInitialPerception(Dock * dock, geometry_msgs::msg::PoseStamped & dock_pose);

  /**
   * @brief Use control law and dock perception to approach the charge dock.
   * @param dock Dock instance, gets queried for refined pose and docked state.
   * @param dock_pose Initial dock pose, will be refined by perception.
   * @returns True if dock successfully approached, False if cancelled. For
   *          any internal error, will throw.
   */
  bool approachDock(Dock * dock, geometry_msgs::msg::PoseStamped & dock_pose);
  bool forwdApproachDock(Dock * dock, geometry_msgs::msg::PoseStamped & dock_pose);

/**
   * @brief Perform a pure rotation to dock orientation.
   * @param dock_pose The target pose that will be used to rotate.
   */
  void rotateToDock(const geometry_msgs::msg::PoseStamped & dock_pose);

  /**
   * @brief Wait for charging to begin.
   * @param dock Dock instance, used to query isCharging().
   * @returns True if charging successfully started within alloted time.
   */
  bool waitForCharge(Dock * dock);

  /**
   * @brief Reset the robot for another approach by controlling back to staging pose.
   * @param staging_pose The target pose that will reset for another approach.
   * @returns True if reset is successful.
   */
  bool resetApproach(const geometry_msgs::msg::PoseStamped & staging_pose);

  /**
   * @brief Run a single iteration of the control loop to approach a pose.
   * @param cmd The return command.
   * @param pose The pose to command towards.
   * @param linear_tolerance Pose is reached when linear distance is within this tolerance.
   * @param angular_tolerance Pose is reached when angular distance is within this tolerance.
   * @param is_docking If true, the robot is docking. If false, the robot is undocking.
   * @param backward If true, the robot will drive backwards.
   * @returns True if pose is reached.
   */
  bool getCommandToPose(
    geometry_msgs::msg::Twist & cmd, const geometry_msgs::msg::PoseStamped & pose,
    double linear_tolerance, double angular_tolerance, bool is_docking, bool backward);

  /**
   * @brief Get the robot pose (aka base_frame pose) in another frame.
   * @param frame The frame_id to get the robot pose in.
   * @returns Computed robot pose, throws TF2 error if failure.
   */
  virtual geometry_msgs::msg::PoseStamped getRobotPoseInFrame(const std::string & frame);

  /**
   * @brief Gets a preempted goal if immediately requested
   * @param Goal goal to check or replace if required with preemption
   * @param action_server Action server to check for preemptions on
   * @return SUCCESS or FAILURE
   */
  template<typename ActionT>
  void getPreemptedGoalIfRequested(
    typename std::shared_ptr<const typename ActionT::Goal> & goal,
    const std::unique_ptr<nav2_util::SimpleActionServer<ActionT>> & action_server);

  /**
   * @brief Checks and logs warning if action canceled
   * @param action_server Action server to check for cancellation on
   * @param name Name of action to put in warning message
   * @return True if action has been cancelled
   */
  template<typename ActionT>
  bool checkAndWarnIfCancelled(
    std::unique_ptr<nav2_util::SimpleActionServer<ActionT>> & action_server,
    const std::string & name);

  /**
   * @brief Checks and logs warning if action preempted
   * @param action_server Action server to check for preemption on
   * @param name Name of action to put in warning message
   * @return True if action has been preempted
   */
  template<typename ActionT>
  bool checkAndWarnIfPreempted(
    std::unique_ptr<nav2_util::SimpleActionServer<ActionT>> & action_server,
    const std::string & name);

  /**
   * @brief Configure member variables
   * @param state Reference to LifeCycle node state
   * @return SUCCESS or FAILURE
   */
  nav2_util::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Activate member variables
   * @param state Reference to LifeCycle node state
   * @return SUCCESS or FAILURE
   */
  nav2_util::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Deactivate member variables
   * @param state Reference to LifeCycle node state
   * @return SUCCESS or FAILURE
   */
  nav2_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Reset member variables
   * @param state Reference to LifeCycle node state
   * @return SUCCESS or FAILURE
   */
  nav2_util::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Called when in shutdown state
   * @param state Reference to LifeCycle node state
   * @return SUCCESS or FAILURE
   */
  nav2_util::CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Publish zero velocity at terminal condition
   */
  void publishZeroVelocity();

protected:
  bool openPile();
  bool closePile();
  bool SetApriltagDetector(bool enable);
  void rotateFacingDock(const geometry_msgs::msg::PoseStamped & dock_pose);
  bool backOffFromDock(double distance);
  bool backAwayFromDockFacing(double distance);
  bool smartBackAwayToCenter(const geometry_msgs::msg::PoseStamped & dock_pose, double distance);
  void startChargingHolding();
  void stopChargingHolding();
  void yieldChargingHolding();
  void chargingHoldingLoop();
  void requestParkHold(int attempt = 0);
  void requestParkHoldLocked(int attempt, uint64_t expected_epoch);
  void scheduleParkHoldRetryLocked(int attempt, uint64_t expected_epoch);
  void eStopCallback(const std_msgs::msg::Int32::SharedPtr msg);
  void requireMotionAllowed();
  void publishMotionCommand(const geometry_msgs::msg::Twist & command);
  void publishDockingPhaseEvent(const std::string & event);
  void publishTerminalMode(bool active);
  /**
   * @brief Main action callback method to complete docking request
   */
  void dockRobot();

  /**
   * @brief Main action callback method to complete undocking request
   */
  void undockRobot();

  /**
   * @brief Callback executed when a parameter change is detected
   * @param event ParameterEvent message
   */
  rcl_interfaces::msg::SetParametersResult
  dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters);

  // Dynamic parameters handler
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr dyn_params_handler_;

  // Mutex for dynamic parameters and dock database
  std::shared_ptr<std::mutex> mutex_;

  // Frequency to run control loops
  double controller_frequency_;
  // Timeout for initially detecting the charge dock
  double initial_perception_timeout_;
  // Timeout after making contact with dock for charging to start
  // If this is exceeded, the robot returns to the staging pose and retries
  double wait_charge_timeout_;
  // Timeout to approach into the dock and reset its approach is retrying
  double dock_approach_timeout_;
  // Timeout to rotate to the dock
  double rotate_to_dock_timeout_;
  // When undocking, these are the tolerances for arriving at the staging pose
  double undock_linear_tolerance_, undock_angular_tolerance_;
  // Straight forward distance to exit dock without rotation
  double undock_distance_{0.20};
  // Maximum number of times the robot will return to staging pose and retry docking
  int max_retries_, num_retries_;
  // This is the root frame of the robot - typically "base_link"
  std::string base_frame_;
  // This is our fixed frame for controlling - typically "odom"
  std::string fixed_frame_;
  // Does the robot drive backwards onto the dock? Default is forwards
  bool dock_backwards_;
  // Whether to rotate to the dock before docking
  bool rotate_to_dock_;
  // Whether to call AprilTag camera enable_detection service (false for pure LiDAR mode)
  bool use_camera_detector_;
  // Whether to communicate with external CAN charge pile (open_pile/close_pile)
  bool enable_pile_control_{false};
  // Angular tolerance to exit the rotation loop when rotate_to_dock is enabled
  double rotation_angular_tolerance_;
  // Pre-rotation forward alignment parameters
  double align_distance_;
  double align_lateral_tolerance_;
  double align_angular_tolerance_;
  double align_max_intercept_deg_{42.0};
  double align_speed_fast_{0.14};
  double align_speed_slow_{0.04};
  double undock_speed_{0.10};

  // Pre-dock check threshold parameters (对准前偏差门禁参数: 偏角阈值 10.0°, 横偏阈值 10cm)
  double pre_dock_max_angle_deg_{10.0};
  double pre_dock_max_lateral_offset_{0.10};
  // Bypass map-based Nav2 staging navigation when live LiDAR reflectors are already within this distance (m)
  double skip_staging_on_live_detection_dist_{2.40};
  // Configurable near-dock escape & anti-inflation-lockup thresholds (热更新支持)
  near_dock::Config near_dock_cfg_;

  // Configurable reverse docking approach speeds
  double dock_reverse_speed_fast_{0.08};
  double dock_reverse_speed_slow_{0.04};
  double dock_reverse_slowdown_dist_{0.20};

  // Charging station contact holding settings (回充成功后充电桩保压顶紧)
  bool dock_charging_holding_enable_{true};
  double dock_charging_holding_velocity_{-0.015};
  double dock_charging_holding_timeout_{30.0};
  bool dock_park_hold_enable_{true};
  std::string motor_mode_service_{"set_motor_mode"};
  std::string estop_topic_{"/e_stop"};
  std::string arbiter_source_topic_{"/cmd_vel_arbiter/active_source"};
  bool charging_holding_active_{false};
  std::chrono::steady_clock::time_point charging_holding_start_time_;
  rclcpp::TimerBase::SharedPtr charging_holding_timer_;
  rclcpp::TimerBase::SharedPtr park_hold_retry_timer_;
  std::atomic<uint64_t> park_hold_epoch_{0};
  std::atomic<int64_t> last_terminal_true_ns_{0};
  std::mutex holding_mutex_;
  MotionSafety motion_safety_;
  HoldOwnership hold_ownership_;
  std::uint64_t action_safety_generation_{0};
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr e_stop_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr arbiter_source_sub_;
  std::vector<rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr> navigation_status_subs_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr remote_cmd_sub_;

  // This is a class member so it can be accessed in publish feedback
  rclcpp::Time action_start_time_;

  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr vel_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr docking_phase_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr terminal_mode_pub_;
  std::unique_ptr<nav_2d_utils::OdomSubscriber> odom_sub_;

  std::unique_ptr<DockingActionServer> docking_action_server_;
  std::unique_ptr<UndockingActionServer> undocking_action_server_;

  std::unique_ptr<DockDatabase> dock_db_;
  std::unique_ptr<Navigator> navigator_;
  std::unique_ptr<Controller> controller_;
  std::string curr_dock_type_;

  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf2_listener_;

  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr callback_group_executor_;

  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr open_pile_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr close_pile_client_;
  rclcpp::Client<aid_robot_msgs::srv::SetString>::SharedPtr motor_mode_client_;

  // Safety limits and battery monitoring
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  sensor_msgs::msg::BatteryState::SharedPtr latest_battery_state_;
  std::mutex battery_mutex_;
  BatteryStatePolicy battery_evidence_{3.0, 0.0};
  double total_docking_timeout_{180.0};
  double max_contact_travel_{0.55};

  // Nav2 goal subscription to cancel holding when navigation starts
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
};

}  // namespace opennav_docking

#endif  // OPENNAV_DOCKING__DOCKING_SERVER_HPP_
