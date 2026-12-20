#ifndef AID_PURE_PURSUIT_SHIM_CONTROLLER__PURE_PURSUIT_SHIM_CONTROLLER_HPP_
#define AID_PURE_PURSUIT_SHIM_CONTROLLER__PURE_PURSUIT_SHIM_CONTROLLER_HPP_

#include <memory>
#include <mutex>
#include <atomic>
#include "std_msgs/msg/int32.hpp"
#include "aid_pure_pursuit_shim_controller/arrival_policy.hpp"
#include "aid_pure_pursuit_shim_controller/command_policy.hpp"
#include <string>

#include "angles/angles.h"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

namespace aid_pure_pursuit_shim_controller
{

/**
 * @brief Shim controller modeled after nav2 RotationShimController (humble).
 *
 * Behavior:
 *  - Outside `goal_distance_threshold` from the path goal: forwards everything
 *    to the `primary_controller` (e.g. MPPI) for long-range path tracking.
 *  - Within `goal_distance_threshold`: takes over with a classic pure pursuit
 *    law (curvature kappa = 2*y / L^2) with acceleration limits, a stop-at-goal
 *    speed profile and an ahead-of-robot collision check.
 *  - Within the goal checker's XY tolerance: rotates in place toward the goal
 *    heading until the goal checker terminates the task.
 *  - Reimplemented candidate: event-latched e-stop, switch hysteresis,
 *    uniform output caps and collision checks. Not vendor source recovery.
 */
class PurePursuitShimController : public nav2_core::Controller
{
public:
  PurePursuitShimController();
  ~PurePursuitShimController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  void setPlan(const nav_msgs::msg::Path & path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

protected:
  geometry_msgs::msg::PoseStamped transformToFrame(
    const geometry_msgs::msg::PoseStamped & pt, const std::string & frame);

  double distanceToGoal(const geometry_msgs::msg::PoseStamped & pose);

  geometry_msgs::msg::TwistStamped computePurePursuitCommand(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    const double & dist_to_goal);

  geometry_msgs::msg::TwistStamped computeRotateToGoalHeadingCommand(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity);

  geometry_msgs::msg::TwistStamped computeAlignToTargetCommand(
    const double & bearing,
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity);

  bool isCollisionFree(
    const geometry_msgs::msg::TwistStamped & cmd_vel,
    const geometry_msgs::msg::PoseStamped & pose);

  nav2_costmap_2d::Footprint getCollisionFootprint() const;

  double distanceToCollision(
    const geometry_msgs::msg::TwistStamped & cmd_vel,
    const geometry_msgs::msg::PoseStamped & pose);

  void applyObstacleSlowdown(
    geometry_msgs::msg::TwistStamped & cmd_vel,
    const geometry_msgs::msg::PoseStamped & pose);

  double getGoalXYTolerance(nav2_core::GoalChecker * goal_checker);

  geometry_msgs::msg::TwistStamped boundedCommand(
    geometry_msgs::msg::TwistStamped cmd,
    const geometry_msgs::msg::PoseStamped & pose);
  geometry_msgs::msg::TwistStamped zeroCommand();
  bool computeInflationEscapeCommand(
    const geometry_msgs::msg::PoseStamped & pose,
    geometry_msgs::msg::TwistStamped & escape_cmd);
  std::recursive_mutex mutex_;
  CommandPolicy policy_;
  std::atomic<unsigned int> estop_epoch_{0};
  unsigned int observed_estop_epoch_{0};
  double xy_tolerance_{0.10};
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr estop_subscription_;
  bool estop_enabled_{true};
  double hysteresis_{0.10};
  double forward_limit_{0.35}, reverse_limit_{0.35};
  double speed_scale_{1.0};

  std::string plugin_name_;
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_{rclcpp::get_logger("PurePursuitShimController")};
  rclcpp::Clock::SharedPtr clock_;

  pluginlib::ClassLoader<nav2_core::Controller> lp_loader_;
  nav2_core::Controller::Ptr primary_controller_;

  nav_msgs::msg::Path current_path_;
  bool in_pursuit_;
  bool in_final_rotation_;
  bool aligning_to_target_;
  double last_linear_vel_;
  double last_angular_vel_;
  double control_duration_;
  double approach_speed_;

  // Parameters
  std::string primary_controller_type_;
  double goal_distance_threshold_;
  double desired_linear_vel_;
  double base_desired_linear_vel_;
  double min_lookahead_dist_;
  double lookahead_gain_;
  double max_angular_vel_;
  double max_linear_accel_;
  double max_angular_accel_;
  double deceleration_;
  double min_approach_linear_vel_;
  double rotate_to_goal_angular_vel_;
  double xy_stop_margin_{0.03};            // 内圆停止前进半径(m)，必须 <= xy_tolerance_
  double xy_rotate_exit_margin_{0.02};     // 旋转退回纯跟踪迟滞余量(m)：dist > xy_tol + exit_margin 才退回
  double angular_deceleration_{0.6};       // 原地对准角减速度包络(rad/s^2)，保守小于 velocity_smoother max_decel
  double min_rotate_angular_vel_{0.05};    // 原地对准最小角速度地板(rad/s)，大于 deadband 防止最后几度卡死
  double simulate_ahead_time_;
  double max_cost_threshold_;
  double collision_margin_;
  bool obstacle_slowdown_enabled_;
  double obstacle_slowdown_distance_;
  double obstacle_stop_distance_;
  double align_angle_threshold_;
  double align_angle_exit_threshold_{0.7854};
  double controller_frequency_;

  // Inflation-zone gradient escape parameters & state
  bool escape_enabled_{true};
  double escape_max_duration_{2.5};
  double escape_linear_vel_{0.10};
  double escape_angular_vel_{0.45};
  double escape_sim_time_{0.4};
  bool in_escape_{false};
  int consecutive_collision_blocks_{0};
  rclcpp::Time escape_start_time_{0, 0, RCL_ROS_TIME};

  std::unique_ptr<nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>>
  collision_checker_;
};

}  // namespace aid_pure_pursuit_shim_controller

#endif  // AID_PURE_PURSUIT_SHIM_CONTROLLER__PURE_PURSUIT_SHIM_CONTROLLER_HPP_
