#ifndef AGING_CONTROL_INCLUDE_AGING_CONTROL_HPP_
#define AGING_CONTROL_INCLUDE_AGING_CONTROL_HPP_

#include <fstream>
#include <functional>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "std_msgs/msg/float32.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "aid_robot_msgs/msg/aid_task_status.hpp"
#include "aid_robot_msgs/srv/get_current_map.hpp"
#include "aid_robot_msgs/srv/map_linked_data_list.hpp"
#include "aid_robot_msgs/srv/patrol_control.hpp"
#include "aid_robot_msgs/srv/set_string.hpp"
#include "aid_robot_msgs/srv/status_change.hpp"
#include "aid_robot_msgs/srv/ai_cmd.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/callback_group.hpp"

namespace aid {
namespace AgingControl {

enum class CHARGESTATE : uint8_t {
    CHARING = 1,       // ROS2 BatteryState: POWER_SUPPLY_STATUS_CHARGING = 1
    NOT_CHARGING = 3   // ROS2 BatteryState: POWER_SUPPLY_STATUS_NOT_CHARGING = 3
};

enum class RobotMode : uint8_t {
    RUNNING = 0,
    CHARGING = 1
};

class AgingControl : public rclcpp::Node {
public:
    explicit AgingControl(const std::string & nodename);
    ~AgingControl();

private:
    // ---- 订阅回调 ----
    void batteryCallback(const sensor_msgs::msg::BatteryState::SharedPtr msg);
    void taskStatusCallback(const aid_robot_msgs::msg::AidTaskStatus::SharedPtr msg);
    void upperLimitCallback(const std_msgs::msg::Float32::SharedPtr msg);
    void lowwerLimitCallback(const std_msgs::msg::Float32::SharedPtr msg);
    void dockStateCallback(const std_msgs::msg::String::SharedPtr msg);

    // ---- 定时器回调 ----
    void headPoseTimerCallback();
    void patrolWatchdog();
    void onDockVerifyTimer();
    void onChargingRetryTimer();

    // ---- 参数回调 ----
    rcl_interfaces::msg::SetParametersResult onParameterChange(
        const std::vector<rclcpp::Parameter> & params);

    // ---- 服务回调 ----
    void stopAgingCallback(
        const std_srvs::srv::Trigger::Request::SharedPtr request,
        std_srvs::srv::Trigger::Response::SharedPtr response);
    void resumeAgingCallback(
        const std_srvs::srv::Trigger::Request::SharedPtr request,
        std_srvs::srv::Trigger::Response::SharedPtr response);

    // ---- 状态切换 ----
    void switchToCharging();
    void switchToRunning();

    // ---- 充电/Dock 控制（同步阻塞） ----
    bool sendDockCommand(const std::string & cmd);
    bool sendPatrolControl(const std::string & cmd);
    bool sendRobotMode(const std::string & action);
    void startCharging();
    void attemptStartCharging();
    void handleDockFailure(int attempt);
    void startDockVerification(int attempt);
    void stopDockVerification();
    void startChargingRetry();
    void stopChargingRetry();
    void stopCharging();

    // ---- 巡逻控制（同步阻塞） ----
    void requestPatrolPathForCurrentMap();
    void requestPatrolPoints(uint32_t map_id);
    void onWaypointReached(int task_type, int prev_status);

    // ---- 路径处理 ----
    void publishPatrolPath(const std::vector<geometry_msgs::msg::PoseStamped> & poses);
    std::vector<geometry_msgs::msg::PoseStamped> parsePointListMessage(
        const std::string & message);

    // ---- 工具函数 ----
    void recordPower(const sensor_msgs::msg::BatteryState::SharedPtr & msg);
    void logInfoIfChanged(std::string & cache, const std::string & message);
    void logWarningIfChanged(std::string & cache, const std::string & message);

    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
    rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
    rclcpp::Subscription<aid_robot_msgs::msg::AidTaskStatus>::SharedPtr task_status_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr upper_limit_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr lowwer_limit_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr patrol_path_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr head_pose_pub_;
    rclcpp::Client<aid_robot_msgs::srv::SetString>::SharedPtr dock_client_;
    rclcpp::Client<aid_robot_msgs::srv::PatrolControl>::SharedPtr patrol_control_client_;
    rclcpp::Client<aid_robot_msgs::srv::StatusChange>::SharedPtr robot_mode_client_;
    rclcpp::Client<aid_robot_msgs::srv::GetCurrentMap>::SharedPtr current_map_client_;
    rclcpp::Client<aid_robot_msgs::srv::MapLinkedDataList>::SharedPtr map_waypoint_list_client_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr dock_state_sub_;
    rclcpp::TimerBase::SharedPtr patrol_watchdog_timer_;
    rclcpp::TimerBase::SharedPtr head_pose_timer_;
    rclcpp::TimerBase::SharedPtr dock_verify_timer_;

    bool discharge_mode_;
    bool record_data_;
    double lowest_percentage_;
    double highest_percentage_;
    int dock_retry_count_;
    int dock_retry_interval_seconds_;
    std::string patrol_data_type_;
    float current_percentage_;
    float upper_limit_;
    float lower_limit_;
    bool head_pose_publish_lower_;

    RobotMode current_mode_;
    int patrol_task_status_;
    int prev_patrol_status_;     // 上一次巡逻状态，用于检测状态转换
    bool patrol_request_in_flight_;
    bool patrol_started_once_;
    int dock_retry_attempt_;
    int dock_verify_count_;
    std::string dock_state_;
    std::mutex state_mutex_;

    static constexpr int DOCK_VERIFY_MAX_CHECKS = 15;  // 15 * 2s = 30s timeout

    rclcpp::TimerBase::SharedPtr dock_retry_timer_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_aging_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resume_aging_srv_;
    rclcpp::Client<aid_robot_msgs::srv::AICmd>::SharedPtr arm_test_client_;
    bool aging_paused_;
    std::vector<geometry_msgs::msg::PoseStamped> last_patrol_path_;

    // ---- 电池日志去重状态 ----
    float last_battery_percentage_{1.0F};
    int dock_verify_attempt_{0};

    std::string last_task_status_log_;
    std::string last_watchdog_log_;
    std::string last_patrol_request_log_;
    std::string last_patrol_result_log_;
    std::string last_service_state_log_;
    std::fstream write_file_;

    rclcpp::executors::SingleThreadedExecutor::SharedPtr callback_group_executor_;
    rclcpp::CallbackGroup::SharedPtr callback_group_;
};

}  // namespace AgingControl
}  // namespace aid

#endif  // AGING_CONTROL_INCLUDE_AGING_CONTROL_HPP_