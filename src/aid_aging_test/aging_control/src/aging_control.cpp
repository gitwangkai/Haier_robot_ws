#include "aging_control.hpp"

#include <algorithm>
#include <chrono>
#include <nlohmann/json.hpp>

namespace aid {
namespace AgingControl {

namespace {
constexpr int TASK_IDLE = 0;
constexpr int TASK_WORKING = 1;
constexpr int TASK_SUCCESS = 2;
constexpr int TASK_FAILED = 3;
constexpr int TASK_SUSPEND = 4;
constexpr int TASK_CANCEL = 5;
}  // namespace

AgingControl::AgingControl(const std::string & nodename)
: rclcpp::Node(nodename),
  discharge_mode_(false),
  record_data_(false),
  lowest_percentage_(0.2),
  highest_percentage_(0.95),
    dock_retry_count_(3),
    dock_retry_interval_seconds_(5),
    patrol_data_type_("waypoint"),
  current_percentage_(1.0F),
  upper_limit_(0.0F),
  lower_limit_(0.0F),
  head_pose_publish_lower_(true),
  current_mode_(RobotMode::RUNNING),
  patrol_task_status_(TASK_IDLE),
  prev_patrol_status_(TASK_IDLE),
    patrol_request_in_flight_(false),
    patrol_started_once_(false),
    dock_retry_attempt_(0),
    dock_verify_count_(0),
    dock_state_("undock"),
    aging_paused_(true)
{
    this->declare_parameter<bool>("discharge_mode", false);
    this->declare_parameter<bool>("record_data", false);
    this->declare_parameter<double>("lowest_percentage", 0.2);
    this->declare_parameter<double>("highest_percentage", 0.95);
        this->declare_parameter<int>("dock_retry_count", 3);
        this->declare_parameter<int>("dock_retry_interval_seconds", 5);
    this->declare_parameter<std::string>("patrol_data_type", "waypoint");

    discharge_mode_ = this->get_parameter("discharge_mode").as_bool();
    record_data_ = this->get_parameter("record_data").as_bool();
    lowest_percentage_ = this->get_parameter("lowest_percentage").as_double();
    highest_percentage_ = this->get_parameter("highest_percentage").as_double();
    dock_retry_count_ = std::max(
        1,
        static_cast<int>(this->get_parameter("dock_retry_count").as_int()));
    dock_retry_interval_seconds_ = std::max(
        1,
        static_cast<int>(this->get_parameter("dock_retry_interval_seconds").as_int()));
    patrol_data_type_ = this->get_parameter("patrol_data_type").as_string();

    patrol_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/patrol_path", 10);
    battery_sub_ = this->create_subscription<sensor_msgs::msg::BatteryState>(
        "/battery_state", 10,
        std::bind(&AgingControl::batteryCallback, this, std::placeholders::_1));
    task_status_sub_ = this->create_subscription<aid_robot_msgs::msg::AidTaskStatus>(
        "/task_status", 10,
        std::bind(&AgingControl::taskStatusCallback, this, std::placeholders::_1));

    callback_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive, false);
    callback_group_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    callback_group_executor_->add_callback_group(
        callback_group_, this->get_node_base_interface());

    dock_client_ = this->create_client<aid_robot_msgs::srv::SetString>(
        "/cmd_dock", rmw_qos_profile_services_default, callback_group_);
    patrol_control_client_ = this->create_client<aid_robot_msgs::srv::PatrolControl>(
        "/patrol_control", rmw_qos_profile_services_default, callback_group_);

    dock_state_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/dock_state", 10,
        std::bind(&AgingControl::dockStateCallback, this, std::placeholders::_1));
    robot_mode_client_ = this->create_client<aid_robot_msgs::srv::StatusChange>(
        "/mode_set", rmw_qos_profile_services_default, callback_group_);
    current_map_client_ = this->create_client<aid_robot_msgs::srv::GetCurrentMap>(
        "/get_current_map_id", rmw_qos_profile_services_default, callback_group_);
    map_waypoint_list_client_ = this->create_client<aid_robot_msgs::srv::MapLinkedDataList>(
        "/get_map_waypoint_list", rmw_qos_profile_services_default, callback_group_);

    dock_verify_timer_ = this->create_wall_timer(
        std::chrono::seconds(2),
        std::bind(&AgingControl::onDockVerifyTimer, this));
    dock_verify_timer_->cancel();

    dock_retry_timer_ = this->create_wall_timer(
        std::chrono::seconds(dock_retry_interval_seconds_),
        std::bind(&AgingControl::onChargingRetryTimer, this));
    dock_retry_timer_->cancel();

    param_cb_handle_ = this->add_on_set_parameters_callback(
        std::bind(&AgingControl::onParameterChange, this, std::placeholders::_1));

    patrol_watchdog_timer_ = this->create_wall_timer(
        std::chrono::seconds(10), std::bind(&AgingControl::patrolWatchdog, this));

    auto keep_last_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    upper_limit_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        "head_upper_limit", keep_last_qos,
        std::bind(&AgingControl::upperLimitCallback, this, std::placeholders::_1));
    lowwer_limit_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        "head_lower_limit", keep_last_qos,
        std::bind(&AgingControl::lowwerLimitCallback, this, std::placeholders::_1));

    head_pose_pub_ = this->create_publisher<std_msgs::msg::Float32>("target_head_position", 10);

    head_pose_timer_ = this->create_wall_timer(
        std::chrono::seconds(5), std::bind(&AgingControl::headPoseTimerCallback, this));

    stop_aging_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "stop_aging",
        std::bind(&AgingControl::stopAgingCallback, this,
            std::placeholders::_1, std::placeholders::_2));
    resume_aging_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "resume_aging",
        std::bind(&AgingControl::resumeAgingCallback, this,
            std::placeholders::_1, std::placeholders::_2));

    // arm_test_node 的 AICmd 服务客户端
    arm_test_client_ = this->create_client<aid_robot_msgs::srv::AICmd>(
        "/arm_test/shake", rmw_qos_profile_services_default, callback_group_);

    RCLCPP_INFO_STREAM(this->get_logger(), "AgingControl started. low=" << lowest_percentage_ * 100.0
              << "% high=" << highest_percentage_ * 100.0
              << "% dock_retry_count=" << dock_retry_count_
              << " dock_retry_interval_seconds=" << dock_retry_interval_seconds_
              << "s patrol_data_type=" << patrol_data_type_);
}

AgingControl::~AgingControl() {
    if (write_file_.is_open()) {
        write_file_.close();
    }
}

void AgingControl::batteryCallback(const sensor_msgs::msg::BatteryState::SharedPtr msg) { 
    current_percentage_ = msg->percentage;
    if (record_data_) {
        recordPower(msg);
    }
    if (discharge_mode_) {
        return;
    }
    const bool is_charging =
        msg->power_supply_status == static_cast<uint8_t>(CHARGESTATE::CHARING);
    if (current_percentage_ != last_battery_percentage_) {
        RCLCPP_INFO_STREAM(this->get_logger(),
            "battery update: percentage=" << msg->percentage * 100.0F
            << "% power_supply_status=" << static_cast<int>(msg->power_supply_status)
            << " current_mode=" << (current_mode_ == RobotMode::RUNNING ? "RUNNING" : "CHARGING")
            << " patrol_status=" << patrol_task_status_);
        last_battery_percentage_ = current_percentage_;
    }
    if (current_mode_ == RobotMode::RUNNING) {
        if (!patrol_started_once_ && !aging_paused_) {
            if (is_charging) {
                RCLCPP_INFO(this->get_logger(),
                    "startup: robot is charging (percentage=%.0f%%), switch to CHARGING mode and wait",
                    msg->percentage * 100.0F);
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    current_mode_ = RobotMode::CHARGING;
                }
                return;
            }
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                patrol_started_once_ = true;
            }
            RCLCPP_INFO(this->get_logger(),
                "[patrol] >>> STARTUP: first battery callback, RUNNING mode, triggering patrol <<<");
            sendRobotMode("patrol");
            requestPatrolPathForCurrentMap();
        }
        if (msg->percentage <= lowest_percentage_ && !is_charging) {
            switchToCharging();
        }
        return;
    }
    if (msg->percentage >= highest_percentage_ && dock_state_ == "charging") {
        switchToRunning();
    } else if (msg->percentage >= highest_percentage_) {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 30000,
            "battery %.0f%% >= threshold but dock_state='%s', not switching to RUNNING",
            msg->percentage * 100.0F, dock_state_.c_str());
    }
}

void AgingControl::taskStatusCallback(const aid_robot_msgs::msg::AidTaskStatus::SharedPtr msg) {
    prev_patrol_status_ = patrol_task_status_;
    patrol_task_status_ = msg->status;
    if (prev_patrol_status_ != patrol_task_status_) {
        RCLCPP_INFO(this->get_logger(), 
            "task status update: status= %d, task_type= %d",msg->status, msg->task_type);
    }

    // 检测到点：状态从 working 变为 success，表示到达目标点
    if (msg->status == TASK_SUCCESS && prev_patrol_status_ == TASK_WORKING) {
        onWaypointReached(msg->task_type, prev_patrol_status_);
    }
}

rcl_interfaces::msg::SetParametersResult AgingControl::onParameterChange(const std::vector<rclcpp::Parameter> & params) {
    for (const auto & param : params) {
        if (param.get_name() == "record_data") {
            record_data_ = param.as_bool();
        } else if (param.get_name() == "discharge_mode") {
            discharge_mode_ = param.as_bool();
        } else if (param.get_name() == "lowest_percentage") {
            lowest_percentage_ = param.as_double();
        } else if (param.get_name() == "highest_percentage") {
            highest_percentage_ = param.as_double();
        } else if (param.get_name() == "dock_retry_count") {
            dock_retry_count_ = std::max(1, static_cast<int>(param.as_int()));
        } else if (param.get_name() == "dock_retry_interval_seconds") {
            dock_retry_interval_seconds_ =
                std::max(1, static_cast<int>(param.as_int()));
        } else if (param.get_name() == "patrol_data_type") {
            patrol_data_type_ = param.as_string();
        }
    }
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    return result;
}

void AgingControl::switchToCharging() {
    current_mode_ = RobotMode::CHARGING;
    RCLCPP_INFO_STREAM(this->get_logger(), "Battery low(" << current_percentage_ * 100.0F
              << "%), cancel patrol and dock");
    sendPatrolControl("cancel");
    startCharging();
}

void AgingControl::switchToRunning() {
    stopDockVerification();
    stopChargingRetry();
    current_mode_ = RobotMode::RUNNING;
    RCLCPP_INFO_STREAM(this->get_logger(), "Battery recovered(" << current_percentage_ * 100.0F
              << "%), undock and restore patrol");
    sendRobotMode("patrol");
    stopCharging();
}

bool AgingControl::sendDockCommand(const std::string & cmd) {
    while (!dock_client_->wait_for_service(std::chrono::milliseconds(30))) {
        if (!rclcpp::ok()) {
            RCLCPP_ERROR_STREAM(this->get_logger(), "/cmd_dock interrupted, cmd=" << cmd);
            return false;
        }
    }
    auto request = std::make_shared<aid_robot_msgs::srv::SetString::Request>();
    request->data = cmd;
    auto future = dock_client_->async_send_request(request);
    auto result = callback_group_executor_->spin_until_future_complete(future);
    if (result == rclcpp::FutureReturnCode::SUCCESS) {
        auto response = future.get();
        if (response->success) {
            RCLCPP_INFO_STREAM(this->get_logger(), "/cmd_dock success, cmd=" << cmd);
            return true;
        }
        RCLCPP_ERROR_STREAM(this->get_logger(), "/cmd_dock failed, cmd=" << cmd
            << " message=" << response->message);
        return false;
    }
    RCLCPP_ERROR_STREAM(this->get_logger(), "/cmd_dock timed out, cmd=" << cmd);
    return false;
}

void AgingControl::startCharging() {
    stopChargingRetry();
    dock_retry_attempt_ = 1;
    attemptStartCharging();
}

void AgingControl::attemptStartCharging() {
    const int current_attempt = dock_retry_attempt_;
    RCLCPP_INFO_STREAM(this->get_logger(), "dock retry attempt " << current_attempt << "/" << dock_retry_count_);
    bool docked = sendDockCommand("dock");
    if (docked) {
        RCLCPP_INFO(this->get_logger(),
            "[dock] dock service returned success, verifying via /dock_state (current=%s)...",
            dock_state_.c_str());
        startDockVerification(current_attempt);
        return;
    }
    handleDockFailure(current_attempt);
}

void AgingControl::handleDockFailure(int attempt) {
    if (attempt >= dock_retry_count_) {
        RCLCPP_ERROR(this->get_logger(),
            "[dock] dock retry exhausted after %d attempts, switching back to RUNNING mode",
            dock_retry_count_);
        stopDockVerification();
        stopChargingRetry();
        dock_retry_attempt_ = 0;
        if (current_mode_ == RobotMode::CHARGING) {
            current_mode_ = RobotMode::RUNNING;
            sendRobotMode("patrol");
        }
        return;
    }

    RCLCPP_WARN(this->get_logger(),
        "[dock] dock failed (attempt %d/%d), retry after %d seconds",
        attempt, dock_retry_count_, dock_retry_interval_seconds_);
    startChargingRetry();
}

void AgingControl::startDockVerification(int attempt) {
    dock_verify_count_ = 0;
    dock_verify_attempt_ = attempt;
    dock_verify_timer_->reset();
}

void AgingControl::stopDockVerification() {
    dock_verify_timer_->cancel();
}

void AgingControl::dockStateCallback(const std_msgs::msg::String::SharedPtr msg) {
    if (dock_state_ != msg->data) {
        RCLCPP_INFO(this->get_logger(),
            "[dock] dock_state changed: '%s' -> '%s'",
            dock_state_.c_str(), msg->data.c_str());
        dock_state_ = msg->data;
    }
}

void AgingControl::startChargingRetry() {
    dock_retry_timer_->reset();
}

void AgingControl::stopChargingRetry() {
    dock_retry_timer_->cancel();
}

void AgingControl::stopCharging() {
    stopDockVerification();
    stopChargingRetry();
    dock_retry_attempt_ = 0;
    if (!sendDockCommand("cancel_dock")) {
        return;
    }
    if (sendDockCommand("undock")) {
        requestPatrolPathForCurrentMap();
    }
}

bool AgingControl::sendPatrolControl(const std::string & cmd) {
    while (!patrol_control_client_->wait_for_service(std::chrono::milliseconds(30))) {
        if (!rclcpp::ok()) {
            RCLCPP_ERROR_STREAM(this->get_logger(), "/patrol_control interrupted, cmd=" << cmd);
            return false;
        }
    }
    auto request = std::make_shared<aid_robot_msgs::srv::PatrolControl::Request>();
    request->cmd = cmd;
    auto future = patrol_control_client_->async_send_request(request);
    auto result = callback_group_executor_->spin_until_future_complete(future);
    if (result == rclcpp::FutureReturnCode::SUCCESS) {
        auto response = future.get();
        if (response->success) {
            RCLCPP_INFO_STREAM(this->get_logger(), "/patrol_control success, cmd=" << cmd);
            return true;
        }
        RCLCPP_WARN_STREAM(this->get_logger(), "/patrol_control failed, cmd=" << cmd
            << " message=" << response->message);
        return false;
    }
    RCLCPP_ERROR_STREAM(this->get_logger(), "/patrol_control timed out, cmd=" << cmd);
    return false;
}

bool AgingControl::sendRobotMode(const std::string & action) {
    while (!robot_mode_client_->wait_for_service(std::chrono::milliseconds(30))) {
        if (!rclcpp::ok()) {
            RCLCPP_ERROR_STREAM(this->get_logger(), "/mode_set interrupted, action=" << action);
            return false;
        }
    }
    auto request = std::make_shared<aid_robot_msgs::srv::StatusChange::Request>();
    request->action = action;
    auto future = robot_mode_client_->async_send_request(request);
    auto result = callback_group_executor_->spin_until_future_complete(future);
    if (result == rclcpp::FutureReturnCode::SUCCESS) {
        auto response = future.get();
        RCLCPP_INFO_STREAM(this->get_logger(), "/mode_set success, action=" << action
            << " message=" << response->message);
        return true;
    }
    RCLCPP_ERROR_STREAM(this->get_logger(), "/mode_set timed out, action=" << action);
    return false;
}

void AgingControl::requestPatrolPathForCurrentMap() {
    if (patrol_request_in_flight_) {
        RCLCPP_INFO(this->get_logger(), "[patrol] skip: request already in flight");
        return;
    }
    while (!current_map_client_->wait_for_service(std::chrono::milliseconds(30))) {
        if (!rclcpp::ok()) {
            RCLCPP_ERROR(this->get_logger(), "[patrol] /get_current_map_id interrupted");
            return;
        }
    }
    patrol_request_in_flight_ = true;
    auto request = std::make_shared<aid_robot_msgs::srv::GetCurrentMap::Request>();
    auto future = current_map_client_->async_send_request(request);
    auto result = callback_group_executor_->spin_until_future_complete(future);
    if (result == rclcpp::FutureReturnCode::SUCCESS) {
        auto response = future.get();
        if (response->success && response->map_id != 0U) {
            RCLCPP_INFO(this->get_logger(),
                "[patrol] current map resolved: map_id=%u", response->map_id);
            requestPatrolPoints(response->map_id);
            return;
        }
        patrol_request_in_flight_ = false;
        RCLCPP_WARN(this->get_logger(),
            "[patrol] get current map failed: success=%d map_id=%u",
            static_cast<int>(response->success), response->map_id);
        return;
    }
    patrol_request_in_flight_ = false;
    RCLCPP_ERROR(this->get_logger(), "[patrol] /get_current_map_id timed out");
}

void AgingControl::requestPatrolPoints(uint32_t map_id) {
    std::string data_type = patrol_data_type_.empty() ? "waypoint" : patrol_data_type_;

    while (!map_waypoint_list_client_->wait_for_service(std::chrono::milliseconds(30))) {
        if (!rclcpp::ok()) {
            patrol_request_in_flight_ = false;
            RCLCPP_ERROR(this->get_logger(),
                "[patrol] /get_map_waypoint_list interrupted for map_id=%u", map_id);
            return;
        }
    }
    RCLCPP_INFO(this->get_logger(),
        "[patrol] calling /get_map_waypoint_list map_id=%u data_type=%s",
        map_id, data_type.c_str());
    auto request = std::make_shared<aid_robot_msgs::srv::MapLinkedDataList::Request>();
    request->map_id = map_id;
    request->data_type = data_type;
    auto future = map_waypoint_list_client_->async_send_request(request);
    auto result = callback_group_executor_->spin_until_future_complete(future);
    patrol_request_in_flight_ = false;
    if (result == rclcpp::FutureReturnCode::SUCCESS) {
        auto response = future.get();
        if (response->success) {
            auto poses = parsePointListMessage(response->message);
            if (!poses.empty()) {
                RCLCPP_INFO(this->get_logger(),
                    "[patrol] loaded %zu points from /get_map_waypoint_list (map_id=%u)",
                    poses.size(), map_id);
                publishPatrolPath(poses);
                return;
            }
            RCLCPP_WARN(this->get_logger(),
                "[patrol] /get_map_waypoint_list returned 0 points for map_id=%u", map_id);
        } else {
            RCLCPP_WARN(this->get_logger(),
                "[patrol] /get_map_waypoint_list failed for map_id=%u", map_id);
        }
    } else {
        RCLCPP_ERROR(this->get_logger(),
            "[patrol] /get_map_waypoint_list timed out for map_id=%u", map_id);
    }
}

void AgingControl::publishPatrolPath(const std::vector<geometry_msgs::msg::PoseStamped> & poses) {
    nav_msgs::msg::Path path;
    path.header.stamp = this->now();
    // path.header.frame_id = poses.front().header.frame_id.empty() ? "map" : poses.front().header.frame_id;
    path.header.frame_id = "map";
    path.poses = poses;
    patrol_path_pub_->publish(path);
    last_patrol_path_ = poses;
    RCLCPP_INFO(this->get_logger(),
        "[patrol] >>> START PATROL: publishing path with %zu points to /patrol_path <<<",
        poses.size());
    for (size_t i = 0; i < poses.size(); ++i) {
        RCLCPP_INFO(this->get_logger(),
            "[patrol]   waypoint[%zu/%zu]: x=%.4f y=%.4f z=%.4f qz=%.4f qw=%.4f",
            i, poses.size() - 1,
            poses[i].pose.position.x,
            poses[i].pose.position.y,
            poses[i].pose.position.z,
            poses[i].pose.orientation.z,
            poses[i].pose.orientation.w);
    }
    RCLCPP_INFO(this->get_logger(),
        "[patrol] patrol path published, total=%zu points", poses.size());
}

std::vector<geometry_msgs::msg::PoseStamped>
AgingControl::parsePointListMessage(const std::string & message) {
    std::vector<geometry_msgs::msg::PoseStamped> poses;
    try {
        const auto rows = nlohmann::json::parse(message);
        if (!rows.is_array()) {
            RCLCPP_WARN(this->get_logger(), "[patrol][parse] not an array");
            return poses;
        }
        for (const auto & row : rows) {
            if (!row.contains("point_list")) continue;
            const auto frame_id = row.value("frame_id", "map");
            const auto points = nlohmann::json::parse(row.at("point_list").get<std::string>());
            if (!points.is_array()) continue;
            for (const auto & pt : points) {
                geometry_msgs::msg::PoseStamped pose;
                pose.header.stamp = this->now();
                pose.header.frame_id = frame_id;
                pose.pose.position.x = pt.value("x", 0.0);
                pose.pose.position.y = pt.value("y", 0.0);
                pose.pose.position.z = pt.value("z", 0.0);
                pose.pose.orientation.w = 1.0;
                poses.push_back(pose);
            }
        }
    } catch (const std::exception & e) {
        RCLCPP_ERROR(this->get_logger(), "[patrol][parse] exception: %s", e.what());
    }
    RCLCPP_INFO(this->get_logger(), "[patrol][parse] parsed %zu points", poses.size());
    return poses;
}

void AgingControl::patrolWatchdog() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (current_mode_ != RobotMode::RUNNING) {
        return;
    }
    std::ostringstream watchdog_stream;
    watchdog_stream << "watchdog state: patrol_status=" << patrol_task_status_
                    << " last_path_size=" << last_patrol_path_.size()
                    << " request_in_flight=" << patrol_request_in_flight_;
    logInfoIfChanged(last_watchdog_log_, watchdog_stream.str());

    if (patrol_task_status_ == TASK_IDLE && !aging_paused_) {
        RCLCPP_INFO(this->get_logger(),
            "[patrol][watchdog] patrol_status=IDLE, triggering requestPatrolPathForCurrentMap");
        requestPatrolPathForCurrentMap();
    }
}

void AgingControl::stopAgingCallback(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response) {
    if (aging_paused_) {
        response->success = true;
        response->message = "Aging already stopped";
        RCLCPP_INFO(this->get_logger(), "stop_aging called but already paused");
        return;
    }
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        aging_paused_ = true;
    }
    sendPatrolControl("cancel");
    response->success = true;
    response->message = "Aging stopped";
    RCLCPP_INFO(this->get_logger(), "stop_aging: patrol cancelled, aging paused");
}

void AgingControl::resumeAgingCallback(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response) {
    if (!aging_paused_) {
        response->success = true;
        response->message = "Aging already running";
        RCLCPP_INFO(this->get_logger(), "resume_aging called but not paused");
        return;
    }
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        aging_paused_ = false;
    }

    if (current_mode_ == RobotMode::RUNNING) {
        sendRobotMode("patrol");
        requestPatrolPathForCurrentMap();
    }
    response->success = true;
    response->message = "Aging resumed";
    RCLCPP_INFO(this->get_logger(), "resume_aging: patrol restarted");
}

void AgingControl::logInfoIfChanged(std::string & cache, const std::string & message) {
    if (cache == message) {
        return;
    }
    cache = message;
    RCLCPP_INFO_STREAM(this->get_logger(), message);
}

void AgingControl::logWarningIfChanged(std::string & cache, const std::string & message) {
    if (cache == message) {
        return;
    }
    cache = message;
    RCLCPP_WARN_STREAM(this->get_logger(), message);
}

void AgingControl::recordPower(const sensor_msgs::msg::BatteryState::SharedPtr & msg) {
    if (!write_file_.is_open()) {
        write_file_.open("data.txt", std::ios::out | std::ios::app);
        if (!write_file_.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "open data.txt failed");
            return;
        }
    }

    auto now = this->now();
    const float power = msg->voltage * msg->current;
    write_file_ << "time: " << now.seconds() << "." << now.nanoseconds()
                << " voltage: " << msg->voltage
                << " current: " << msg->current
                << " percentage: " << msg->percentage
                << " power: " << power << "\n";
    write_file_.flush();
}

void AgingControl::upperLimitCallback(const std_msgs::msg::Float32::SharedPtr msg) {
    RCLCPP_INFO(this->get_logger(), "Received head upper limit: %f", msg->data);
    lower_limit_ = msg->data - 0.05F;  // 兼容了海尔应用，这个需要反一下
}

void AgingControl::lowwerLimitCallback(const std_msgs::msg::Float32::SharedPtr msg) {
    RCLCPP_INFO(this->get_logger(), "Received head lowwer limit: %f", msg->data);
    upper_limit_ = msg->data + 0.05F;  // 兼容了海尔应用，这个需要反一下
}

void AgingControl::headPoseTimerCallback() {
    if (aging_paused_) {
        return;
    }
    if (upper_limit_ == 0.0F && lower_limit_ == 0.0F) {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 30000,
            "Head pose timer: waiting for limit values from topics");
        return;
    }
    auto msg = std_msgs::msg::Float32();
    if (head_pose_publish_lower_) {
        msg.data = lower_limit_;
        head_pose_pub_->publish(msg);
        // RCLCPP_INFO(this->get_logger(), "Head pose timer: published lower_limit=%f", lower_limit_);
    } else {
        msg.data = upper_limit_;
        head_pose_pub_->publish(msg);
        // RCLCPP_INFO(this->get_logger(), "Head pose timer: published upper_limit=%f", upper_limit_);
    }
    head_pose_publish_lower_ = !head_pose_publish_lower_;
}

void AgingControl::onWaypointReached(int task_type, int) {
    RCLCPP_INFO(this->get_logger(),
        "[waypoint] ===== REACHED WAYPOINT ===== task_type=%d", task_type);

    while (!arm_test_client_->wait_for_service(std::chrono::milliseconds(30))) {
        if (!rclcpp::ok()) {
            RCLCPP_WARN(this->get_logger(),
                "[waypoint] /arm_test/shake interrupted, skip arm action");
            return;
        }
    }

    auto request = std::make_shared<aid_robot_msgs::srv::AICmd::Request>();
    request->cmd = "SHAKE";
    RCLCPP_INFO(this->get_logger(),
        "[waypoint] calling /arm_test/shake for SHAKE action...");
    auto future = arm_test_client_->async_send_request(request);
    auto result = callback_group_executor_->spin_until_future_complete(future);
    if (result == rclcpp::FutureReturnCode::SUCCESS) {
        auto response = future.get();
        RCLCPP_INFO(this->get_logger(),
            "[waypoint] /arm_test/shake result: success=%d message=%s",
            static_cast<int>(response->success), response->message.c_str());
    } else {
        RCLCPP_WARN(this->get_logger(),
            "[waypoint] /arm_test/shake timed out");
    }
}

void AgingControl::onDockVerifyTimer() {
    ++dock_verify_count_;
    RCLCPP_INFO(this->get_logger(),
        "[dock] verify check %d/%d: dock_state='%s'",
        dock_verify_count_, DOCK_VERIFY_MAX_CHECKS, dock_state_.c_str());

    if (dock_state_ == "charging") {
        RCLCPP_INFO(this->get_logger(),
            "[dock] >>> DOCK CONFIRMED: dock_state='charging', charging verified <<<");
        stopDockVerification();
        stopChargingRetry();
        dock_retry_attempt_ = 0;
        return;
    }

    if (dock_verify_count_ >= DOCK_VERIFY_MAX_CHECKS) {
        RCLCPP_WARN(this->get_logger(),
            "[dock] dock NOT confirmed after %d checks, dock_state='%s'",
            DOCK_VERIFY_MAX_CHECKS, dock_state_.c_str());
        stopDockVerification();
        handleDockFailure(dock_verify_attempt_);
    }
}

void AgingControl::onChargingRetryTimer() {
    stopChargingRetry();

    if (current_mode_ != RobotMode::CHARGING) {
        dock_retry_attempt_ = 0;
        return;
    }

    ++dock_retry_attempt_;
    attemptStartCharging();
}

}  // namespace AgingControl
}  // namespace aid

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<aid::AgingControl::AgingControl>("aging_control_node");
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
