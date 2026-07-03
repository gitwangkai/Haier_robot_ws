#include "sensor_diagnostics/sensor_diagnostics_node.hpp"
#include <regex>
#include <sstream>
#include <vector>

using std::placeholders::_1;
using std::placeholders::_2;

namespace sensor_diagnostics {
constexpr uint32_t MCU_SEND_ID       = 0x0013FFF0u;  // 发送广播 RTR 帧
constexpr uint32_t MCU_RECV_ID       = 0x0013F001u;  // MCU 响应帧 ID
constexpr uint32_t electrical_board_SEND_ID = 0x001302F0u;  // 发送广播 RTR 帧
constexpr uint32_t electrical_board_RECV_ID = 0x0013F002u;  // 响应帧 ID
constexpr uint32_t MCU_APP_TYPE_APP  = 0xAAAAu;
constexpr uint32_t MCU_APP_TYPE_BOOT = 0x5555u;
constexpr uint32_t E_STOP_QUERY_ID   = 0x316u;
constexpr uint32_t E_STOP_STATUS_ID  = 0x104u;
constexpr uint32_t POWER_BOARD_CURRENT_ID = 0x00200102u;
constexpr uint32_t POWER_BOARD_VOLTAGE_ID = 0x00210102u;

SensorDiagnosticsNode::SensorDiagnosticsNode()
    : Node("sensor_diagnostics_node")
{
    auto qos = rclcpp::SensorDataQoS();
    auto keep_last_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    // 超声波
    ultrasonic_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
        "/ultrasonic/range", qos,
        std::bind(&SensorDiagnosticsNode::ultrasonic_callback, this, _1));

    // 激光雷达
    lidar_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", qos,
        std::bind(&SensorDiagnosticsNode::lidar_callback, this, _1));

    // 陀螺仪
    gyroscope_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
        "/imu/data", qos,
        std::bind(&SensorDiagnosticsNode::gyroscope_callback, this, _1));

    // 后置摄像头
    // rear_camera_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
    //     "/rear_camera/image_raw", qos,
    //     std::bind(&SensorDiagnosticsNode::rear_camera_callback, this, _1));

    // RGBD 点云 1
    rgbd_aurora1_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/aurora_1/points2", qos,
        std::bind(&SensorDiagnosticsNode::rgbd_aurora1_callback, this, _1));

    // RGBD 点云 2
    rgbd_aurora2_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/aurora_2/points2", qos,
        std::bind(&SensorDiagnosticsNode::rgbd_aurora2_callback, this, _1));

    // 悬崖-前左
    cliff_fl_sub_ = this->create_subscription<aid_robot_msgs::msg::BoolSensor>(
        "/cliff_front_left", qos,
        std::bind(&SensorDiagnosticsNode::cliff_fl_callback, this, _1));

    // 悬崖-前右
    cliff_fr_sub_ = this->create_subscription<aid_robot_msgs::msg::BoolSensor>(
        "/cliff_front_right", qos,
        std::bind(&SensorDiagnosticsNode::cliff_fr_callback, this, _1));

    // 悬崖-后左
    cliff_rl_sub_ = this->create_subscription<aid_robot_msgs::msg::BoolSensor>(
        "/cliff_rear_left", qos,
        std::bind(&SensorDiagnosticsNode::cliff_rl_callback, this, _1));

    // 悬崖-后右
    cliff_rr_sub_ = this->create_subscription<aid_robot_msgs::msg::BoolSensor>(
        "/cliff_rear_right", qos,
        std::bind(&SensorDiagnosticsNode::cliff_rr_callback, this, _1));
    upper_limit_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        "head_upper_limit", keep_last_qos,
        std::bind(&SensorDiagnosticsNode::upperLimitCallback, this, _1));
    lowwer_limit_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        "head_lower_limit", keep_last_qos,
        std::bind(&SensorDiagnosticsNode::lowwerLimitCallback, this, _1));
    // 定时器：周期性评估频率
    eval_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(eval_period_sec_),
        std::bind(&SensorDiagnosticsNode::timer_callback, this));
  
    auto make_twist = [](double lx, double az) {
        geometry_msgs::msg::Twist twist;
        twist.linear.x  = lx;
        twist.angular.z = az;
        return twist;
    };
    motion_mode_map_ = {
        {"turn_left",  make_twist(0.0,    0.2)},
        {"turn_right", make_twist(0.0,   -0.2)},
        {"go_ahead",   make_twist(0.1,   0.0)},
        {"go_back",    make_twist(-0.1,  0.0)},
    };
    version_map_ = {
        {"mcu_board",       {MCU_SEND_ID, MCU_RECV_ID}},
        {"electrical_board",{electrical_board_SEND_ID, electrical_board_RECV_ID}},
    };
    motion_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(20),
        std::bind(&SensorDiagnosticsNode::motionTimer, this));

    service_ = this->create_service<aid_robot_msgs::srv::SensorDiagnostics>(
        "sensor_diagnostics",
        std::bind(&SensorDiagnosticsNode::service_callback, this, _1, _2));
    header_up_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "header_up", 
        std::bind(&SensorDiagnosticsNode::upHeaderCallback, this,_1, _2));
    header_down_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "header_down", 
        std::bind(&SensorDiagnosticsNode::downHeaderCallback, this,_1, _2));
    motor_control_srv_ = this->create_service<aid_robot_msgs::srv::SetString>(
        "motor_detect_control",
        std::bind(&SensorDiagnosticsNode::motorDetectCallback, this, _1, _2));
    rom_version_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "get_rom_version",
        std::bind(&SensorDiagnosticsNode::getRomVersionCallback, this, _1, _2));
    haier_apk_version_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "get_haier_apk_version",
        std::bind(&SensorDiagnosticsNode::getHaierApkVersionCallback, this, _1, _2));


    selfcheck_apk_version_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "get_selfcheck_apk_version",
        std::bind(&SensorDiagnosticsNode::getSelfCheckApkVersionCallback, this, _1, _2));
    ros_ota_version_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "get_ros_ota_version",
        std::bind(&SensorDiagnosticsNode::getRosOtaVersionCallback, this, _1, _2));
    hub_version_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "get_hub_version",
        std::bind(&SensorDiagnosticsNode::getHubVersionCallback, this, _1, _2));

    get_embedded_version_ = this->create_service<aid_robot_msgs::srv::SetString>(
        "get_embedded_version",
        std::bind(&SensorDiagnosticsNode::getEmbeddedVersion, this, _1, _2));
    can3_transmit_pub_ = this->create_publisher<can_msgs::msg::Frame>("CAN/can3/transmit", 20);
    mcu_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions mcu_sub_opts;
    mcu_sub_opts.callback_group = mcu_cb_group_;
    can3_receive_sub_ = this->create_subscription<can_msgs::msg::Frame>(
        "CAN/can3/receive", 20,
        [this](const can_msgs::msg::Frame::SharedPtr msg) {
            // can_id 里面有标志位，需要& 取 29 位有效ID，不然拿不到正确的
            uint32_t raw_id = msg->id & 0x1FFFFFFFu;
            handlePowerBoardFrame(*msg, raw_id);
            std::lock_guard<std::mutex> lock(mcu_resp_mutex_);
            if (!mcu_resp_ready_ && raw_id == mcu_wait_id_) {
                mcu_resp_frame_ = *msg;
                mcu_resp_ready_ = true;
                mcu_resp_cv_.notify_one();
            }
        }, mcu_sub_opts);
    head_pose_pub_ = this->create_publisher<std_msgs::msg::Float32>("target_head_position", 10);
    vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    // 急停直接监听 e_stop 话题 std_msgs::msg::Int32
    RCLCPP_INFO(this->get_logger(),
        "Sensor diagnostics node started "
        "(eval_period=%.1fs, default_threshold=%.1fHz, rgbd_threshold=%.1fHz)",
        eval_period_sec_, default_threshold_hz_, rgbd_threshold_hz_);
    power_board_current_pub_ =
        this->create_publisher<aid_robot_msgs::msg::PowerBoardTelemetry>(
            "power_board_current", 10);
    power_board_voltage_pub_ =
        this->create_publisher<aid_robot_msgs::msg::PowerBoardTelemetry>(
            "power_board_voltage", 10);
    initEmergencyStopStatus();
}


// ==================== 话题回调 ====================

void SensorDiagnosticsNode::ultrasonic_callback(
    const sensor_msgs::msg::Range::SharedPtr /*msg*/)
{
    ultrasonic_count_++;
}

void SensorDiagnosticsNode::lidar_callback(
    const sensor_msgs::msg::LaserScan::SharedPtr /*msg*/)
{
    lidar_count_++;
}

void SensorDiagnosticsNode::gyroscope_callback(
    const sensor_msgs::msg::Imu::SharedPtr /*msg*/)
{
    gyroscope_count_++;
}

void SensorDiagnosticsNode::rear_camera_callback(
    const sensor_msgs::msg::Image::SharedPtr /*msg*/)
{
    rear_camera_count_++;
}

void SensorDiagnosticsNode::rgbd_aurora1_callback(
    const sensor_msgs::msg::PointCloud2::SharedPtr /*msg*/)
{
    rgbd_aurora1_count_++;
}

void SensorDiagnosticsNode::rgbd_aurora2_callback(
    const sensor_msgs::msg::PointCloud2::SharedPtr /*msg*/)
{
    rgbd_aurora2_count_++;
}

void SensorDiagnosticsNode::cliff_fl_callback(
    const aid_robot_msgs::msg::BoolSensor::SharedPtr msg) {
    cliff_fl_ok_ = (msg->triggered != aid_robot_msgs::msg::BoolSensor::UNKNOWN);
}

void SensorDiagnosticsNode::cliff_fr_callback(
    const aid_robot_msgs::msg::BoolSensor::SharedPtr msg) {
    cliff_fr_ok_ = (msg->triggered != aid_robot_msgs::msg::BoolSensor::UNKNOWN);
}

void SensorDiagnosticsNode::cliff_rl_callback(
    const aid_robot_msgs::msg::BoolSensor::SharedPtr msg) {
    cliff_rl_ok_ = (msg->triggered != aid_robot_msgs::msg::BoolSensor::UNKNOWN);
}

void SensorDiagnosticsNode::cliff_rr_callback(
    const aid_robot_msgs::msg::BoolSensor::SharedPtr msg) {
    cliff_rr_ok_ = (msg->triggered != aid_robot_msgs::msg::BoolSensor::UNKNOWN);
}

void SensorDiagnosticsNode::upperLimitCallback(
    const std_msgs::msg::Float32::SharedPtr msg) {
    RCLCPP_INFO(this->get_logger(), "Received head upper limit: %f, ", msg->data);
    lower_limit_ = msg->data - 0.05; //兼容了海尔应用，这个需要反一下
}
void SensorDiagnosticsNode::lowwerLimitCallback(
    const std_msgs::msg::Float32::SharedPtr msg) {
    RCLCPP_INFO(this->get_logger(), "Received head lowwer limit: %f", msg->data);
    upper_limit_ = msg->data + 0.05; //兼容了海尔应用，这个需要反一下
}
// ==================== 定时器回调 ====================

void SensorDiagnosticsNode::timer_callback()
{
    // 计算频率
    ultrasonic_hz_   = static_cast<double>(ultrasonic_count_)   / eval_period_sec_;
    lidar_hz_        = static_cast<double>(lidar_count_)        / eval_period_sec_;
    gyroscope_hz_    = static_cast<double>(gyroscope_count_)    / eval_period_sec_;
    rear_camera_hz_  = static_cast<double>(rear_camera_count_)  / eval_period_sec_;
    rgbd_aurora1_hz_ = static_cast<double>(rgbd_aurora1_count_) / eval_period_sec_;
    rgbd_aurora2_hz_ = static_cast<double>(rgbd_aurora2_count_) / eval_period_sec_;
    cliff_fl_hz_     = static_cast<double>(cliff_fl_count_)     / eval_period_sec_;
    cliff_fr_hz_     = static_cast<double>(cliff_fr_count_)     / eval_period_sec_;
    cliff_rl_hz_     = static_cast<double>(cliff_rl_count_)     / eval_period_sec_;
    cliff_rr_hz_     = static_cast<double>(cliff_rr_count_)     / eval_period_sec_;

    // 判定通过/失败
    ultrasonic_ok_   = (ultrasonic_hz_   >= default_threshold_hz_);
    lidar_ok_        = (lidar_hz_        >= default_threshold_hz_);
    gyroscope_ok_    = (gyroscope_hz_    >= default_threshold_hz_);
    rear_camera_ok_  = (rear_camera_hz_  >= default_threshold_hz_);
    rgbd_aurora1_ok_ = (rgbd_aurora1_hz_ >= rgbd_threshold_hz_);
    rgbd_aurora2_ok_ = (rgbd_aurora2_hz_ >= rgbd_threshold_hz_);

    // 清零计数器
    ultrasonic_count_   = 0;
    lidar_count_        = 0;
    gyroscope_count_    = 0;
    rear_camera_count_  = 0;
    rgbd_aurora1_count_ = 0;
    rgbd_aurora2_count_ = 0;
    cliff_fl_count_     = 0;
    cliff_fr_count_     = 0;
    cliff_rl_count_     = 0;
    cliff_rr_count_     = 0;
}
void SensorDiagnosticsNode::motionTimer() {
    if (!active_) return;
    if (this->now() > end_time_) {
        active_ = false;
        vel_pub_->publish(geometry_msgs::msg::Twist());
        return;
    }
    vel_pub_->publish(vel_msg_);
}

void SensorDiagnosticsNode::initEmergencyStopStatus() {
    can_msgs::msg::Frame query;
    query.id = E_STOP_QUERY_ID;
    query.dlc = 8;
    std::fill(query.data.begin(), query.data.end(), 0);
    usleep(1e5);
    can3_transmit_pub_->publish(query);
    RCLCPP_INFO(this->get_logger(), "Sent one-time emergency-stop query (CAN ID 0x316)");
}

bool SensorDiagnosticsNode::runCommand(const char* cmd, std::string& output) {
    std::array<char, 256> buffer{};
    FILE* pipe = popen(cmd, "r");
    if (!pipe) return false;
    while (fgets(buffer.data(), buffer.size(), pipe)) {
        output += buffer.data();
    }
    int status = pclose(pipe);
    while (!output.empty() && (output.back() == '\n' || output.back() == '\r')) {
        output.pop_back();
    }
    return status == 0 && !output.empty();
}

void SensorDiagnosticsNode::updatePowerBoardIoStatus(uint8_t io_status_mask) {
    power_board_telemetry_.flag_power_hold = (io_status_mask & 0x01u) != 0u;
    power_board_telemetry_.flag_mcu_12v_enabled = (io_status_mask & 0x02u) != 0u;
    power_board_telemetry_.flag_ven_12v = (io_status_mask & 0x04u) != 0u;
    power_board_telemetry_.flag_chassis_24v_enabled = (io_status_mask & 0x08u) != 0u;
    power_board_telemetry_.flag_arm_24v_enabled = (io_status_mask & 0x10u) != 0u;
    power_board_telemetry_.flag_fan_enabled = (io_status_mask & 0x20u) != 0u;
    power_board_telemetry_.flag_chest_light_enabled = (io_status_mask & 0x40u) != 0u;
}

void SensorDiagnosticsNode::handlePowerBoardFrame(
    const can_msgs::msg::Frame & msg, uint32_t raw_id) {
    if (msg.dlc != 8) {
        return;
    }
    if (raw_id == POWER_BOARD_CURRENT_ID) {
        handlePowerBoardCurrentFrame(msg);
    } else if (raw_id == POWER_BOARD_VOLTAGE_ID) {
        handlePowerBoardVoltageFrame(msg);
    }
}

void SensorDiagnosticsNode::handlePowerBoardCurrentFrame(
    const can_msgs::msg::Frame & msg) {
    aid_robot_msgs::msg::PowerBoardTelemetry telemetry;
    {
        std::lock_guard<std::mutex> lock(power_board_mutex_);
        power_board_telemetry_.chassis_motor_current = static_cast<float>(
            static_cast<int16_t>(
                (static_cast<uint16_t>(msg.data[1]) << 8) | msg.data[0])) * 0.001f;
        power_board_telemetry_.arm_joint_current = static_cast<float>(
            static_cast<int16_t>(
                (static_cast<uint16_t>(msg.data[3]) << 8) | msg.data[2])) * 0.001f;
        power_board_telemetry_.power_12v_current = static_cast<float>(
            static_cast<int16_t>(
                (static_cast<uint16_t>(msg.data[5]) << 8) | msg.data[4])) * 0.001f;
        updatePowerBoardIoStatus(msg.data[7]);
        power_board_telemetry_.timestamp = this->now();
        telemetry = power_board_telemetry_;
    }
    power_board_current_pub_->publish(telemetry);
}

void SensorDiagnosticsNode::handlePowerBoardVoltageFrame(const can_msgs::msg::Frame & msg) {
    aid_robot_msgs::msg::PowerBoardTelemetry telemetry;
    {
        std::lock_guard<std::mutex> lock(power_board_mutex_);
        power_board_telemetry_.adapter_voltage = static_cast<float>(
            (static_cast<uint16_t>(msg.data[1]) << 8) | msg.data[0]) * 0.001f;
        power_board_telemetry_.power_voltage = static_cast<float>(
            (static_cast<uint16_t>(msg.data[3]) << 8) | msg.data[2]) * 0.001f;
        power_board_telemetry_.qualcomm_power_12v_voltage = static_cast<float>(
            (static_cast<uint16_t>(msg.data[5]) << 8) | msg.data[4]) * 0.001f;
        updatePowerBoardIoStatus(msg.data[7]);
        power_board_telemetry_.timestamp = this->now();
        telemetry = power_board_telemetry_;
    }
    power_board_voltage_pub_->publish(telemetry);
}

// ==================== 服务回调 ====================

void SensorDiagnosticsNode::service_callback(
    const std::shared_ptr<aid_robot_msgs::srv::SensorDiagnostics::Request> /*request*/,
    std::shared_ptr<aid_robot_msgs::srv::SensorDiagnostics::Response> response)
{
    RCLCPP_INFO(this->get_logger(), "=== Sensor diagnostics requested ===");

    response->ultrasonic                = ultrasonic_ok_;
    response->lidar                     = lidar_ok_;
    response->gyroscope                 = gyroscope_ok_;
    response->rear_camera               = rear_camera_ok_;
    response->rgbd_aurora1_pointcloud   = rgbd_aurora1_ok_;
    response->rgbd_aurora2_pointcloud   = rgbd_aurora2_ok_;
    response->cliff_front_left          = cliff_fl_ok_;
    response->cliff_front_right         = cliff_fr_ok_;
    response->cliff_rear_left           = cliff_rl_ok_;
    response->cliff_rear_right          = cliff_rr_ok_;

    RCLCPP_INFO(this->get_logger(), "Result: %s",
                (ultrasonic_ok_ && lidar_ok_ && gyroscope_ok_ && rear_camera_ok_ &&
                 rgbd_aurora1_ok_ && rgbd_aurora2_ok_ && cliff_fl_ok_ &&
                 cliff_fr_ok_ && cliff_rl_ok_ && cliff_rr_ok_)
                ? "ALL PASSED" : "SOME FAILED");
}

void SensorDiagnosticsNode::upHeaderCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response>response) {
    auto msg = std_msgs::msg::Float32();
    msg.data = upper_limit_;
    head_pose_pub_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "Publish head pose: %f", msg.data);
    response->message = "set success";
    response->success = "true";
}

void SensorDiagnosticsNode::downHeaderCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response>response) {
    auto msg = std_msgs::msg::Float32();
    msg.data = lower_limit_;
    head_pose_pub_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "Publish head pose: %f", msg.data);
    response->message = "set success";
    response->success = "true";
}

void SensorDiagnosticsNode::motorDetectCallback(
    const std::shared_ptr<aid_robot_msgs::srv::SetString::Request> request,
    std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response) {
    auto it = motion_mode_map_.find(request->data);
    if (it == motion_mode_map_.end()) {
        response->message = "unknown command: " + request->data;
        response->success = "false";
        return;
    }
    vel_msg_ = it->second;
    end_time_ = this->get_clock()->now() + rclcpp::Duration::from_seconds(5.0);
    active_ = true;
    response->message = "set success";
    response->success = "true";
}

void SensorDiagnosticsNode::getEmbeddedVersion(
    const std::shared_ptr<aid_robot_msgs::srv::SetString::Request> request,
    std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response) {
    auto it = version_map_.find(request->data);
    if (it == version_map_.end()){
        response->message = "unknown command: " + request->data;
        response->success = "false";
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mcu_resp_mutex_);
        mcu_resp_ready_ = false;
        mcu_wait_id_    = it->second.RECV_ID;
        RCLCPP_INFO(this->get_logger(), "mcu_wait_id change to  id=0x%08X", mcu_wait_id_);
    }
    // 发送扩展 RTR 帧至 CAN/can3/transmit，广播发送等待对应的返回
    can_msgs::msg::Frame req;
    req.header.stamp = this->now();
    req.id          = it->second.SEND_ID;
    req.is_extended = true;
    req.is_rtr      = true;
    req.dlc         = 0;
    can3_transmit_pub_->publish(req);
    RCLCPP_INFO(this->get_logger(), "Sent RTR frame id=0x%08X", req.id);

    std::unique_lock<std::mutex> lock(mcu_resp_mutex_);
    if (!mcu_resp_cv_.wait_for(lock, std::chrono::seconds(1),
            [this] { return mcu_resp_ready_; })) {
        response->success = false;
        response->message = "Timeout: no response from MCU (node 0x01)";
        RCLCPP_WARN(this->get_logger(), "MCU version query timeout");
        return;
    }

    can_msgs::msg::Frame resp = mcu_resp_frame_;
    lock.unlock();

    // 解析版本信息
    const uint32_t hw_ver  = (static_cast<uint32_t>(resp.data[0]) << 16)
                           | (static_cast<uint32_t>(resp.data[1]) <<  8)
                           |  static_cast<uint32_t>(resp.data[2]);
    const uint32_t sw_ver  = (static_cast<uint32_t>(resp.data[3]) << 16)
                           | (static_cast<uint32_t>(resp.data[4]) <<  8)
                           |  static_cast<uint32_t>(resp.data[5]);
    const uint32_t app_type = (static_cast<uint32_t>(resp.data[7]) << 8)
                            |  static_cast<uint32_t>(resp.data[6]);

    const std::string type_str = (app_type == MCU_APP_TYPE_APP)  ? "APP"
                                : (app_type == MCU_APP_TYPE_BOOT) ? "BOOT"
                                : "UNKNOWN";
    response->message = "hw_ver: v" +
        std::to_string((hw_ver >> 16) & 0xFF) + "." +
        std::to_string((hw_ver >>  8) & 0xFF) + "." +
        std::to_string( hw_ver        & 0xFF) + ", sw_ver: v" +
        std::to_string((sw_ver >> 16) & 0xFF) + "." +
        std::to_string((sw_ver >>  8) & 0xFF) + "." +
        std::to_string( sw_ver        & 0xFF) + ", type: " + type_str;
    response->success = true;
    RCLCPP_INFO(this->get_logger(), "MCU version: %s", response->message.c_str());
}

void SensorDiagnosticsNode::getRomVersionCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    std::string result;
    std::array<char, 256> buffer;
    FILE* pipe = popen("and -s \"getprop ro.build.version.incremental\"", "r");
    if (!pipe) {
        response->success = false;
        response->message = "Failed to execute command";
        return;
    }
    while (fgets(buffer.data(), buffer.size(), pipe) != nullptr) {
        result += buffer.data();
    }
    pclose(pipe);
    // 去除末尾换行符
    if (!result.empty() && result.back() == '\n') {
        result.pop_back();
    }
    response->success = true;
    response->message = result;
    RCLCPP_INFO(this->get_logger(), "ROM version: %s", result.c_str());
}

void SensorDiagnosticsNode::getHaierApkVersionCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    static const char cmd[] =
        "sh -c '"
        "for pkg in com.xingchidongli.robot.launcher "
        "com.xingchidongli.robot.aichat "
        "com.xingchidongli.robot.service.microphone; "
        "do "
        "path=$(pm path $pkg 2>/dev/null | head -n 1 | cut -d: -f2); "
        "[ -n \"$path\" ] && md5sum $path || echo \"$pkg: not installed\"; "
        "done'";
    std::string result;
    char buffer[256];
    FILE* pipe = popen(cmd, "r");
    if (!pipe) {
        response->success = false;
        response->message = "Failed to execute command";
        return;
    }
    while (fgets(buffer, sizeof(buffer), pipe) != nullptr) {
        result += buffer;
    }
    pclose(pipe);
    if (!result.empty() && result.back() == '\n') {
        result.pop_back();
    }
    response->success = true;
    response->message = result;
    RCLCPP_INFO(this->get_logger(), "Haier APK version: %s", result.c_str());
}

void SensorDiagnosticsNode::getSelfCheckApkVersionCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    std::string result;
    char buffer[256];
    FILE* pipe = popen("adb shell dumpsys package com.aplux.hardwarediagnostic | grep versionName", "r");
    if (!pipe) {
        response->success = false;
        response->message = "Failed to execute command";
        return;
    }
    while (fgets(buffer, sizeof(buffer), pipe) != nullptr) {
        result += buffer;
    }
    pclose(pipe);
    if (!result.empty() && result.back() == '\n') {
        result.pop_back();
    }
    response->success = true;
    response->message = result;
    RCLCPP_INFO(this->get_logger(), "SelfCheck APK version: %s", result.c_str());
}

void SensorDiagnosticsNode::getRosOtaVersionCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    static const char cmd[] =
        "curl -s -H 'X-OTA-Token: test-token' "
        "'http://127.0.0.1:8086/api/v1/frontend/agent-version'";
    std::string output;
    if (!runCommand(cmd, output)) {
        response->success = false;
        response->message = output.empty() ? "ROS OTA query failed" : output;
        RCLCPP_WARN(this->get_logger(), "%s", response->message.c_str());
        return;
    }
    std::smatch m;
    if (std::regex_search(output, m, std::regex(R"re("version"\s*:\s*"([^"]+)")re"))) {
        response->success = true;
        response->message = m[1].str();
    } else {
        response->success = false;
        response->message = output;
    }
    RCLCPP_INFO(this->get_logger(), "ROS OTA version: %s", response->message.c_str());
}

void SensorDiagnosticsNode::getHubVersionCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    static const char cmd[] =
        "python3 -c \""
        "import usb.core,usb.util;"
        "dev=usb.core.find(idVendor=0x1d50,idProduct=0x606f);"
        "dev is not None or (_ for _ in ()).throw(Exception('device not found'));"
        "intf=0;"
        "dev.is_kernel_driver_active(intf) and dev.detach_kernel_driver(intf);"
        "dev.set_configuration();"
        "res=dev.ctrl_transfer(0xC0,0x05,0,0,12,timeout=1000);"
        "raw=bytes(res).rstrip(b'\\x00');"
        "print(raw.decode('ascii') if raw and all(32<=b<127 for b in raw) "
        "else ' '.join(format(b,'02X') for b in raw));"
        "usb.util.dispose_resources(dev)"
        "\" 2>&1";

    std::string output;
    if (!runCommand(cmd, output)) {
        response->success = false;
        response->message = output.empty() ? "HUB version query failed" : output;
        RCLCPP_WARN(this->get_logger(), "%s", response->message.c_str());
        return;
    }
    std::vector<uint8_t> data;
    std::istringstream iss(output);
    std::string h;
    while (iss >> h) data.push_back(static_cast<uint8_t>(std::stoul(h, nullptr, 16)));
    if (data.size() < 6) {
        response->success = false;
        response->message = "Invalid HUB version data: " + output;
        RCLCPP_WARN(this->get_logger(), "%s", response->message.c_str());
        return;
    }
    response->message = "hw_ver: v" +
        std::to_string(static_cast<uint32_t>(data[0])) + "." +
        std::to_string(static_cast<uint32_t>(data[1])) + "." +
        std::to_string(static_cast<uint32_t>(data[2])) + ", sw_ver: v" +
        std::to_string(static_cast<uint32_t>(data[3])) + "." +
        std::to_string(static_cast<uint32_t>(data[4])) + "." +
        std::to_string(static_cast<uint32_t>(data[5]));
    response->success = true;
    RCLCPP_INFO(this->get_logger(), "HUB version: %s", response->message.c_str());
}


}  // namespace sensor_diagnostics
