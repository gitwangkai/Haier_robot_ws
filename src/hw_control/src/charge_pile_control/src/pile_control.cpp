#include "pile_control.hpp"
#include <algorithm>
#include <iomanip>

using namespace Aid::PileControl;
using namespace open;

// 静态 FSM 注册 —— 参照 openfsm test.cpp
static void RegisterFSM() {
    OpenFSM::RegisterAction<ActionIdle>("ActionIdle");
    OpenFSM::RegisterAction<ActionSendCmd>("ActionSendCmd");
    OpenFSM::RegisterAction<ActionWaitResp>("ActionWaitResp");
    OpenFSM::RegisterAction<ActionRetry>("ActionRetry");
    OpenFSM::RegisterAction<ActionSuccess>("ActionSuccess");
    OpenFSM::RegisterAction<ActionFailed>("ActionFailed");

    OpenFSM::RegisterState("StateIdle",     {"ActionIdle"},     EStateIdle);
    OpenFSM::RegisterState("StateSendCmd",  {"ActionSendCmd"},  EStateSendCmd);
    OpenFSM::RegisterState("StateWaitResp", {"ActionWaitResp"}, EStateWaitResp);
    OpenFSM::RegisterState("StateRetry",    {"ActionRetry"},    EStateRetry);
    OpenFSM::RegisterState("StateSuccess",  {"ActionSuccess"},  EStateSuccess);
    OpenFSM::RegisterState("StateFailed",   {"ActionFailed"},   EStateFailed);

    OpenFSM::RegisterRelation("StateIdle",     {"StateSendCmd"});
    OpenFSM::RegisterRelation("StateSendCmd",  {"StateWaitResp"});
    OpenFSM::RegisterRelation("StateWaitResp", {"StateSuccess", "StateFailed", "StateRetry"});
    OpenFSM::RegisterRelation("StateRetry",    {"StateWaitResp", "StateFailed"});
    OpenFSM::RegisterRelation("StateSuccess",  {"StateIdle"});
    OpenFSM::RegisterRelation("StateFailed",   {"StateIdle"});
}

// Action 实现  —— 每个 Action 单一职责，无 switch / 嵌套 if-else
// ---- ActionIdle: 等待 pending_cmd_ ----
void ActionIdle::enter(OpenFSM& fsm) const {
    LOG_DEBUG << "[FSM] → Idle";
}

void ActionIdle::update(OpenFSM& fsm) const {
    auto* node = fsm.custom<PileControl>();
    if (node->pending_cmd_.load() != PileControl::PendingCmd::kNone) {
        fsm.nextState(EStateSendCmd);
    }
}

void ActionIdle::exit(OpenFSM& /*fsm*/) const {}

// ---- ActionSendCmd: 发送 CAN 帧并转入等待 ----
void ActionSendCmd::enter(OpenFSM& fsm) const {
    auto* node = fsm.custom<PileControl>();
    node->retry_count_.store(0);
    node->can_resp_status_.store(CanRespStatus::kNone);
    node->wait_start_time_ = node->now();
    node->sendPileCan();
    LOG(INFO) << "[FSM] → SendCmd  (cmd="
              << (node->pending_cmd_.load() == PileControl::PendingCmd::kOpen ? "OPEN" : "CLOSE")
              << ")";
}

void ActionSendCmd::update(OpenFSM& fsm) const {
    fsm.nextState(EStateWaitResp);
}

void ActionSendCmd::exit(OpenFSM& /*fsm*/) const {}

// ---- ActionWaitResp: 等待 CAN 回复，按映射表跳转 ----
void ActionWaitResp::enter(OpenFSM& fsm) const {
    auto* node = fsm.custom<PileControl>();
    node->wait_start_time_ = node->now();
    LOG_DEBUG << "[FSM] → WaitResp";
}

void ActionWaitResp::update(OpenFSM& fsm) const {
    auto* node = fsm.custom<PileControl>();
    auto resp = node->can_resp_status_.load();

    // 尚未收到回复 → 仅检查超时
    if (resp == CanRespStatus::kNone) {
        double elapsed = (node->now() - node->wait_start_time_).seconds();
        if (elapsed > PileControl::kWaitRespTimeoutSec) {
            LOG(WARNING) << "[FSM] WaitResp 超时 (" << elapsed << "s)，视为未响应";
            fsm.nextState(EStateRetry);
        }
        return;
    }

    // 收到回复 → 查映射表决定下一个状态（替代 switch-case）
    fsm.nextState(kRespTransitionTable.at(resp));
}

void ActionWaitResp::exit(OpenFSM& /*fsm*/) const {}

// ---- ActionRetry: 重试一次并回 WaitResp，或超限转 Failed ----
void ActionRetry::enter(OpenFSM& fsm) const {
    auto* node = fsm.custom<PileControl>();
    node->retry_count_.fetch_add(1);
    node->can_resp_status_.store(CanRespStatus::kNone);
    node->sendPileCan();
    LOG(WARNING) << "[FSM] → Retry  #" << node->retry_count_.load()
                 << " / " << PileControl::kMaxRetries;
}

void ActionRetry::update(OpenFSM& fsm) const {
    auto* node = fsm.custom<PileControl>();
    // 索引数组替代 if-else：false(0)→WaitResp, true(1)→Failed
    static constexpr int kRetryRoute[] = {EStateWaitResp, EStateFailed};
    bool exceeded = (node->retry_count_.load() >= PileControl::kMaxRetries);
    fsm.nextState(kRetryRoute[exceeded]);
}

void ActionRetry::exit(OpenFSM& /*fsm*/) const {}

// ---- ActionSuccess: 通知 service、回 Idle ----
void ActionSuccess::enter(OpenFSM& fsm) const {
    auto* node = fsm.custom<PileControl>();
    const char* cmd_str =
        (node->pending_cmd_.load() == PileControl::PendingCmd::kOpen)
            ? "开启" : "关闭";
    LOG(INFO) << "[FSM] → Success  充电桩" << cmd_str << "成功!";

    {
        std::lock_guard<std::mutex> lock(node->result_mutex_);
        node->result_ready_   = true;
        node->result_success_ = true;
        node->result_message_ = std::string("充电桩") + cmd_str + "成功";
    }
    node->result_cv_.notify_all();
    node->last_executed_cmd_.store(node->pending_cmd_.load());  // 记录本次成功执行的命令
    node->pending_cmd_.store(PileControl::PendingCmd::kNone);
}

void ActionSuccess::update(OpenFSM& fsm) const {
    fsm.nextState(EStateIdle);
}

void ActionSuccess::exit(OpenFSM& /*fsm*/) const {}

// ---- ActionFailed: 通知 service、回 Idle ----
void ActionFailed::enter(OpenFSM& fsm) const {
    auto* node = fsm.custom<PileControl>();

    // 失败原因映射表（数据驱动，无 if-else 链）
    static const std::map<CanRespStatus, std::string> kReasonTable = {
        {CanRespStatus::kFailed,     "充电桩回复失败"},
        {CanRespStatus::kNoResponse, "充电桩未响应，重试耗尽"},
        {CanRespStatus::kNone,       "等待超时，重试耗尽"},
    };
    auto it = kReasonTable.find(node->can_resp_status_.load());
    std::string reason = (it != kReasonTable.end()) ? it->second : "未知原因";

    LOG(ERROR) << "[FSM] → Failed  原因: " << reason;

    {
        std::lock_guard<std::mutex> lock(node->result_mutex_);
        node->result_ready_   = true;
        node->result_success_ = false;
        node->result_message_ = "操作失败: " + reason;
    }
    node->result_cv_.notify_all();
    node->pending_cmd_.store(PileControl::PendingCmd::kNone);
}

void ActionFailed::update(OpenFSM& fsm) const {
    fsm.nextState(EStateIdle);
}

void ActionFailed::exit(OpenFSM& ) const {}

// PileControl Node 实现
PileControl::PileControl(const std::string& nodename)
    : rclcpp::Node(nodename)
{
    LOG(INFO) << "[INIT] 开始初始化 PileControl ...";
    RegisterFSM();

    // ----- FSM 初始化 -----
    fsm_.setCustom(this);
    fsm_.setStates({EStateIdle, EStateSendCmd, EStateWaitResp,
                    EStateRetry, EStateSuccess, EStateFailed});
    fsm_.enterState(EStateIdle);
    LOG(INFO) << "[INIT] FSM 初始化完成，当前状态=" << fsm_.focusEState();

    // ----- 创建独立回调组 -----
    // timer 和 subscription 用 Reentrant 组，不会被 service 阻塞
    timer_cb_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    sub_cb_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    srv_cb_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    LOG(INFO) << "[INIT] 回调组创建完成 (timer/sub/srv 三组独立)";

    // ----- CAN publisher / subscriber -----
    can_pub_ = this->create_publisher<can_msgs::msg::Frame>(
        "CAN/can3/transmit", 10);

    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = sub_cb_group_;
    can_sub_ = this->create_subscription<can_msgs::msg::Frame>(
        "CAN/can3/receive", 10,
        std::bind(&PileControl::canFrameCallback, this, std::placeholders::_1),
        sub_opts);

    // ----- dock_state subscriber -----
    dock_state_sub_ = this->create_subscription<std_msgs::msg::String>(
        "dock_state", 10,
        std::bind(&PileControl::dockStateCallback, this, std::placeholders::_1),
        sub_opts);

    // ----- Service servers（独立回调组，阻塞不影响 timer/sub）-----
    open_pile_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "open_pile",
        std::bind(&PileControl::openPile, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        srv_cb_group_);
    close_pile_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "close_pile",
        std::bind(&PileControl::closePile, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        srv_cb_group_);
    query_pile_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "query_pile_status",
        std::bind(&PileControl::queryPileStatus, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        srv_cb_group_);

    // ----- FSM 定时驱动（独立回调组，不被 service 阻塞）-----
    fsm_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(kFsmTickMs),
        [this]() { fsm_.update(); },
        timer_cb_group_);

    LOG(INFO) << "PileControl 节点已启动 (FSM tick=" << kFsmTickMs
              << "ms, 重试上限=" << kMaxRetries
              << ", 等待超时=" << kWaitRespTimeoutSec << "s)";
}

PileControl::~PileControl() {
    // 唤醒可能阻塞在 service handler 中的线程
    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        result_ready_ = true;
    }
    result_cv_.notify_all();
    {
        std::lock_guard<std::mutex> lock(query_mutex_);
        query_ready_ = true;
    }
    query_cv_.notify_all();
    LOG(INFO) << "PileControl 节点已关闭";
}

// CAN 帧发送 —— 统一接口，open/close 由 pending_cmd_ 决定
void PileControl::sendPileCan() {
    auto frame = can_msgs::msg::Frame();
    frame.id  = kCanIdSendCmd;
    frame.dlc = 6;
    std::fill(frame.data.begin(), frame.data.end(), 0);
    frame.data[0] =
        (pending_cmd_.load() == PendingCmd::kOpen) ? 1 : 0;
    can_pub_->publish(frame);
    LOG(INFO) << "[CAN TX] ID=0x" << std::hex << std::uppercase << kCanIdSendCmd
              << std::dec << "  data[0]=" << static_cast<int>(frame.data[0]);
}

// ============================================================================
// CAN 查询帧发送 —— 0x311, dlc=0
// ============================================================================
void PileControl::sendQueryCan() {
    auto frame = can_msgs::msg::Frame();
    frame.id  = kCanIdQueryStatus;
    frame.dlc = 0;
    std::fill(frame.data.begin(), frame.data.end(), 0);
    can_pub_->publish(frame);
    LOG(INFO) << "[CAN TX] 查询充电桩状态  ID=0x" << std::hex << std::uppercase
              << kCanIdQueryStatus << std::dec;
}

// ============================================================================
// CAN 接收回调 —— 处理控制回复(0x112)和查询回复(0x111)
// ============================================================================
void PileControl::canFrameCallback(const can_msgs::msg::Frame::SharedPtr msg) {
    // ── 充电桩状态查询回复 (0x111) ──
    if (msg->id == kCanIdQueryResp) {
        static const std::map<uint8_t, QueryRespStatus> kQueryStatusMap = {
            {0, QueryRespStatus::kNotCharging},
            {1, QueryRespStatus::kCharging},
            {2, QueryRespStatus::kNoResponse},
        };
        auto it = kQueryStatusMap.find(msg->data[0]);
        if (it != kQueryStatusMap.end()) {
            {
                std::lock_guard<std::mutex> lock(query_mutex_);
                query_resp_status_.store(it->second);
                query_ready_ = true;
            }
            query_cv_.notify_all();
            LOG(INFO) << "[CAN RX] 查询回复 data[0]=" << static_cast<int>(msg->data[0])
                      << " → QueryRespStatus=" << static_cast<int>(it->second);
        } else {
            LOG(WARNING) << "[CAN RX] 查询回复未知状态 data[0]="
                         << static_cast<int>(msg->data[0]);
        }
        return;
    }

    // ── 充电桩控制回复 (0x112) ──
    if (msg->id != kCanIdRespStatus) return;

    if (fsm_.focusEState() != EStateWaitResp) {
        LOG(WARNING) << "[CAN RX] FSM 不在 WaitResp 状态(当前="
                     << fsm_.focusEState() << ")，忽略控制回复帧";
        return;
    }

    // CAN data[0] → CanRespStatus 映射表
    static const std::map<uint8_t, CanRespStatus> kStatusMap = {
        {0, CanRespStatus::kFailed},
        {1, CanRespStatus::kSuccess},
        {2, CanRespStatus::kNoResponse},
    };
    auto it = kStatusMap.find(msg->data[0]);
    if (it != kStatusMap.end()) {
        can_resp_status_.store(it->second);
        LOG(INFO) << "[CAN RX] 控制回复 data[0]=" << static_cast<int>(msg->data[0])
                  << " → CanRespStatus=" << static_cast<int>(it->second);
    } else {
        LOG(WARNING) << "[CAN RX] 控制回复未知状态 data[0]="
                     << static_cast<int>(msg->data[0]);
    }
}

// dock_state 回调 —— 连续收到 kRequiredConsecutiveFrames 帧相同指令才触发 FSM
void PileControl::dockStateCallback(const std_msgs::msg::String::SharedPtr msg) {
    // dock_state → PendingCmd 映射表
    static const std::map<std::string, PendingCmd> kCmdMap = {
        {"undock",        PendingCmd::kClose},
        {"goto_dock_pose", PendingCmd::kOpen},
    };
    auto it = kCmdMap.find(msg->data);
    if (it == kCmdMap.end()) {
        // 不在映射表中，重置连续帧计数
        pending_dock_state_.clear();
        pending_dock_count_ = 0;
        return;
    }

    // 连续帧计数：与上一帧相同则累加，否则重置为 1
    if (msg->data == pending_dock_state_) {
        pending_dock_count_++;
    } else {
        pending_dock_state_ = msg->data;
        pending_dock_count_ = 1;
    }

    LOG_DEBUG << "dock_state [" << msg->data << "] 连续帧计数: "
              << pending_dock_count_ << " / " << kRequiredConsecutiveFrames;

    // 未达到阈值，继续等待
    if (pending_dock_count_ < kRequiredConsecutiveFrames) return;

    // 达到阈值后重置计数，避免后续重复触发
    pending_dock_count_ = 0;

    // 语义去重：与上次成功执行的命令相同则跳过（避免重复下发 CAN 帧）
    if (it->second == last_executed_cmd_.load()) {
        LOG_DEBUG << "dock_state [" << msg->data << "] 对应命令与上次相同，跳过";
        return;
    }

    // FSM 空闲时才接受新指令
    if (fsm_.focusEState() != EStateIdle) {
        LOG(WARNING) << "dock_state [" << msg->data << "] 被忽略：FSM 忙碌";
        return;
    }

    pending_cmd_.store(it->second);
    LOG(INFO) << "dock_state [" << msg->data << "] 连续" << kRequiredConsecutiveFrames
              << "帧确认 → " << (it->second == PendingCmd::kOpen ? "OPEN" : "CLOSE");
}

// Service handlers
void PileControl::openPile(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    LOG(INFO) << "收到 open_pile 服务请求";
    executeAndWaitResult(PendingCmd::kOpen, response);
}

void PileControl::closePile(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    LOG(INFO) << "收到 close_pile 服务请求";
    executeAndWaitResult(PendingCmd::kClose, response);
}

// ============================================================================
// 查询充电桩状态 —— 直接 CAN 请求-应答，不走 FSM
// ============================================================================
void PileControl::queryPileStatus(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    LOG(INFO) << "收到 query_pile_status 服务请求";

    {
        std::lock_guard<std::mutex> lock(query_mutex_);
        query_ready_ = false;
        query_resp_status_.store(QueryRespStatus::kNone);
    }

    sendQueryCan();

    // 等待回复，超时 kWaitRespTimeoutSec
    auto deadline = std::chrono::steady_clock::now()
                  + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                        std::chrono::duration<double>(kWaitRespTimeoutSec));
    {
        std::unique_lock<std::mutex> lock(query_mutex_);
        while (!query_ready_) {
            if (!rclcpp::ok()) {
                response->success = false;
                response->message = "节点正在关闭";
                return;
            }
            if (query_cv_.wait_until(lock, deadline) == std::cv_status::timeout) {
                if (!query_ready_) {
                    LOG(WARNING) << "[QUERY] 查询超时";
                    response->success = false;
                    response->message = "查询超时，充电桩未响应";
                    return;
                }
                break;
            }
        }
    }

    auto status = query_resp_status_.load();
    auto it = kQueryResultTable.find(status);
    if (it != kQueryResultTable.end()) {
        response->success = it->second.first;
        response->message = it->second.second;
    } else {
        response->success = false;
        response->message = "未知查询结果";
    }
    LOG(INFO) << "[QUERY] 查询完成  success=" << response->success
              << "  message=" << response->message;
}

void PileControl::executeAndWaitResult(
    PendingCmd cmd,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    LOG(INFO) << "[SVC] executeAndWaitResult 开始  cmd="
              << (cmd == PendingCmd::kOpen ? "OPEN" : "CLOSE")
              << "  当前FSM状态=" << fsm_.focusEState();

    if (fsm_.focusEState() != EStateIdle) {
        LOG(WARNING) << "[SVC] FSM 不在 Idle 状态，拒绝请求";
        response->success = false;
        response->message = "FSM 忙碌，请稍后重试";
        return;
    }

    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        result_ready_ = false;
    }

    pending_cmd_.store(cmd);
    LOG(INFO) << "[SVC] pending_cmd_ 已设置，等待 FSM 完成 ...";

    // 阻塞等待 FSM 执行完成（Success/Failed 的 enter() 会 notify）
    // 使用 wait_for 周期唤醒，检查 rclcpp::ok() 防止关机死锁
    {
        std::unique_lock<std::mutex> lock(result_mutex_);
        while (!result_ready_) {
            if (result_cv_.wait_for(lock, std::chrono::milliseconds(200)) == std::cv_status::timeout) {
                if (!rclcpp::ok()) {
                    LOG(WARNING) << "[SVC] 节点正在关闭，中止等待";
                    response->success = false;
                    response->message = "节点正在关闭";
                    pending_cmd_.store(PendingCmd::kNone);
                    return;
                }
            }
        }
    }

    LOG(INFO) << "[SVC] FSM 已完成  success=" << result_success_
              << "  message=" << result_message_;
    response->success = result_success_;
    response->message = result_message_;
}

// main
int main(int argc, char** argv) {
    AID_INIT_LOG(argv[0]);
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PileControl>("pile_control_node");
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    AID_SHUTDOWN_LOG();
    return 0;
}
