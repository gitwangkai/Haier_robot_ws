#ifndef CHARGE_PILE_CONTROL_INCLUDE_HPP_
#define CHARGE_PILE_CONTROL_INCLUDE_HPP_

#include <atomic>
#include <map>
#include <mutex>
#include <string>
#include <condition_variable>

#include "rclcpp/rclcpp.hpp"
#include "aid_logging.h"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "can_msgs/msg/frame.hpp"
#include "openfsm.hpp"

namespace Aid {
namespace PileControl {

// ============================================================================
// 状态枚举  —— 每个状态只做一件事，分支通过状态转移完成
// ============================================================================
enum EPileState {
    EStateIdle     = 100,  // 空闲，等待 pending_cmd_
    EStateSendCmd  = 101,  // 发送 CAN 帧（open/close 由 pending_cmd_ 决定）
    EStateWaitResp = 102,  // 等 CAN 回复，收到后按 response→state 表跳转
    EStateRetry    = 103,  // 重试：检查次数 → 重发 → 回 WaitResp
    EStateSuccess  = 104,  // 成功：通知 service、回 Idle
    EStateFailed   = 105,  // 失败：通知 service、回 Idle
};

// ============================================================================
// CAN 回复码  —— 与充电桩协议一一对应
// ============================================================================
enum class CanRespStatus : int {
    kNone       = -1,  // 尚未收到回复
    kFailed     = 0,   // data[0]=0 失败
    kSuccess    = 1,   // data[0]=1 成功
    kNoResponse = 2,   // data[0]=2 充电桩未响应
};

// CAN response → 下一个状态的映射表（消除 switch/if-else）
const std::map<CanRespStatus, int> kRespTransitionTable = {
    {CanRespStatus::kSuccess,    EStateSuccess},
    {CanRespStatus::kFailed,     EStateFailed},
    {CanRespStatus::kNoResponse, EStateRetry},
};

// ============================================================================
// 充电桩状态查询回复码 —— 0x311 查询 / 0x111 回复
// ============================================================================
enum class QueryRespStatus : int {
    kNone        = -1,  // 尚未收到回复
    kNotCharging = 0,   // data[0]=0 未在充电
    kCharging    = 1,   // data[0]=1 正在充电
    kNoResponse  = 2,   // data[0]=2 充电桩未响应
};

// 查询回复 → (success, message) 映射表
const std::map<QueryRespStatus, std::pair<bool, std::string>> kQueryResultTable = {
    {QueryRespStatus::kNotCharging, {true,  "未在充电"}},
    {QueryRespStatus::kCharging,    {true,  "正在充电"}},
    {QueryRespStatus::kNoResponse,  {false, "充电桩未响应"}},
};

// ============================================================================
// FSM Actions  —— 每个 Action 只关心一件事
// ============================================================================
class ActionIdle      : public open::OpenFSMAction {
    void enter(open::OpenFSM& fsm)  const override;
    void update(open::OpenFSM& fsm) const override;
    void exit(open::OpenFSM& fsm)   const override;
};

class ActionSendCmd   : public open::OpenFSMAction {
    void enter(open::OpenFSM& fsm)  const override;
    void update(open::OpenFSM& fsm) const override;
    void exit(open::OpenFSM& fsm)   const override;
};

class ActionWaitResp  : public open::OpenFSMAction {
    void enter(open::OpenFSM& fsm)  const override;
    void update(open::OpenFSM& fsm) const override;
    void exit(open::OpenFSM& fsm)   const override;
};

class ActionRetry     : public open::OpenFSMAction {
    void enter(open::OpenFSM& fsm)  const override;
    void update(open::OpenFSM& fsm) const override;
    void exit(open::OpenFSM& fsm)   const override;
};

class ActionSuccess   : public open::OpenFSMAction {
    void enter(open::OpenFSM& fsm)  const override;
    void update(open::OpenFSM& fsm) const override;
    void exit(open::OpenFSM& fsm)   const override;
};

class ActionFailed    : public open::OpenFSMAction {
    void enter(open::OpenFSM& fsm)  const override;
    void update(open::OpenFSM& fsm) const override;
    void exit(open::OpenFSM& fsm)   const override;
};

// ============================================================================
// PileControl Node
// ============================================================================
class PileControl : public rclcpp::Node {
public:
    explicit PileControl(const std::string& nodename);
    ~PileControl();

    // ---- 发送 CAN 帧 ----
    void sendPileCan();
    void sendQueryCan();

    // ---- 状态机实例 ----
    open::OpenFSM fsm_;

    // ---- 当前指令 ----
    enum class PendingCmd { kNone, kOpen, kClose };
    std::atomic<PendingCmd> pending_cmd_{PendingCmd::kNone};

    // ---- 上一次成功执行的指令（用于去重：相同命令不重复触发 FSM）----
    std::atomic<PendingCmd> last_executed_cmd_{PendingCmd::kNone};

    // ---- CAN 回复 ----
    std::atomic<CanRespStatus> can_resp_status_{CanRespStatus::kNone};

    // ---- 重试 ----
    std::atomic<int> retry_count_{0};
    static constexpr int kMaxRetries = 1000;

    // ---- 等待超时（WaitResp 状态下无 CAN 回复时的超时秒数）----
    rclcpp::Time wait_start_time_;
    static constexpr double kWaitRespTimeoutSec = 2.0;

    // ---- Service 同步 ----
    std::mutex              result_mutex_;
    std::condition_variable result_cv_;
    bool                    result_ready_{false};
    bool                    result_success_{false};
    std::string             result_message_;

    // ---- 查询同步 ----
    std::mutex              query_mutex_;
    std::condition_variable query_cv_;
    bool                    query_ready_{false};
    std::atomic<QueryRespStatus> query_resp_status_{QueryRespStatus::kNone};

    // ---- CAN publisher ----
    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_pub_;

private:
    void dockStateCallback(const std_msgs::msg::String::SharedPtr msg);
    void canFrameCallback(const can_msgs::msg::Frame::SharedPtr msg);

    void openPile(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                  std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void closePile(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void executeAndWaitResult(PendingCmd cmd,
                              std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void queryPileStatus(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                         std::shared_ptr<std_srvs::srv::Trigger::Response> response);

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr dock_state_sub_;
    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_sub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr open_pile_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr close_pile_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr query_pile_srv_;
    rclcpp::TimerBase::SharedPtr fsm_timer_;
    // 连续帧计数：同一 dock_state 需连续收到 kRequiredConsecutiveFrames 帧才触发 FSM
    std::string pending_dock_state_;
    int         pending_dock_count_{0};
    static constexpr int kRequiredConsecutiveFrames = 5;

    // 回调组：timer/subscription 和 service 分离，避免死锁
    rclcpp::CallbackGroup::SharedPtr timer_cb_group_;
    rclcpp::CallbackGroup::SharedPtr sub_cb_group_;
    rclcpp::CallbackGroup::SharedPtr srv_cb_group_;

    // FSM tick 周期
    static constexpr int kFsmTickMs = 20;

    // CAN 帧 ID —— 控制
    static constexpr uint32_t kCanIdSendCmd    = 0x312;
    static constexpr uint32_t kCanIdRespStatus = 0x112;
    // CAN 帧 ID —— 查询
    static constexpr uint32_t kCanIdQueryStatus = 0x311;
    static constexpr uint32_t kCanIdQueryResp   = 0x111;
};

}  // namespace PileControl
}  // namespace Aid

#endif  // CHARGE_PILE_CONTROL_INCLUDE_HPP_
