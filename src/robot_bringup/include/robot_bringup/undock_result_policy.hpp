// Copyright 2026. Behavioural policy for undocking results.
//
// Why this file exists
// --------------------
// `auto_docking.cpp` used to decide "did undocking succeed?" inline, inside a
// function that also creates a node and an action client. That made the decision
// untestable without a live ROS graph, so the release could only offer a static
// grep as evidence (G2 rework_v1/v2, Codex: "不能以静态检查冒充行为验证").
//
// The decision itself has no ROS types in it: three booleans. It lives here as a
// pure function so a host-side test can drive every combination, while the node
// keeps owning the ROS plumbing (waiting for the server, spinning futures).
//
// The caller is responsible for evaluating `code_succeeded` from
// rclcpp_action::ResultCode and for evaluating `result_success` ONLY when
// `has_result` is true (a null result pointer must never be dereferenced).

#ifndef ROBOT_BRINGUP__UNDOCK_RESULT_POLICY_HPP_
#define ROBOT_BRINGUP__UNDOCK_RESULT_POLICY_HPP_

namespace robot_bringup
{
namespace dock_policy
{

struct UndockResultView
{
  bool code_succeeded;   // action result code == rclcpp_action::ResultCode::SUCCEEDED
  bool has_result;       // wrapped_result.result != nullptr
  bool result_success;   // has_result && wrapped_result.result->success
};

// Success requires all three. Anything else - aborted, cancelled, a rejected
// goal, a null result, or a result that reports success=false - is a failure and
// must NOT be treated as "undocked".
inline bool UndockResultIsSuccess(const UndockResultView & view)
{
  return view.code_succeeded && view.has_result && view.result_success;
}

// ---------------------------------------------------------------------------
// Action cancel / timeout classification (G2 rework_v4)
// ---------------------------------------------------------------------------
// Undock() has four ways to stop waiting, and before this header they were four
// nested `return false` branches: only one of them logged anything, and NONE of
// them cancelled the goal. "We stopped waiting" is not the same statement as
// "the robot stopped undocking": on a timeout the docking server keeps executing
// the goal while this node has already reported failure to its caller.
//
// The classification below separates those two facts so the node can cancel
// explicitly, and so a host test can prove it for every combination without a
// ROS graph.

enum class UndockWaitStage
{
  kServerUnavailable,   // wait_for_action_server() timed out
  kGoalSendUnanswered,  // spin_until_future_complete(send_goal) did not return SUCCESS
  kGoalRejected,        // the server answered and returned a null goal handle
  kResultUnanswered,    // spin_until_future_complete(get_result) did not return SUCCESS
  kResultReceived,      // the result arrived; UndockResultView decides pass/fail
};

struct UndockCallView
{
  bool server_available;     // wait_for_action_server(...) == true
  bool goal_send_answered;   // spin of the send_goal future returned SUCCESS
  bool goal_accepted;        // goal_send_answered && goal_handle != nullptr
  bool result_answered;      // spin of the get_result future returned SUCCESS
  UndockResultView result;   // only read when result_answered is true
};

struct UndockDecision
{
  UndockWaitStage stage;
  bool success;
  bool cancel_goal;   // true only when a goal is live but we stopped waiting
};

inline UndockDecision ClassifyUndockCall(const UndockCallView & call)
{
  if (!call.server_available) {
    return UndockDecision{UndockWaitStage::kServerUnavailable, false, false};
  }
  if (!call.goal_send_answered) {
    return UndockDecision{UndockWaitStage::kGoalSendUnanswered, false, false};
  }
  if (!call.goal_accepted) {
    return UndockDecision{UndockWaitStage::kGoalRejected, false, false};
  }
  if (!call.result_answered) {
    // A live goal exists and we gave up waiting: cancel it, then report failure.
    return UndockDecision{UndockWaitStage::kResultUnanswered, false, true};
  }
  return UndockDecision{
    UndockWaitStage::kResultReceived, UndockResultIsSuccess(call.result), false};
}

// Short, stable labels for logs. Kept next to the enum so a new stage cannot be
// added without this switch being updated (the compiler warns on -Wswitch).
inline const char * UndockStageLabel(UndockWaitStage stage)
{
  switch (stage) {
    case UndockWaitStage::kServerUnavailable: return "server-unavailable";
    case UndockWaitStage::kGoalSendUnanswered: return "goal-send-unanswered";
    case UndockWaitStage::kGoalRejected: return "goal-rejected";
    case UndockWaitStage::kResultUnanswered: return "result-unanswered";
    case UndockWaitStage::kResultReceived: return "result-received";
  }
  return "unknown";
}

}  // namespace dock_policy
}  // namespace robot_bringup

#endif  // ROBOT_BRINGUP__UNDOCK_RESULT_POLICY_HPP_
