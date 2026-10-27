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

}  // namespace dock_policy
}  // namespace robot_bringup

#endif  // ROBOT_BRINGUP__UNDOCK_RESULT_POLICY_HPP_
