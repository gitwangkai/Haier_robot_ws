#!/usr/bin/env python3
"""Static stage/ownership contract for undock (rework_v6 item3).

Behavioural coverage already exists for the client-side decision
(tests/regression/test_dock_outcome_policy.cpp drives ClassifyUndockCall and
the hold timer without ROS). This suite pins the parts that cannot be a pure
function: the SERVER-side undock stages, the flush-zero-velocity rule on every
exit path, the client timeout budget, and the cmd_vel ownership invariants.

Every fact is asserted against source so a silent change to a stage, a timeout,
or an ownership rule fails here and must be either reverted or documented in
docs/undock_stages.md.

Run: python3 tests/shell/test_undock_stages.py
"""
import re
import sys
from pathlib import Path

WS = Path(__file__).resolve().parents[2]
fails = []


def check(name, ok, detail=""):
    print(("  PASS  " if ok else "  FAIL  ") + name + ("" if ok else f": {detail}"))
    if not ok:
        fails.append(name)


def region(text, start_rx, end_rx):
    """Substring between a start match and the next end match."""
    m = re.search(start_rx, text, re.M)
    if not m:
        return ""
    e = re.search(end_rx, text[m.end():], re.M)
    return text[m.start(): m.end() + (e.start() if e else len(text))]


server = (WS / "src/opennav_docking/opennav_docking/src/docking_server.cpp").read_text()
client = (WS / "src/robot_bringup/src/auto_docking.cpp").read_text()
action = (WS / "src/opennav_docking/opennav_docking_msgs/action/UndockRobot.action").read_text()

undock = region(server, r"^void DockingServer::undockRobot\(\)",
                r"^geometry_msgs::msg::PoseStamped DockingServer::getRobotPoseInFrame")
hold = region(server, r"^void DockingServer::chargingHoldingLoop\(\)",
              r"^void DockingServer::publishDockingFeedback")

print("== S1: server-side undock stages ==")
check("undock entry stops charging holding first (hold tick loses cmd_vel before motion)",
      undock.lstrip().startswith("void DockingServer::undockRobot()") and
      re.search(r"undockRobot\(\)\s*\{[^}]*stopChargingHolding\(\);", undock, re.S) is not None)
check("disableCharging retry loop is capped at 5.0 s",
      "steady_clock::now() - disable_start).count() > 5.0" in undock)
check("disableCharging timeout aborts rather than moving anyway",
      'throw opennav_docking_core::FailedToControl("disableCharging timed out")' in undock)
check("strict straight-line exit: angular.z is hard 0.0",
      "command.angular.z = 0.0;" in undock)
check("exit speed is clamped to the documented 0.035..0.060 m/s band",
      r"std::clamp(0.25 * remaining, 0.035, 0.060)" in undock.replace("0.25 * remaining", "0.25 * remaining"))
check("timeout path flushes zero velocity BEFORE reporting failure",
      re.search(r"publishZeroVelocity\(\);\s*\n\s*throw opennav_docking_core::FailedToControl\(\"Undocking timed out\"\)",
                undock) is not None)
check("cancel/preempt path flushes zero velocity and terminates all goals",
      re.search(r"publishZeroVelocity\(\);\s*\n\s*undocking_action_server_->terminate_all", undock) is not None)
check("success path verifies BMS charge stop within a 2.0 s window",
      "steady_clock::now() - stop_wait_start).count() < 2.0" in undock)
check("unverified BMS stop fails the action",
      'throw opennav_docking_core::FailedToControl("BMS did not verify charging stopped after undocking")' in undock)
check("success path flushes zero velocity and succeeds the action",
      re.search(r"publishZeroVelocity\(\);\s*\n\s*undocking_action_server_->succeeded_current", undock) is not None)
check("catch fallthrough flushes zero velocity and terminates the current goal",
      re.search(r"publishZeroVelocity\(\);\s*\n\s*undocking_action_server_->terminate_current\(result\);",
                undock) is not None)

print("== S2: result error_code mapping ==")
check("DockNotValid maps to DOCK_NOT_VALID (902)",
      "DockRobot::Result::DOCK_NOT_VALID" in undock)
check("FailedToControl maps to FAILED_TO_CONTROL (905)",
      "DockRobot::Result::FAILED_TO_CONTROL" in undock)
check("generic/DockingException paths map to UNKNOWN (999)",
      undock.count("DockRobot::Result::UNKNOWN") >= 2)
check("action declares the documented error codes",
      all(k in action for k in ("DOCK_NOT_VALID=902", "FAILED_TO_CONTROL=905", "UNKNOWN=999")))

print("== C1: client-side action answering budget (auto_docking Undock) ==")
undock_client = region(client, r"bool Undock\(\) \{", r"void handleCmdDockService")
check("client waits 5 s for the action server",
      re.search(r"wait_for_action_server\(std::chrono::seconds\(5\)\)", undock_client) is not None)
check("client waits 5 s for the send-goal answer",
      re.search(r"future_goal_handle, std::chrono::seconds\(5\)", undock_client) is not None)
check("client waits 35 s for the result answer",
      re.search(r"future_result, std::chrono::seconds\(35\)", undock_client) is not None)
check("client cancels a live goal with a 2 s answer window and logs the outcome",
      re.search(r"async_cancel_goal\(goal_handle\)", undock_client) is not None and
      re.search(r"future_cancel, std::chrono::seconds\(2\)", undock_client) is not None)
check("every branch is decided by ClassifyUndockCall (no inline re-decision)",
      "dp::ClassifyUndockCall" in undock_client)
check("client leaves max_undocking_time at the action default",
      re.search(r"max_undocking_time", undock_client) is None)
check("action default max_undocking_time is 30.0 s (client relies on it)",
      re.search(r"float32 max_undocking_time 30\.0", action) is not None)

print("== O1: cmd_vel ownership invariants ==")
check("hold tick publishes ONLY while active and the publisher is activated",
      re.search(r"if \(vel_publisher_ && vel_publisher_->is_activated\(\)\)", hold) is not None and
      "tick.publish_hold" in hold)
check("hold timeout publishes zero velocity before standing down",
      re.search(r"charging_holding_active_ = false;\s*\n\s*publishZeroVelocity\(\);", hold) is not None)
check("stopChargingHolding flushes zero velocity when it was active",
      re.search(r"charging_holding_active_ = false;\s*\n\s*publishZeroVelocity\(\);\s*\n"
                r"\s*RCLCPP_INFO\(get_logger\(\),\s*\"Active dock holding stopped", server, re.S) is not None)
check("docking publishes cmd_vel through vel_publisher_ (single owned publisher)",
      'vel_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);' in server)

print()
if fails:
    print(f"undock stage tests: FAIL ({len(fails)} failure(s))")
    sys.exit(1)
print("undock stage tests: PASS")
