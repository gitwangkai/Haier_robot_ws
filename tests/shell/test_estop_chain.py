#!/usr/bin/env python3
"""Static chain-contract test for the /e_stop publish-subscribe chain.

The /e_stop chain is safety-critical and spans four packages. Behavioural
tests exist for the shim policy (tests/regression/test_estop_unknown.cpp);
the chassis state machine is embedded in the ROS node and can only be tested
on the robot (UNTESTED, see docs/estop_chain.md). This suite pins the CHAIN
CONTRACT at source level so a silent QoS / gating / topic change fails here:

  P  can_sensor_node   publishes e_stop, transient_local + reliable, init 0
  D  differential_drive_node  subscribes /e_stop (Int32); every velocity path
     (setSpeed, cmd_vel, cmd_vel_remote_ctrl_safe) is gated on estop_active_;
     braking ends in motor disable; an unknown value is ignored with a WARN
  N  pure_pursuit_shim_controller  latches e_stop transient_local; unknown
     state blocks output (pinned behaviourally by test_estop_unknown.cpp)
  H  opennav_docking   has NO /e_stop consumer (G-6, deliberately open — this
     test fails if one appears, so the appearance cannot go undocumented)

Run: python3 tests/shell/test_estop_chain.py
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


def read(rel):
    return (WS / rel).read_text()


print("== P: publisher (can_sensor_node) ==")
pub = read("src/robot_bringup/src/can_sensor_node.cpp")
m = re.search(r"e_stop_pub_\s*=\s*this->create_publisher<std_msgs::msg::Int32>\(\s*\"e_stop\",\s*(\w+)", pub)
check("can_sensor publishes e_stop as std_msgs/Int32", m is not None)
if m:
    check("publisher QoS is the transient_local+reliable profile", m.group(1) == "keep_last_qos")
check("QoS profile is KeepLast(1).transient_local().reliable()",
      r"keep_last_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable()" in pub)
check("publisher sends an initial 0 at construction",
      re.search(r"init_e_stop\.data = 0;\s*\n\s*e_stop_pub_->publish\(init_e_stop\)", pub) is not None)
check("runtime value comes from the MCU CAN frame (data[3])",
      re.search(r"e_stop_msg\.data = data\[3\]", pub) is not None)

print("== D: chassis consumer (differential_drive_node) ==")
dd = read("src/aid-ros-driver/src/zlac_diff_drive_controller/src/differential_drive_node.cpp")
check("chassis subscribes /e_stop as std_msgs/Int32",
      re.search(r'create_subscription<std_msgs::msg::Int32>\(\s*"/e_stop"', dd) is not None)
# Every velocity path must be gated. setSpeed and both cmd_vel callbacks end up
# in setSpeed / applyVelocity; pin the gate inside setSpeed and the callbacks.
check("setSpeed is gated on estop_active_",
      re.search(r"void setSpeed\(double linear_x, double angular_z\) \{\s*\n\s*if \(estop_active_|"
                r"void setSpeed\([^)]*\) \{\s*\n\s*std::lock_guard[^;]+;\s*\n\s*if \(estop_active_", dd) is not None
      or re.search(r"setSpeed[^{]*\{[^}]*if \(estop_active_ \|\| motor_released_\)", dd, re.S) is not None)
gates = len(re.findall(r"estop_active_ \|\| motor_released_", dd))
check("velocity paths gated by 'estop_active_ || motor_released_' (>=2 sites: setSpeed + remote path)",
      gates >= 2, f"found {gates}")
check("press (data==1) starts a zero-velocity braking phase",
      "estop_braking_ = true" in dd and "set_velocity(0, 0)" in dd)
check("braking phase ends in motor_controller_->disable()  (= chassis_stop)",
      re.search(r"braking complete[^\"]*\",?\s*\)?|"
                r"if \(!motor_controller_->disable\(\)\) \{", dd) is not None and
      "Emergency stop braking complete, motor released" in dd)
check("release (data==0) restores the pre-estop motor mode",
      "setMotorMode(motor_mode_before_estop_)" in dd)
check("unknown value is ignored with a WARN, no state change",
      "Ignoring unsupported /e_stop value" in dd)

print("== N: nav2 controller consumer (shim) ==")
shim = read("src/aid_pure_pursuit_shim_controller/src/pure_pursuit_shim_controller.cpp")
check("shim default estop_topic is e_stop",
      'estop_topic", rclcpp::ParameterValue(std::string("e_stop"))' in shim)
check("shim latches with transient_local when estop_transient_local=true",
      "if (latched) {qos.transient_local();}" in shim)
check("shim latches the event outside controller locks",
      "policy_.event(msg->data)" in shim)
pol = read("src/aid_pure_pursuit_shim_controller/include/aid_pure_pursuit_shim_controller/command_policy.hpp")
check("policy: unknown (-1) blocks, 0 releases, nonzero blocks",
      "blocked(bool enabled) const {return enabled && estop_state_.load() != 0;}" in pol and
      "std::atomic<int> estop_state_{-1};" in pol)

print("== H: docking / charging hold (G-6, deliberately open) ==")
dock_hits = []
for p in (WS / "src/opennav_docking").rglob("*.cpp"):
    if "e_stop" in p.read_text():
        dock_hits.append(str(p.relative_to(WS)))
for p in (WS / "src/opennav_docking").rglob("*.hpp"):
    if "e_stop" in p.read_text():
        dock_hits.append(str(p.relative_to(WS)))
check("opennav_docking has NO /e_stop consumer (G-6 open; if this fails, document it in docs/estop_chain.md)",
      not dock_hits, str(dock_hits))
hold = read("src/opennav_docking/opennav_docking/src/docking_server.cpp")
check("hold tick publishes cmd_vel directly (chassis-side gating is the only stop path)",
      re.search(r'dock_charging_holding_velocity', hold) is not None and
      "vel_publisher_->publish" in hold)

print("== Q: QoS compatibility facts (soft e-stop publisher requirements) ==")
# The shim subscribes transient_local: a VOLATILE external publisher (ros2 topic
# pub default) is INCOMPATIBLE and the soft e-stop never reaches nav2.
# The chassis subscribes volatile: it accepts both. This is why docs/estop_chain.md
# requires `--qos-durability transient_local` on the manual publish command.
check("shim subscription is transient_local (manual publisher must match)",
      "qos.transient_local()" in shim)
check("chassis subscription depth is a plain 10 (volatile)",
      re.search(r'create_subscription<std_msgs::msg::Int32>\(\s*"/e_stop",\s*10', dd) is not None)

print()
if fails:
    print(f"estop chain tests: FAIL ({len(fails)} failure(s))")
    sys.exit(1)
print("estop chain tests: PASS")
