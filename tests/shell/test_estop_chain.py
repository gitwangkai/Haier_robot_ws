#!/usr/bin/env python3
"""Static chain-contract test for the /e_stop -> /chassis_stop publish-subscribe chain.

The /e_stop / /chassis_stop chain is safety-critical and spans four packages.
Behavioural tests exist for the shim policy (tests/regression/test_estop_unknown.cpp)
and the chassis CommandGate (zlac_diff_drive_controller); this suite pins the
CHAIN CONTRACT at source level so a silent QoS / gating / topic / remap change
fails here:

  P  can_sensor_node   publishes e_stop & chassis_stop, transient_local + reliable, init unknown
  D  differential_drive_node  subscribes /e_stop (remapped to /chassis_stop in launch);
     every velocity path (setSpeed, cmdVelCallback, remoteCmdVelCallback, controlLoop,
     publishOdometry) is gated on CommandGate (gate_->motion_allowed() / gate_->estop_active());
     braking ends in motor disable; unknown values block, only 0 releases
  N  pure_pursuit_shim_controller  latches estop_topic (default e_stop, nav2_params.yaml
     sets /chassis_stop) transient_local; unknown state blocks output (pinned by test_estop_unknown.cpp)
  H  opennav_docking  parameterizes estop_topic (default /e_stop, robot_docking_lidar.yaml
     sets /chassis_stop, launches remap /e_stop -> /chassis_stop) with transient_local+reliable QoS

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
m_cs = re.search(r"chassis_stop_pub_\s*=\s*this->create_publisher<std_msgs::msg::Int32>\(\s*\"chassis_stop\",\s*(\w+)", pub)
check("can_sensor publishes chassis_stop with keep_last_qos",
      m_cs is not None and m_cs.group(1) == "keep_last_qos")
check("QoS profile is KeepLast(1).transient_local().reliable()",
      r"keep_last_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable()" in pub)
check("publisher starts unknown rather than fabricating release",
      re.search(r"init_e_stop\.data = -1;[^\n]*\n\s*e_stop_pub_->publish\(init_e_stop\)", pub) is not None)
check("runtime value comes from the MCU CAN frame (data[3])",
      re.search(r"e_stop_msg\.data = data\[3\]", pub) is not None)

print("== D: chassis consumer (differential_drive_node + CommandGate) ==")
dd = read("src/aid-ros-driver/src/zlac_diff_drive_controller/src/differential_drive_node.cpp")
gate_hpp = read("src/aid-ros-driver/src/zlac_diff_drive_controller/include/zlac_diff_drive_controller/chassis_command_gate.hpp")
gate_cpp = read("src/aid-ros-driver/src/zlac_diff_drive_controller/src/chassis_command_gate.cpp")
dd_launch = read("src/robot_bringup/launch/chassis_driver.launch.py")
check("chassis subscribes /e_stop as std_msgs/Int32",
      re.search(r'create_subscription<std_msgs::msg::Int32>\(\s*"/e_stop"', dd) is not None)
check("chassis launch remaps /e_stop -> /chassis_stop",
      "('/e_stop', '/chassis_stop')" in dd_launch)
check("eStopCallback delegates to gate_->on_report(...)",
      "gate_->on_report(" in dd)
check("setSpeed is gated on !gate_->motion_allowed()",
      re.search(r"void setSpeed\([^)]*\)\s*\{\s*\n\s*if \(!gate_->motion_allowed\(\)\)", dd) is not None)
motion_gates = len(re.findall(r"gate_->motion_allowed\(\)", dd))
check("velocity paths gated by gate_->motion_allowed() (>=4 sites: setSpeed, cmdVel, controlLoop, remote, publishOdometry)",
      motion_gates >= 4, f"found {motion_gates}")
check("setMotorModeCallback gates on gate_->estop_active()",
      "if (gate_->estop_active() && request->data != \"release\")" in dd)
check("CommandGate press (value != 0) starts braking with set_velocity(0, 0)",
      "estop_braking_ = true;" in gate_cpp and "motor_.set_velocity(0, 0);" in gate_cpp)
check("braking phase ends in motor_.disable() + kMotorReleasedByTimeout",
      "motor_.disable()" in gate_cpp and
      "GateEvent::kMotorReleasedByTimeout" in gate_cpp and
      "Emergency stop braking complete, motor released" in dd)
check("release (value == 0) restores pre-estop motor mode",
      "motor_.set_mode(mode_before_estop_)" in gate_cpp)
check("CommandGate starts blocked and treats any value != 0 as press",
      "if (value != 0)" in gate_cpp and "bool estop_active_{true};" in gate_hpp)
check("initial hardware state is zeroed AND disabled before release",
      "const bool startup_zeroed = motor_controller_->set_velocity(0, 0);" in dd and
      "const bool startup_disabled = motor_controller_->disable();" in dd)

print("== N: nav2 controller consumer (shim) ==")
shim = read("src/aid_pure_pursuit_shim_controller/src/pure_pursuit_shim_controller.cpp")
nav2_yaml = read("src/aid_navigation2/param/nav2_params.yaml")
check("shim default estop_topic is e_stop",
      'estop_topic", rclcpp::ParameterValue(std::string("e_stop"))' in shim)
check("nav2_params.yaml configures shim estop_topic to /chassis_stop",
      re.search(r'^\s*estop_topic:\s*"/chassis_stop"', nav2_yaml, re.M) is not None)
check("shim latches with transient_local when estop_transient_local=true",
      "if (latched) {qos.transient_local();}" in shim)
check("shim latches the event outside controller locks",
      "policy_.event(msg->data)" in shim)
pol = read("src/aid_pure_pursuit_shim_controller/include/aid_pure_pursuit_shim_controller/command_policy.hpp")
check("policy: unknown (-1) blocks, 0 releases, nonzero blocks",
      "blocked(bool enabled) const {return enabled && estop_state_.load() != 0;}" in pol and
      "std::atomic<int> estop_state_{-1};" in pol)

print("== H: docking / charging hold ==")
hold = read("src/opennav_docking/opennav_docking/src/docking_server.cpp")
dock_yaml = read("src/robot_bringup/param/robot_docking_lidar.yaml")
dock_launch = read("src/robot_bringup/launch/robot_docking_with_lidar.launch.py")
check("docking declares estop_topic parameter and subscribes with reliable transient-local QoS",
      'declare_parameter("estop_topic", std::string("/e_stop"))' in hold and
      'get_parameter("estop_topic", estop_topic_)' in hold and
      'estop_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable()' in hold)
check("robot_docking_lidar.yaml sets estop_topic to /chassis_stop",
      re.search(r'^\s*estop_topic:\s*"/chassis_stop"', dock_yaml, re.M) is not None)
check("docking launch remaps /e_stop -> /chassis_stop",
      "('/e_stop', '/chassis_stop')" in dock_launch)
check("docking gates motion publications and invalidates interrupted actions",
      "motion_safety_.event(msg->data)" in hold and
      "motion_safety_.allows(action_safety_generation_)" in hold and
      "publishMotionCommand(command);" in hold)

print("== Q: QoS compatibility facts (soft e-stop publisher requirements) ==")
check("shim subscription is transient_local (manual publisher must match)",
      "qos.transient_local()" in shim)
check("chassis subscription replays the latched hardware state",
      '"/e_stop", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable()' in dd)

print()
if fails:
    print(f"estop chain tests: FAIL ({len(fails)} failure(s))")
    sys.exit(1)
print("estop chain tests: PASS")
