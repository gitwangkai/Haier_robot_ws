#!/usr/bin/env python3
"""Static conformance checks for behaviours that cannot be executed without a ROS graph.

These are NOT behavioural tests and they are NOT a substitute for one. They verify
that the required safety invariants are still present in the merged source, with file
and line references, so a reviewer can confirm the code path exists.

Behavioural coverage status (G2 rework_v3):

    undock result handling          decision covered behaviourally
                                    (test_dock_outcome_policy.cpp drives the same
                                    header auto_docking.cpp includes); ROS action
                                    plumbing still UNTESTED
    charging hold yield on cmd_vel  decisions covered behaviourally
                                    (should-yield + finite-timeout, same header
                                    docking_server.cpp includes); subscription,
                                    timer and publisher still UNTESTED
    single-cluster fallback         tested behaviourally (test_single_cluster_fallback.cpp)
    E-stop unknown state            tested behaviourally (test_estop_unknown.cpp)

What "still UNTESTED" means here: no live docking action server, no charging pile and
no ROS graph were used. The decision functions are exercised; the ROS glue around
them is not. This script prints the status on every run so a green exit code can
never be read as "undocking and holding were verified end to end".

Checks
  C1  undock result is judged by the action result, not by "no timeout"
  C2  charging hold has a finite timeout and yields cmd_vel on a new goal
  C3  E-stop unknown state blocks output (default -1, comparison != 0)
  C4  single-cluster fallback is disabled by default
"""
import os
import re
import sys

WS = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))

AUTO_DOCKING = os.path.join(WS, 'src/robot_bringup/src/auto_docking.cpp')
DOCKING_SERVER = os.path.join(WS, 'src/opennav_docking/opennav_docking/src/docking_server.cpp')
DOCKING_YAML = os.path.join(WS, 'src/robot_bringup/param/robot_docking.yaml')
COMMAND_POLICY = os.path.join(
    WS, 'src/aid_pure_pursuit_shim_controller/include/aid_pure_pursuit_shim_controller/command_policy.hpp')
DETECTOR_CORE = os.path.join(WS, 'src/robot_bringup/include/robot_bringup/lidar_dock_detector_core.hpp')
UNDOCK_POLICY = os.path.join(WS, 'src/robot_bringup/include/robot_bringup/undock_result_policy.hpp')
HOLD_POLICY = os.path.join(WS, 'src/opennav_docking/opennav_docking/include/opennav_docking/charging_hold_policy.hpp')

failures = []


def read(path):
    if not os.path.isfile(path):
        failures.append('missing file: %s' % path)
        return ''
    with open(path, encoding='utf-8', errors='replace') as handle:
        return handle.read()


def check(label, condition, detail):
    if condition:
        print('  PASS  %-62s %s' % (label, detail))
    else:
        print('  FAIL  %-62s %s' % (label, detail))
        failures.append(label)


def line_of(text, needle):
    for index, line in enumerate(text.splitlines(), 1):
        if needle in line:
            return index
    return None


def main():
    print('static conformance (not behavioural)')

    # ---- C1: undock result / cancel / timeout ------------------------------
    # Since rework_v3 the decision is a pure function in undock_result_policy.hpp;
    # rework_v4 added the wait-stage classification and the explicit cancel, so the
    # node must feed all four wait facts to the policy and cancel a live goal.
    auto = read(AUTO_DOCKING)
    undock_start = auto.find('bool Undock()')
    undock_body = auto[undock_start:] if undock_start >= 0 else ''
    policy = read(UNDOCK_POLICY)
    check('C1.undock_decision_is_delegated_to_policy',
          'ClassifyUndockCall(' in undock_body and
          'inline UndockDecision ClassifyUndockCall(const UndockCallView & call)' in policy,
          'auto_docking.cpp:%s + undock_result_policy.hpp' % line_of(auto, 'ClassifyUndockCall('))
    check('C1.undock_feeds_all_wait_facts',
          'wait_for_action_server' in undock_body and
          'goal_send_answered' in undock_body and
          'goal_accepted = goal_handle != nullptr' in undock_body and
          'result_answered' in undock_body,
          'auto_docking.cpp:%s' % line_of(auto, 'const bool server_available'))
    check('C1.undock_feeds_code_has_result_and_success',
          'rclcpp_action::ResultCode::SUCCEEDED' in undock_body and
          'wrapped_result.result != nullptr' in undock_body and
          'has_result && wrapped_result.result->success' in undock_body,
          'auto_docking.cpp:%s' % line_of(auto, 'const bool has_result'))
    check('C1.undock_policy_requires_all_three',
          'view.code_succeeded && view.has_result && view.result_success' in policy,
          'undock_result_policy.hpp:%s' % line_of(policy, 'view.code_succeeded'))
    check('C1.undock_cancels_the_live_goal_on_timeout',
          'decision.cancel_goal && goal_handle' in undock_body and
          'async_cancel_goal(goal_handle)' in undock_body and
          'kResultUnanswered, false, true' in policy.replace('  ', ' '),
          'auto_docking.cpp:%s + undock_result_policy.hpp' % line_of(auto, 'decision.cancel_goal'))
    check('C1.undock_has_explicit_failure_return',
          'Undock failed (stage=' in undock_body and 'return false;' in undock_body,
          'auto_docking.cpp:%s' % line_of(auto, 'Undock failed (stage='))

    # ---- C2: charging hold -------------------------------------------------
    server = read(DOCKING_SERVER)
    yaml_text = read(DOCKING_YAML)
    declare_line = line_of(server, 'declare_parameter("dock_charging_holding_timeout"')
    check('C2.holding_timeout_is_declared', declare_line is not None,
          'docking_server.cpp:%s' % declare_line)

    finite_ok = False
    hold_value = None
    for line in yaml_text.splitlines():
        stripped = line.split('#', 1)[0].strip()
        if stripped.startswith('dock_charging_holding_timeout:'):
            raw = stripped.split(':', 1)[1].strip()
            try:
                hold_value = float(raw)
                finite_ok = hold_value > 0.0
            except ValueError:
                finite_ok = False
            break
    check('C2.holding_timeout_is_finite_positive',
          finite_ok,
          'robot_docking.yaml value=%r (0.0 would mean indefinite push)' % hold_value)

    hold_policy = read(HOLD_POLICY)
    # rework_v4 moved the whole timer decision into HoldingTick(); the node must
    # call it and act on both outputs, and the policy must keep the finite-timeout
    # rule (0.0 == no timeout) that the factory value depends on.
    timeout_guard = ('HoldingTick(' in server and
                     'if (!(timeout_s > 0.0))' in hold_policy and
                     'return elapsed_s > timeout_s;' in hold_policy)
    check('C2.holding_timeout_is_enforced', timeout_guard,
          'docking_server.cpp:%s + charging_hold_policy.hpp:%s'
          % (line_of(server, 'HoldingTick('), line_of(hold_policy, 'return elapsed_s > timeout_s')))
    check('C2.timer_publishes_zero_when_expired',
          'if (!tick.publish_hold)' in server and
          'if (tick.publish_zero)' in server and
          'publishZeroVelocity();' in server,
          'docking_server.cpp:%s' % line_of(server, 'tick.publish_zero'))
    check('C2.timer_uses_the_policy_velocity',
          'vx = tick.vx;' in server and
          'backwards ? -magnitude : magnitude' in hold_policy.replace('  ', ' '),
          'docking_server.cpp:%s' % line_of(server, 'vx = tick.vx'))

    yield_line = line_of(server, 'Stopping dock holding to yield cmd_vel')
    stop_line = line_of(server, 'stopChargingHolding')
    check('C2.new_goal_yields_cmd_vel',
          yield_line is not None and stop_line is not None and
          'ShouldYieldOnNewGoal(charging_holding_active_)' in server and
          'return holding_active;' in hold_policy,
          'docking_server.cpp:%s -> stopChargingHolding():%s' % (yield_line, stop_line))

    # ---- C3: E-stop unknown state -----------------------------------------
    policy = read(COMMAND_POLICY)
    init_line = line_of(policy, 'estop_state_{-1}')
    compare_ok = 'estop_state_.load() != 0' in policy
    forget_ok = 'void forget() {estop_state_.store(-1);}' in policy
    check('C3.estop_default_state_is_unknown', init_line is not None,
          'command_policy.hpp:%s' % init_line)
    check('C3.estop_unknown_blocks_output', compare_ok,
          'blocked() uses "!= 0" so -1 also blocks')
    check('C3.estop_forget_returns_to_unknown', forget_ok,
          'command_policy.hpp:%s' % line_of(policy, 'void forget()'))

    # ---- C4: single cluster fallback --------------------------------------
    core = read(DETECTOR_CORE)
    default_off = 'bool enable_single_fallback{false}' in core
    gate_line = line_of(core, 'if (!config_.enable_single_fallback)')
    check('C4.single_fallback_defaults_off', default_off,
          'lidar_dock_detector_core.hpp:%s' % line_of(core, 'bool enable_single_fallback{false}'))
    check('C4.single_fallback_is_gated', gate_line is not None,
          'lidar_dock_detector_core.hpp:%s' % gate_line)

    print('static conformance: %s (%d failure(s))'
          % ('PASS' if not failures else 'FAIL', len(failures)))
    # Printed unconditionally: a PASS above must never be read as behavioural proof.
    print('behavioural coverage:')
    print('  undock_result_handling            decision TESTED, ROS plumbing UNTESTED')
    print('  charging_hold_yield_on_cmd_vel    decisions TESTED, ROS plumbing UNTESTED')
    print('  single_cluster_fallback           covered by test_single_cluster_fallback.cpp')
    print('  estop_unknown_state               covered by test_estop_unknown.cpp')
    return 0 if not failures else 1


if __name__ == '__main__':
    sys.exit(main())
