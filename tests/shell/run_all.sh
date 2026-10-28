#!/usr/bin/env bash
# Run every isolatable test in this workspace and summarise.
#
# No ROS, no colcon, no hardware, no network writes: see each suite's header.
# The exit code is 0 only when every suite passes.
#
# Usage: tests/shell/run_all.sh
set -u

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
fails=0

run() { # <label> <command...>
  local label="$1"; shift
  printf '\n########## %s ##########\n' "${label}"
  "$@"
  local rc=$?
  printf '########## %s rc=%d ##########\n' "${label}" "${rc}"
  [ "${rc}" -eq 0 ] || fails=$((fails + 1))
  return 0
}

run "shell: startup + environment"      bash "${WS}/tests/shell/test_startup_env.sh"
run "shell: network init stubs"         bash "${WS}/tests/shell/test_net_init_stub.sh"
run "python: broadcast transport parity" python3 "${WS}/tests/shell/test_broadcast_parity.py"
run "python: estop chain contract"      python3 "${WS}/tests/shell/test_estop_chain.py"
run "python: undock stages + ownership" python3 "${WS}/tests/shell/test_undock_stages.py"
run "python: config manifest drift guard" python3 "${WS}/tests/shell/test_config_manifest.py"
run "python: package resolution"        python3 "${WS}/tests/shell/test_resolve_priority.py"
run "python: syntorn optional"          python3 "${WS}/tests/shell/test_syntorn_optional.py"
run "regression: hold publish ordering" python3 "${WS}/tests/regression/test_hold_publish_race.py"
run "regression: undock method boundaries" python3 "${WS}/tests/regression/test_undock_method.py"
run "regression: chassis e-stop callback" python3 "${WS}/tests/regression/test_chassis_estop_method.py"
run "regression: charge-wait method" python3 "${WS}/tests/regression/test_wait_charge_method.py"
run "regression: parameter callback" python3 "${WS}/tests/regression/test_parameter_callback.py"
run "regression: preempted goal" python3 "${WS}/tests/regression/test_preempt_goal.py"
run "regression: c++ + static"          bash "${WS}/tests/regression/run_tests.sh"

printf '\n################ summary ################\n'
if [ "${fails}" -eq 0 ]; then
  printf 'all suites: PASS\n'
  exit 0
fi
printf 'all suites: %d suite(s) failed\n' "${fails}"
exit 1
