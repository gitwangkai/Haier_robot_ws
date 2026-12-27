#!/usr/bin/env bash
# Build and run the isolatable regressions for the merged workspace.
#
# No ROS, no hardware, no colcon. The two C++ tests compile against the real
# production headers, so they exercise the shipped logic rather than a copy.
#
# Usage: tests/regression/run_tests.sh
# Each test prints its own PASS/FAIL and a final return code; this script exits
# non-zero if any stage failed.
set -u

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT="${WS}/tests/regression/.build"
mkdir -p "${OUT}"

CXX_BIN="${CXX:-g++}"
fails=0
declare -a RESULTS=()

run_stage() { # <name> <command...>
  local name="$1"; shift
  printf '\n== %s ==\n' "${name}"
  "$@"
  local rc=$?
  RESULTS+=("${name}|${rc}")
  if [ "${rc}" -ne 0 ]; then fails=$((fails + 1)); fi
  return "${rc}"
}

echo "workspace=${WS}"
echo "compiler=$(${CXX_BIN} --version 2>/dev/null | head -1)"

# ------------------------------------------------------------------ C++ tests
for policy_test in test_motion_safety test_charge_confirmation test_hold_ownership test_near_dock_policy; do
  if run_stage "compile:${policy_test}" \
    "${CXX_BIN}" -std=c++17 -Wall -Wextra -Werror \
    -I "${WS}/src/opennav_docking/opennav_docking/include" \
    "${WS}/tests/regression/${policy_test}.cpp" -o "${OUT}/${policy_test}"; then
    run_stage "run:${policy_test}" "${OUT}/${policy_test}"
  fi
done

run_stage "compile:test_battery_state_policy" \
  "${CXX_BIN}" -std=c++17 -Wall -Wextra -Werror -pthread \
  -I "${WS}/src/opennav_docking/opennav_docking/include" \
  "${WS}/tests/regression/test_battery_state_policy.cpp" \
  -o "${OUT}/test_battery_state_policy"
battery_compile_rc=$?
if [ "${battery_compile_rc}" -eq 0 ]; then
  run_stage "run:test_battery_state_policy" "${OUT}/test_battery_state_policy"
fi

run_stage "compile:test_estop_unknown" \
  "${CXX_BIN}" -std=c++17 -Wall -Wextra -O1 \
  -I "${WS}/src/aid_pure_pursuit_shim_controller/include" \
  "${WS}/tests/regression/test_estop_unknown.cpp" \
  -o "${OUT}/test_estop_unknown"

if [ -x "${OUT}/test_estop_unknown" ]; then
  run_stage "run:test_estop_unknown" "${OUT}/test_estop_unknown"
else
  echo "  SKIP  run:test_estop_unknown (compile failed)"
  RESULTS+=("run:test_estop_unknown|SKIP")
  fails=$((fails + 1))
fi

run_stage "compile:test_single_cluster_fallback" \
  "${CXX_BIN}" -std=c++17 -Wall -Wextra -O1 \
  -I "${WS}/src/robot_bringup/include" \
  "${WS}/tests/regression/test_single_cluster_fallback.cpp" \
  -o "${OUT}/test_single_cluster_fallback"

if [ -x "${OUT}/test_single_cluster_fallback" ]; then
  run_stage "run:test_single_cluster_fallback" "${OUT}/test_single_cluster_fallback"
else
  echo "  SKIP  run:test_single_cluster_fallback (compile failed)"
  RESULTS+=("run:test_single_cluster_fallback|SKIP")
  fails=$((fails + 1))
fi

run_stage "compile:test_dock_outcome_policy" \
  "${CXX_BIN}" -std=c++17 -Wall -Wextra -O1 \
  -I "${WS}/src/robot_bringup/include" \
  -I "${WS}/src/opennav_docking/opennav_docking/include" \
  "${WS}/tests/regression/test_dock_outcome_policy.cpp" \
  -o "${OUT}/test_dock_outcome_policy"

if [ -x "${OUT}/test_dock_outcome_policy" ]; then
  run_stage "run:test_dock_outcome_policy" "${OUT}/test_dock_outcome_policy"
else
  echo "  SKIP  run:test_dock_outcome_policy (compile failed)"
  RESULTS+=("run:test_dock_outcome_policy|SKIP")
  fails=$((fails + 1))
fi

run_stage "compile:test_dock_precheck_policy" \
  "${CXX_BIN}" -std=c++17 -Wall -Wextra -Werror \
  -I "${WS}/src/robot_bringup/include" \
  "${WS}/tests/regression/test_dock_precheck_policy.cpp" \
  -o "${OUT}/test_dock_precheck_policy"
if [ -x "${OUT}/test_dock_precheck_policy" ]; then
  run_stage "run:test_dock_precheck_policy" "${OUT}/test_dock_precheck_policy"
fi

run_stage "compile:test_lidar_dock_detector_hardening" \
  "${CXX_BIN}" -std=c++17 -Wall -Wextra -Werror \
  -I "${WS}/src/robot_bringup/include" \
  "${WS}/tests/regression/test_lidar_dock_detector_hardening.cpp" \
  -o "${OUT}/test_lidar_dock_detector_hardening"
if [ -x "${OUT}/test_lidar_dock_detector_hardening" ]; then
  run_stage "run:test_lidar_dock_detector_hardening" "${OUT}/test_lidar_dock_detector_hardening"
fi

run_stage "compile:test_map_save_transaction" \
  "${CXX_BIN}" -std=c++17 -Wall -Wextra -Werror \
  -I "${WS}/src/robot_bringup/include" \
  "${WS}/tests/regression/test_map_save_transaction.cpp" \
  -ldl -o "${OUT}/test_map_save_transaction"
if [ -x "${OUT}/test_map_save_transaction" ]; then
  run_stage "run:test_map_save_transaction" "${OUT}/test_map_save_transaction"
fi

# The controller package ships its own policy test; compile it unchanged.
run_stage "compile:package_command_policy_test" \
  "${CXX_BIN}" -std=c++17 -Wall -Wextra -O1 \
  -I "${WS}/src/aid_pure_pursuit_shim_controller/include" \
  "${WS}/src/aid_pure_pursuit_shim_controller/test/command_policy_test.cpp" \
  -o "${OUT}/package_command_policy_test"

if [ -x "${OUT}/package_command_policy_test" ]; then
  run_stage "run:package_command_policy_test" "${OUT}/package_command_policy_test"
else
  echo "  SKIP  run:package_command_policy_test (compile failed)"
  RESULTS+=("run:package_command_policy_test|SKIP")
  fails=$((fails + 1))
fi

# --------------------------------------------------------- static conformance
run_stage "static:conformance_checks" python3 "${WS}/tests/regression/conformance_checks.py"

# ------------------------------------------------------------------- summary
printf '\n=== summary ===\n'
for entry in "${RESULTS[@]}"; do
  printf '  %-42s %s\n' "${entry%%|*}" "${entry##*|}"
done

if [ "${fails}" -eq 0 ]; then
  printf 'regression: PASS (all stages)\n'
  exit 0
fi
printf 'regression: FAIL (%d stage(s) failed)\n' "${fails}"
exit 1
