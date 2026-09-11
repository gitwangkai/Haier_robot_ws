#!/usr/bin/env bash
# ==============================================================================
# S01 Simulation Container Verification Suite (Humble / Fortress)
#
# Modes:
#   offline   - Python unit/behavior tests, xacro expansions, URDF syntax
#   mock      - Offline tests + ROS 2 mock launch, active controllers, kinematics TF, topics
#               (Note: Mock mode verifies ROS 2 control without physics clock; /clock is Fortress only)
#   fortress  - Offline tests + Gazebo Fortress SDF conversion, runtime launch, /clock, TF,
#               sensors (/scan, camera/depth), and active controllers
#   all       - Full test sequence across all available layers
#
# Exit Code Protocol:
#   0 - All checks in selected mode PASSED
#   1 - One or more checks FAILED
#   2 - One or more checks BLOCKED (missing environment / dependencies)
# ==============================================================================
set -u

MODE="${1:-all}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

# Resolve package, tests, and share directories across source tree and installed layouts
if [ -f "$SCRIPT_DIR/../urdf/s01.urdf.xacro" ]; then
  PKG_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
  URDF_DIR="$PKG_DIR/urdf"
  TESTS_DIR="$PKG_DIR/tests"
  SHARE_DIR="$PKG_DIR"
  WS_DIR="$(cd "$PKG_DIR/../.." && pwd)"
elif [ -f "$SCRIPT_DIR/../../share/s01_sim/urdf/s01.urdf.xacro" ]; then
  SHARE_DIR="$(cd "$SCRIPT_DIR/../../share/s01_sim" && pwd)"
  URDF_DIR="$SHARE_DIR/urdf"
  TESTS_DIR="$SHARE_DIR/tests"
  PKG_DIR="$SHARE_DIR"
  WS_DIR="$(cd "$SCRIPT_DIR/../../.." && pwd)"
else
  PKG_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
  URDF_DIR="$PKG_DIR/urdf"
  TESTS_DIR="$PKG_DIR/tests"
  SHARE_DIR="$PKG_DIR"
  WS_DIR=""
fi

# Fallback resolution for TESTS_DIR if not present in primary location
if [ ! -d "$TESTS_DIR" ]; then
  if [ -d "/ws/src/s01_sim/tests" ]; then
    TESTS_DIR="/ws/src/s01_sim/tests"
  elif [ -n "$WS_DIR" ] && [ -d "$WS_DIR/src/s01_sim/tests" ]; then
    TESTS_DIR="$WS_DIR/src/s01_sim/tests"
  fi
fi

# Source ROS 2 environments if available (temporarily disable nounset as ROS setup is not set -u safe)
set +u
if [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
fi
if [ -n "$WS_DIR" ] && [ -f "$WS_DIR/install/setup.bash" ]; then
  source "$WS_DIR/install/setup.bash"
fi
set -u

if [ -z "${PYTHON_BIN:-}" ] || [ "$PYTHON_BIN" = "python3" ]; then
  if [ -x "/Users/wk/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/bin/python3" ]; then
    PYTHON_BIN="/Users/wk/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/bin/python3"
  else
    PYTHON_BIN="python3"
  fi
fi

if [ -d "/private/tmp/s01-sim-python" ] && [[ ":${PYTHONPATH:-}:" != *":/private/tmp/s01-sim-python:"* ]]; then
  export PYTHONPATH="/private/tmp/s01-sim-python:${PYTHONPATH:-}"
fi

# Isolated temporary workspace for this run
TMP_DIR="$(mktemp -d -t s01_verify_XXXXXX)"
PIDS_TO_CLEAN=()

cleanup() {
  local exit_code=$?
  if [ ${#PIDS_TO_CLEAN[@]} -gt 0 ]; then
    echo ""
    echo "--- [CLEANUP] Stopping background processes started by verify_container.sh ---"
    for pid in "${PIDS_TO_CLEAN[@]}"; do
      if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
        echo "Terminating PID $pid..."
        kill -INT "$pid" 2>/dev/null || true
        sleep 1
        kill -TERM "$pid" 2>/dev/null || true
        sleep 1
        kill -KILL "$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
      fi
    done
  fi
  if [ -n "${TMP_DIR:-}" ] && [ -d "$TMP_DIR" ]; then
    rm -rf "$TMP_DIR"
  fi
  exit "$exit_code"
}
trap cleanup EXIT INT TERM

run_with_timeout() {
  local timeout_s="$1"
  shift
  if command -v timeout >/dev/null 2>&1; then
    timeout "$timeout_s" "$@"
  elif command -v gtimeout >/dev/null 2>&1; then
    gtimeout "$timeout_s" "$@"
  else
    "$@" &
    local cmd_pid=$!
    local count=0
    while kill -0 "$cmd_pid" 2>/dev/null; do
      if [ "$count" -ge "$timeout_s" ]; then
        kill -TERM "$cmd_pid" 2>/dev/null || true
        wait "$cmd_pid" 2>/dev/null || true
        return 124
      fi
      sleep 1
      count=$((count + 1))
    done
    wait "$cmd_pid"
    return $?
  fi
}

PASSED=0
FAILED=0
BLOCKED=0
declare -a CHECK_NAMES=()
declare -a CHECK_RESULTS=()
declare -a CHECK_CODES=()

record_check() {
  local name="$1"
  local status="$2"
  local code="$3"
  CHECK_NAMES+=("$name")
  CHECK_RESULTS+=("$status")
  CHECK_CODES+=("$code")
  if [ "$status" = "PASS" ]; then
    PASSED=$((PASSED + 1))
  elif [ "$status" = "FAIL" ]; then
    FAILED=$((FAILED + 1))
  elif [ "$status" = "BLOCKED" ]; then
    BLOCKED=$((BLOCKED + 1))
  fi
}

run_check() {
  local name="$1"
  shift
  echo ""
  echo "--- [CHECK] $name ---"
  if "$@"; then
    echo ">>> [PASS] $name"
    record_check "$name" "PASS" 0
    return 0
  else
    local code=$?
    echo ">>> [FAIL] $name (exit code: $code)"
    record_check "$name" "FAIL" "$code"
    return "$code"
  fi
}

block_check() {
  local name="$1"
  local reason="$2"
  echo ""
  echo "--- [CHECK] $name ---"
  echo ">>> [BLOCKED] $name ($reason)"
  record_check "$name" "BLOCKED" 2
}

echo "=================================================================="
echo "S01 Simulation Verification Suite"
echo "Timestamp:  $(date -u +"%Y-%m-%dT%H:%M:%SZ")"
echo "Mode:       $MODE"
echo "Workspace:  ${WS_DIR:-N/A}"
echo "Package:    $PKG_DIR"
echo "Share Dir:  $SHARE_DIR"
echo "Tests Dir:  $TESTS_DIR"
echo "Temp Dir:   $TMP_DIR"
echo "=================================================================="

# ==============================================================================
# 1. Python Unit & Behavioral Tests
# ==============================================================================
if [ -d "$TESTS_DIR" ]; then
  run_check "Python Offline & Behavioral Tests" \
    "$PYTHON_BIN" -m unittest discover -s "$TESTS_DIR" -v
else
  block_check "Python Offline & Behavioral Tests" "Tests directory not found at $TESTS_DIR"
fi

# ==============================================================================
# 2. Xacro Expansion
# ==============================================================================
HAS_XACRO=false
if command -v xacro >/dev/null 2>&1; then
  XACRO_CMD=(xacro)
  HAS_XACRO=true
elif "$PYTHON_BIN" -c "import xacro" >/dev/null 2>&1; then
  XACRO_CMD=("$PYTHON_BIN" -c "import sys, xacro; xacro.main()")
  HAS_XACRO=true
fi

if [ "$HAS_XACRO" = true ]; then
  run_check "Xacro Expand (backend:=mock)" \
    "${XACRO_CMD[@]}" "$URDF_DIR/s01.urdf.xacro" backend:=mock -o "$TMP_DIR/s01_mock.urdf"

  run_check "Xacro Expand (backend:=fortress)" \
    "${XACRO_CMD[@]}" "$URDF_DIR/s01.urdf.xacro" backend:=fortress -o "$TMP_DIR/s01_fortress.urdf"

  run_check "Xacro Expand (sim_down_rgbd_mount:=false raw calib)" \
    "${XACRO_CMD[@]}" "$URDF_DIR/s01.urdf.xacro" backend:=fortress sim_down_rgbd_mount:=false -o "$TMP_DIR/s01_raw.urdf"

  run_check "Xacro Expand (sim_up_rgbd_mount:=false raw calib)" \
    "${XACRO_CMD[@]}" "$URDF_DIR/s01.urdf.xacro" backend:=fortress sim_up_rgbd_mount:=false -o "$TMP_DIR/s01_raw_up.urdf"
else
  block_check "Xacro Expand (backend:=mock)" "xacro not found in PATH or python environment"
  block_check "Xacro Expand (backend:=fortress)" "xacro not found in PATH or python environment"
  block_check "Xacro Expand (sim_down_rgbd_mount:=false raw calib)" "xacro not found in PATH or python environment"
  block_check "Xacro Expand (sim_up_rgbd_mount:=false raw calib)" "xacro not found in PATH or python environment"
fi

# ==============================================================================
# 3. check_urdf (urdfdom)
# ==============================================================================
if command -v check_urdf >/dev/null 2>&1; then
  if [ -f "$TMP_DIR/s01_mock.urdf" ]; then
    run_check "check_urdf Mock URDF" check_urdf "$TMP_DIR/s01_mock.urdf"
  fi
  if [ -f "$TMP_DIR/s01_fortress.urdf" ]; then
    run_check "check_urdf Fortress URDF" check_urdf "$TMP_DIR/s01_fortress.urdf"
  fi
else
  if [ "$MODE" != "offline" ]; then
    block_check "check_urdf Mock URDF" "check_urdf CLI not installed in host/container PATH"
    block_check "check_urdf Fortress URDF" "check_urdf CLI not installed in host/container PATH"
  fi
fi

# ==============================================================================
# 4. Gazebo Fortress SDF Conversion (ign sdf -p)
# ==============================================================================
if [ "$MODE" = "fortress" ] || [ "$MODE" = "all" ]; then
  if command -v ign >/dev/null 2>&1; then
    if [ -f "$TMP_DIR/s01_fortress.urdf" ]; then
      echo ""
      echo "--- [CHECK] ign sdf -p Fortress Conversion ---"
      if ign sdf -p "$TMP_DIR/s01_fortress.urdf" > "$TMP_DIR/s01_fortress.sdf" 2> "$TMP_DIR/ign_sdf.err"; then
        if python3 "$SCRIPT_DIR/validate_sdf.py" "$TMP_DIR/s01_fortress.sdf" &&
           ! grep -Ei 'Non-unique name|already exists|Error \[|Error Code|\[Err\]' "$TMP_DIR/ign_sdf.err"; then
          echo ">>> [PASS] ign sdf -p Fortress Conversion (XML and frame names checked; runtime loading checked separately)"
          record_check "ign sdf -p Fortress Conversion" "PASS" 0
        else
          echo ">>> [FAIL] ign sdf -p Fortress Conversion: output does not contain valid SDF XML"
          record_check "ign sdf -p Fortress Conversion" "FAIL" 1
        fi
      else
        code=$?
        echo ">>> [FAIL] ign sdf -p Fortress Conversion (exit code: $code)"
        cat "$TMP_DIR/ign_sdf.err" 2>/dev/null || true
        record_check "ign sdf -p Fortress Conversion" "FAIL" "$code"
      fi
    else
      block_check "ign sdf -p Fortress Conversion" "URDF generation failed or missing"
    fi
  else
    block_check "ign sdf -p Fortress Conversion" "ign CLI not installed in host/container PATH"
  fi
fi

# ==============================================================================
# 5. ROS 2 Mock Launch & Controller State Verification
# ==============================================================================
if [ "$MODE" = "mock" ] || [ "$MODE" = "all" ]; then
  if command -v ros2 >/dev/null 2>&1; then
    echo ""
    echo "--- [TEST] Starting Mock Launch for controller/topic verification ---"
    echo "[NOTE] Mock mode validates ROS 2 control interfaces without physics simulation clock;"
    echo "       /clock and physical sensors are validated exclusively under Fortress mode."
    ros2 launch s01_sim sim.launch.py backend:=mock > "$TMP_DIR/mock_launch.log" 2>&1 &
    LAUNCH_PID=$!
    PIDS_TO_CLEAN+=("$LAUNCH_PID")

    # Wait up to 30s for controller_manager with explicit service target
    READY=false
    echo "Waiting for /controller_manager to become responsive (timeout: 30s)..."
    for i in $(seq 1 30); do
      if run_with_timeout 3 ros2 control list_controllers --controller-manager /controller_manager >/dev/null 2>&1; then
        READY=true
        echo "Controller manager ready after ${i}s."
        break
      fi
      sleep 1
    done

    if [ "$READY" = true ]; then
      # Verify that ALL five controllers are present and active
      check_controllers_active() {
        local ctrl_out
        ctrl_out="$(run_with_timeout 10 ros2 control list_controllers --controller-manager /controller_manager 2>&1)"
        echo "$ctrl_out"
        local missing=0
        for ctrl in joint_state_broadcaster base_controller head_controller left_arm_controller right_arm_controller; do
          if echo "$ctrl_out" | grep -E "${ctrl}\[.*\][[:space:]]+active" >/dev/null 2>&1; then
            echo "  [OK] $ctrl is [active]"
          else
            echo "  [FAIL] $ctrl is NOT [active]"
            missing=$((missing + 1))
          fi
        done
        return "$missing"
      }
      run_check "Assert All 5 Controllers Active" check_controllers_active

      # Assert /joint_states message arrives within 10s
      run_check "Echo /joint_states (receive message)" \
        run_with_timeout 10 ros2 topic echo /joint_states --once

      # Assert required topics exist
      run_check "Check /robot_description Topic" \
        run_with_timeout 5 ros2 topic info /robot_description
      run_check "Check /cmd_vel Topic" \
        run_with_timeout 5 ros2 topic info /cmd_vel
      run_check "Check /odom Topic" \
        run_with_timeout 5 ros2 topic info /odom

      # Check kinematics TF published by robot_state_publisher
      run_check "TF base_footprint -> depth_camera_link Query" \
        run_with_timeout 10 ros2 run tf2_ros tf2_echo base_footprint depth_camera_link --once
    else
      echo ">>> [FAIL] Controller Manager did not become ready within 30s"
      record_check "Controller Manager Startup" "FAIL" 1
      cat "$TMP_DIR/mock_launch.log" 2>/dev/null || true
    fi

    # Clean shutdown of mock launch
    kill -INT "$LAUNCH_PID" 2>/dev/null || true
    sleep 2
    kill -TERM "$LAUNCH_PID" 2>/dev/null || true
    wait "$LAUNCH_PID" 2>/dev/null || true
    PIDS_TO_CLEAN=()
  else
    block_check "ROS 2 Mock Launch" "ros2 CLI not found in PATH"
    block_check "Assert All 5 Controllers Active" "ros2 CLI not found in PATH"
    block_check "ROS 2 Joint State & Sensor Topics" "ros2 CLI not found in PATH"
    block_check "TF base_footprint -> depth_camera_link Query" "ros2 CLI not found in PATH"
  fi
fi

# ==============================================================================
# 6. Gazebo Fortress Runtime Verification (Real Pipeline)
# ==============================================================================
if [ "$MODE" = "fortress" ] || [ "$MODE" = "all" ]; then
  if command -v ign >/dev/null 2>&1 && command -v ros2 >/dev/null 2>&1; then
    echo ""
    echo "--- [TEST] Starting Fortress Gazebo Launch for runtime verification ---"
    ros2 launch s01_sim sim.launch.py backend:=fortress headless_rendering:=true > "$TMP_DIR/fortress_launch.log" 2>&1 &
    FORTRESS_PID=$!
    PIDS_TO_CLEAN+=("$FORTRESS_PID")

    # Wait up to 45s for simulation clock /clock to become active
    CLOCK_READY=false
    echo "Waiting for simulation /clock to publish (timeout: 45s)..."
    for i in $(seq 1 45); do
      if run_with_timeout 2 ros2 topic echo /clock --once >/dev/null 2>&1; then
        CLOCK_READY=true
        echo "Simulation /clock published after ${i}s."
        break
      fi
      sleep 1
    done

    if [ "$CLOCK_READY" = true ]; then
      # Verify simulation clock is actively publishing
      run_check "Verify /clock Simulation Clock Active" \
        run_with_timeout 10 ros2 topic echo /clock --once

      # Verify TF lookup from base_footprint to depth_camera_link
      run_check "Fortress TF base_footprint -> depth_camera_link Query" \
        run_with_timeout 15 ros2 run tf2_ros tf2_echo base_footprint depth_camera_link --once

      # Verify 2D Lidar scan topic has active data
      run_check "Fortress Sensor /scan Active" \
        run_with_timeout 15 ros2 topic echo /scan --once

      # Verify depth camera image topic has active data
      run_check "Fortress Sensor Depth Camera Active" \
        run_with_timeout 15 ros2 topic echo /camera/depth_down/depth/image_raw --once

      # Verify controller manager readiness and active states
      check_fortress_controllers() {
        local ctrl_out
        ctrl_out="$(run_with_timeout 10 ros2 control list_controllers --controller-manager /controller_manager 2>&1)"
        echo "$ctrl_out"
        local missing=0
        for ctrl in joint_state_broadcaster base_controller head_controller left_arm_controller right_arm_controller; do
          if echo "$ctrl_out" | grep -E "${ctrl}\[.*\][[:space:]]+active" >/dev/null 2>&1; then
            echo "  [OK] $ctrl is [active]"
          else
            echo "  [FAIL] $ctrl is NOT [active]"
            missing=$((missing + 1))
          fi
        done
        return "$missing"
      }
      run_check "Fortress Controller Manager & Active Controllers" check_fortress_controllers
    else
      echo ">>> [FAIL] Gazebo Fortress did not publish /clock within 45s"
      record_check "Gazebo Fortress /clock Active" "FAIL" 1
      cat "$TMP_DIR/fortress_launch.log" 2>/dev/null || true
    fi

    # Clean shutdown of fortress launch
    kill -INT "$FORTRESS_PID" 2>/dev/null || true
    sleep 3
    kill -TERM "$FORTRESS_PID" 2>/dev/null || true
    wait "$FORTRESS_PID" 2>/dev/null || true
    PIDS_TO_CLEAN=()
  else
    block_check "Gazebo Fortress Headless Launch" "ign or ros2 CLI not installed in PATH"
    block_check "Verify /clock Simulation Clock Active" "ign or ros2 CLI not installed in PATH"
    block_check "Fortress TF base_footprint -> depth_camera_link Query" "ign or ros2 CLI not installed in PATH"
    block_check "Fortress Sensor /scan Active" "ign or ros2 CLI not installed in PATH"
    block_check "Fortress Sensor Depth Camera Active" "ign or ros2 CLI not installed in PATH"
    block_check "Fortress Controller Manager & Active Controllers" "ign or ros2 CLI not installed in PATH"
  fi
fi

echo ""
echo "=================================================================="
echo "VERIFICATION SUMMARY (Mode: $MODE):"
echo "------------------------------------------------------------------"
printf "%-55s %-10s %s\n" "CHECK NAME" "STATUS" "EXIT CODE"
printf "%-55s %-10s %s\n" "-------------------------------------------------------" "----------" "---------"
for i in "${!CHECK_NAMES[@]}"; do
  printf "%-55s %-10s %d\n" "${CHECK_NAMES[$i]}" "${CHECK_RESULTS[$i]}" "${CHECK_CODES[$i]}"
done
echo "------------------------------------------------------------------"
echo "TOTAL: PASSED: $PASSED, FAILED: $FAILED, BLOCKED: $BLOCKED"

if [ "$FAILED" -gt 0 ]; then
  echo "OVERALL RESULT: FAILED (exit code: 1)"
  echo "=================================================================="
  exit 1
elif [ "$BLOCKED" -gt 0 ]; then
  echo "OVERALL RESULT: BLOCKED (exit code: 2, required dependencies/tools missing in environment)"
  echo "=================================================================="
  exit 2
else
  echo "OVERALL RESULT: PASSED (exit code: 0, all checks completed successfully)"
  echo "=================================================================="
  exit 0
fi
