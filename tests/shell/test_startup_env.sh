#!/usr/bin/env bash
# Isolated shell tests for the unified startup entry and environment loader.
#
# Nothing here touches hardware: every privileged command (ip, systemctl, lsusb,
# am, ros2, sudo) is replaced by a stub that only records its arguments. The
# workspace underlays are replaced by stub setup files so no ROS runtime is needed.
#
# Verifies
#   T1  every script parses                       (bash -n)
#   T2  the env loader sources ONLY this workspace + the ROS base (+ optional RRT)
#   T3  the env loader never references haier_rrt_env.bash or the legacy _codeup tree
#   T4  start_unified --dry-run exits 0 and executes nothing
#   T5  network init in "report" mode issues no write command
#   T6  systemd unit templates render without leaving @HAIER_WS@ behind
#   T7  an unsatisfiable env plan makes start_unified fail instead of launching
#
# Run: tests/shell/test_startup_env.sh
set -u

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SANDBOX="$(mktemp -d "${TMPDIR:-/tmp}/haier-shell-test.XXXXXX")"
BIN="${SANDBOX}/bin"
STUBS="${SANDBOX}/stubs"
CALLS="${SANDBOX}/calls.log"

cleanup() { rm -rf "${SANDBOX}"; }
trap cleanup EXIT

mkdir -p "${BIN}" "${STUBS}"
: > "${CALLS}"

fails=0
pass() { printf '  PASS  %s\n' "$1"; }
fail() { printf '  FAIL  %s\n' "$1"; fails=$((fails + 1)); }
check() { if [ "$1" -eq 0 ]; then pass "$2"; else fail "$2"; fi; }

# ------------------------------------------------------------------ stubs
make_stub() { # <name> <body>
  printf '#!/usr/bin/env bash\nprintf "%%s %%s\\n" "%s" "$*" >> "%s"\n%s\n' "$1" "${CALLS}" "$2" > "${BIN}/$1"
  chmod +x "${BIN}/$1"
}
make_stub ip        'exit 0'
make_stub systemctl 'exit 0'
make_stub lsusb     'exit 1'
make_stub am        'exit 0'
make_stub sudo      '"$@"'
make_stub ros2      'echo "STUB ros2 $*"; exit 0'
make_stub pkill     'exit 0'

export PATH="${BIN}:${PATH}"

# stub underlays: prove which files actually get sourced
cat > "${STUBS}/ros_setup.bash" <<'EOF'
STUB_ROS_BASE=1
EOF
cat > "${STUBS}/ws_setup.bash" <<'EOF'
STUB_WORKSPACE_SETUP=1
export COLCON_PREFIX_PATH="/stub/ws/install"
EOF
cat > "${STUBS}/rrt_setup.bash" <<'EOF'
STUB_RRT=1
EOF

echo "== T1: syntax =="
echo "== T0: systemd cannot bypass required network checks =="
for bypass in skip off; do
  if [ "${bypass}" = skip ]; then
    bypass_out="$(HAIER_NET_INIT=report bash "${WS}/start_unified.bash" --systemd --skip-net 2>&1)"
  else
    bypass_out="$(HAIER_NET_INIT=off bash "${WS}/start_unified.bash" --systemd 2>&1)"
  fi
  bypass_rc=$?
  if [ "${bypass_rc}" -ne 0 ] && printf '%s' "${bypass_out}" | grep -q 'systemd requires network checks'; then
    pass "systemd rejects ${bypass} network-check bypass"
  else
    fail "systemd did not reject ${bypass} network-check bypass"
  fi
done
for script in \
  "${WS}/start_unified.bash" \
  "${WS}/scripts/haier_env.bash" \
  "${WS}/scripts/haier_net_init.bash" \
  "${WS}/scripts/install_systemd_units.bash" \
  "${WS}/src/robot_bringup/script/ros2_robot_start.bash" \
  "${WS}/src/rgbd_calibration/restart_tf_loader.sh" \
  "${WS}/src/rgbd_calibration/script/restart_tf_loader.sh"; do
  bash -n "${script}" 2>/dev/null
  check $? "bash -n $(basename "${script}")"
done

echo "== T2/T3: environment loader isolation =="
env_out="$(
  HAIER_WS="${WS}" \
  HAIER_ROS_SETUP="${STUBS}/ros_setup.bash" \
  HAIER_WS_SETUP="${STUBS}/ws_setup.bash" \
  HAIER_RRT_SETUP="${STUBS}/rrt_setup.bash" \
  HAIER_ENV_DRY_RUN=1 \
  bash -c 'source "$1"' _ "${WS}/scripts/haier_env.bash" 2>&1
)"
rc=$?
check "${rc}" "env loader dry-run returns 0 with stub underlays"
if printf '%s' "${env_out}" | grep -q "source#1 ros_base|${STUBS}/ros_setup.bash"; then
  pass "ros base is the first underlay"
else
  fail "ros base is not the first underlay"
fi
if printf '%s' "${env_out}" | grep -q "source#2 workspace|${STUBS}/ws_setup.bash"; then
  pass "this workspace is the second underlay (explicit install/setup.bash)"
else
  fail "workspace underlay is not second"
fi
if printf '%s' "${env_out}" | grep -q 'haier_rrt_env'; then
  fail "loader still references haier_rrt_env.bash"
else
  pass "loader does not reference haier_rrt_env.bash"
fi
if printf '%s' "${env_out}" | grep -q 'Haier_robot_ws_codeup/install'; then
  fail "loader still references the legacy _codeup install"
else
  pass "loader does not reference the legacy _codeup install"
fi

echo "== T2b: loader really sources the stub underlays =="
src_out="$(
  HAIER_WS="${WS}" \
  HAIER_ROS_SETUP="${STUBS}/ros_setup.bash" \
  HAIER_WS_SETUP="${STUBS}/ws_setup.bash" \
  HAIER_RRT_SETUP="${STUBS}/rrt_setup.bash" \
  bash -c 'source "$1" >/dev/null 2>&1; echo "ros=${STUB_ROS_BASE:-nil} ws=${STUB_WORKSPACE_SETUP:-nil} rrt=${STUB_RRT:-nil} rmm=${RMW_IMPLEMENTATION:-nil} dom=${ROS_DOMAIN_ID:-nil}"' _ "${WS}/scripts/haier_env.bash" 2>&1
)"
if printf '%s' "${src_out}" | grep -q 'ros=1 ws=1 rrt=1'; then
  pass "all three underlays were sourced in order"
else
  fail "underlay sourcing failed: ${src_out}"
fi
if printf '%s' "${src_out}" | grep -q 'rmm=rmw_cyclonedds_cpp dom=15'; then
  pass "RMW implementation and ROS domain are set"
else
  fail "RMW/domain not set: ${src_out}"
fi

echo "== T4/T5: start_unified dry-run touches nothing =="
: > "${CALLS}"
start_out="$(
  HAIER_WS="${WS}" \
  HAIER_ROS_SETUP="${STUBS}/ros_setup.bash" \
  HAIER_WS_SETUP="${STUBS}/ws_setup.bash" \
  HAIER_RRT_SETUP="${STUBS}/rrt_setup.bash" \
  bash "${WS}/start_unified.bash" --dry-run 2>&1
)"
rc=$?
check "${rc}" "start_unified --dry-run exits 0"
if printf '%s' "${start_out}" | grep -q 'dry-run complete, nothing executed'; then
  pass "dry-run reports that nothing was executed"
else
  fail "dry-run did not report completion"
fi
if printf '%s' "${start_out}" | grep -q 'would exec:'; then
  pass "dry-run prints the launch command it would run"
else
  fail "dry-run did not print the launch command"
fi
if printf '%s' "${start_out}" | grep -q 'haier_rrt_env'; then
  fail "dry-run output still mentions haier_rrt_env"
else
  pass "dry-run output does not mention haier_rrt_env"
fi

# No write-type network command may appear in report mode.
if grep -qE '^(ip) .*(addr add|link set|del )' "${CALLS}" 2>/dev/null; then
  fail "report mode issued a write network command: $(grep -E '^(ip) .*(addr add|link set|del )' "${CALLS}" | head -1)"
else
  pass "report mode issued no write network command"
fi
if grep -q '^ros2 ' "${CALLS}" 2>/dev/null; then
  fail "dry-run started ros2"
else
  pass "dry-run did not start ros2"
fi

echo "== T5b: report mode is read-only by construction =="
: > "${CALLS}"
HAIER_NET_INIT=report HAIER_WS="${WS}" bash "${WS}/scripts/haier_net_init.bash" >/dev/null 2>&1
report_rc=$?
if [ "${report_rc}" -ne 0 ]; then
  pass "report mode reports drift (rc=${report_rc}) instead of silently succeeding"
else
  fail "report mode returned 0 despite no network state being verifiable"
fi
if grep -qE '^ip .*(addr add|link set dev .* up)' "${CALLS}" 2>/dev/null; then
  fail "report mode modified an interface"
else
  pass "report mode modified no interface"
fi

echo "== T6: systemd unit templates render =="
render_dir="${SANDBOX}/units"
HAIER_WS="${WS}" bash "${WS}/scripts/install_systemd_units.bash" --render-only --out "${render_dir}" >/dev/null 2>&1
check $? "render-only exits 0"
if grep -rq '@HAIER_WS@' "${render_dir}" 2>/dev/null; then
  fail "rendered units still contain @HAIER_WS@"
else
  pass "no unrendered @HAIER_WS@ remains"
fi
if grep -q "${WS}/start_unified.bash" "${render_dir}/ros_launch.service" 2>/dev/null; then
  pass "ros_launch.service points at the merged entry"
else
  fail "ros_launch.service does not point at start_unified.bash"
fi
if grep -q "${WS}/install/share/robot_bringup/script/eth2_ip_guard.bash" "${render_dir}/eth2_ip_guard.service" 2>/dev/null; then
  pass "eth2_ip_guard.service points at this workspace"
else
  fail "eth2_ip_guard.service does not point at this workspace"
fi

echo "== T7: unsatisfiable plan fails instead of launching =="
: > "${CALLS}"
HAIER_WS="${WS}" \
HAIER_ROS_SETUP="${SANDBOX}/does-not-exist/setup.bash" \
HAIER_WS_SETUP="${STUBS}/ws_setup.bash" \
bash "${WS}/start_unified.bash" --dry-run >/dev/null 2>&1
if [ $? -ne 0 ]; then
  pass "missing ROS base makes the entry fail (no silent launch)"
else
  fail "missing ROS base did not stop the entry"
fi

echo "== T8: vendor is appended AFTER the candidate install =="
mkdir -p "${STUBS}/vendor_1_0_52"
# A workspace setup.bash puts the install prefix on AMENT_PREFIX_PATH; the generic
# stub above only sets COLCON_PREFIX_PATH, so use a dedicated one here.
cat > "${STUBS}/ws_setup_ament.bash" <<'EOF'
export AMENT_PREFIX_PATH="${HAIER_INSTALL}"
EOF
order_out="$(
  HAIER_WS="${WS}" \
  HAIER_INSTALL="${STUBS}/ws-install" \
  HAIER_VENDOR="${STUBS}/vendor_1_0_52" \
  HAIER_ROS_SETUP="${STUBS}/ros_setup.bash" \
  HAIER_WS_SETUP="${STUBS}/ws_setup_ament.bash" \
  HAIER_RRT_SETUP="${STUBS}/rrt_setup.bash" \
  bash -c 'source "$1" >/dev/null 2>&1; printf "%s\n" "${AMENT_PREFIX_PATH}"' _ "${WS}/scripts/haier_env.bash" 2>&1
)"
vendor_pos="$(printf '%s' "${order_out}" | tr ':' '\n' | grep -n 'vendor_1_0_52' | cut -d: -f1)"
ws_pos="$(printf '%s' "${order_out}" | tr ':' '\n' | grep -n 'ws-install' | cut -d: -f1)"
total_pos="$(printf '%s' "${order_out}" | tr ':' '\n' | grep -c .)"
if [ -n "${vendor_pos}" ] && [ -n "${ws_pos}" ] && [ "${vendor_pos}" -gt "${ws_pos}" ] &&
   [ "${vendor_pos}" -eq "${total_pos}" ]; then
  pass "T8: vendor is last on AMENT_PREFIX_PATH (install ${ws_pos} < vendor ${vendor_pos} of ${total_pos})"
else
  fail "T8: vendor position wrong: order=${order_out}"
fi

echo "== T9: network mode defaults, required failure blocks in every mode, apply requires root =="
: > "${CALLS}"
HAIER_WS="${WS}" \
HAIER_INSTALL="${STUBS}/ws-install" \
HAIER_ROS_SETUP="${STUBS}/ros_setup.bash" \
HAIER_WS_SETUP="${STUBS}/ws_setup.bash" \
HAIER_GUARD_SCRIPT="${STUBS}/eth2_ip_guard.bash" \
HAIER_PYTHON_BIN="${BIN}/ros2" \
HAIER_ROS2_BIN="${BIN}/ros2" \
bash "${WS}/start_unified.bash" --skip-net >/dev/null 2>&1
skip_rc=$?
if [ "${skip_rc}" -ne 0 ] && grep -q '^ros2 ' "${CALLS}" 2>/dev/null; then
  fail "T9a: --skip-net still attempted to launch without an install"
else
  pass "T9a: --skip-net does not fall through to a launch"
fi
: > "${CALLS}"
HAIER_WS="${WS}" \
HAIER_INSTALL="${STUBS}/ws-install" \
HAIER_ROS_SETUP="${STUBS}/ros_setup.bash" \
HAIER_WS_SETUP="${STUBS}/ws_setup.bash" \
HAIER_GUARD_SCRIPT="${STUBS}/eth2_ip_guard.bash" \
HAIER_PYTHON_BIN="${BIN}/ros2" \
HAIER_ROS2_BIN="${BIN}/ros2" \
HAIER_NET_INIT=report \
bash "${WS}/start_unified.bash" > "${SANDBOX}/block.txt" 2>&1
block_rc=$?
# rework_v6: a report-mode required finding is genuine drift, so the start
# refuses to launch right at the network check (retracting the rework_v4
# "report never blocks" narrowing). The failure must name the network check,
# and no node may be started.
if [ "${block_rc}" -ne 0 ] && grep -q 'refusing to launch' "${SANDBOX}/block.txt" &&
   grep -q 'required network/guard check failed' "${SANDBOX}/block.txt"; then
  pass "T9b: report-mode required drift blocks the start at the network check (rc=${block_rc})"
else
  fail "T9b: report-mode required drift did not block: rc=${block_rc}"
fi
if grep -q '^ros2 ' "${CALLS}" 2>/dev/null; then
  fail "T9b: a node was started despite no install tree"
else
  pass "T9b: no node was started"
fi

if [ "$(id -u)" -ne 0 ]; then
  echo "== T9c: apply mode without root is refused before it can write =="
  : > "${CALLS}"
  HAIER_WS="${WS}" \
  HAIER_INSTALL="${STUBS}/ws-install" \
  HAIER_ROS_SETUP="${STUBS}/ros_setup.bash" \
  HAIER_WS_SETUP="${STUBS}/ws_setup.bash" \
  HAIER_GUARD_SCRIPT="${STUBS}/eth2_ip_guard.bash" \
  HAIER_PYTHON_BIN="${BIN}/ros2" \
  HAIER_ROS2_BIN="${BIN}/ros2" \
  HAIER_NET_INIT=apply \
  bash "${WS}/start_unified.bash" > "${SANDBOX}/root.txt" 2>&1
  root_rc=$?
  if [ "${root_rc}" -ne 0 ] && grep -q 'requires root' "${SANDBOX}/root.txt"; then
    pass "T9c: apply without root is refused (rc=${root_rc})"
  else
    fail "T9c: apply without root was not refused: rc=${root_rc}"
  fi
  if grep -qE '^(ip|and|systemctl) ' "${CALLS}" 2>/dev/null; then
    fail "T9c: apply reached the network layer before the root check"
  else
    pass "T9c: no network command ran before the root check"
  fi

  echo "== T9d: an unset HAIER_NET_INIT defaults to report, not apply =="
  : > "${CALLS}"
  HAIER_WS="${WS}" \
  HAIER_INSTALL="${STUBS}/ws-install" \
  HAIER_ROS_SETUP="${STUBS}/ros_setup.bash" \
  HAIER_WS_SETUP="${STUBS}/ws_setup.bash" \
  HAIER_GUARD_SCRIPT="${STUBS}/eth2_ip_guard.bash" \
  HAIER_PYTHON_BIN="${BIN}/ros2" \
  HAIER_ROS2_BIN="${BIN}/ros2" \
  bash "${WS}/start_unified.bash" > "${SANDBOX}/default.txt" 2>&1
  if grep -q 'cold-boot network initialisation (mode=report)' "${SANDBOX}/default.txt"; then
    pass "T9d: default mode is report in a manual (non-systemd) start"
  else
    fail "T9d: default mode was not report: $(grep -m1 'network initialisation (mode' "${SANDBOX}/default.txt")"
  fi

  echo "== T9e: --systemd alone no longer implies apply =="
  : > "${CALLS}"
  HAIER_WS="${WS}" \
  HAIER_INSTALL="${STUBS}/ws-install" \
  HAIER_ROS_SETUP="${STUBS}/ros_setup.bash" \
  HAIER_WS_SETUP="${STUBS}/ws_setup.bash" \
  HAIER_GUARD_SCRIPT="${STUBS}/eth2_ip_guard.bash" \
  HAIER_PYTHON_BIN="${BIN}/ros2" \
  HAIER_ROS2_BIN="${BIN}/ros2" \
  bash "${WS}/start_unified.bash" --systemd > "${SANDBOX}/sysd.txt" 2>&1
  if grep -q 'cold-boot network initialisation (mode=report)' "${SANDBOX}/sysd.txt"; then
    pass "T9e: --systemd defaults to report (production parity: boot chain does no net init)"
  else
    fail "T9e: --systemd still implied apply: $(grep -m1 'network initialisation (mode' "${SANDBOX}/sysd.txt")"
  fi
fi

echo
if [ "${fails}" -eq 0 ]; then
  echo "shell tests: PASS"
  exit 0
fi
echo "shell tests: FAIL (${fails} failure(s))"
exit 1
