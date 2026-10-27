#!/usr/bin/env bash
# Unified startup entry for the Haier S01 robot workspace (integration candidate).
#
# Replaces the untracked production /home/aidlux/Haier_robot_ws_codeup/start_codeup.bash.
#
# Contract with the rest of the release
# -------------------------------------
#  * Environment comes from scripts/haier_env.bash, which sources THIS workspace's
#    install/setup.bash explicitly and never the legacy shared environment file
#    /home/aidlux/haier_rrt_env.bash. That file chains the factory workspace and the
#    legacy _codeup workspace and points CYCLONEDDS_URI at the factory tree, so it
#    cannot survive the single-workspace merge.
#  * Cold-boot network initialisation is preserved through scripts/haier_net_init.bash,
#    so a cold start still brings up eth2/eth1/eth0, clears stale /dev/shm segments
#    and keeps eth2_ip_guard.service running, exactly as the factory entry did.
#  * The hardware initialisation chain is unchanged:
#    ros2 launch robot_bringup robot_timer.launch.py
#
# Modes
# -----
#   --dry-run / HAIER_DRY_RUN=1   Resolve and print everything; source nothing,
#                                 touch no hardware, launch nothing. Exit 0 when the
#                                 plan is satisfiable, 1 otherwise.
#   --systemd                     Production mode (cold boot). Network init defaults
#                                 to "apply".
#   --skip-net                    Do not run network initialisation at all.
#
# Network policy override: HAIER_NET_INIT=report|apply|off.
# Outside --systemd the default is "report", so a manual invocation never rewrites
# host networking by accident.

set -o pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export HAIER_WS="${HAIER_WS:-${WS}}"
# Resolved here as well as inside the loader, so a dry run can report the expected
# paths without sourcing anything.
export HAIER_INSTALL="${HAIER_INSTALL:-${HAIER_WS}/install}"

DRY_RUN="${HAIER_DRY_RUN:-0}"
SYSTEMD_MODE=0
SKIP_NET=0
NET_MODE_EXPLICIT="${HAIER_NET_INIT:-}"

for arg in "$@"; do
  case "${arg}" in
    --dry-run|--plan) DRY_RUN=1 ;;
    --systemd)        SYSTEMD_MODE=1 ;;
    --skip-net)       SKIP_NET=1 ;;
    -h|--help)
      sed -n '2,30p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
      exit 0 ;;
    *) printf 'start_unified: unknown argument: %s\n' "${arg}" >&2; exit 2 ;;
  esac
done

fail() { printf 'start_unified: %s\n' "$*" >&2; exit 1; }
step() { printf 'start_unified: [%s] %s\n' "$1" "$2" >&2; }

ENV_LOADER="${WS}/scripts/haier_env.bash"
NET_INIT="${WS}/scripts/haier_net_init.bash"
LAUNCH_PKG="${HAIER_LAUNCH_PKG:-robot_bringup}"
LAUNCH_FILE="${HAIER_LAUNCH_FILE:-robot_timer.launch.py}"
ROS2_BIN="${HAIER_ROS2_BIN:-/opt/ros/humble/bin/ros2}"
PYTHON_BIN="${HAIER_PYTHON_BIN:-/usr/bin/python3}"

# -------------------------------------------------------------- 0. static checks
step 0 "workspace=${HAIER_WS} dry_run=${DRY_RUN} systemd=${SYSTEMD_MODE}"
[ -r "${ENV_LOADER}" ] || fail "missing environment loader: ${ENV_LOADER}"
[ -r "${NET_INIT}" ]   || fail "missing network init: ${NET_INIT}"

# ------------------------------------------------------ 1. environment preflight
step 1 "resolving environment (this workspace only; no legacy shared env)"
if ! HAIER_ENV_DRY_RUN=1 bash -c 'source "$1"' _ "${ENV_LOADER}"; then
  fail "environment plan unsatisfiable; see [haier_env] output above"
fi

if [ "${DRY_RUN}" = "0" ]; then
  set +u
  # shellcheck disable=SC1090
  source "${ENV_LOADER}" || fail "environment load failed"
  set -u
fi

# ------------------------------------------------ 2. cold-boot network bring-up
if [ "${SKIP_NET}" = "1" ]; then
  step 2 "network initialisation skipped (--skip-net)"
else
  if [ -n "${NET_MODE_EXPLICIT}" ]; then
    NET_MODE="${NET_MODE_EXPLICIT}"
  elif [ "${DRY_RUN}" = "1" ]; then
    NET_MODE="report"
  elif [ "${SYSTEMD_MODE}" = "1" ]; then
    NET_MODE="apply"
  else
    NET_MODE="report"
  fi
  step 2 "cold-boot network initialisation (mode=${NET_MODE})"
  HAIER_NET_INIT="${NET_MODE}" bash "${NET_INIT}"
  NET_RC=$?
  if [ "${NET_RC}" -ne 0 ]; then
    if [ "${DRY_RUN}" = "1" ]; then
      step 2 "network plan reports drift (rc=${NET_RC}); dry-run continues"
    else
      printf 'start_unified: network init rc=%s (continuing to launch)\n' "${NET_RC}" >&2
    fi
  fi
fi

# ------------------------------------------------------ 3. hardware init chain
if [ "${DRY_RUN}" = "1" ]; then
  step 3 "would exec: ${PYTHON_BIN} ${ROS2_BIN} launch ${LAUNCH_PKG} ${LAUNCH_FILE}"
  if [ -r "${HAIER_INSTALL}/share/${LAUNCH_PKG}/launch/${LAUNCH_FILE}" ]; then
    step 3 "launch file resolves: ${HAIER_INSTALL}/share/${LAUNCH_PKG}/launch/${LAUNCH_FILE}"
  else
    step 3 "launch file not installed yet (expected before the G3 build): ${HAIER_INSTALL}/share/${LAUNCH_PKG}/launch/${LAUNCH_FILE}"
  fi
  echo "start_unified: dry-run complete, nothing executed"
  exit 0
fi

[ -r "${HAIER_INSTALL}/setup.bash" ] || fail "workspace not built: ${HAIER_INSTALL}/setup.bash missing"
step 3 "exec ros2 launch ${LAUNCH_PKG} ${LAUNCH_FILE}"
exec "${PYTHON_BIN}" "${ROS2_BIN}" launch "${LAUNCH_PKG}" "${LAUNCH_FILE}"
