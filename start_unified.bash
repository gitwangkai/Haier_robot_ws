#!/usr/bin/env bash
# Unified startup entry for the Haier S01 robot workspace (integration candidate).
#
# Replaces the untracked production /home/aidlux/Haier_robot_ws_codeup/start_codeup.bash.
#
# Contract with the rest of the release
# -------------------------------------
#  * Environment comes from scripts/haier_env.bash, which sources THIS workspace's
#    install/setup.bash explicitly and never the legacy shared environment file
#    /home/aidlux/haier_rrt_env.bash.
#  * Cold-boot network initialisation is OPT-IN and defaults to observation only.
#    The archived production entry (start_codeup.bash, 555 B, sha256 b2105c43...)
#    does no network work at all: it sources the environment, prepends
#    vendor_1_0_52 to AMENT_PREFIX_PATH and execs ros2 launch. Address assignment
#    on the robot comes from systemd (eth2_ip_guard.service, enabled+active).
#    So this entry must not "restore" a broadcast that the boot chain never ran.
#    See docs/network_init_parity.md and docs/cold_boot_service_audit.md.
#  * The hardware initialisation chain is unchanged:
#    ros2 launch robot_bringup robot_timer.launch.py
#
# Modes
# -----
#   --dry-run / HAIER_DRY_RUN=1   Resolve and print everything; source nothing,
#                                 touch no hardware, launch nothing. Network init is
#                                 forced to report+read-only, whatever HAIER_NET_INIT
#                                 says. Exit 0 when the plan is satisfiable.
#   --systemd                     Production mode (cold boot): journald-friendly
#                                 logging and strict blocking. Network init still
#                                 defaults to "report"; "apply" must be requested
#                                 explicitly in the unit.
#   --skip-net                    Do not run network initialisation at all.
#
# Network policy: HAIER_NET_INIT=report|apply|off (only these three values).
# Any other value is a hard error: there is no "fall back to something reasonable"
# for host networking. The default is "report" in every mode, including --systemd,
# because the production cold boot performs no network initialisation and this
# entry must not invent one. Required-check failures still block a real start.
# Non-dry-run systemd starts may not bypass checks with off/--skip-net.
#
# Failure policy (G2 rework_v2, narrowed in rework_v4, RESTORED in rework_v6)
# ---------------------------------------------------------------------------
# A required network or guard-service failure BLOCKS the launch in EVERY
# non-dry-run mode, report included. The rework_v4 narrowing ("report changed
# nothing, so it cannot be the cause of a broken boot") is RETRACTED per the
# rework_v6 directive: a required-check failure in report mode is genuine drift
# against the factory state (the factory would have configured the subnet via
# broadcast), and launching on top of it means booting blind. The factory
# script silently continued; that deviation is now the opposite direction and
# is recorded as [D-5] in docs/network_init_parity.md.
# A dry run never blocks: it prints PLAN-WOULD-BLOCK and exits 0, because it
# is a read-only plan, not a start.

set -o pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export HAIER_WS="${HAIER_WS:-${WS}}"
export HAIER_INSTALL="${HAIER_INSTALL:-${HAIER_WS}/install}"

DRY_RUN="${HAIER_DRY_RUN:-0}"
SYSTEMD_MODE=0
SKIP_NET=0
NET_MODE_REQUESTED="${HAIER_NET_INIT:-}"

for arg in "$@"; do
  case "${arg}" in
    --dry-run|--plan) DRY_RUN=1 ;;
    --systemd)        SYSTEMD_MODE=1 ;;
    --skip-net)       SKIP_NET=1 ;;
    -h|--help)
      sed -n '2,40p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
      exit 0 ;;
    *) printf 'start_unified: unknown argument: %s\n' "${arg}" >&2; exit 2 ;;
  esac
done

fail()  { printf 'start_unified: BLOCKED: %s\n' "$*" >&2; exit 1; }
usage() { printf 'start_unified: %s\n' "$*" >&2; exit 2; }
step()  { printf 'start_unified: [%s] %s\n' "$1" "$2" >&2; }

ENV_LOADER="${WS}/scripts/haier_env.bash"
NET_INIT="${WS}/scripts/haier_net_init.bash"
RESOLVE_CHECK="${WS}/scripts/haier_resolve_check.py"
LAUNCH_PKG="${HAIER_LAUNCH_PKG:-robot_bringup}"
LAUNCH_FILE="${HAIER_LAUNCH_FILE:-robot_timer.launch.py}"
ROS2_BIN="${HAIER_ROS2_BIN:-/opt/ros/humble/bin/ros2}"
PYTHON_BIN="${HAIER_PYTHON_BIN:-/usr/bin/python3}"

# ------------------------------------------------------------- 0. mode checks
step 0 "workspace=${HAIER_WS} dry_run=${DRY_RUN} systemd=${SYSTEMD_MODE}"
[ -r "${ENV_LOADER}" ] || fail "missing environment loader: ${ENV_LOADER}"
[ -r "${NET_INIT}" ]   || fail "missing network init: ${NET_INIT}"

# Validate the requested network mode before anything can act on it.
case "${NET_MODE_REQUESTED}" in
  "")
    # Same default in every mode, including --systemd: the production cold boot
    # runs no network initialisation, so observation is the parity-correct choice.
    NET_MODE="report"
    ;;
  report|apply|off)
    NET_MODE="${NET_MODE_REQUESTED}"
    ;;
  *)
    # Never guess. A typo must not become "apply" on a cold boot, and must not
    # become a silent no-op either.
    usage "invalid HAIER_NET_INIT='${NET_MODE_REQUESTED}' (accepted: report|apply|off); refusing to start"
    ;;
esac

if [ "${SYSTEMD_MODE}" = "1" ] && [ "${DRY_RUN}" = "0" ] &&
   { [ "${SKIP_NET}" = "1" ] || [ "${NET_MODE}" = "off" ]; }; then
  fail "systemd requires network checks; --skip-net and HAIER_NET_INIT=off are not permitted"
fi

if [ "${SKIP_NET}" = "1" ]; then
  step 2 "network initialisation skipped by --skip-net (HAIER_NET_INIT=${NET_MODE_REQUESTED:-unset})"
  if [ "${SYSTEMD_MODE}" = "1" ] && [ "${DRY_RUN}" = "0" ]; then
    step 2 "WARNING: cold-boot network initialisation is skipped on a systemd start"
  fi
elif [ "${DRY_RUN}" = "1" ]; then
  if [ "${NET_MODE}" != "report" ]; then
    step 2 "dry-run: HAIER_NET_INIT=${NET_MODE} overridden to report/read-only (dry-run never writes)"
  fi
  NET_MODE="report"
else
  if [ "${NET_MODE}" = "apply" ] && [ "$(id -u)" -ne 0 ]; then
    fail "HAIER_NET_INIT=apply requires root (systemd unit runs as root)"
  fi
fi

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
if [ "${SKIP_NET}" = "0" ]; then
  step 2 "cold-boot network initialisation (mode=${NET_MODE})"
  if [ "${DRY_RUN}" = "1" ]; then
    HAIER_NET_INIT=report HAIER_NET_READONLY=1 HAIER_NET_SETTLE_SECONDS=0 \
      bash "${NET_INIT}"
  else
    HAIER_NET_INIT="${NET_MODE}" HAIER_NET_SETTLE_SECONDS="${HAIER_NET_SETTLE_SECONDS:-}" \
      bash "${NET_INIT}"
  fi
  NET_RC=$?
  if [ "${NET_RC}" -eq 3 ]; then
    fail "network init refused apply (unverified broadcast semantics, see docs/network_init_parity.md §5)"
  elif [ "${NET_RC}" -ne 0 ]; then
    if [ "${DRY_RUN}" = "1" ]; then
      # A dry run is a plan, not a start: never block, but say loudly that a
      # real start with these findings would refuse to launch.
      step 2 "PLAN-WOULD-BLOCK: required network/guard findings (rc=${NET_RC}); a real start would refuse to launch"
    else
      # rework_v6: blocking in every non-dry-run mode. A report-mode finding is
      # still genuine drift — report changed nothing, so the drift predates
      # this start and booting on top of it is booting blind.
      fail "required network/guard check failed (rc=${NET_RC}, mode=${NET_MODE}); refusing to launch"
    fi
  fi
fi

# ------------------------------------------------- 3. package resolution audit
# Only meaningful once the workspace has been built. Before the G3 build there is
# no install/ tree, so the check reports itself as deferred instead of pretending.
if [ -r "${RESOLVE_CHECK}" ] && [ -d "${HAIER_INSTALL}" ]; then
  step 3 "package resolution audit (candidate install must win for safety packages)"
  _res_out="$("${PYTHON_BIN}" "${RESOLVE_CHECK}" --strict-safety \
    --prefixes "${AMENT_PREFIX_PATH:-}" --candidate "${HAIER_INSTALL}" 2>&1)"
  _res_rc=$?
  printf '%s\n' "${_res_out}" >&2
  if [ "${_res_rc}" -ne 0 ]; then
    fail "package resolution audit failed (a safety package is shadowed by vendor/RRT)"
  fi
else
  step 3 "package resolution audit deferred (no ${HAIER_INSTALL} yet; enforced from G3 on)"
fi

# ------------------------------------------------------ 4. hardware init chain
if [ "${DRY_RUN}" = "1" ]; then
  step 4 "would exec: ${PYTHON_BIN} ${ROS2_BIN} launch ${LAUNCH_PKG} ${LAUNCH_FILE}"
  if [ -r "${HAIER_INSTALL}/share/${LAUNCH_PKG}/launch/${LAUNCH_FILE}" ]; then
    step 4 "launch file resolves: ${HAIER_INSTALL}/share/${LAUNCH_PKG}/launch/${LAUNCH_FILE}"
  else
    step 4 "launch file not installed yet (expected before the G3 build): ${HAIER_INSTALL}/share/${LAUNCH_PKG}/launch/${LAUNCH_FILE}"
  fi
  echo "start_unified: dry-run complete, nothing executed"
  exit 0
fi

[ -r "${HAIER_INSTALL}/setup.bash" ] || fail "workspace not built: ${HAIER_INSTALL}/setup.bash missing"
step 4 "exec ros2 launch ${LAUNCH_PKG} ${LAUNCH_FILE}"
exec "${PYTHON_BIN}" "${ROS2_BIN}" launch "${LAUNCH_PKG}" "${LAUNCH_FILE}"
