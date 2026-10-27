#!/usr/bin/env bash
# Cold-boot network initialisation for the Haier S01 unified workspace.
#
# THIS IS A PORT, NOT A REIMPLEMENTATION.
# -----------------------------------------------------------------------------
# The factory cold-boot entry is
#   src/robot_bringup/script/ros2_robot_start.bash
# and it configures eth1/eth0 (or eth4/eth3 on DVT2) with an Android *broadcast*
# ("and am broadcast -a a.e.c --es <iface> ia:s,ip:...,sm:24,gw:...,dns1:...,dns2:..."),
# not with `ip addr add`. `ip addr add` is NOT equivalent: it cannot carry
# gateway/DNS through the Android network service, it does not go through the
# Android network stack at all, and it does not reproduce the retry/verify loop.
# The item-by-item comparison lives in docs/network_init_parity.md; every
# deviation is marked there as [D-n] with its reason.
#
# What runs where
# ---------------
#   eth2   192.168.158.15/24   NOT set here. The factory script leaves eth2 to
#                              eth2_ip_guard.service (the `ifconfig eth2` lines are
#                              commented out in the original). This script only
#                              verifies/installs that unit, exactly like the original.
#   eth1   192.168.3.120/24    broadcast  (non-DVT2)   service subnet
#   eth0   10.251.251.120/24   broadcast  (non-DVT2)   field subnet
#   eth4   192.168.3.120/24    broadcast  (DVT2, usb eba4:1303)
#   eth3   10.251.251.120/24   broadcast  (DVT2)
#   opposite-model interfaces are *removed* by broadcast (ia:d) first, as in the
#   original.
#   /dev/shm/arm_joint_target_{left,right}, /dev/shm/fisheye_pose_shm are deleted.
#
# Modes (HAIER_NET_INIT)
#   report  (default)  read-only. Performs the same reads as apply, prints the
#                      exact commands apply *would* run, writes nothing.
#   apply              performs the writes. Root required.
#   off                skip entirely.
#
# Hard read-only gate
#   HAIER_NET_READONLY=1  forces report semantics for every write path even when
#                         HAIER_NET_INIT=apply. start_unified.bash sets this for
#                         every dry run, so a dry run can never write.
#
# Apply gate for unverified semantics
#   The broadcast transport itself has never been observed working end to end
#   (see docs/network_init_parity.md §5). apply therefore refuses to run unless
#   the operator acknowledges that explicitly with HAIER_NET_ACK_UNVERIFIED=1.
#   Real cold-boot verification is G7, not G2.
#
# Exit codes
#   0  report done / apply done
#   1  required step failed, drifted or absent  (start_unified refuses to launch,
#      in EVERY non-dry-run mode as of rework_v6)
#   2  invalid mode or usage
#   3  apply refused: unverified semantics not acknowledged
#
# Nothing here launches ROS, starts drivers or moves the robot.

set -o pipefail

MODE="${HAIER_NET_INIT:-report}"
READONLY="${HAIER_NET_READONLY:-0}"
ACK_UNVERIFIED="${HAIER_NET_ACK_UNVERIFIED:-0}"
GUARD_SERVICE="${HAIER_GUARD_SERVICE:-eth2_ip_guard.service}"

# Retry budget copied verbatim from the factory script.
ENSURE_ATTEMPTS="${HAIER_NET_ENSURE_ATTEMPTS:-15}"     # ensure_iface_via_raw_broadcast($3=15)
REMOVE_ATTEMPTS="${HAIER_NET_REMOVE_ATTEMPTS:-10}"     # remove_iface_via_raw_broadcast($2=10)
RETRY_SLEEP="${HAIER_NET_RETRY_SLEEP:-3}"              # sleep 3 after each broadcast

# The factory script opens with a flat `sleep 15` so the Android network service
# and USB NICs have settled. Kept for apply; a report run does not need it.
if [ -n "${HAIER_NET_SETTLE_SECONDS:-}" ]; then
  SETTLE="${HAIER_NET_SETTLE_SECONDS}"
elif [ "${MODE}" = "apply" ]; then
  SETTLE=15
else
  SETTLE=0
fi

# Verbatim command prefix. The factory script literally runs
#     and am broadcast -a a.e.c --es "${iface}" "${raw_string}"
# i.e. it execs a program named `and` with `am broadcast ...` as its arguments.
# Whether `and` exists on the robot was never verified (no robot access in G2),
# so it is kept verbatim instead of being silently "fixed". Set
# HAIER_NET_BROADCAST_PREFIX= (empty) to drop the prefix.
BROADCAST_PREFIX="${HAIER_NET_BROADCAST_PREFIX-and}"

_log() { printf '[haier_net] %s\n' "$*"; }
_rc=0
_reasons=()

_note() { _log "BLOCK $*"; _reasons+=("$*"); _rc=1; }

_write_allowed() { [ "${MODE}" = "apply" ] && [ "${READONLY}" != "1" ]; }

# ---------------------------------------------------------------- validation
case "${MODE}" in
  report|apply|off) : ;;
  *)
    _log "INVALID mode '${MODE}' (accepted: report|apply|off); nothing was executed"
    exit 2
    ;;
esac

if [ "${MODE}" = "apply" ] && [ "${READONLY}" = "1" ]; then
  _log "READONLY: HAIER_NET_INIT=apply refused by HAIER_NET_READONLY=1; downgraded to report"
  MODE="report"
fi

if [ "${MODE}" = "apply" ] && [ "${ACK_UNVERIFIED}" != "1" ]; then
  _log "REFUSED apply: the broadcast transport is UNVERIFIED (G2 recorded, G7 must confirm)."
  _log "  U1 the factory command is 'and am broadcast -a a.e.c ...'; whether 'and' resolves on the robot is unverified"
  _log "  U2 the Android-side broadcast handler for action a.e.c is not inspected in this release"
  _log "  U3 'ip addr add' has the same addresses but NOT the same gateway/DNS/Android semantics; neither path is proven here"
  _log "  U4 eth0/eth3 are absent on the recorded site state, so that branch has never been observed running"
  _log "Set HAIER_NET_ACK_UNVERIFIED=1 only at G7, with the operator present."
  exit 3
fi

# ---------------------------------------------------------------- guard script
# Resolve the IP-guard implementation from *this* workspace. The factory unit
# points into the factory tree, which stops existing once that tree is isolated.
_ws_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
_guard_candidates=(
  "${HAIER_GUARD_SCRIPT:-}"
  "${_ws_root}/install/share/robot_bringup/script/eth2_ip_guard.bash"
  "${_ws_root}/src/robot_bringup/script/eth2_ip_guard.bash"
)
_guard_script=""
for _c in "${_guard_candidates[@]}"; do
  [ -n "${_c}" ] || continue
  if [ -r "${_c}" ]; then _guard_script="${_c}"; break; fi
done

# ------------------------------------------------------------------- helpers
# Port of the factory helpers. Two behavioural changes vs the factory:
#   1. a missing OPTIONAL interface is reported instead of being silently
#      produced by a 15x3s retry loop ([D-3]: on the recorded site state eth0/
#      eth3 do not exist, so blocking on them would break every cold boot);
#   2. a missing REQUIRED interface now BLOCKS (rework_v6): the factory's
#      "loop 15x then return 1 (ignored)" left the robot booting with no
#      service subnet at all. See docs/network_init_parity.md [D-3]/[D-5].
iface_has_ipv4() { ip -4 addr show dev "$1" 2>/dev/null | grep -q 'inet '; }
iface_has_plain() { ip -4 addr show dev "$1" 2>/dev/null | grep -qw "$2"; }
iface_exists() { ip link show dev "$1" >/dev/null 2>&1; }
detect_dvt2_hardware() { lsusb 2>/dev/null | grep -q 'eba4:1303'; }
systemd_ready() {
  [ -d /run/systemd/system ] && return 0
  # Test-only hook: the isolated suite runs on a host without systemd and still has
  # to exercise the guard-service branch. Production takes the real path above.
  if [ "${HAIER_TEST_SYSTEMD:-0}" = "1" ] && command -v systemctl >/dev/null 2>&1; then
    return 0
  fi
  return 1
}

_send_broadcast() { # <iface> <raw-or-ia:d>
  if [ -n "${BROADCAST_PREFIX}" ]; then
    # shellcheck disable=SC2086
    ${BROADCAST_PREFIX} am broadcast -a a.e.c --es "$1" "$2"
  else
    am broadcast -a a.e.c --es "$1" "$2"
  fi
}

# Factory ensure_iface_via_raw_broadcast: 15 attempts, "any IPv4 present" is the
# success test (not the target address), sleep 3 between attempts.
ensure_iface_via_raw_broadcast() { # <iface> <raw> <subnet-class: required|optional>
  local iface="$1" raw="$2" klass="${3:-required}"
  local attempt

  if ! iface_exists "${iface}"; then
    # Original: loops 15x sending broadcasts at an interface that does not
    # exist, then returns 1 (which the factory ignores) and keeps booting.
    # rework_v6: an absent REQUIRED interface is a blocking finding — its
    # subnet can never come up, so launching would be booting blind. An
    # absent OPTIONAL interface stays non-blocking ([D-3]: eth0/eth3 are
    # absent on the recorded site state and must not break every cold boot).
    _log "ABSENT ${iface} (no such interface; broadcast not attempted, ${klass})"
    if [ "${klass}" = "required" ]; then
      _note "${iface} absent but carries a required subnet; nothing can configure it"
    fi
    return 0
  fi

  if ! _write_allowed; then
    if iface_has_ipv4 "${iface}"; then
      _log "OK ${iface} already has IPv4: $(ip -4 -brief addr show dev "${iface}" 2>/dev/null | awk '{print $3}')"
    else
      _log "DRIFT ${iface} has no IPv4; would send: ${BROADCAST_PREFIX:+${BROADCAST_PREFIX} }am broadcast -a a.e.c --es ${iface} '${raw}' (x${ENSURE_ATTEMPTS})"
      [ "${klass}" = "required" ] && _note "${iface} required subnet not configured (report mode)"
    fi
    return 0
  fi

  _log "APPLY ${iface} broadcast ${raw}"
  for attempt in $(seq 1 "${ENSURE_ATTEMPTS}"); do
    if iface_has_ipv4 "${iface}"; then
      _log "OK ${iface} IPv4 present after ${attempt} attempt(s)"
      return 0
    fi
    _send_broadcast "${iface}" "${raw}"
    sleep "${RETRY_SLEEP}"
  done
  _log "FAIL ${iface} timeout after ${ENSURE_ATTEMPTS} attempts, no IPv4"
  if [ "${klass}" = "required" ]; then
    _note "${iface} broadcast timed out (required subnet)"
  fi
  return 1
}

# Factory remove_iface_via_raw_broadcast: 10 attempts; absent iface or already
# IPv4-free counts as success; otherwise broadcast ia:d.
remove_iface_via_raw_broadcast() { # <iface>
  local iface="$1" attempt

  if ! iface_exists "${iface}"; then
    _log "OK ${iface} absent, nothing to remove"
    return 0
  fi
  if ! iface_has_ipv4 "${iface}"; then
    _log "OK ${iface} has no IPv4, nothing to remove"
    return 0
  fi
  if ! _write_allowed; then
    _log "DRIFT ${iface} still has IPv4; would send: ${BROADCAST_PREFIX:+${BROADCAST_PREFIX} }am broadcast -a a.e.c --es ${iface} 'ia:d' (x${REMOVE_ATTEMPTS})"
    return 0
  fi

  _log "APPLY ${iface} remove via broadcast ia:d"
  for attempt in $(seq 1 "${REMOVE_ATTEMPTS}"); do
    _send_broadcast "${iface}" "ia:d"
    sleep "${RETRY_SLEEP}"
    if ! iface_has_ipv4 "${iface}"; then
      _log "OK ${iface} IPv4 removed after ${attempt} attempt(s)"
      return 0
    fi
  done
  _log "WARN ${iface} removal timed out; IPv4 may remain (original continues as well)"
  return 1
}

# Factory ensure_systemd_service_running, same steps and same order:
# install-if-different -> daemon-reload -> enable -> restart-if-not-active.
# Deviation [D-4]: a failure of an *available* systemd now blocks instead of
# only printing, and the unrendered-template guard from the merged unit set is
# kept.
ensure_guard_service() {
  local src_dir_guess
  if ! systemd_ready; then
    _note "${GUARD_SERVICE} cannot be managed: systemd unavailable (eth2 would stay unconfigured)"
    return 0
  fi
  if [ -z "${_guard_script}" ]; then
    _note "${GUARD_SERVICE} implementation not found in this workspace"
    return 0
  fi

  src_dir_guess="${_guard_script%/*}"
  local unit_src="${src_dir_guess}/${GUARD_SERVICE}"
  local unit_dir="${HAIER_SYSTEMD_UNIT_DIR:-/etc/systemd/system}"
  local unit_dst="${unit_dir}/${GUARD_SERVICE}"
  local enabled active needs_reload=0

  if [ ! -f "${unit_src}" ]; then
    _note "${GUARD_SERVICE} unit source missing: ${unit_src}"
    return 0
  fi
  if grep -q '@HAIER_WS@' "${unit_src}" 2>/dev/null; then
    _note "${GUARD_SERVICE} is an unrendered template; run scripts/install_systemd_units.bash"
    return 0
  fi

  enabled="$(systemctl is-enabled "${GUARD_SERVICE}" 2>/dev/null || true)"
  active="$(systemctl is-active "${GUARD_SERVICE}" 2>/dev/null || true)"

  if ! _write_allowed; then
    _log "${GUARD_SERVICE} enabled=${enabled:-unknown} active=${active:-unknown}"
    if [ "${active}" != "active" ]; then
      _note "${GUARD_SERVICE} not active (would enable+restart on apply)"
    fi
    return 0
  fi

  if [ ! -f "${unit_dst}" ] || ! cmp -s "${unit_src}" "${unit_dst}"; then
    _log "APPLY install ${GUARD_SERVICE}"
    cp "${unit_src}" "${unit_dst}" 2>/dev/null || { _note "${GUARD_SERVICE} install failed"; return 0; }
    needs_reload=1
  fi
  if [ "${needs_reload}" = "1" ]; then
    _log "APPLY daemon-reload"
    systemctl daemon-reload 2>/dev/null || { _note "${GUARD_SERVICE} daemon-reload failed"; return 0; }
  fi
  if [ "${enabled}" != "enabled" ]; then
    _log "APPLY enable ${GUARD_SERVICE}"
    systemctl enable "${GUARD_SERVICE}" >/dev/null 2>&1 || { _note "${GUARD_SERVICE} enable failed"; return 0; }
  fi
  if [ "${needs_reload}" = "1" ] || [ "${active}" != "active" ]; then
    _log "APPLY restart ${GUARD_SERVICE}"
    systemctl restart "${GUARD_SERVICE}" >/dev/null 2>&1 || { _note "${GUARD_SERVICE} restart failed"; return 0; }
  else
    _log "OK ${GUARD_SERVICE} already running"
  fi
  return 0
}

cleanup_shm() {
  local f
  for f in /dev/shm/arm_joint_target_left /dev/shm/arm_joint_target_right /dev/shm/fisheye_pose_shm; do
    if ! _write_allowed; then
      if [ -e "${f}" ]; then
        _log "PRESENT ${f} (would be removed on apply)"
      else
        _log "OK ${f} absent"
      fi
      continue
    fi
    # Factory behaviour: rm -f, unconditional, silent. The merged entry logs the
    # intent so a G7 cold boot can prove the cleanup ran.
    if [ -e "${f}" ]; then
      _log "APPLY remove ${f}"
    else
      _log "APPLY rm -f ${f} (already absent)"
    fi
    rm -f "${f}"
  done
  return 0
}

# ---------------------------------------------------------------------- main
_log "mode=${MODE} readonly=${READONLY} workspace=${_ws_root} prefix='${BROADCAST_PREFIX}'"

if [ "${MODE}" = "off" ]; then
  _log "cold-boot network initialisation skipped by request (HAIER_NET_INIT=off)"
  exit 0
fi

if [ "${SETTLE}" -gt 0 ] 2>/dev/null; then
  _log "settle ${SETTLE}s (factory opens with sleep 15)"
  sleep "${SETTLE}"
else
  _log "settle skipped (report mode or HAIER_NET_SETTLE_SECONDS=0)"
fi

# 1. Model branch, verbatim from the factory script.
if detect_dvt2_hardware; then
  _log "Detected DVT2 hardware (usb eba4:1303)"
  remove_iface_via_raw_broadcast "eth0"
  remove_iface_via_raw_broadcast "eth1"
  ensure_iface_via_raw_broadcast "eth4" \
    "ia:s,ip:192.168.3.120,sm:24,gw:192.168.3.1,dns1:114.114.114.114,dns2:8.8.8.8" required
  ensure_iface_via_raw_broadcast "eth3" \
    "ia:s,ip:10.251.251.120,sm:24,gw:10.251.251.1,dns1:114.114.114.114,dns2:8.8.8.8" optional
else
  _log "Standard hardware (no usb eba4:1303)"
  remove_iface_via_raw_broadcast "eth3"
  remove_iface_via_raw_broadcast "eth4"
  ensure_iface_via_raw_broadcast "eth1" \
    "ia:s,ip:192.168.3.120,sm:24,gw:192.168.3.1,dns1:114.114.114.114,dns2:8.8.8.8" required
  ensure_iface_via_raw_broadcast "eth0" \
    "ia:s,ip:10.251.251.120,sm:24,gw:10.251.251.1,dns1:114.114.114.114,dns2:8.8.8.8" optional
fi

# 2. eth2 guard unit (the factory equivalent of `ifconfig eth2`).
ensure_guard_service

# 3. Stale shared-memory segments.
cleanup_shm

# 4. Operator unit, reported only, exactly as the original ignores it.
if systemd_ready; then
  _ei="$(systemctl is-enabled eth1-static-ip.service 2>/dev/null || echo absent)"
  _ai="$(systemctl is-active eth1-static-ip.service 2>/dev/null || echo absent)"
  _log "eth1-static-ip.service enabled=${_ei} active=${_ai} (operator unit, not managed here)"
fi

if [ "${_rc}" -ne 0 ]; then
  _log "result=${MODE} rc=${_rc} reasons=${#_reasons[@]}"
  for _r in "${_reasons[@]}"; do _log "  reason: ${_r}"; done
else
  _log "result=${MODE} rc=0"
fi
exit "${_rc}"
