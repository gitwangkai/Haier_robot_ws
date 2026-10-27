#!/usr/bin/env bash
# Cold-boot network initialisation for the Haier S01 unified workspace.
#
# This script preserves the network bring-up that the factory entry
# (src/robot_bringup/script/ros2_robot_start.bash + device_init.sh) performs on a
# cold start. It is the *only* part of the merged release that touches host
# networking, so it is separated from the launch entry and is never implicit.
#
# Modes (HAIER_NET_INIT)
#   report  (default) verify and print required state; never writes anything.
#   apply             perform the writes. Requires root. Used on cold boot.
#   off               skip entirely (report that it was skipped).
#
# What it reproduces, verbatim from the factory scripts:
#   eth2   192.168.158.15/24   via eth2_ip_guard.service (lidar + vision subnet)
#   eth1   192.168.3.120/24    static, gateway 192.168.3.1
#   eth0   10.251.251.120/24   static, gateway 10.251.251.1
#   DVT2 variant (usb id eba4:1303): eth4 192.168.3.120/24, eth3 10.251.251.120/24
#   /dev/shm cleanup: arm_joint_target_{left,right}, fisheye_pose_shm
#
# eth1-static-ip.service (192.168.110.55/19) is a separate operator unit that
# already exists on the robot; this script reports it but does not manage it.
#
# Nothing here launches ROS, starts drivers or moves the robot.

set -o pipefail

MODE="${HAIER_NET_INIT:-report}"
GUARD_SERVICE="${HAIER_GUARD_SERVICE:-eth2_ip_guard.service}"

_log() { printf '[haier_net] %s\n' "$*"; }
_rc=0

# ---------------------------------------------------------------- guard script
# Resolve the IP-guard implementation from *this* workspace. The factory unit
# points at /home/aidlux/Haier_robot_ws/install/..., which stops existing once the
# legacy tree is isolated (G7), so the merged layout must carry its own copy.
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

# ------------------------------------------------------------------- interfaces
iface_has_ipv4() { # <iface>
  ip -4 addr show dev "$1" 2>/dev/null | grep -q 'inet '
}
iface_has_cidr() { # <iface> <cidr>
  ip -4 addr show dev "$1" 2>/dev/null | grep -qw "${2%/*}"
}
iface_exists() { ip link show dev "$1" >/dev/null 2>&1; }

_detect_dvt2() { lsusb 2>/dev/null | grep -q 'eba4:1303'; }

# ----------------------------------------------------------------- report/apply
_ensure_ip() { # <iface> <cidr> <required:0|1>
  local iface="$1" cidr="$2" required="$3"
  if ! iface_exists "${iface}"; then
    if [ "${required}" = "1" ]; then
      _log "MISSING iface ${iface} (required)"; _rc=1
    else
      _log "iface ${iface} absent (optional)"
    fi
    return 0
  fi
  if iface_has_cidr "${iface}" "${cidr}"; then
    _log "OK ${iface} has ${cidr}"
    return 0
  fi
  if [ "${MODE}" = "report" ]; then
    _log "DRIFT ${iface} lacks ${cidr} (current: $(ip -4 -brief addr show dev "${iface}" 2>/dev/null | awk '{print $3}'))"
    [ "${required}" = "1" ] && _rc=1
    return 0
  fi
  _log "APPLY ${iface} += ${cidr}"
  ip addr add "${cidr}" dev "${iface}" 2>/dev/null || true
  if iface_has_cidr "${iface}" "${cidr}"; then
    _log "OK ${iface} now has ${cidr}"
  else
    _log "FAIL ${iface} did not take ${cidr}"; _rc=1
  fi
}

_log "mode=${MODE} workspace=${_ws_root}"

if [ "${MODE}" = "off" ]; then
  _log "cold-boot network initialisation skipped by request (HAIER_NET_INIT=off)"
  exit 0
fi

if [ -z "${_guard_script}" ]; then
  _log "MISSING eth2_ip_guard.bash not found in this workspace"; _rc=1
else
  _log "guard script=${_guard_script}"
  # The unit must reference this workspace, not the legacy factory tree. Comments
  # that merely *mention* the old path are fine; only an active directive matters.
  _unit_src="${_guard_script%/*}/${GUARD_SERVICE}"
  if [ -r "${_unit_src}" ] && grep -v '^[[:space:]]*#' "${_unit_src}" 2>/dev/null |
       grep -q '/home/aidlux/Haier_robot_ws/'; then
    _log "WARN ${GUARD_SERVICE} still references the legacy factory workspace in an active directive"
  fi
  if command -v systemctl >/dev/null 2>&1 && [ -d /run/systemd/system ]; then
    _enabled="$(systemctl is-enabled "${GUARD_SERVICE}" 2>/dev/null || true)"
    _active="$(systemctl is-active "${GUARD_SERVICE}" 2>/dev/null || true)"
    _log "${GUARD_SERVICE} enabled=${_enabled:-unknown} active=${_active:-unknown}"
    if [ "${MODE}" = "apply" ]; then
      if [ "${_enabled}" != "enabled" ]; then
        _log "APPLY enable ${GUARD_SERVICE}"; systemctl enable "${GUARD_SERVICE}" >/dev/null 2>&1 || _rc=1
      fi
      if [ "${_active}" != "active" ]; then
        _log "APPLY start ${GUARD_SERVICE}"; systemctl restart "${GUARD_SERVICE}" >/dev/null 2>&1 || _rc=1
      fi
    elif [ "${_active}" != "active" ]; then
      _log "DRIFT ${GUARD_SERVICE} not active"; _rc=1
    fi
  else
    _log "systemd unavailable; guard service cannot be verified (report only)"
    [ "${MODE}" = "apply" ] && _log "APPLY skipped: no systemd"
  fi
fi

# Lidar / vision subnet - required.
_ensure_ip eth2 "${HAIER_ETH2_CIDR:-192.168.158.15/24}" 1

# Operator / service subnets - required on this hardware.
if _detect_dvt2; then
  _log "DVT2 hardware detected (usb eba4:1303)"
  _ensure_ip eth4 "${HAIER_ETH_SERVICE_CIDR:-192.168.3.120/24}" 1
  _ensure_ip eth3 "${HAIER_ETH_FIELD_CIDR:-10.251.251.120/24}" 1
else
  _ensure_ip eth1 "${HAIER_ETH_SERVICE_CIDR:-192.168.3.120/24}" 1
  _ensure_ip eth0 "${HAIER_ETH_FIELD_CIDR:-10.251.251.120/24}" 0
fi

# Separate operator unit, reported but not managed here.
if command -v systemctl >/dev/null 2>&1 && [ -d /run/systemd/system ]; then
  _ei="$(systemctl is-enabled eth1-static-ip.service 2>/dev/null || echo absent)"
  _ai="$(systemctl is-active eth1-static-ip.service 2>/dev/null || echo absent)"
  _log "eth1-static-ip.service enabled=${_ei} active=${_ai} (operator unit, not managed here)"
fi

# Shared-memory stale segment cleanup, identical to the factory entry.
for _shm in /dev/shm/arm_joint_target_left /dev/shm/arm_joint_target_right /dev/shm/fisheye_pose_shm; do
  if [ -e "${_shm}" ]; then
    if [ "${MODE}" = "apply" ]; then
      rm -f "${_shm}" && _log "APPLY removed ${_shm}" || { _log "FAIL remove ${_shm}"; _rc=1; }
    else
      _log "PRESENT ${_shm} (would be removed on apply)"
    fi
  else
    _log "OK ${_shm} absent"
  fi
done

_log "result=${MODE} rc=${_rc}"
exit "${_rc}"
