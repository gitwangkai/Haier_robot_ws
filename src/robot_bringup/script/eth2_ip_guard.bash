#!/bin/bash

ensure_iface_ip() {
  local iface="$1"
  local ip_cidr="$2"
  local ip_plain="${ip_cidr%/*}"
  local timeout_s="${3:-15}"

  for _ in $(seq 1 "${timeout_s}"); do
    if ip link show dev "${iface}" >/dev/null 2>&1; then
      break
    fi
    log_msg "Waiting for ${iface} to appear..."
    sleep 1
  done

  if ! ip link show dev "${iface}" >/dev/null 2>&1; then
    log_msg "WARN: ${iface} not found, skip IP config"
    return 0
  fi

  ip link set dev "${iface}" up >/dev/null 2>&1 || true

  if ip -4 addr show dev "${iface}" | grep -qw "${ip_plain}"; then
    log_msg "${iface} already has IP ${ip_plain}"
    return 0
  fi

  if ip -4 addr show dev "${iface}" | grep -q "inet "; then
    log_msg "${iface} has IPv4 but not ${ip_plain}; adding ${ip_cidr}"
  else
    log_msg "${iface} has no IPv4; setting ${ip_cidr}"
  fi

  ip addr add "${ip_cidr}" dev "${iface}" >/dev/null 2>&1 || true
}

log_msg() {
  local message="$1"
  printf '[%s] %s\n' "$(date '+%F %T')" "${message}" | tee -a "${LOGFILE}"
}

main() {
  local iface="${1:-eth2}"
  local ip_cidr="${2:-192.168.158.15/24}"
  local interval_s="${3:-2}"
  local last_carrier=""

  LOGFILE="/tmp/${iface}_ip_guard.log"
  log_msg "${iface} IP guard started (target=${ip_cidr}, interval=${interval_s}s)"

  while true; do
    if ip link show dev "${iface}" >/dev/null 2>&1; then
      ip link set dev "${iface}" up >/dev/null 2>&1 || true

      local carrier=""
      if [ -r "/sys/class/net/${iface}/carrier" ]; then
        carrier="$(cat "/sys/class/net/${iface}/carrier" 2>/dev/null)"
      fi

      if [ "${carrier}" != "${last_carrier}" ] && [ -n "${carrier}" ]; then
        log_msg "${iface} carrier ${last_carrier:-?} -> ${carrier}"
        last_carrier="${carrier}"
      fi

      if ! ip -4 addr show dev "${iface}" | grep -qw "${ip_cidr%/*}"; then
        log_msg "${iface} missing target IP, re-applying ${ip_cidr}"
        ensure_iface_ip "${iface}" "${ip_cidr}" 1
      fi
    else
      if [ "${last_carrier}" != "absent" ]; then
        log_msg "${iface} not found, waiting for device"
        last_carrier="absent"
      fi
    fi

    sleep "${interval_s}"
  done
}

main "$@"
