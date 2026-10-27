#!/usr/bin/env bash
# Render and install the systemd units for the merged workspace.
#
# The factory units hard-code /home/aidlux/Haier_robot_ws/install/..., which stops
# existing once the legacy tree is isolated (G7). The merged release therefore ships
# templates containing @HAIER_WS@ and renders them against the workspace root here.
#
# This script is NOT run during G2/G3. It is the G6 maintenance-step tool.
#
# Usage
#   scripts/install_systemd_units.bash --render-only            # print rendered units
#   scripts/install_systemd_units.bash --render-only --out DIR  # write rendered units to DIR
#   sudo scripts/install_systemd_units.bash --install           # write to /etc/systemd/system
#
# Refuses to install a unit that still contains an unrendered placeholder.

set -o pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TPL_DIR="${WS}/scripts/systemd"
# The package copy is the source of truth for the bringup units; keep both in sync.
PKG_DIR="${WS}/src/robot_bringup/script"

MODE="render-only"
OUT_DIR=""
UNITS=("ros_launch.service" "eth2_ip_guard.service")

while [ $# -gt 0 ]; do
  case "$1" in
    --render-only) MODE="render-only" ;;
    --install)     MODE="install" ;;
    --out)         OUT_DIR="$2"; shift ;;
    -h|--help)     sed -n '2,18p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) printf 'unknown argument: %s\n' "$1" >&2; exit 2 ;;
  esac
  shift
done

printf '[systemd-units] mode=%s workspace=%s\n' "${MODE}" "${WS}"

_rc=0
_rendered=()

for unit in "${UNITS[@]}"; do
  tpl=""
  for cand in "${TPL_DIR}/${unit}.in" "${PKG_DIR}/${unit}"; do
    [ -r "${cand}" ] && { tpl="${cand}"; break; }
  done
  if [ -z "${tpl}" ]; then
    printf '[systemd-units] MISSING template for %s\n' "${unit}" >&2
    _rc=1; continue
  fi

  body="$(sed "s|@HAIER_WS@|${WS}|g" "${tpl}")"
  if printf '%s' "${body}" | grep -q '@HAIER_WS@'; then
    printf '[systemd-units] FAIL unrendered placeholder remains in %s\n' "${tpl}" >&2
    _rc=1; continue
  fi
  if printf '%s' "${body}" | grep -q '/home/aidlux/Haier_robot_ws/'; then
    printf '[systemd-units] WARN %s still mentions the legacy factory path (comment only?)\n' "${unit}" >&2
  fi

  printf '[systemd-units] rendered %s from %s\n' "${unit}" "${tpl}"
  _rendered+=("${unit}")

  if [ "${MODE}" = "render-only" ]; then
    if [ -n "${OUT_DIR}" ]; then
      mkdir -p "${OUT_DIR}" && printf '%s\n' "${body}" > "${OUT_DIR}/${unit}"
      printf '[systemd-units] wrote %s\n' "${OUT_DIR}/${unit}"
    else
      printf -- '--- %s ---\n%s\n' "${unit}" "${body}"
    fi
  else
    if [ "$(id -u)" -ne 0 ]; then
      printf '[systemd-units] FAIL --install requires root\n' >&2; _rc=1; continue
    fi
    printf '%s\n' "${body}" > "/etc/systemd/system/${unit}"
    printf '[systemd-units] installed /etc/systemd/system/%s\n' "${unit}"
  fi
done

if [ "${MODE}" = "install" ] && [ "${_rc}" -eq 0 ]; then
  systemctl daemon-reload && printf '[systemd-units] daemon-reload ok\n' || _rc=1
fi

printf '[systemd-units] rendered=%d rc=%d\n' "${#_rendered[@]}" "${_rc}"
exit "${_rc}"
