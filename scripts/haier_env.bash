#!/usr/bin/env bash
# Candidate-owned ROS 2 environment loader for the Haier S01 unified workspace.
#
# Contract
# --------
# This file must be *sourced*, not executed:
#
#     source scripts/haier_env.bash
#
# It resolves the runtime environment from THIS workspace only. It deliberately
# does NOT source any other robot workspace:
#
#   * no /home/aidlux/haier_rrt_env.bash  (that shared file chains the factory
#     workspace /home/aidlux/Haier_robot_ws and the legacy _codeup workspace)
#   * no hard-coded /home/aidlux/Haier_robot_ws sources
#
# External dependencies that genuinely live outside this workspace are treated as
# underlays and registered explicitly (see config/site_paths.yaml):
#
#   * /opt/ros/humble                     ROS 2 base distribution
#   * ${RRT_WS}/install/local_setup.bash  vision workspace (optional; the robot
#                                         keeps standard modes when absent)
#
# Resolution order (underlay -> overlay):
#   1. /opt/ros/${ROS_DISTRO}/setup.bash
#   2. ${HAIER_WS}/install/setup.bash          <- this workspace, explicit
#   3. ${RRT_WS}/install/local_setup.bash      <- optional external underlay
#   4. ${HAIER_WS}/vendor_1_0_52               <- fallback only, appended LAST so it
#                                                 can never outrank install/
#
# Environment variables produced:
#   HAIER_WS, HAIER_INSTALL, HAIER_SITE_CONFIG, ROS_DOMAIN_ID,
#   RMW_IMPLEMENTATION, CYCLONEDDS_URI, RRT_WS, PYTHONPATH, PATH
#
# Dry-run
# -------
#   HAIER_ENV_DRY_RUN=1 source scripts/haier_env.bash
# Prints the resolution plan and every action it would take, sources nothing,
# and sets HAIER_ENV_RC to 0 (plan is satisfiable) or 1 (a required path is
# missing). Used by the isolated shell tests so no ROS runtime is required.

# shellcheck shell=bash

_haier_env_log() { printf '[haier_env] %s\n' "$*" >&2; }

# ---------------------------------------------------------------- workspace root
_haier_env_self="${BASH_SOURCE[0]}"
_haier_env_dir="$(cd "$(dirname "${_haier_env_self}")" && pwd)"
HAIER_WS_DEFAULT="$(cd "${_haier_env_dir}/.." && pwd)"

HAIER_WS="${HAIER_WS:-${HAIER_WS_DEFAULT}}"
HAIER_INSTALL="${HAIER_INSTALL:-${HAIER_WS}/install}"
HAIER_SITE_CONFIG="${HAIER_SITE_CONFIG:-${HAIER_WS}/config/site_paths.yaml}"

ROS_DISTRO="${ROS_DISTRO:-humble}"
RRT_WS="${RRT_WS:-/home/aidlux/RRT_ws}"

# Optional overrides used by tests: point each underlay at a stub file.
_HAIER_ROS_SETUP="${HAIER_ROS_SETUP:-/opt/ros/${ROS_DISTRO}/setup.bash}"
_HAIER_WS_SETUP="${HAIER_WS_SETUP:-${HAIER_INSTALL}/setup.bash}"
_HAIER_RRT_SETUP="${HAIER_RRT_SETUP:-${RRT_WS}/install/local_setup.bash}"
_HAIER_RRT_REQUIRED="${HAIER_RRT_REQUIRED:-0}"

_haier_env_plan=()
_haier_env_missing=()

_haier_env_collect() { # <label> <path> <required:0|1>
  local label="$1" path="$2" required="$3"
  if [ -r "${path}" ]; then
    _haier_env_plan+=("${label}|${path}")
  elif [ "${required}" = "1" ]; then
    _haier_env_missing+=("${label}|${path}")
  else
    _haier_env_plan+=("${label}(absent,optional)|${path}")
  fi
}

_haier_env_collect "ros_base" "${_HAIER_ROS_SETUP}" 1
_haier_env_collect "workspace" "${_HAIER_WS_SETUP}" 1
_haier_env_collect "rrt_underlay" "${_HAIER_RRT_SETUP}" "${_HAIER_RRT_REQUIRED}"

if [ "${HAIER_ENV_DRY_RUN:-0}" = "1" ]; then
  echo "[haier_env] dry-run: HAIER_WS=${HAIER_WS}"
  echo "[haier_env] dry-run: HAIER_INSTALL=${HAIER_INSTALL}"
  echo "[haier_env] dry-run: site config=${HAIER_SITE_CONFIG}"
  local_i=0
  for entry in "${_haier_env_plan[@]}"; do
    local_i=$((local_i + 1))
    echo "[haier_env] dry-run: source#${local_i} ${entry}"
  done
  if [ "${#_haier_env_missing[@]}" -gt 0 ]; then
    for entry in "${_haier_env_missing[@]}"; do
      echo "[haier_env] dry-run: MISSING(required) ${entry}"
    done
    HAIER_ENV_RC=1
  else
    HAIER_ENV_RC=0
  fi
  echo "[haier_env] dry-run: would set ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-15} RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
  _vendor_probe="${HAIER_VENDOR:-${HAIER_WS}/vendor_1_0_52}"
  if [ -d "${_vendor_probe}" ]; then
    echo "[haier_env] dry-run: vendor overlay present ${_vendor_probe} (appended last, fallback only)"
  else
    echo "[haier_env] dry-run: vendor overlay absent ${_vendor_probe} (would continue on underlay)"
  fi
  echo "[haier_env] dry-run: planned AMENT order: ${HAIER_INSTALL} -> /opt/ros/${ROS_DISTRO} -> ${RRT_WS}/install -> ${_vendor_probe}"
  echo "[haier_env] dry-run: HAIER_ENV_RC=${HAIER_ENV_RC}"
  # Deliberately no sourcing, no exports, no side effects.
  unset _haier_env_self _haier_env_dir _haier_env_plan _haier_env_missing local_i _vendor_probe
  # Propagate the verdict so callers can refuse to launch on an unsatisfiable plan.
  return "${HAIER_ENV_RC}"
fi

if [ "${#_haier_env_missing[@]}" -gt 0 ]; then
  for entry in "${_haier_env_missing[@]}"; do
    _haier_env_log "missing required component: ${entry}"
  done
  HAIER_ENV_RC=1
  unset _haier_env_self _haier_env_dir _haier_env_plan _haier_env_missing
  return 1
fi

# ------------------------------------------------------------------- underlays
# 1. ROS 2 base
# shellcheck disable=SC1090
source "${_HAIER_ROS_SETUP}" || { _haier_env_log "failed: ${_HAIER_ROS_SETUP}"; return 1; }

# 2. This workspace - explicit, never the legacy shared env file.
# shellcheck disable=SC1090
source "${_HAIER_WS_SETUP}" || { _haier_env_log "failed: ${_HAIER_WS_SETUP}"; return 1; }

# 3. Optional external vision underlay
if [ -r "${_HAIER_RRT_SETUP}" ]; then
  # shellcheck disable=SC1090
  source "${_HAIER_RRT_SETUP}" || _haier_env_log "warning: ${_HAIER_RRT_SETUP} failed"
fi

# --------------------------------------------------------------- fixed runtime
export HAIER_WS
export HAIER_INSTALL
export HAIER_SITE_CONFIG

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-15}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

# Vendor v1.0.52 overlay, **last** on AMENT_PREFIX_PATH.
#
# Production (`start_codeup.bash`, untracked) puts vendor_1_0_52 FIRST. In the
# merged release that is a shadowing hazard: vendor_1_0_52 duplicates seven
# packages that this workspace builds from source
# (bluesea2, deptrum-ros-driver-aurora930, haier_opt_driver, hair_arm_control,
#  hipnuc_imu, rgbd_calibration, zlac8015d_ros2), and first position would let
# the v1.0.52 copies win over the merged build - including the chassis and
# sensor drivers a safety decision depends on.
#
# The merged release therefore appends vendor as a *fallback* underlay only, so
# it still satisfies packages this workspace does not build, and it can never
# outrank the candidate. scripts/haier_resolve_check.py turns that ordering into
# an executable check (see tests/shell/test_resolve_priority.sh), and
# start_unified.bash blocks when a safety package resolves outside install/.
HAIER_VENDOR="${HAIER_VENDOR:-${HAIER_WS}/vendor_1_0_52}"
if [ -d "${HAIER_VENDOR}" ]; then
  export HAIER_VENDOR
  case ":${AMENT_PREFIX_PATH:-}:" in
    *":${HAIER_VENDOR}:"*) : ;;
    *) export AMENT_PREFIX_PATH="${AMENT_PREFIX_PATH:+${AMENT_PREFIX_PATH}:}${HAIER_VENDOR}" ;;
  esac
  if [ -d "${HAIER_VENDOR}/lib/python3.10/site-packages" ]; then
    case ":${PYTHONPATH:-}:" in
      *":${HAIER_VENDOR}/lib/python3.10/site-packages:"*) : ;;
      *) export PYTHONPATH="${PYTHONPATH:+${PYTHONPATH}:}${HAIER_VENDOR}/lib/python3.10/site-packages" ;;
    esac
  fi
else
  _haier_env_log "vendor overlay absent at ${HAIER_VENDOR}; continuing with workspace underlay"
fi

# DDS profile: this workspace only. Prefer the installed copy; during a source
# checkout fall back to the source tree. Never reference another workspace.
_dds_mode="${HAIER_DDS_MODE:-${ROS_DDS_MODE:-}}"
if [ -z "${_dds_mode}" ] && { [ "${ROS_DDS_DEBUG:-0}" = "1" ] || [ "${ROS_DDS_DEBUG:-0}" = "true" ]; }; then
  _dds_mode="wlan0"
fi
_dds_profile="cyclonedds.xml"
case "${_dds_mode}" in
  wlan0|debug|remote|rviz) _dds_profile="cyclonedds_debug.xml" ;;
  ""|lo|local|default)     _dds_profile="cyclonedds.xml" ;;
  *)
    _haier_env_log "warning: unknown HAIER_DDS_MODE='${_dds_mode}', falling back to cyclonedds.xml"
    _dds_profile="cyclonedds.xml"
    ;;
esac

if [ -n "${_dds_mode}" ] || [ -z "${CYCLONEDDS_URI:-}" ]; then
  for _cand in \
    "${HAIER_INSTALL}/share/robot_bringup/param/${_dds_profile}" \
    "${HAIER_WS}/src/robot_bringup/param/${_dds_profile}"; do
    if [ -r "${_cand}" ]; then
      export CYCLONEDDS_URI="file://${_cand}"
      break
    fi
  done
fi
if [ -z "${CYCLONEDDS_URI:-}" ]; then
  _haier_env_log "warning: no ${_dds_profile} found in this workspace; DDS uses defaults"
else
  export CYCLONEDDS_URI
fi
unset _cand _dds_mode _dds_profile

# Python isolation, same intent as production: no user site, /usr/local/lib visible.
export PYTHONNOUSERSITE=1
case ":${PYTHONPATH:-}:" in
  *":/usr/local/lib:"*) : ;;
  *) export PYTHONPATH="/usr/local/lib${PYTHONPATH:+:${PYTHONPATH}}" ;;
esac

if [ -d "${RRT_WS}/.venv/bin" ]; then
  case ":${PATH}:" in
    *":${RRT_WS}/.venv/bin:"*) : ;;
    *) export PATH="${RRT_WS}/.venv/bin:${PATH}" ;;
  esac
fi

HAIER_ENV_RC=0
# Record the effective search order: the vendor-shadowing question is decided here,
# so the log has to show it.
_haier_env_log "AMENT_PREFIX_PATH=${AMENT_PREFIX_PATH:-}"
unset _haier_env_self _haier_env_dir _haier_env_plan _haier_env_missing \
      _HAIER_ROS_SETUP _HAIER_WS_SETUP _HAIER_RRT_SETUP _HAIER_RRT_REQUIRED
return 0
