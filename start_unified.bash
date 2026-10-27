#!/usr/bin/env bash
# Unified startup entry for the Haier S01 robot workspace (integration candidate).
#
# Purpose: replace the untracked production /home/aidlux/Haier_robot_ws_codeup/start_codeup.bash
# with a tracked, reviewable entry that preserves the *complete* hardware initialisation
# chain (robot_timer.launch.py -> sensor drivers -> CAN bridge -> chassis -> navigation).
#
# Order matters and is identical to production:
#   1. ROS base environment (humble + factory underlay + this workspace + RRT vision ws)
#   2. vendor overlay first on AMENT_PREFIX_PATH (vendor v1.0.52 binaries)
#   3. PYTHONPATH: vendor site-packages, then /usr/local/lib
#   4. COLCON_PREFIX_PATH: this workspace install
#   5. exec ros2 launch robot_bringup robot_timer.launch.py  (full hardware init, unchanged)
#
# This script starts production services. It is NOT executed during G2/G3; it is only
# committed for review and for the eventual G6 maintenance switch.
set -euo pipefail

WS="${HAIER_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)}"
ROS_ENV="${HAIER_ROS_ENV:-/home/aidlux/haier_rrt_env.bash}"
LAUNCH_PKG="${HAIER_LAUNCH_PKG:-robot_bringup}"
LAUNCH_FILE="${HAIER_LAUNCH_FILE:-robot_timer.launch.py}"

fail() { printf 'start_unified: %s\n' "$*" >&2; exit 1; }

# 1. Base ROS environment. haier_rrt_env.bash sets ROS_DOMAIN_ID=15,
#    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp, CYCLONEDDS_URI, HAIER_WS, RRT_WS.
[ -r "$ROS_ENV" ] || fail "missing ROS environment file: $ROS_ENV"
# shellcheck disable=SC1090
source "$ROS_ENV"

# Workspace must be the one this script lives in, not a hard-coded path.
export HAIER_WS="$WS"
export COLCON_PREFIX_PATH="${WS}/install${COLCON_PREFIX_PATH:+:${COLCON_PREFIX_PATH}}"

# 2. Vendor v1.0.52 overlay first. In the merged release layout this is a real
#    directory tree (non-symlink), never a link back into another workspace.
if [ -d "${WS}/vendor_1_0_52" ]; then
  export AMENT_PREFIX_PATH="${WS}/vendor_1_0_52:${AMENT_PREFIX_PATH}"
  if [ -d "${WS}/vendor_1_0_52/lib/python3.10/site-packages" ]; then
    export PYTHONPATH="${WS}/vendor_1_0_52/lib/python3.10/site-packages${PYTHONPATH:+:${PYTHONPATH}}"
  fi
else
  printf 'start_unified: vendor_1_0_52 absent, continuing with workspace underlay only\n' >&2
fi

# 3./4. Python isolation and site path, same as production.
export PYTHONNOUSERSITE=1
export PYTHONPATH="/usr/local/lib${PYTHONPATH:+:${PYTHONPATH}}"

# 5. Full hardware initialisation chain, unchanged.
[ -r "${WS}/install/setup.bash" ] || fail "workspace not built: ${WS}/install/setup.bash missing"
exec /usr/bin/python3 /opt/ros/humble/bin/ros2 launch "$LAUNCH_PKG" "$LAUNCH_FILE"
