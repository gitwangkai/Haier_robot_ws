#!/usr/bin/env bash
# Run inside the simulation container attached to the server's authorized X11 session.
set -e
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
: "${DISPLAY:?A desktop DISPLAY and X11 socket mount are required}"
export IGN_GAZEBO_RESOURCE_PATH="/ws/install/s01_sim/share:/ws/install/haier_robot_urdf/share:/ws/install/rohand_lites_urdf_ros2/share:${IGN_GAZEBO_RESOURCE_PATH:-}"
case "${1:-}" in
  gazebo) exec ign gazebo -g ;;
  rviz) exec rviz2 -d /ws/install/s01_sim/share/s01_sim/config/s01.rviz --ros-args -p use_sim_time:=true ;;
  *) echo 'Usage: bash open_gui.sh gazebo|rviz' >&2; exit 2 ;;
esac
