#!/usr/bin/env bash
set -e

# Disable nounset while sourcing ROS 2 setup scripts (they are not nounset-safe)
set +u
if [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
fi
if [ -f /ws/install/setup.bash ]; then
  source /ws/install/setup.bash
fi

# Ensure CycloneDDS configuration and Fortress plugin paths are set
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-15}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

if [ -z "${CYCLONEDDS_URI:-}" ]; then
  if [ -f /ws/src/s01_sim/config/cyclonedds.xml ]; then
    export CYCLONEDDS_URI="file:///ws/src/s01_sim/config/cyclonedds.xml"
  elif [ -f /ws/install/s01_sim/share/s01_sim/config/cyclonedds.xml ]; then
    export CYCLONEDDS_URI="file:///ws/install/s01_sim/share/s01_sim/config/cyclonedds.xml"
  fi
fi

if [ -z "${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}" ]; then
  export IGN_GAZEBO_SYSTEM_PLUGIN_PATH="/opt/ros/humble/lib"
elif [[ ":${IGN_GAZEBO_SYSTEM_PLUGIN_PATH}:" != *":/opt/ros/humble/lib:"* ]]; then
  export IGN_GAZEBO_SYSTEM_PLUGIN_PATH="/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH}"
fi

exec "$@"


