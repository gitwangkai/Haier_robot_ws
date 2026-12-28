#!/bin/bash
set -e

sleep 25

export PALLAS_ARM_MODE=single
export ROS_DOMAIN_ID=15
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/aidlux/Haier_robot_ws/install/share/robot_bringup/param/cyclonedds.xml

source /opt/ros/humble/setup.bash
source /home/aidlux/Haier_robot_ws/install/setup.bash
PYTHON_SITE_PACKAGES=$(python3 -c 'import site; print(site.getsitepackages()[0])')
export PYTHONPATH=/usr/local/lib:${PYTHON_SITE_PACKAGES}:${PYTHONPATH:-}

PROJECT_DIR=/home/aidlux/Haier_robot_ws/emi_action_service
export ROS_LOG_DIR="$PROJECT_DIR/ros_logs"
mkdir -p "$ROS_LOG_DIR"
cd "$PROJECT_DIR"

# Keep the same SDK lock as the old deployment; do not start both versions.
exec /usr/bin/flock -n --no-fork /home/aidlux/.pallas_arm_sdk.lock \
  python3 "$PROJECT_DIR/dual_arm_fist_stretch.py"
