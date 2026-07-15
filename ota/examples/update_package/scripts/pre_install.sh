#!/bin/bash
set -e

echo "[OTA] pre_install start"

if [ -n "$OTA_SERVICE_NAME" ] && [ "$OTA_DRY_RUN" != "1" ]; then
    systemctl stop "$OTA_SERVICE_NAME"
fi

mkdir -p "$OTA_BACKUP_ROOT"

if [ -d "$OTA_ROS_INSTALL_DIR" ]; then
    backup_dir="$OTA_BACKUP_ROOT/install_$(date +%s)"
    cp -a "$OTA_ROS_INSTALL_DIR" "$backup_dir"
    echo "[OTA] backup created at $backup_dir"
fi

sudo apt update || true
sudo apt install -y --no-install-recommends ros-humble-libg2o || true

df -h "$OTA_WORKSPACE_ROOT" || true

echo "[OTA] pre_install done"