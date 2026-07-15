#!/bin/bash
set -e

echo "[OTA] post_install start"

SERVICE_TEMPLATE="${OTA_EXTRACT_DIR}/app/scripts/${OTA_SERVICE_NAME}"
SERVICE_FALLBACK_TEMPLATE="${OTA_ROS_INSTALL_DIR}/share/robot_bringup/script/${OTA_SERVICE_NAME}"
SERVICE_INSTALL_PATH="/etc/systemd/system/${OTA_SERVICE_NAME}"
SERVICE_EXEC_START="${OTA_ROS_INSTALL_DIR}/share/robot_bringup/script/ros2_robot_start.bash"

if [ -d "$OTA_ROS_INSTALL_DIR/bin" ]; then
    chmod +x "$OTA_ROS_INSTALL_DIR"/bin/* || true
fi

if [ -f "$SERVICE_EXEC_START" ]; then
    chmod +x "$SERVICE_EXEC_START" || true
fi

service_source=""
if [ -f "$SERVICE_TEMPLATE" ]; then
    service_source="$SERVICE_TEMPLATE"
elif [ -f "$SERVICE_FALLBACK_TEMPLATE" ]; then
    service_source="$SERVICE_FALLBACK_TEMPLATE"
fi

if [ -n "$OTA_SERVICE_NAME" ] && [ "$OTA_DRY_RUN" != "1" ] && [ -z "$service_source" ]; then
    echo "[OTA] service template not found: $SERVICE_TEMPLATE"
    exit 1
fi

if [ -n "$OTA_SERVICE_NAME" ] && [ "$OTA_DRY_RUN" != "1" ] && [ -n "$service_source" ]; then
    mkdir -p /etc/systemd/system
    sed \
        -e "s|__OTA_ROS_INSTALL_DIR__|$OTA_ROS_INSTALL_DIR|g" \
        -e "s|__OTA_SERVICE_NAME__|$OTA_SERVICE_NAME|g" \
        "$service_source" > "$SERVICE_INSTALL_PATH"
    chmod 644 "$SERVICE_INSTALL_PATH"
    systemctl daemon-reload
    systemctl enable "$OTA_SERVICE_NAME"
fi

if [ -n "$OTA_SERVICE_NAME" ] && [ "$OTA_DRY_RUN" != "1" ]; then
    systemctl start "$OTA_SERVICE_NAME"
fi

echo "[OTA] post_install done"