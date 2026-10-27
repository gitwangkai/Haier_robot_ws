#!/bin/bash
# 重启 TF 加载 (robot_state_publisher)
# 标定程序写入外参 yaml 后自动调用, 使新标定结果立即生效; 也可手动执行
# 流程: 终止现有 robot_state_publisher -> 重新 launch (启动时重新读取标定 yaml 并生成 URDF/TF)

# Resolve this workspace from the script location instead of a hard-coded site path.
# Installed location is <ws>/install/lib/rgbd_calibration/restart_tf_loader.sh, so the
# workspace root is three levels up; the source copy is <ws>/src/rgbd_calibration/.
_self_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_ws="${HAIER_WS:-}"
if [ -z "${_ws}" ]; then
    _ws="${_self_dir}"
    while [ "${_ws}" != "/" ] && [ ! -d "${_ws}/install" ]; do
        _ws="$(dirname "${_ws}")"
    done
    [ -d "${_ws}/install" ] || _ws="${_self_dir%/install/lib/rgbd_calibration}"
fi

LOG_FILE="${TF_LOADER_LOG:-${_ws}/log/tf_loader.log}"
mkdir -p "$(dirname "$LOG_FILE")"

# 手动执行且未 source 环境时兜底
if ! command -v ros2 >/dev/null 2>&1; then
    source /opt/ros/humble/setup.bash
    [ -f "${_ws}/install/setup.bash" ] && source "${_ws}/install/setup.bash"
fi

echo "$(date '+%F %T') restarting TF loader (robot_state_publisher)" >> "$LOG_FILE"

# 终止现有 robot_state_publisher (含此前独立拉起的 launch 进程)
pkill -f robot_state_publisher
sleep 2

echo "$(date '+%F %T') relaunching robot_state_publisher.launch.py" >> "$LOG_FILE"
setsid ros2 launch robot_bringup robot_state_publisher.launch.py </dev/null >> "$LOG_FILE" 2>&1 &
