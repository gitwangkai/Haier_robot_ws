ROS_DISTRO=humble
export ROS_DOMAIN_ID=15
sleep 45

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ETH2_GUARD_SERVICE_NAME="eth2_ip_guard.service"
ETH2_GUARD_SERVICE_SRC="${SCRIPT_DIR}/${ETH2_GUARD_SERVICE_NAME}"

run_as_root() {
  if [ "$(id -u)" -eq 0 ]; then
    "$@"
    return $?
  fi

  if command -v sudo >/dev/null 2>&1; then
    sudo "$@"
    return $?
  fi

  echo "WARN: root privileges required to run: $*"
  return 1
}

systemd_ready() {
  command -v systemctl >/dev/null 2>&1 && [ -d /run/systemd/system ]
}

ensure_systemd_service_running() {
  local service_name="$1"
  local service_src="$2"
  local service_dst="/etc/systemd/system/${service_name}"
  local needs_reload=0

  if ! systemd_ready; then
    echo "WARN: systemd not available, skip ${service_name}"
    return 0
  fi

  if [ ! -f "${service_src}" ]; then
    echo "WARN: ${service_src} not found, skip ${service_name}"
    return 0
  fi

  # The merged release ships this unit as a template; installing it unrendered would
  # produce an ExecStart containing a literal @HAIER_WS@. Render it first with
  # scripts/install_systemd_units.bash.
  if grep -q '@HAIER_WS@' "${service_src}" 2>/dev/null; then
    echo "WARN: ${service_src} is an unrendered template; run scripts/install_systemd_units.bash"
    return 0
  fi

  if [ ! -f "${service_dst}" ]; then
    echo "Installing ${service_name}"
    run_as_root cp "${service_src}" "${service_dst}" || return 1
    needs_reload=1
  elif ! cmp -s "${service_src}" "${service_dst}"; then
    echo "Updating ${service_name}"
    run_as_root cp "${service_src}" "${service_dst}" || return 1
    needs_reload=1
  fi

  if [ "${needs_reload}" -eq 1 ]; then
    run_as_root systemctl daemon-reload || return 1
  fi

  if ! systemctl is-enabled --quiet "${service_name}" >/dev/null 2>&1; then
    echo "Enabling ${service_name}"
    run_as_root systemctl enable "${service_name}" >/dev/null 2>&1 || return 1
  fi

  if [ "${needs_reload}" -eq 1 ]; then
    echo "Restarting ${service_name}"
    run_as_root systemctl restart "${service_name}" || return 1
  elif ! systemctl is-active --quiet "${service_name}"; then
    echo "Starting ${service_name}"
    run_as_root systemctl restart "${service_name}" || return 1
  else
    echo "${service_name} already running"
  fi
}

ensure_iface_ip() {
  local iface="$1"
  local ip_cidr="$2"
  local ip_plain="${ip_cidr%/*}"
  local timeout_s="${3:-15}"

  for _ in $(seq 1 "${timeout_s}"); do
    if ip link show dev "${iface}" >/dev/null 2>&1; then
      break
    fi
    echo "Waiting for ${iface} to appear..."
    sleep 1
  done

  if ! ip link show dev "${iface}" >/dev/null 2>&1; then
    echo "WARN: ${iface} not found, skip IP config"
    return 0
  fi

  ip link set dev "${iface}" up >/dev/null 2>&1 || true

  if ip -4 addr show dev "${iface}" | grep -qw "${ip_plain}"; then
    echo "${iface} already has IP ${ip_plain}"
    return 0
  fi

  if ip -4 addr show dev "${iface}" | grep -q "inet "; then
    echo "${iface} has IPv4 but not ${ip_plain}; adding ${ip_cidr}"
  else
    echo "${iface} has no IPv4; setting ${ip_cidr}"
  fi

  ip addr add "${ip_cidr}" dev "${iface}" >/dev/null 2>&1 || true
}

ensure_iface_via_raw_broadcast() {
  local iface="$1"       # 传入 eth0 或 eth1
  local raw_string="$2"  # 传入完整的 ia:s,ip:... 字符串
  local timeout_s="${3:-15}"

  echo "开始配置 ${iface}..."

  for i in $(seq 1 "${timeout_s}"); do
    # 优化检查 1：仅检查是否已经成功分配了任意 IPv4 地址 (inet)，无视网线是否插好
    if ip -4 addr show dev "${iface}" 2>&1 | grep -q "inet "; then
      echo "SUCCESS: ${iface} 检测到 IP 已生效 (第 ${i} 次尝试成功)"
      ip -4 addr show dev "${iface}" | grep "inet "
      return 0
    fi

    echo "[$i/${timeout_s}] 正在发送原始广播设置 ${iface}..."
    
    # 严格按照你要求的格式执行，保留 and
    # 移除 >/dev/null 2>&1 以便万一有报错能直接看到
    and am broadcast -a a.e.c --es "${iface}" "${raw_string}"

    # 关键改动：延长等待时间。Android 处理广播并应用到内核需要时间，
    # 如果 sleep 太短（如 1 秒），在 IP 还没生效时连续轰炸广播，会导致网络服务卡死。
    sleep 3
  done

  echo "ERROR: ${iface} 设置超时，未检测到 IP 生效"
  return 1
}

remove_iface_via_raw_broadcast() {
  local iface="$1"
  local timeout_s="${2:-10}"

  echo "开始移除 ${iface} 配置..."

  for i in $(seq 1 "${timeout_s}"); do
    # 网卡不存在则直接视为成功
    if ! ip link show dev "${iface}" >/dev/null 2>&1; then
      echo "SUCCESS: ${iface} 不存在，跳过移除"
      return 0
    fi

    # 已经没有 IPv4 地址则视为已移除
    if ! ip -4 addr show dev "${iface}" 2>&1 | grep -q "inet "; then
      echo "SUCCESS: ${iface} 已无 IPv4 配置 (第 ${i} 次检查)"
      return 0
    fi

    echo "[$i/${timeout_s}] 正在发送广播移除 ${iface}..."
    and am broadcast -a a.e.c --es "${iface}" ia:d
    sleep 3
  done

  echo "WARN: ${iface} 移除超时，可能仍有 IP 配置"
  return 1
}

# DVT2 hardware detection (Image+ Fic760xUsbCamera eba4:1303)
detect_dvt2_hardware() {
    lsusb 2>/dev/null | grep -q 'eba4:1303'
}

if detect_dvt2_hardware; then
    echo "Detected DVT2 hardware"
    # Remove non-DVT2 interface configs first
    remove_iface_via_raw_broadcast "eth0"
    remove_iface_via_raw_broadcast "eth1"
    # 设置 eth4
    ensure_iface_via_raw_broadcast "eth4" "ia:s,ip:192.168.3.120,sm:24,gw:192.168.3.1,dns1:114.114.114.114,dns2:8.8.8.8"
    ip route del 192.168.3.0/24 dev eth4 2>/dev/null || true
    ip route add 192.168.3.100/32 dev eth4 src 192.168.3.120 2>/dev/null || true
    # 设置 eth3
    ensure_iface_via_raw_broadcast "eth3" "ia:s,ip:10.251.251.120,sm:24,gw:10.251.251.1,dns1:114.114.114.114,dns2:8.8.8.8"
    ip route del 10.251.251.0/24 dev eth3 2>/dev/null || true
    ip route add 10.251.251.100/32 dev eth3 src 10.251.251.120 2>/dev/null || true
else
    # Remove DVT2 interface configs first
    remove_iface_via_raw_broadcast "eth3"
    remove_iface_via_raw_broadcast "eth4"
    # 设置 eth1
    ensure_iface_via_raw_broadcast "eth1" "ia:s,ip:192.168.3.120,sm:24,gw:192.168.3.1,dns1:114.114.114.114,dns2:8.8.8.8"
    ip route del 192.168.3.0/24 dev eth1 2>/dev/null || true
    ip route add 192.168.3.100/32 dev eth1 src 192.168.3.120 2>/dev/null || true
    # 设置 eth0
    ensure_iface_via_raw_broadcast "eth0" "ia:s,ip:10.251.251.120,sm:24,gw:10.251.251.1,dns1:114.114.114.114,dns2:8.8.8.8"
    ip route del 10.251.251.0/24 dev eth0 2>/dev/null || true
    ip route add 10.251.251.100/32 dev eth0 src 10.251.251.120 2>/dev/null || true
fi


ensure_systemd_service_running "${ETH2_GUARD_SERVICE_NAME}" "${ETH2_GUARD_SERVICE_SRC}"
# 删除共享内存（-f 表示不存在时静默跳过）
rm -f /dev/shm/arm_joint_target_left /dev/shm/arm_joint_target_right \
      /dev/shm/fisheye_pose_shm
# # 等待eth2网卡启动成功
# while ip addr show eth2 | grep "does not exist" > /dev/null; do
#   echo "Waiting for eth2 to be up..."
#   sleep 1
# done

# ifconfig eth2 192.168.158.15/24


#export ROS_LOCALHOST_ONLY=1

# Resolve this workspace from the script location. The factory version hard-coded
# /home/aidlux/Haier_robot_ws in three places (CYCLONEDDS_URI, ENVFILE, and the unit
# ExecStart), which breaks as soon as the legacy tree is isolated. Site values that
# were in force before the merge are recorded in config/site_paths.yaml.
SCRIPT_DIR_WS="${SCRIPT_DIR}"
WS_ROOT="${HAIER_WS:-}"
if [ -z "${WS_ROOT}" ]; then
  WS_ROOT="${SCRIPT_DIR_WS}"
  while [ "${WS_ROOT}" != "/" ] && [ ! -d "${WS_ROOT}/install" ]; do
    WS_ROOT="$(dirname "${WS_ROOT}")"
  done
  [ -d "${WS_ROOT}/install" ] || WS_ROOT="${SCRIPT_DIR_WS%/install/share/robot_bringup/script}"
fi

# Optional drop-in override (e.g. HAIER_DDS_MODE=wlan0 or CYCLONEDDS_URI=...)
if [ -r /etc/default/ros_launch_dds ]; then
  # shellcheck disable=SC1091
  source /etc/default/ros_launch_dds
fi

_DDS_MODE="${HAIER_DDS_MODE:-${ROS_DDS_MODE:-}}"
if [ -z "${_DDS_MODE}" ] && { [ "${ROS_DDS_DEBUG:-0}" = "1" ] || [ "${ROS_DDS_DEBUG:-0}" = "true" ]; }; then
  _DDS_MODE="wlan0"
fi

if [ -n "${_DDS_MODE}" ]; then
  case "${_DDS_MODE}" in
    wlan0|debug|remote|rviz) _DDS_PROFILE="cyclonedds_debug.xml" ;;
    lo|local|default)        _DDS_PROFILE="cyclonedds.xml" ;;
    *)
      echo "WARN: unknown HAIER_DDS_MODE='${_DDS_MODE}', falling back to cyclonedds.xml (lo)"
      _DDS_PROFILE="cyclonedds.xml"
      ;;
  esac
  DDS_XML="${WS_ROOT}/install/share/robot_bringup/param/${_DDS_PROFILE}"
  [ -r "${DDS_XML}" ] || DDS_XML="${WS_ROOT}/src/robot_bringup/param/${_DDS_PROFILE}"
  if [ -r "${DDS_XML}" ]; then
    export CYCLONEDDS_URI="file://${DDS_XML}"
    echo "[DDS] mode=${_DDS_MODE} -> CYCLONEDDS_URI=${CYCLONEDDS_URI}"
  else
    echo "WARN: ${_DDS_PROFILE} not found in ${WS_ROOT}; DDS uses defaults"
  fi
elif [ -n "${CYCLONEDDS_URI:-}" ]; then
  echo "[DDS] Using preset CYCLONEDDS_URI=${CYCLONEDDS_URI}"
else
  DDS_XML="${WS_ROOT}/install/share/robot_bringup/param/cyclonedds.xml"
  [ -r "${DDS_XML}" ] || DDS_XML="${WS_ROOT}/src/robot_bringup/param/cyclonedds.xml"
  if [ -r "${DDS_XML}" ]; then
    export CYCLONEDDS_URI="file://${DDS_XML}" # 默认回归出厂纯 lo 单机模式
    echo "[DDS] default(lo) -> CYCLONEDDS_URI=${CYCLONEDDS_URI}"
  else
    echo "WARN: cyclonedds.xml not found in ${WS_ROOT}; DDS uses defaults"
  fi
fi
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp # 可选rmw_cyclonedds_cpp / rmw_fastrtps_cpp

ENVFILE="${WS_ROOT}/install/setup.bash" # ros2的环境

if [ -f ${ENVFILE} ] ; then
  echo "Loading robot env..."
  source /opt/ros/${ROS_DISTRO}/setup.bash
  source ${ENVFILE}
  RRT_ENVFILE="${RRT_WS:-/home/aidlux/RRT_ws}/install/setup.bash"
  if [ -f "${RRT_ENVFILE}" ]; then
    echo "Loading independent RRT workspace..."
    source "${RRT_ENVFILE}"
  else
    echo "RRT workspace not installed; standard robot modes remain available"
  fi
  export PYTHONPATH=/usr/local/lib:$PYTHONPATH
 PYTHON_SITE_PACKAGES=$(python3 -c "import site; print(site.getsitepackages()[0])")
# 合并自定义路径 + 系统路径（确保root能识别）
export PYTHONPATH=/usr/local/lib:$PYTHON_SITE_PACKAGES:$PYTHONPATH
echo "PYTHONPATH: $PYTHONPATH"
  # ---------------------------------------------------------------------------
  # 臂型探测：新机型(3指)=差速+电缸 → differential；旧机型(5指)=解耦+灵巧手 → decoupled
  #   探测脚本内部：ping 不通 → 立即返回；connect → get_product_identity → disconnect
  #   任何失败一律回退 differential，不阻塞开机
  # ---------------------------------------------------------------------------
  ARM_TYPE="differential"
  ARM_DETECT_TIMEOUT=15
  ARM_DETECT_SCRIPT=""
  ROBOT_BRINGUP_PREFIX="$(ros2 pkg prefix robot_bringup 2>/dev/null)"
  if [ -n "${ROBOT_BRINGUP_PREFIX}" ]; then
    ARM_DETECT_SCRIPT="${ROBOT_BRINGUP_PREFIX}/share/robot_bringup/script/detect_arm_type.py"
  fi

  if [ -f "${ARM_DETECT_SCRIPT}" ]; then
    if command -v timeout >/dev/null 2>&1; then
      ARM_DETECTED="$(timeout ${ARM_DETECT_TIMEOUT} python3 "${ARM_DETECT_SCRIPT}" 2>/dev/null | tr -d '\r' | tail -n 1)"
    else
      ARM_DETECTED="$(python3 "${ARM_DETECT_SCRIPT}" 2>/dev/null | tr -d '\r' | tail -n 1)"
    fi
    case "${ARM_DETECTED}" in
      decoupled|differential)
        ARM_TYPE="${ARM_DETECTED}"
        echo "Arm type detected: ${ARM_TYPE}"
        ;;
      *)
        echo "WARN: 臂型探测失败(输出='${ARM_DETECTED}')，回退 differential"
        ;;
    esac
  else
    echo "WARN: 未找到 ${ARM_DETECT_SCRIPT}，回退 differential"
  fi

  #nohup ros2 run aid_robot_py launch_manager_node &
  ros2 launch robot_bringup robot_timer.launch.py wrist_model:="${ARM_TYPE}"
else
  echo "ros robot ws not found"
fi
