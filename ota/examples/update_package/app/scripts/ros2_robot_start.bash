ROS_DISTRO=humble
export ROS_DOMAIN_ID=15
ETH2_GUARD_PID=""
sleep 2

cleanup_background_jobs() {
  if [ -n "${ETH2_GUARD_PID}" ] && kill -0 "${ETH2_GUARD_PID}" >/dev/null 2>&1; then
    kill "${ETH2_GUARD_PID}" >/dev/null 2>&1 || true
    wait "${ETH2_GUARD_PID}" 2>/dev/null || true
  fi
}

trap cleanup_background_jobs EXIT INT TERM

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

start_eth2_ip_guard() {
  local iface="${1:-eth2}"
  local ip_cidr="${2:-192.168.158.15/24}"
  local interval_s="${3:-2}"

  local pidfile="/tmp/${iface}_ip_guard.pid"
  local logfile="/tmp/${iface}_ip_guard.log"

  if [ -f "${pidfile}" ] && kill -0 "$(cat "${pidfile}" 2>/dev/null)" 2>/dev/null; then
    echo "${iface} IP guard already running (pid=$(cat "${pidfile}" 2>/dev/null))"
    return 0
  fi

  (
    echo "[$(date '+%F %T')] ${iface} IP guard started (target=${ip_cidr}, interval=${interval_s}s)" >> "${logfile}"
    local last_carrier=""
    while true; do
      if ip link show dev "${iface}" >/dev/null 2>&1; then
        ip link set dev "${iface}" up >/dev/null 2>&1 || true

        local carrier=""
        if [ -r "/sys/class/net/${iface}/carrier" ]; then
          carrier="$(cat "/sys/class/net/${iface}/carrier" 2>/dev/null)"
        fi

        if [ "${carrier}" != "${last_carrier}" ] && [ -n "${carrier}" ]; then
          echo "[$(date '+%F %T')] ${iface} carrier ${last_carrier:-?} -> ${carrier}" >> "${logfile}"
          last_carrier="${carrier}"
        fi

        # 如果没配置IP，或者链路刚从断开变为连接，则确保IP存在（硬件重联场景）
        if ! ip -4 addr show dev "${iface}" | grep -qw "${ip_cidr%/*}"; then
          echo "[$(date '+%F %T')] ${iface} missing target IP, re-applying ${ip_cidr}" >> "${logfile}"
          ensure_iface_ip "${iface}" "${ip_cidr}" 1
        elif [ "${carrier}" = "1" ] && [ "${last_carrier}" = "1" ]; then
          :
        fi
      fi

      sleep "${interval_s}"
    done
  ) &

  ETH2_GUARD_PID=$!
  echo $! > "${pidfile}" 2>/dev/null || true
  echo "${iface} IP guard started (pid=$!, log=${logfile})"
}

ensure_iface_ip eth0 192.168.1.120/24
ensure_iface_ip eth1 192.168.3.120/24
ensure_iface_ip eth2 192.168.158.15/24
start_eth2_ip_guard eth2 192.168.158.15/24 2
# # 等待eth2网卡启动成功
# while ip addr show eth2 | grep "does not exist" > /dev/null; do
#   echo "Waiting for eth2 to be up..."
#   sleep 1
# done

# ifconfig eth2 192.168.158.15/24
ensure_can_up() {
  local iface="$1"
  local bitrate="$2"
  local timeout_s="${3:-10}"

  for _ in $(seq 1 "${timeout_s}"); do
    if ip link show dev "${iface}" >/dev/null 2>&1; then
      break
    fi
    echo "Waiting for ${iface} to appear..."
    sleep 1
  done

  if ! ip link show dev "${iface}" >/dev/null 2>&1; then
    echo "WARN: ${iface} not found, skip CAN config"
    return 0
  fi

  if ip link show dev "${iface}" 2>/dev/null | grep -q "state UP"; then
    echo "${iface} already UP"
    return 0
  fi

  echo "Bringing ${iface} UP (bitrate=${bitrate})"
  ip link set dev "${iface}" down >/dev/null 2>&1 || true
  ip link set dev "${iface}" type can bitrate "${bitrate}" >/dev/null 2>&1 || true
  ip link set dev "${iface}" up >/dev/null 2>&1 || true
}

ensure_can_up can2 1000000
ensure_can_up can3 250000

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROBOT_BRINGUP_SHARE_DIR=$(cd "$SCRIPT_DIR/.." && pwd)
ROS_INSTALL_DIR=$(cd "$ROBOT_BRINGUP_SHARE_DIR/../.." && pwd)

# export ROS_LOCALHOST_ONLY=1
export CYCLONEDDS_URI="file://${ROBOT_BRINGUP_SHARE_DIR}/param/cyclonedds.xml" # cyclonedds 的配置文件，没有可以不写
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp # 可选rmw_cyclonedds_cpp / rmw_fastrtps_cpp

ENVFILE="${ROS_INSTALL_DIR}/setup.bash" # ros2的环境

if [ -f ${ENVFILE} ] ; then
  echo "Loading robot env..."
  source /opt/ros/${ROS_DISTRO}/setup.bash
  source ${ENVFILE}
  export PYTHONPATH=/usr/local/lib:$PYTHONPATH
 PYTHON_SITE_PACKAGES=$(python3 -c "import site; print(site.getsitepackages()[0])")
# 合并自定义路径 + 系统路径（确保root能识别）
export PYTHONPATH=/usr/local/lib:$PYTHON_SITE_PACKAGES:$PYTHONPATH
echo "PYTHONPATH: $PYTHONPATH"
  #nohup ros2 run aid_robot_py launch_manager_node &
  ros2 launch robot_bringup robot_timer.launch.py
else
  echo "ros robot ws not found"
fi
