#!/bin/bash
set -euo pipefail

MODE=${1:-}
if [[ $# -ne 1 || ( "$MODE" != single && "$MODE" != dual ) ]]; then
  echo '用法：bash deploy.sh single  或  bash deploy.sh dual' >&2
  exit 2
fi
if [[ $(id -un) != aidlux ]]; then
  echo '请以 aidlux 用户运行 bash deploy.sh，不要使用 sudo bash deploy.sh。' >&2
  exit 2
fi

SOURCE_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
TARGET_DIR=/home/aidlux/Haier_robot_ws/emi_action_service
SERVICE=pallas_dual_arm_motion.service
WORKSPACE_SETUP=/home/aidlux/Haier_robot_ws/install/setup.bash
CYCLONE_CONFIG=/home/aidlux/Haier_robot_ws/install/share/robot_bringup/param/cyclonedds.xml

for required in python3 flock install systemctl timeout pgrep sudo; do
  command -v "$required" >/dev/null || { echo "缺少命令：$required" >&2; exit 1; }
done
for required in /opt/ros/humble/setup.bash "$WORKSPACE_SETUP" "$CYCLONE_CONFIG"; do
  [[ -r "$required" ]] || { echo "缺少依赖文件：$required" >&2; exit 1; }
done
exec 9>/home/aidlux/.pallas_action_deploy.lock
flock -n 9 || { echo '已有部署任务运行，请稍后重试。' >&2; exit 1; }

STAGE_DIR=$(mktemp -d /home/aidlux/.emi_path_deploy.XXXXXX)
mkdir -p "$STAGE_DIR/actions"
# Stage first: source and destination may be the same directory.
install -m 644 "$SOURCE_DIR"/*.py "$SOURCE_DIR/README.md" \
  "$SOURCE_DIR/DEPLOYMENT_MANIFEST.json" "$SOURCE_DIR/VALIDATION.json" "$STAGE_DIR/"
install -m 644 "$SOURCE_DIR"/actions/*.json "$STAGE_DIR/actions/"
install -m 644 "$SOURCE_DIR/pallas_dual_arm_motion.service" "$STAGE_DIR/"
sed "s/^export PALLAS_ARM_MODE=.*/export PALLAS_ARM_MODE=$MODE/" \
  "$SOURCE_DIR/start_dual_arm_motion.sh" > "$STAGE_DIR/start_dual_arm_motion.sh"
bash -n "$STAGE_DIR/start_dual_arm_motion.sh"

python3 - "$STAGE_DIR" <<'PY'
import hashlib
import json
import pathlib
import py_compile
import sys
root = pathlib.Path(sys.argv[1])
manifest = json.loads((root / 'DEPLOYMENT_MANIFEST.json').read_text(encoding='utf-8'))
for name, expected in manifest['runtime_sha256'].items():
    actual = hashlib.sha256((root / name).read_bytes()).hexdigest()
    if actual != expected:
        raise SystemExit('源码校验失败：' + name)
for path in root.glob('*.py'):
    py_compile.compile(str(path), doraise=True)
for path in (root / 'actions').glob('*.json'):
    json.loads(path.read_text(encoding='utf-8'))
print('运行文件哈希、Python 语法及动作 JSON 检查通过')
PY

# ROS setup scripts may read unset variables: do not source them under nounset.
set +u
source /opt/ros/humble/setup.bash
source "$WORKSPACE_SETUP"
set -u
PYTHON_SITE_PACKAGES=$(python3 -c 'import site; print(site.getsitepackages()[0])')
export PYTHONPATH=/usr/local/lib:${PYTHON_SITE_PACKAGES}:${PYTHONPATH:-}
(cd "$STAGE_DIR" && python3 - <<'PY'
import dual_arm_fist_stretch
from PallasSDK.robot import Robot
assert hasattr(Robot, 'servo_j'), 'PallasSDK 缺少 servo_j'
assert hasattr(Robot, 'set_emi_feedback_callback'), 'PallasSDK 缺少 EMI 反馈接口'
print('ROS、项目依赖和 SDK 接口导入通过（未连接机械臂）')
PY
)

echo "目标：$TARGET_DIR；机型：$MODE"
echo '请确保机械臂和底盘静止。即将停止动作服务并切换部署路径。'
sudo -v
mkdir -p /home/aidlux/action_service_backups
BACKUP_DIR=$(mktemp -d /home/aidlux/action_service_backups/before_emi_path.XXXXXX)
for old_file in /home/aidlux/start_dual_arm_motion.sh \
                /etc/systemd/system/pallas_dual_arm_motion.service \
                /home/aidlux/dual_arm_motion_actions.py; do
  if [[ -e "$old_file" ]]; then
    sudo cp -a -- "$old_file" "$BACKUP_DIR/"
  fi
done
if [[ -d "$TARGET_DIR" ]]; then
  cp -a -- "$TARGET_DIR" "$BACKUP_DIR/emi_action_service"
fi
echo "备份：$BACKUP_DIR"
sudo journalctl -u "$SERVICE" --no-pager -o short-iso > "$BACKUP_DIR/service_before.log"

SWITCHING=0
on_exit() {
  result=$?
  trap - EXIT
  if (( result != 0 && SWITCHING == 1 )); then
    sudo systemctl stop "$SERVICE" || true
    echo "部署/验收失败，已尝试停止动作服务；不自动回滚或恢复运动。备份：$BACKUP_DIR" >&2
  fi
  echo "部署暂存目录：$STAGE_DIR（保留供诊断）"
  exit "$result"
}
trap on_exit EXIT
SWITCHING=1
if systemctl cat "$SERVICE" >/dev/null 2>&1; then
  sudo systemctl stop "$SERVICE"
fi
mkdir -p "$TARGET_DIR/actions" "$TARGET_DIR/ros_logs" "$TARGET_DIR/traces"
install -m 644 "$STAGE_DIR"/*.py "$STAGE_DIR/README.md" \
  "$STAGE_DIR/DEPLOYMENT_MANIFEST.json" "$STAGE_DIR/VALIDATION.json" "$TARGET_DIR/"
install -m 644 "$STAGE_DIR"/actions/*.json "$TARGET_DIR/actions/"
install -m 755 "$STAGE_DIR/start_dual_arm_motion.sh" /home/aidlux/start_dual_arm_motion.sh
sudo install -m 644 "$STAGE_DIR/pallas_dual_arm_motion.service" \
  /etc/systemd/system/pallas_dual_arm_motion.service
sudo systemctl daemon-reload
sudo systemctl enable "$SERVICE"
STARTED_AT=$(date '+%Y-%m-%d %H:%M:%S')
sudo systemctl restart "$SERVICE"

export ROS_DOMAIN_ID=15
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$CYCLONE_CONFIG"
export ROS_LOG_DIR="$TARGET_DIR/ros_logs"
echo '等待节点启动（最长约 90 秒）……'
verified=0
for attempt in {1..12}; do
  if systemctl is-active --quiet "$SERVICE" && \
     pgrep -u aidlux -f "^python3 $TARGET_DIR/dual_arm_fist_stretch.py$" >/dev/null; then
    observed_pid=$(pgrep -u aidlux -f "^python3 $TARGET_DIR/dual_arm_fist_stretch.py$" | head -n 1)
    if timeout 12 python3 "$TARGET_DIR/verify_startup.py" > "$STAGE_DIR/status_check.txt" 2>&1; then
      if systemctl is-active --quiet "$SERVICE" && \
         [[ $(systemctl show "$SERVICE" -p MainPID --value) == "$observed_pid" ]]; then
        verified=1
        cat "$STAGE_DIR/status_check.txt"
        break
      fi
    fi
  fi
  sleep 3
done
if (( verified == 0 )); then
  sudo journalctl -u "$SERVICE" --since "$STARTED_AT" --no-pager -n 60
  exit 1
fi
SWITCHING=0
echo '部署成功：本机 EMI 主进程与状态订阅已确认，未发送动作。'
systemctl show "$SERVICE" -p ActiveState -p SubState -p NRestarts --no-pager
sha256sum "$TARGET_DIR/dual_arm_fist_stretch.py"
echo "机型：$MODE；备份：$BACKUP_DIR"
echo 'ready 仅表示服务状态；急停报警或动作能力需按 README 单独验证。'
