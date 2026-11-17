#!/bin/bash
# 离线安装 OTA 升级包（必须 root）。
#
# 流程与 ota_agent 一致：校验 checksum → 停服务 → 备份 install →
# 替换 install → 执行包内 post_install.sh（重写 systemd 单元并启动）→ 健康检查。
#
# 与包内 pre_install.sh 的差异：备份照做，但跳过它无条件执行的 `apt update`
# —— 生产换装期间不应隐式更新系统软件包。需要原样执行可加 --run-package-preinstall。
#
# 用法：
#   sudo -E bash scripts/sop/install-ota-package.sh dist/update_package_1.0.63.tar.xz --yes
#   sudo -E bash scripts/sop/install-ota-package.sh <pkg> --yes --auto-rollback --expect-nodes 70
#
# 退出码非 0 时服务可能处于停止状态，请立刻执行 rollback.sh。

set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/lib.sh"

PACKAGE_PATH=""
AUTO_ROLLBACK=0
EXPECT_NODES=""
SET_AGENT_VER=0
KEEP_EXTRACT=0
RUN_PACKAGE_PREINSTALL=0
WORK_DIR=""
PKG_ROOT=""

usage() { sed -n '2,18p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

while [ $# -gt 0 ]; do
    case "$1" in
        --yes)                     SOP_ASSUME_YES=1; shift ;;
        --auto-rollback)           AUTO_ROLLBACK=1; shift ;;
        --expect-nodes)            EXPECT_NODES="${2:?}"; shift 2 ;;
        --set-agent-version)       SET_AGENT_VER=1; shift ;;
        --keep-extract)            KEEP_EXTRACT=1; shift ;;
        --run-package-preinstall)  RUN_PACKAGE_PREINSTALL=1; shift ;;
        --help|-h)                 usage; exit 0 ;;
        -*)                        die "未知参数：$1（--help 查看用法）" ;;
        *)                         PACKAGE_PATH="$1"; shift ;;
    esac
done

cleanup() {
    if [ -n "$WORK_DIR" ] && [ "$KEEP_EXTRACT" -eq 0 ] && [ -d "$WORK_DIR" ]; then
        rm -rf "$WORK_DIR"
    fi
}
trap cleanup EXIT

# 失败时保留解压目录，便于看日志；必要时自动回滚
fail_and_maybe_rollback() {
    local msg="$1"
    KEEP_EXTRACT=1
    warn "${msg}"
    journalctl -u "$SOP_SERVICE" -n 80 --no-pager 2>/dev/null || true
    if [ "$AUTO_ROLLBACK" -eq 1 ] && [ -n "$BACKUP_DIR_CREATED" ]; then
        warn "自动回滚到 ${BACKUP_DIR_CREATED}"
        restore_install_from_backup "$BACKUP_DIR_CREATED"
        rewrite_unit_from_install || warn "重写 systemd 单元失败"
        start_services
        if wait_unit_active "$SOP_SERVICE" 120; then
            die "${msg}（已回滚到 ${BACKUP_DIR_CREATED}，服务已恢复）"
        fi
        die "${msg}（已回滚，但服务仍未 active，请人工介入）"
    fi
    die "${msg}。手动回滚：sudo -E bash ${SOP_SOP_DIR}/rollback.sh --backup ${BACKUP_DIR_CREATED:-<无备份>} --yes"
}

# 与 ros2_robot_start.bash 保持同一套 DDS 配置后统计在线节点
count_ros_nodes() {
    (
        set +u
        # shellcheck disable=SC1090
        . "$SOP_ROS_SETUP"
        # shellcheck disable=SC1091
        . "${SOP_INSTALL_DIR}/setup.bash"
        export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-15}"
        export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
        if [ -f "${SOP_INSTALL_DIR}/share/robot_bringup/param/cyclonedds.xml" ]; then
            export CYCLONEDDS_URI="file://${SOP_INSTALL_DIR}/share/robot_bringup/param/cyclonedds.xml"
        fi
        sleep 15
        if command -v timeout >/dev/null 2>&1; then
            timeout 30 ros2 node list 2>/dev/null | wc -l
        else
            ros2 node list 2>/dev/null | wc -l
        fi
    ) | tr -d ' '
}

require_root
require_cmd tar
require_cmd sha256sum
[ -n "$PACKAGE_PATH" ] || die "缺少升级包路径（--help 查看用法）"
[ -f "$PACKAGE_PATH" ] || die "升级包不存在：${PACKAGE_PATH}"
PACKAGE_PATH="$(cd "$(dirname "$PACKAGE_PATH")" && pwd)/$(basename "$PACKAGE_PATH")"

step "1. 解压并校验升级包"
WORK_DIR="$(mktemp -d /tmp/ota_upgrade_XXXXXX)"
PKG_ROOT="$WORK_DIR"
log "解压到 ${WORK_DIR}"
case "$PACKAGE_PATH" in
    *.tar.gz|*.tgz) tar -xzf "$PACKAGE_PATH" -C "$PKG_ROOT" ;;
    *.tar.xz)       tar -xJf "$PACKAGE_PATH" -C "$PKG_ROOT" ;;
    *.tar.zst)      require_cmd zstd; tar --zstd -xf "$PACKAGE_PATH" -C "$PKG_ROOT" ;;
    *)              die "不认识的包格式：${PACKAGE_PATH}" ;;
esac

[ -f "${PKG_ROOT}/checksum.txt" ] || die "升级包缺少 checksum.txt"
[ -d "${PKG_ROOT}/app/install" ]  || die "升级包缺少 app/install"
[ -f "${PKG_ROOT}/scripts/post_install.sh" ] || die "升级包缺少 scripts/post_install.sh"

( cd "$PKG_ROOT" && sha256sum -c checksum.txt ) || die "checksum 校验失败，拒绝安装"
log "checksum 校验通过"

step "2. 包元数据与产物预检"
PKG_VERSION="$(json_field "${PKG_ROOT}/info.json" version)"
PKG_ARCH="$(json_field "${PKG_ROOT}/info.json" arch)"
PKG_MIN="$(json_field "${PKG_ROOT}/info.json" min_version)"
log "包版本=${PKG_VERSION:-<空>}  最低可升级版本=${PKG_MIN:-<空>}  架构=${PKG_ARCH:-<空>}"
[ -n "$PKG_VERSION" ] || die "info.json 缺少 version"
[ "$PKG_ARCH" = "arm64" ] || die "包架构为 ${PKG_ARCH:-<空>}，本机只接受 arm64"
require_aarch64

PKG_INSTALL="${PKG_ROOT}/app/install"
assert_install_layout "$PKG_INSTALL"
links="$(count_symlinks "$PKG_INSTALL")"
[ "$links" -eq 0 ] || die "包内 install 有 ${links} 个符号链接，不能用于生产替换"
log "包内 install 无符号链接（$(dir_size_h "$PKG_INSTALL")）"

# 先确认盘上有「新 install + 一份备份」的空间，再动生产
need_kb=$(( $(dir_size_kb "$PKG_INSTALL") + $(dir_size_kb "$SOP_INSTALL_DIR") ))
free_kb="$(free_kb_of "$SOP_WS_ROOT")"
log "预计需要 $((need_kb / 1024)) MiB，可用 $((free_kb / 1024)) MiB"
[ "$free_kb" -gt "$need_kb" ] || die "磁盘空间不足，拒绝安装"

step "3. 安装前状态"
OLD_VERSION="$(release_info_version "$SOP_INSTALL_DIR" || true)"
AGENT_VERSION="$(agent_current_version || true)"
log "车上 install 版本：${OLD_VERSION:-<空>}"
log "ota_agent 记录版本：${AGENT_VERSION:-<空>}"
log "即将安装：${PKG_VERSION}"
if [ -n "$PKG_MIN" ] && [ -n "$OLD_VERSION" ]; then
    version_ge "$OLD_VERSION" "$PKG_MIN" \
        || die "当前版本 ${OLD_VERSION} 低于包要求的最低可升级版本 ${PKG_MIN}"
    log "版本门槛满足：${OLD_VERSION} >= ${PKG_MIN}"
fi
confirm "确认把 ${SOP_INSTALL_DIR} 替换为 ${PKG_VERSION}？"

step "4. 停止服务"
stop_services

step "5. 备份当前 install"
if [ "$RUN_PACKAGE_PREINSTALL" -eq 1 ]; then
    log "按要求执行包内 pre_install.sh（包含 apt update）"
    OTA_SERVICE_NAME="$SOP_SERVICE" \
    OTA_ROS_INSTALL_DIR="$SOP_INSTALL_DIR" \
    OTA_BACKUP_ROOT="$SOP_BACKUP_ROOT" \
    OTA_WORKSPACE_ROOT="$SOP_WS_ROOT" \
    OTA_DRY_RUN=0 \
        bash "${PKG_ROOT}/scripts/pre_install.sh" || die "pre_install.sh 失败"
    BACKUP_DIR_CREATED="$(latest_backup)"
else
    backup_install
fi
[ -n "$BACKUP_DIR_CREATED" ] || warn "本次没有创建备份（原 install 不存在）"

step "6. 替换 install"
STAGING="${SOP_INSTALL_DIR}.new"
rm -rf "$STAGING"
mkdir -p "$STAGING" || fail_and_maybe_rollback "创建临时目录失败：${STAGING}"
cp -a "$PKG_INSTALL"/. "$STAGING"/ || fail_and_maybe_rollback "复制新 install 失败"
rm -rf "$SOP_INSTALL_DIR"            || fail_and_maybe_rollback "删除旧 install 失败"
mv "$STAGING" "$SOP_INSTALL_DIR"      || fail_and_maybe_rollback "切换 install 失败"
assert_install_layout "$SOP_INSTALL_DIR"
log "install 已替换（$(dir_size_h "$SOP_INSTALL_DIR")）"

step "7. 执行包内 post_install.sh（重写 systemd 单元并启动）"
OTA_EXTRACT_DIR="$PKG_ROOT" \
OTA_SERVICE_NAME="$SOP_SERVICE" \
OTA_ROS_INSTALL_DIR="$SOP_INSTALL_DIR" \
OTA_DRY_RUN=0 \
    bash "${PKG_ROOT}/scripts/post_install.sh" || fail_and_maybe_rollback "post_install.sh 失败"

step "8. 健康检查"
wait_unit_active "$SOP_SERVICE" 180 || fail_and_maybe_rollback "${SOP_SERVICE} 180s 内未进入 active"
log "${SOP_SERVICE} 已 active"

if [ -n "$EXPECT_NODES" ]; then
    if command -v ros2 >/dev/null 2>&1 || [ -f "$SOP_ROS_SETUP" ]; then
        step "8.1 节点数检查（期望 ≥ ${EXPECT_NODES}）"
        count="$(count_ros_nodes)"
        log "在线节点：${count}"
        [ "$count" -ge "$EXPECT_NODES" ] || fail_and_maybe_rollback "节点数 ${count} < 期望 ${EXPECT_NODES}"
    else
        warn "没有 ros2 环境，跳过节点数检查"
    fi
fi

step "9. 收尾"
if [ "$SET_AGENT_VER" -eq 1 ]; then
    set_agent_version "$PKG_VERSION"
fi
start_services
wait_unit_active "$SOP_SERVICE" 30 || warn "${SOP_SERVICE} 未保持 active，请检查 journalctl"

cat <<EOF

安装完成
  版本      : ${OLD_VERSION:-<空>} → ${PKG_VERSION}
  备份      : ${BACKUP_DIR_CREATED:-<无>}
  回滚命令  : sudo -E bash ${SOP_SOP_DIR}/rollback.sh --backup ${BACKUP_DIR_CREATED:-<无>} --yes
  保留解压  : ${KEEP_EXTRACT}（0=已清理 ${WORK_DIR}）
EOF

if [ "$SET_AGENT_VER" -eq 0 ] && [ -n "$AGENT_VERSION" ] && [ "$AGENT_VERSION" != "$PKG_VERSION" ]; then
    warn "ota_agent 仍记录 ${AGENT_VERSION}。需要同步请重跑并加 --set-agent-version，或手工改 ${SOP_OTA_AGENT_CONF}"
fi
exit 0
