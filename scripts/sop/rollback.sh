#!/bin/bash
# 回滚 install 到指定/最近一份备份（必须 root）。
#
# 与包内 rollback.sh 的关键差异：按修改时间选备份。
# 包内用的是 `find | sort | tail -1`（字典序），在 install_OQ8CZyCpzo /
# install_mhcrsCYJZS 这类随机后缀下会选到更旧的一份。
#
# 用法：
#   sudo -E bash scripts/sop/rollback.sh --list
#   sudo -E bash scripts/sop/rollback.sh --yes                 # 回滚到最新备份
#   sudo -E bash scripts/sop/rollback.sh --backup /home/aidlux/Haier_robot_ws/.ota-backups/install_xxx --yes
#   sudo -E bash scripts/sop/rollback.sh --yes --set-agent-version 1.0.62 --prune
#
# 退出码非 0 时服务可能未启动，请查看 journalctl -u ros_launch -n 100。

set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/lib.sh"

TARGET_BACKUP=""
DO_LIST=0
DO_PRUNE=0
AGENT_VER=""

usage() { sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

while [ $# -gt 0 ]; do
    case "$1" in
        --list)                DO_LIST=1; shift ;;
        --backup)              TARGET_BACKUP="${2:?--backup 需要参数}"; shift 2 ;;
        --yes)                 SOP_ASSUME_YES=1; shift ;;
        --prune)               DO_PRUNE=1; shift ;;
        --set-agent-version)   AGENT_VER="${2:?--set-agent-version 需要参数}"; shift 2 ;;
        --help|-h)             usage; exit 0 ;;
        *)                     die "未知参数：$1（--help 查看用法）" ;;
    esac
done

print_backups() {
    local dir index=0
    if [ ! -d "$SOP_BACKUP_ROOT" ]; then
        warn "备份目录不存在：${SOP_BACKUP_ROOT}"
        return 0
    fi
    while IFS= read -r dir; do
        [ -n "$dir" ] || continue
        index=$((index + 1))
        printf '  %d) %s  %s  %s\n' \
            "$index" \
            "$(date -r "$dir" '+%F %T' 2>/dev/null || echo '?')" \
            "$(dir_size_h "$dir")" "$dir"
    done < <(list_backups)
    [ "$index" -gt 0 ] || warn "没有任何 install_* 备份"
}

if [ "$DO_LIST" -eq 1 ]; then
    step "备份（按修改时间从新到旧）"
    print_backups
    exit 0
fi

require_root
require_cmd tar

step "1. 选择备份"
if [ -z "$TARGET_BACKUP" ]; then
    print_backups
    TARGET_BACKUP="$(latest_backup)"
    [ -n "$TARGET_BACKUP" ] || die "没有可用备份，无法回滚"
    log "未指定 --backup，按 mtime 选中最新一份"
else
    [ -d "$TARGET_BACKUP" ] || die "备份不存在：${TARGET_BACKUP}"
fi

TARGET_BACKUP="$(cd "$TARGET_BACKUP" && pwd)"
assert_install_layout "$TARGET_BACKUP"
BACKUP_VER="$(release_info_version "$TARGET_BACKUP" || true)"
CURRENT_VER="$(release_info_version "$SOP_INSTALL_DIR" || true)"

log "目标备份：${TARGET_BACKUP}（$(dir_size_h "$TARGET_BACKUP")）"
log "备份版本：${BACKUP_VER:-<空>}    当前 install 版本：${CURRENT_VER:-<空>}"
confirm "确认用该备份覆盖 ${SOP_INSTALL_DIR}？"

step "2. 停止服务"
stop_services

step "3. 恢复 install"
restore_install_from_backup "$TARGET_BACKUP"
assert_install_layout "$SOP_INSTALL_DIR"

step "4. 重写 systemd 单元"
rewrite_unit_from_install

step "5. 启动并检查"
start_services
if wait_unit_active "$SOP_SERVICE" 180; then
    log "${SOP_SERVICE} 已 active"
else
    warn "${SOP_SERVICE} 180s 内未进入 active"
    journalctl -u "$SOP_SERVICE" -n 80 --no-pager 2>/dev/null || true
    die "回滚后服务未启动，请人工介入"
fi

step "6. 收尾"
if [ -n "$AGENT_VER" ]; then
    set_agent_version "$AGENT_VER"
fi
if [ "$DO_PRUNE" -eq 1 ]; then
    prune_backups "$SOP_KEEP_BACKUPS"
fi

cat <<EOF

回滚完成
  从版本    : ${CURRENT_VER:-<空>}
  恢复为    : ${BACKUP_VER:-<空>}
  备份来源  : ${TARGET_BACKUP}
  agent 版本: $(agent_current_version 2>/dev/null || echo '<未配置>')
EOF
