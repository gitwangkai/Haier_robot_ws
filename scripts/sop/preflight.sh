#!/bin/bash
# S01 只读体检：确认机器是否具备执行「生产替换 / 回滚」的条件。
#
# 不修改任何文件、不启停任何服务，可在生产车上随时运行。
#
# 用法：
#   bash scripts/sop/preflight.sh
#   sudo -E bash scripts/sop/preflight.sh      # 能多看到 root 属主与完整备份列表
#
# 退出码：0 = 无阻断项；1 = 存在阻断项（不要继续升级/回滚）

set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/lib.sh"

BLOCKERS=0
WARNINGS=0

blocker() { printf '[BLOCK]  %s\n' "$*"; BLOCKERS=$((BLOCKERS + 1)); }
warning() { printf '[WARN]   %s\n' "$*"; WARNINGS=$((WARNINGS + 1)); }
ok()      { printf '[ OK ]   %s\n' "$*"; }
info()    { printf '[INFO]   %s\n' "$*"; }

step "0. 主机与权限"
info "主机名：$(hostname)"
info "架构：$(uname -m) / 内核：$(uname -r)"
info "当前用户：$(id -un) (uid=$(id -u))"
if [ "$(id -u)" -eq 0 ]; then
    ok "当前为 root"
else
    info "当前非 root：install 替换与 systemd 操作需要 root（sudo -E bash ...）"
    if sudo -n true >/dev/null 2>&1; then
        ok "sudo 免密可用"
    else
        warning "sudo 需要密码：脚本内不能自动提权，请用 sudo -E 手工执行"
    fi
fi

step "1. 运行环境"
if [ -f "$SOP_ROS_SETUP" ]; then ok "ROS 环境：$SOP_ROS_SETUP"; else warning "未找到 ${SOP_ROS_SETUP}"; fi
for cmd in tar sha256sum find du; do
    command -v "$cmd" >/dev/null 2>&1 && ok "命令 ${cmd}" || blocker "缺少命令 ${cmd}"
done
command -v xz >/dev/null 2>&1 && ok "命令 xz" || warning "缺少 xz（--compressor xz 不可用，可退回 gzip）"
if stat -c '%s' / >/dev/null 2>&1; then
    ok "GNU stat 可用"
else
    blocker "当前 stat 不支持 -c：打包脚本会失败，必须换到 aarch64 Linux"
fi

step "2. 磁盘空间"
if [ -d "$SOP_WS_ROOT" ]; then
    free_kb="$(df -Pk "$SOP_WS_ROOT" | awk 'NR==2 {print $4}')"
    free_gb=$((free_kb / 1024 / 1024))
    install_size="$(dir_size_h "$SOP_INSTALL_DIR")"
    info "工作区：$SOP_WS_ROOT"
    info "剩余空间：${free_gb} GiB    当前 install：${install_size}"
    # 一次替换大约需要「一份新 install + 一份备份」的空间
    if [ "$free_gb" -lt 4 ]; then
        blocker "剩余空间 ${free_gb} GiB 不足（建议 ≥ 4 GiB）"
    else
        ok "空间充足"
    fi
else
    blocker "生产工作区不存在：$SOP_WS_ROOT"
fi

step "3. 生产 install 状态"
if [ -d "$SOP_INSTALL_DIR" ]; then
    if [ -d "${SOP_INSTALL_DIR}/share/robot_bringup" ]; then
        ok "merge-install 布局（share/robot_bringup 存在）"
    else
        blocker "疑似 isolated-install 布局：找不到 ${SOP_INSTALL_DIR}/share/robot_bringup"
    fi
    if [ -f "${SOP_INSTALL_DIR}/${SOP_START_SCRIPT_REL}" ]; then
        ok "启动脚本存在：${SOP_START_SCRIPT_REL}"
    else
        blocker "缺少启动脚本 ${SOP_START_SCRIPT_REL}"
    fi
    links="$(count_symlinks "$SOP_INSTALL_DIR")"
    if [ "$links" -eq 0 ]; then
        ok "install 内无符号链接（可脱离 src 独立运行）"
    else
        warning "install 内有 ${links} 个符号链接；若指向 src，删掉 src 后会立刻失效"
        find "$SOP_INSTALL_DIR" -type l 2>/dev/null | head -5 | sed 's/^/         /'
    fi
    ver="$(release_info_version "$SOP_INSTALL_DIR" || true)"
    if [ -n "$ver" ]; then ok "车上 release_info 版本：${ver}"; else warning "install 内读不到 release_info.yaml 版本"; fi
    if [ -f "${SOP_INSTALL_DIR}/setup.bash" ]; then ok "setup.bash 存在"; else warning "缺少 ${SOP_INSTALL_DIR}/setup.bash"; fi
else
    blocker "生产 install 不存在：$SOP_INSTALL_DIR"
fi

step "4. 服务状态"
for unit in "$SOP_SERVICE" "$SOP_OTA_AGENT_SERVICE"; do
    if systemctl cat "$unit" >/dev/null 2>&1; then
        state="$(systemctl is-active "$unit" 2>/dev/null || true)"
        info "${unit}：${state}"
        case "$unit" in
            "$SOP_SERVICE")
                [ "$state" = "active" ] && ok "${unit} 正常运行" || warning "${unit} 当前不是 active"
                ;;
            "$SOP_OTA_AGENT_SERVICE")
                if [ "$state" = "active" ]; then
                    info "${unit} 在运行：替换 install 前必须停止，否则可能被自动回滚"
                fi
                ;;
        esac
    else
        warning "未找到单元 ${unit}"
    fi
done

step "5. ota_agent 配置一致性"
if [ -f "$SOP_OTA_AGENT_CONF" ]; then
    agent_ver="$(agent_current_version || true)"
    conf_install="$(sed -n 's/^ros_install_dir=//p' "$SOP_OTA_AGENT_CONF" | head -1)"
    conf_backup="$(sed -n 's/^backup_root=//p' "$SOP_OTA_AGENT_CONF" | head -1)"
    info "current_version=${agent_ver:-<空>}"
    info "ros_install_dir=${conf_install:-<空>}"
    info "backup_root=${conf_backup:-<空>}"
    [ "$conf_install" = "$SOP_INSTALL_DIR" ] && ok "ros_install_dir 与本次操作目录一致" \
        || blocker "ota_agent 的 ros_install_dir 与 ${SOP_INSTALL_DIR} 不一致"
    [ "$conf_backup" = "$SOP_BACKUP_ROOT" ] && ok "backup_root 与本次操作目录一致" \
        || blocker "ota_agent 的 backup_root 与 ${SOP_BACKUP_ROOT} 不一致"
    install_ver="$(release_info_version "$SOP_INSTALL_DIR" || true)"
    if [ -n "$agent_ver" ] && [ -n "$install_ver" ] && [ "$agent_ver" != "$install_ver" ]; then
        warning "agent 记录 ${agent_ver}，install 实际 ${install_ver}：手工升级后需要同步 current_version"
    fi
else
    warning "未找到 ${SOP_OTA_AGENT_CONF}（未安装 ota_agent 时可忽略）"
fi

step "6. 备份与回滚可用性"
if [ -d "$SOP_BACKUP_ROOT" ]; then
    count="$(list_backups | wc -l | tr -d ' ')"
    info "备份数量：${count}"
    if [ "$count" -gt 0 ]; then
        while IFS= read -r dir; do
            [ -n "$dir" ] || continue
            printf '         %s  %s  %s\n' \
                "$(date -r "$dir" '+%F %T' 2>/dev/null || echo '?')" \
                "$(dir_size_h "$dir")" "$dir"
        done < <(list_backups | head -5)
        newest="$(latest_backup)"
        ok "按 mtime 选出的最新备份：${newest}"
        # 旧 rollback.sh 用 find|sort|tail，是字典序，可能选到更旧的一份
        lexical="$(find "$SOP_BACKUP_ROOT" -maxdepth 1 -type d -name 'install_*' 2>/dev/null | sort | tail -1 || true)"
        if [ -n "$lexical" ] && [ "$lexical" != "$newest" ]; then
            warning "旧 rollback.sh 的字典序逻辑会选到 ${lexical}（不是最新）；本仓库脚本已改用 mtime"
        fi
    else
        warning "还没有任何 install_* 备份：本次替换前会先创建一份"
    fi
else
    warning "备份目录不存在：${SOP_BACKUP_ROOT}（替换时会自动创建）"
fi

step "7. 源码工作区（编译/打包用）"
if [ -d "$SOP_SRC_WS" ]; then
    info "源码工作区：$SOP_SRC_WS"
    if [ -d "${SOP_SRC_WS}/.git" ]; then
        branch="$(git -C "$SOP_SRC_WS" rev-parse --abbrev-ref HEAD 2>/dev/null || echo '?')"
        head_sha="$(git -C "$SOP_SRC_WS" rev-parse --short HEAD 2>/dev/null || echo '?')"
        dirty="$(git -C "$SOP_SRC_WS" status --porcelain 2>/dev/null | wc -l | tr -d ' ')"
        info "分支 ${branch} @ ${head_sha}，未提交改动 ${dirty} 项"
        [ "$dirty" -eq 0 ] && ok "工作区干净" || warning "工作区有 ${dirty} 项未提交改动，打包前请确认"
        sub="$(git -C "$SOP_SRC_WS" submodule status -- src/aid-ros-driver 2>/dev/null || true)"
        if [ -n "$sub" ]; then info "子模块：${sub}"; else warning "未找到 src/aid-ros-driver 子模块记录"; fi
    else
        blocker "源码工作区不是 git 仓库：$SOP_SRC_WS"
    fi
    [ -d "${SOP_SRC_WS}/src" ] && ok "存在 src/" || blocker "源码工作区缺少 src/"
    command -v colcon >/dev/null 2>&1 && ok "colcon 可用" || warning "本机无 colcon（只能在构建机上编译）"
else
    warning "源码工作区不存在：$SOP_SRC_WS"
fi

step "8. 结论"
if [ "$BLOCKERS" -eq 0 ]; then
    printf '通过：0 个阻断项，%d 个警告。\n' "$WARNINGS"
    exit 0
fi
printf '未通过：%d 个阻断项，%d 个警告。请先处理上面的 [BLOCK]，再执行替换/回滚。\n' "$BLOCKERS" "$WARNINGS"
exit 1
