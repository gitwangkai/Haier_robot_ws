#!/bin/bash
# S01 生产自闭环 / OTA 运维 SOP —— 共享配置与工具函数
#
# 本文件被 scripts/sop/*.sh 以 source 方式引入，不单独执行。
# 所有路径都可以用同名环境变量覆盖，方便先在测试机上演练。

set -euo pipefail

# 在 source 时就捕获调用者的路径与参数，供 require_root 给出准确的重试命令
# BASH_SOURCE[0] 是本文件，BASH_SOURCE[1] 才是那个 source 它的脚本
if [ "${#BASH_SOURCE[@]}" -gt 1 ]; then
    SOP_SCRIPT_PATH="${BASH_SOURCE[1]}"
else
    SOP_SCRIPT_PATH="${BASH_SOURCE[0]}"
fi
SOP_SCRIPT_ARGS="$*"

SOP_SOP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SOP_REPO_ROOT="$(cd "${SOP_SOP_DIR}/../.." && pwd)"

# ---------- 可覆盖配置 ----------

# 生产工作区：只保留 install/ 等运行产物，不放源码
SOP_WS_ROOT="${SOP_WS_ROOT:-/home/aidlux/Haier_robot_ws}"
# 源码工作区：编译、测试、打包都在这里，与生产工作区物理分离
SOP_SRC_WS="${SOP_SRC_WS:-/home/aidlux/Haier_robot_ws_codeup}"
# 生产 install 目录
SOP_INSTALL_DIR="${SOP_INSTALL_DIR:-${SOP_WS_ROOT}/install}"
# 备份根目录：必须与 /etc/ota-agent/ota_agent.conf 的 backup_root 一致
SOP_BACKUP_ROOT="${SOP_BACKUP_ROOT:-${SOP_WS_ROOT}/.ota-backups}"
SOP_SERVICE="${SOP_SERVICE:-ros_launch.service}"
SOP_OTA_AGENT_SERVICE="${SOP_OTA_AGENT_SERVICE:-ota_agent.service}"
SOP_OTA_AGENT_CONF="${SOP_OTA_AGENT_CONF:-/etc/ota-agent/ota_agent.conf}"
SOP_ROS_SETUP="${SOP_ROS_SETUP:-/opt/ros/humble/setup.bash}"
# 只保留最近 N 份 install 备份
SOP_KEEP_BACKUPS="${SOP_KEEP_BACKUPS:-3}"
# merge-install 布局下启动脚本的相对路径
SOP_START_SCRIPT_REL="share/robot_bringup/script/ros2_robot_start.bash"

# ---------- 日志 ----------

log()  { printf '[%s] INFO  %s\n' "$(date '+%F %T')" "$*"; }
warn() { printf '[%s] WARN  %s\n' "$(date '+%F %T')" "$*" >&2; }
die()  { printf '[%s] ERROR %s\n' "$(date '+%F %T')" "$*" >&2; exit 1; }
step() { printf '\n==> %s\n' "$*"; }

# ---------- 前置条件 ----------

require_root() {
    if [ "$(id -u)" -ne 0 ]; then
        die "需要 root 权限。请改用：sudo -E bash ${SOP_SCRIPT_PATH} ${SOP_SCRIPT_ARGS}"
    fi
}

require_cmd() {
    command -v "$1" >/dev/null 2>&1 || die "缺少命令：$1"
}

# 打包脚本依赖 GNU stat -c，macOS/BSD 上会直接报错
require_gnu_stat() {
    stat -c '%s' / >/dev/null 2>&1 \
        || die "需要 GNU stat（当前 stat 不支持 -c）。编译/打包必须在一台 aarch64 Linux 上进行。"
}

require_aarch64() {
    local arch
    arch="$(uname -m)"
    case "$arch" in
        aarch64|arm64) : ;;
        *)
            die "必须在 aarch64 上编译/打包（当前：${arch}）。--arch arm64 只是写进 info.json 的元数据，不会改变二进制架构。"
            ;;
    esac
}

confirm() {
    local prompt="$1" answer=""
    if [ "${SOP_ASSUME_YES:-0}" = "1" ]; then
        log "已按 --yes 跳过确认：${prompt}"
        return 0
    fi
    [ -t 0 ] || die "非交互环境无法确认。请确认后显式加 --yes 重跑：${prompt}"
    read -r -p "${prompt} [y/N] " answer || true
    case "$answer" in
        y|Y|yes|YES) : ;;
        *) die "已取消" ;;
    esac
}

# ---------- 目录/布局 ----------

dir_size_h() { du -sh "$1" 2>/dev/null | awk '{print $1}'; }

# 目录大小（KiB），目录不存在时返回 0，避免算术表达式报错
dir_size_kb() {
    local kb
    kb="$(du -sk "$1" 2>/dev/null | awk '{print $1}')"
    printf '%s' "${kb:-0}"
}

# 可用空间（KiB），路径不可用时返回 0
free_kb_of() {
    local kb
    kb="$(df -Pk "$1" 2>/dev/null | awk 'NR==2 {print $4}')"
    printf '%s' "${kb:-0}"
}

count_symlinks() { find "$1" -type l 2>/dev/null | wc -l | tr -d ' '; }

# 校验一个目录是否是 merge-install 布局的 install 根
assert_install_layout() {
    local install_dir="$1"
    [ -d "$install_dir" ] || die "install 目录不存在：${install_dir}"
    [ -d "${install_dir}/share/robot_bringup" ] \
        || die "不是 merge-install 布局（缺少 share/robot_bringup）：${install_dir}"
    [ -f "${install_dir}/${SOP_START_SCRIPT_REL}" ] \
        || die "缺少启动脚本：${install_dir}/${SOP_START_SCRIPT_REL}"
}

# 读取 release_info.yaml 里的 version。$1 可以是工作区根，也可以是 install 根
release_info_version() {
    local root="$1" file=""
    if [ -f "${root}/src/robot_bringup/param/release_info.yaml" ]; then
        file="${root}/src/robot_bringup/param/release_info.yaml"
    elif [ -f "${root}/share/robot_bringup/param/release_info.yaml" ]; then
        file="${root}/share/robot_bringup/param/release_info.yaml"
    else
        return 1
    fi
    sed -n 's/^version:[[:space:]]*"\{0,1\}\([^"]*\)"\{0,1\}[[:space:]]*$/\1/p' "$file" | head -1
}

# 版本比较：$1 >= $2 时返回 0。只比较点分数字段，忽略前缀 v
version_ge() {
    awk -v a="${1#v}" -v b="${2#v}" 'BEGIN {
        na = split(a, x, "."); nb = split(b, y, ".")
        n = (na > nb ? na : nb)
        for (i = 1; i <= n; i++) {
            A = (i <= na ? x[i] + 0 : 0)
            B = (i <= nb ? y[i] + 0 : 0)
            if (A > B) exit 0
            if (A < B) exit 1
        }
        exit 0
    }'
}

# 读取 info.json 的字段（只处理扁平的字符串/布尔值）
json_field() {
    sed -n "s/.*\"$2\"[[:space:]]*:[[:space:]]*\"\{0,1\}\([^\",}]*\)\"\{0,1\}.*/\1/p" "$1" \
        | head -1 | tr -d ' '
}

# ---------- 服务 ----------

unit_is_active() { systemctl is-active --quiet "$1" 2>/dev/null; }

stop_services() {
    local unit
    for unit in "$SOP_OTA_AGENT_SERVICE" "$SOP_SERVICE"; do
        if unit_is_active "$unit"; then
            step "停止 ${unit}"
            systemctl stop "$unit" || die "停止 ${unit} 失败"
        else
            log "${unit} 未运行，跳过"
        fi
    done
}

start_services() {
    local unit
    for unit in "$SOP_SERVICE" "$SOP_OTA_AGENT_SERVICE"; do
        if systemctl cat "$unit" >/dev/null 2>&1; then
            step "启动 ${unit}"
            if ! systemctl start "$unit"; then
                warn "${unit} 启动失败：journalctl -u ${unit} -n 100 --no-pager"
                continue
            fi
        else
            warn "未找到 systemd 单元 ${unit}，跳过"
        fi
    done
}

wait_unit_active() {
    local unit="$1" timeout="${2:-120}" waited=0
    while [ "$waited" -lt "$timeout" ]; do
        unit_is_active "$unit" && return 0
        sleep 1
        waited=$((waited + 1))
    done
    return 1
}

agent_current_version() {
    [ -f "$SOP_OTA_AGENT_CONF" ] || return 1
    sed -n 's/^current_version=//p' "$SOP_OTA_AGENT_CONF" | head -1
}

set_agent_version() {
    local ver="$1"
    [ -n "$ver" ] || die "set_agent_version: 版本号为空"
    if [ ! -f "$SOP_OTA_AGENT_CONF" ]; then
        warn "未找到 ${SOP_OTA_AGENT_CONF}，跳过 current_version 更新"
        return 0
    fi
    cp -a "$SOP_OTA_AGENT_CONF" "${SOP_OTA_AGENT_CONF}.bak.$(date +%Y%m%d_%H%M%S)"
    sed -i "s|^current_version=.*|current_version=${ver}|" "$SOP_OTA_AGENT_CONF"
    log "ota_agent current_version 更新为 ${ver}"
}

# ---------- 备份 ----------

# 按修改时间从新到旧列出（不要用 sort|tail，那是字典序，会选错）
list_backups() {
    [ -d "$SOP_BACKUP_ROOT" ] || return 0
    ls -1dt "${SOP_BACKUP_ROOT}"/install_* 2>/dev/null || true
}

latest_backup() { list_backups | head -1; }

prune_backups() {
    local keep="${1:-$SOP_KEEP_BACKUPS}" index=0 dir
    [ -n "$keep" ] || return 0
    while IFS= read -r dir; do
        [ -n "$dir" ] || continue
        index=$((index + 1))
        if [ "$index" -gt "$keep" ]; then
            warn "删除旧备份：${dir}（$(dir_size_h "$dir")）"
            rm -rf "$dir" || warn "删除失败：${dir}"
        fi
    done < <(list_backups)
}

# 备份当前 install，成功时把路径写入全局 BACKUP_DIR_CREATED
BACKUP_DIR_CREATED=""
backup_install() {
    BACKUP_DIR_CREATED=""
    if [ ! -d "$SOP_INSTALL_DIR" ]; then
        warn "install 目录不存在，跳过备份"
        return 0
    fi
    mkdir -p "$SOP_BACKUP_ROOT" || die "无法创建备份目录：${SOP_BACKUP_ROOT}"
    local base dest n
    base="${SOP_BACKUP_ROOT}/install_$(date +%s)"
    dest="$base"
    n=1
    # 同一秒内跑两次不能让两份备份落进同一个目录
    while [ -e "$dest" ]; do
        dest="${base}-${n}"
        n=$((n + 1))
    done
    step "备份 install → ${dest}（$(dir_size_h "$SOP_INSTALL_DIR")）"
    # 必须先建目录再拷内容：cp -a src dest（dest 已存在）会变成 dest/src。
    # 拷完 touch 一次：cp -a 会保留源的目录 mtime，若不刷新，
    # 多次备份会共享同一个 mtime，按时间排序就退化成按名字排序。
    mkdir -p "$dest" || die "无法创建备份目录：${dest}"
    cp -a "$SOP_INSTALL_DIR"/. "$dest"/ || die "备份失败：${dest}（检查磁盘空间与属主）"
    touch "$dest"
    BACKUP_DIR_CREATED="$dest"
    log "备份完成：${dest}"
}

# 用备份目录整体替换 install（先拷到 .rollback 再换，缩短 install 缺失窗口）
restore_install_from_backup() {
    local backup="$1"
    [ -d "$backup" ] || die "备份不存在：${backup}"
    assert_install_layout "$backup"
    mkdir -p "$(dirname "$SOP_INSTALL_DIR")"
    local staging="${SOP_INSTALL_DIR}.rollback"
    rm -rf "$staging"
    step "恢复 install ← ${backup}（$(dir_size_h "$backup")）"
    mkdir -p "$staging" || die "无法创建临时目录：${staging}"
    cp -a "$backup"/. "$staging"/ || die "复制备份失败：${backup}"
    rm -rf "$SOP_INSTALL_DIR"
    mv "$staging" "$SOP_INSTALL_DIR"
    log "install 已从备份恢复"
}

# install 里带了 service 模板就重写单元文件，没带就保留现有
rewrite_unit_from_install() {
    local template="${SOP_INSTALL_DIR}/share/robot_bringup/script/${SOP_SERVICE}"
    local target="/etc/systemd/system/${SOP_SERVICE}"
    if [ ! -f "$template" ]; then
        warn "install 内没有 ${SOP_SERVICE} 模板，保留现有单元文件"
        return 0
    fi
    mkdir -p /etc/systemd/system
    sed -e "s|__OTA_ROS_INSTALL_DIR__|${SOP_INSTALL_DIR}|g" \
        -e "s|__OTA_SERVICE_NAME__|${SOP_SERVICE}|g" \
        "$template" > "$target" || die "写入 ${target} 失败"
    chmod 644 "$target"
    systemctl daemon-reload || die "systemctl daemon-reload 失败"
    log "已重写 ${target}"
}
