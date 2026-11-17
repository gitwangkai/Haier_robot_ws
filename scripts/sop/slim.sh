#!/bin/bash
# 生产工作区瘦身 + 备份轮转（必须 root）。
#
# 默认只删 build/ 和 log/（可再生成，不影响运行）。
# --strip-source 额外删除 src/、.git、.gitmodules。
#
# 重要：删 src/ 的真实收益是「减小体积、避免在生产机上误编译」，
# 不是「防源码外泄」。merge-install 会把 Python 源码物理拷贝进 install，
# 删掉 src 之后 install 里仍有大量 .py 可读。脚本会把实际数量打印出来。
#
# 用法：
#   sudo -E bash scripts/sop/slim.sh --yes
#   sudo -E bash scripts/sop/slim.sh --yes --strip-source
#   sudo -E bash scripts/sop/slim.sh --yes --keep-backups 2

set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/lib.sh"

STRIP_SOURCE=0
KEEP_BACKUPS="$SOP_KEEP_BACKUPS"
SKIP_HEALTH_CHECK=0

usage() { sed -n '2,17p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

while [ $# -gt 0 ]; do
    case "$1" in
        --strip-source)      STRIP_SOURCE=1; shift ;;
        --keep-backups)      KEEP_BACKUPS="${2:?}"; shift 2 ;;
        --force)             SKIP_HEALTH_CHECK=1; shift ;;
        --yes)               SOP_ASSUME_YES=1; shift ;;
        --help|-h)           usage; exit 0 ;;
        *)                   die "未知参数：$1（--help 查看用法）" ;;
    esac
done

require_root

step "1. 安全检查"
WS_ROOT="$(cd "$SOP_WS_ROOT" && pwd)"
if [ "$WS_ROOT" = "$(cd "$SOP_SRC_WS" 2>/dev/null && pwd || echo '__none__')" ]; then
    die "SOP_WS_ROOT 与 SOP_SRC_WS 是同一目录，拒绝瘦身（会删掉编译用的源码）"
fi
assert_install_layout "$SOP_INSTALL_DIR"

if unit_is_active "$SOP_SERVICE"; then
    log "${SOP_SERVICE} 正在运行"
else
    [ "$SKIP_HEALTH_CHECK" -eq 1 ] || die "${SOP_SERVICE} 未运行。请先确认升级成功，或加 --force"
    warn "${SOP_SERVICE} 未运行，继续执行（--force）"
fi

step "2. 现状"
for dir in build log src; do
    if [ -e "${WS_ROOT}/${dir}" ]; then
        printf '  %-8s %s\n' "$dir" "$(dir_size_h "${WS_ROOT}/${dir}")"
    fi
done

step "3. 删除可再生成目录"
for dir in build log; do
    if [ -e "${WS_ROOT}/${dir}" ]; then
        log "删除 ${WS_ROOT}/${dir}（$(dir_size_h "${WS_ROOT}/${dir}")）"
        rm -rf "${WS_ROOT}/${dir}"
    else
        log "${dir} 不存在，跳过"
    fi
done

if [ "$STRIP_SOURCE" -eq 1 ]; then
    step "4. 删除源码与 git 元数据"
    confirm "将删除 ${WS_ROOT}/{src,.git,.gitmodules}，之后该目录无法再编译"
    py_count="$(find "$SOP_INSTALL_DIR" -name '*.py' -type f 2>/dev/null | wc -l | tr -d ' ')"
    warn "注意：install 内仍有 ${py_count} 个 .py 文件（merge-install 是物理拷贝），删 src 不会移除它们"
    for entry in src .git .gitmodules; do
        if [ -e "${WS_ROOT}/${entry}" ]; then
            log "删除 ${WS_ROOT}/${entry}"
            rm -rf "${WS_ROOT}/${entry}"
        fi
    done
else
    step "4. 保留源码"
    log "未加 --strip-source，src/ 与 git 元数据保留（推荐：便于下次原地重建）"
fi

step "5. 备份轮转（保留最近 ${KEEP_BACKUPS} 份）"
prune_backups "$KEEP_BACKUPS"

step "6. 结果"
log "install：$(dir_size_h "$SOP_INSTALL_DIR")，$(find "$SOP_INSTALL_DIR" -type f | wc -l | tr -d ' ') 个文件"
log "剩余空间：$(df -Ph "$WS_ROOT" | awk 'NR==2 {print $4}')"
log "备份："
while IFS= read -r d; do
    if [ -n "$d" ]; then
        log "  $(dir_size_h "$d")  $d"
    fi
done < <(list_backups)
if unit_is_active "$SOP_SERVICE"; then
    log "${SOP_SERVICE} 仍正常运行"
else
    warn "${SOP_SERVICE} 当前不是 active"
fi
