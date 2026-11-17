#!/bin/bash
# 打包并发布云端 OTA（aarch64 Linux + 可访问外网）。
#
# 第一个参数必须是「工作区路径」，不是 tarball 路径 —— 这是最常见的误用。
# 本脚本负责参数拼装与版本一致性检查，实际发布仍由 ota/tools/publish_ros_ota.sh 完成。
#
# 用法：
#   bash scripts/sop/publish.sh --version 1.0.63
#   bash scripts/sop/publish.sh --version 1.0.63 --channel dev --dry-run
#   bash scripts/sop/publish.sh --version 1.0.63 --skip-upload    # 只出包和 payload，不上传
#
# 先在各环节确认无误再发布：build.sh → package.sh 本地验证 → publish.sh。

set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/lib.sh"

WORKSPACE="$SOP_SRC_WS"
VERSION=""
MIN_VERSION="1.0.0"
CHANNEL="dev"
MODEL="Sflare-H1-Home"
OUTPUT_DIR="${SOP_REPO_ROOT}/ota/dist"
COMPRESSOR="xz"
API_URL=""
EXTRA_ARGS=()
ALLOW_MISMATCH=0

usage() { sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

while [ $# -gt 0 ]; do
    case "$1" in
        --workspace)        WORKSPACE="${2:?}"; shift 2 ;;
        --version)          VERSION="${2:?}"; shift 2 ;;
        --min-version)      MIN_VERSION="${2:?}"; shift 2 ;;
        --channel)          CHANNEL="${2:?}"; shift 2 ;;
        --model)            MODEL="${2:?}"; shift 2 ;;
        --output-dir)       OUTPUT_DIR="${2:?}"; shift 2 ;;
        --compressor)       COMPRESSOR="${2:?}"; shift 2 ;;
        --api-url)          API_URL="${2:?}"; shift 2 ;;
        --allow-version-mismatch) ALLOW_MISMATCH=1; shift ;;
        --dry-run)          EXTRA_ARGS+=(--dry-run); shift ;;
        --skip-upload)      EXTRA_ARGS+=(--skip-upload); shift ;;
        --skip-post)        EXTRA_ARGS+=(--skip-post); shift ;;
        --is-force)         EXTRA_ARGS+=(--is-force); shift ;;
        --help|-h)          usage; exit 0 ;;
        *)                  die "未知参数：$1（--help 查看用法）" ;;
    esac
done

step "1. 环境检查"
require_aarch64
require_gnu_stat
require_cmd colcon
require_cmd sha256sum
require_cmd curl

[ -n "$VERSION" ] || die "必须显式指定 --version（OTA 版本号不带 v 前缀）"
VERSION="${VERSION#v}"
[ -d "$WORKSPACE/src" ] || die "源码工作区缺少 src/：${WORKSPACE}"
[ -d "${WORKSPACE}/install" ] || die "没有 ${WORKSPACE}/install，请先执行 bash scripts/sop/build.sh"
[ -d "${WORKSPACE}/build" ] \
    || warn "没有 ${WORKSPACE}/build：publish 会全量重编，可能不是 Release 构建"
WORKSPACE="$(cd "$WORKSPACE" && pwd)"

UPLOADER="${SOP_REPO_ROOT}/ota/tools/ajx_upload_ros_ota_arm64"
[ -x "$UPLOADER" ] || die "上传器不可执行（需要 aarch64 Linux）：${UPLOADER}"
PUBLISH_SCRIPT="${SOP_REPO_ROOT}/ota/tools/publish_ros_ota.sh"
[ -f "$PUBLISH_SCRIPT" ] || die "找不到发布脚本：${PUBLISH_SCRIPT}"

step "2. 版本一致性"
ws_ver="$(release_info_version "$WORKSPACE" || true)"
if [ -n "$ws_ver" ] && [ "${ws_ver#v}" != "$VERSION" ]; then
    [ "$ALLOW_MISMATCH" -eq 1 ] \
        && warn "release_info=${ws_ver}，发布=${VERSION}（已放行）" \
        || die "版本不一致：release_info=${ws_ver}，发布=${VERSION}。请修正 release_info.yaml"
fi
log "发布版本：${VERSION}（min=${MIN_VERSION}, channel=${CHANNEL}, model=${MODEL}）"

step "3. 发布"
args=(
    "$WORKSPACE"
    --version "$VERSION"
    --min-version "$MIN_VERSION"
    --arch arm64
    --channel "$CHANNEL"
    --model "$MODEL"
    --output-dir "$OUTPUT_DIR"
    --compressor "$COMPRESSOR"
    --service-name "$SOP_SERVICE"
)
if [ -n "$API_URL" ]; then
    args+=(--api-url "$API_URL")
fi
if [ ${#EXTRA_ARGS[@]} -gt 0 ]; then
    args+=("${EXTRA_ARGS[@]}")
fi

bash "$PUBLISH_SCRIPT" "${args[@]}"

step "4. 结果"
case "$COMPRESSOR" in
    gzip) ext="tar.gz" ;;
    xz)   ext="tar.xz" ;;
    zstd) ext="tar.zst" ;;
    *)    ext="tar.*" ;;
esac
PACKAGE_PATH="${OUTPUT_DIR}/update_package_${VERSION}.${ext}"
if [ -f "$PACKAGE_PATH" ]; then
    log "包路径：${PACKAGE_PATH}"
    log "包大小：$(du -h "$PACKAGE_PATH" | awk '{print $1}')"
    log "sha256：$(sha256sum "$PACKAGE_PATH" | awk '{print $1}')"
else
    warn "未找到预期产物：${PACKAGE_PATH}"
fi
log "提示：发布后请在机器人侧先 preflight，再用 install-ota-package.sh 验证同一份包，最后才放量。"
