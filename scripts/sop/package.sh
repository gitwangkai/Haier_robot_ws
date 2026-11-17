#!/bin/bash
# 生成 OTA 升级包（update_package_<version>.tar.*）。
#
# 内部调用 ota/examples/build_update_package.sh，而它自己还会再跑一次
# `colcon build --merge-install`（增量，复用 build/ 里的 Release 缓存）。
# 所以务必先执行 build.sh，且不要删 build/。
#
# 用法：
#   bash scripts/sop/package.sh --version 1.0.63
#   bash scripts/sop/package.sh --version 1.0.63 --min-version 1.0.0 \
#        --compressor xz --output-dir ./dist
#
# 产出：<output-dir>/update_package_<version>.tar.<ext>

set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/lib.sh"

WORKSPACE="$SOP_SRC_WS"
VERSION=""
MIN_VERSION="1.0.0"
OUTPUT_DIR="${SOP_REPO_ROOT}/ota/dist"
COMPRESSOR="xz"
CONFIG_DIR=""
IS_FORCE=""
ALLOW_MISMATCH=0

usage() { sed -n '2,14p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

while [ $# -gt 0 ]; do
    case "$1" in
        --workspace)      WORKSPACE="${2:?}"; shift 2 ;;
        --version)        VERSION="${2:?}"; shift 2 ;;
        --min-version)    MIN_VERSION="${2:?}"; shift 2 ;;
        --output-dir)     OUTPUT_DIR="${2:?}"; shift 2 ;;
        --compressor)     COMPRESSOR="${2:?}"; shift 2 ;;
        --config-dir)     CONFIG_DIR="${2:?}"; shift 2 ;;
        --force)          IS_FORCE="--force"; shift ;;
        --allow-version-mismatch) ALLOW_MISMATCH=1; shift ;;
        --help|-h)        usage; exit 0 ;;
        *)                die "未知参数：$1（--help 查看用法）" ;;
    esac
done

step "1. 环境检查"
require_aarch64
require_gnu_stat
require_cmd colcon
require_cmd sha256sum

[ -d "$WORKSPACE/src" ] || die "源码工作区缺少 src/：${WORKSPACE}"
[ -d "${WORKSPACE}/install" ] || die "没有 ${WORKSPACE}/install，请先执行 bash scripts/sop/build.sh"
[ -d "${WORKSPACE}/build" ] \
    || warn "没有 ${WORKSPACE}/build：打包脚本会全量重编，可能不是 Release 构建"
WORKSPACE="$(cd "$WORKSPACE" && pwd)"

BUILD_SCRIPT="${SOP_REPO_ROOT}/ota/examples/build_update_package.sh"
[ -f "$BUILD_SCRIPT" ] || die "找不到打包脚本：${BUILD_SCRIPT}"

step "2. 版本号"
ws_ver="$(release_info_version "$WORKSPACE" || true)"
if [ -z "$VERSION" ]; then
    VERSION="${ws_ver#v}"
    [ -n "$VERSION" ] || die "无法从 release_info.yaml 推断版本，请显式指定 --version"
    log "未指定 --version，使用 release_info.yaml 的 ${VERSION}"
else
    VERSION="${VERSION#v}"
fi

if [ -n "$ws_ver" ]; then
    if [ "${ws_ver#v}" = "$VERSION" ]; then
        log "版本一致：${VERSION}"
    elif [ "$ALLOW_MISMATCH" -eq 1 ]; then
        warn "版本不一致：release_info=${ws_ver}，打包=${VERSION}（已按 --allow-version-mismatch 放行）"
    else
        die "版本不一致：release_info=${ws_ver}，打包=${VERSION}。请先改 release_info.yaml，或加 --allow-version-mismatch"
    fi
fi

step "3. 打包"
log "workspace=${WORKSPACE}  version=${VERSION}  min=${MIN_VERSION}  compressor=${COMPRESSOR}"
args=(
    --version "$VERSION"
    --min-version "$MIN_VERSION"
    --arch arm64
    --output-dir "$OUTPUT_DIR"
    --compressor "$COMPRESSOR"
    --service-name "$SOP_SERVICE"
)
if [ -n "$CONFIG_DIR" ]; then
    args+=(--config-dir "$CONFIG_DIR")
fi
if [ -n "$IS_FORCE" ]; then
    args+=("$IS_FORCE")
fi

bash "$BUILD_SCRIPT" "$WORKSPACE" "${args[@]}"

case "$COMPRESSOR" in
    gzip) ext="tar.gz" ;;
    xz)   ext="tar.xz" ;;
    zstd) ext="tar.zst" ;;
    *)    ext="tar.*" ;;
esac
PACKAGE_PATH="${OUTPUT_DIR}/update_package_${VERSION}.${ext}"

[ -f "$PACKAGE_PATH" ] || die "打包脚本没有产出预期文件：${PACKAGE_PATH}"

step "4. 产物"
log "包路径：${PACKAGE_PATH}"
log "包大小：$(du -h "$PACKAGE_PATH" | awk '{print $1}')"
log "sha256：$(sha256sum "$PACKAGE_PATH" | awk '{print $1}')"
log "下一步：sudo -E bash scripts/sop/install-ota-package.sh ${PACKAGE_PATH} --yes"
