#!/bin/bash
# 在源码工作区执行 Release 编译 + 单元测试 + merge-install 产物校验。
#
# 必须在 aarch64 Linux 上运行（机器人本机，或同架构构建机 / CI runner）。
# 不能在 macOS / x86 上跑：没有 colcon，且 stat -c、目标二进制架构都不对。
#
# 用法：
#   bash scripts/sop/build.sh                       # 用默认源码工作区
#   bash scripts/sop/build.sh --workspace ~/ws \
#        --test --packages robot_bringup            # 指定目录 + 跑测试
#   bash scripts/sop/build.sh --clean               # 先删 build/install 再全量编译
#   bash scripts/sop/build.sh --submodule-url git@codeup...:lab-ai/aid-ros-driver.git
#
# 退出码非 0 时不要继续打包/替换。

set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/lib.sh"

WORKSPACE="$SOP_SRC_WS"
RUN_TESTS=0
TEST_PACKAGES="robot_bringup"
DO_CLEAN=0
SUBMODULE_URL=""

usage() {
    sed -n '2,18p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

while [ $# -gt 0 ]; do
    case "$1" in
        --workspace)    WORKSPACE="${2:?--workspace 需要参数}"; shift 2 ;;
        --test)         RUN_TESTS=1; shift ;;
        --packages)     TEST_PACKAGES="${2:?--packages 需要参数}"; shift 2 ;;
        --clean)        DO_CLEAN=1; shift ;;
        --submodule-url) SUBMODULE_URL="${2:?--submodule-url 需要参数}"; shift 2 ;;
        --help|-h)      usage; exit 0 ;;
        *)              die "未知参数：$1（--help 查看用法）" ;;
    esac
done

source_ros() {
    set +u
    # shellcheck disable=SC1090
    . "$SOP_ROS_SETUP"
    set -u
}

step "1. 环境检查"
require_aarch64
require_gnu_stat
require_cmd colcon
require_cmd git

[ -d "$WORKSPACE" ] || die "源码工作区不存在：${WORKSPACE}"
[ -d "${WORKSPACE}/src" ] || die "源码工作区缺少 src/：${WORKSPACE}"
[ -f "$SOP_ROS_SETUP" ] || die "未找到 ROS 环境：${SOP_ROS_SETUP}"
WORKSPACE="$(cd "$WORKSPACE" && pwd)"
log "源码工作区：${WORKSPACE}"

if [ -d "${WORKSPACE}/.git" ]; then
    branch="$(git -C "$WORKSPACE" rev-parse --abbrev-ref HEAD)"
    head_sha="$(git -C "$WORKSPACE" rev-parse HEAD)"
    dirty="$(git -C "$WORKSPACE" status --porcelain | wc -l | tr -d ' ')"
    log "git：${branch} @ ${head_sha:0:12}，未提交改动 ${dirty} 项"
    [ "$dirty" -eq 0 ] || warn "工作区有未提交改动，打出的包无法用 commit 精确追溯"
else
    die "源码工作区不是 git 仓库：${WORKSPACE}"
fi

step "2. 子模块"
SUBMODULE_NAME="src/aid-ros-driver"
EXPECTED_SHA="$(git -C "$WORKSPACE" ls-tree HEAD -- "$SUBMODULE_NAME" | awk '{print $3}')"
[ -n "$EXPECTED_SHA" ] || die "${SUBMODULE_NAME} 不是子模块（gitlink 缺失）"

git -C "$WORKSPACE" submodule sync --recursive -- "$SUBMODULE_NAME"
if [ -n "$SUBMODULE_URL" ]; then
    warn "使用命令行覆盖的子模块地址（不要提交到仓库）"
    git -C "$WORKSPACE" config "submodule.${SUBMODULE_NAME}.url" "$SUBMODULE_URL"
    if [ -e "${WORKSPACE}/${SUBMODULE_NAME}/.git" ]; then
        git -C "${WORKSPACE}/${SUBMODULE_NAME}" remote set-url origin "$SUBMODULE_URL" 2>/dev/null \
            || git -C "${WORKSPACE}/${SUBMODULE_NAME}" remote add origin "$SUBMODULE_URL"
    fi
fi
git -C "$WORKSPACE" submodule update --init --recursive -- "$SUBMODULE_NAME" \
    || die "子模块拉取失败。检查：git -C ${WORKSPACE} config --get submodule.${SUBMODULE_NAME}.url"

ACTUAL_SHA="$(git -C "${WORKSPACE}/${SUBMODULE_NAME}" rev-parse HEAD 2>/dev/null || true)"
TOPLEVEL="$(git -C "${WORKSPACE}/${SUBMODULE_NAME}" rev-parse --show-toplevel 2>/dev/null || true)"
[ "$TOPLEVEL" = "$(cd "${WORKSPACE}/${SUBMODULE_NAME}" && pwd -P)" ] \
    || die "子模块目录不是独立仓库：${SUBMODULE_NAME}"
[ "$ACTUAL_SHA" = "$EXPECTED_SHA" ] \
    || die "子模块 commit 不符：期望 ${EXPECTED_SHA}，实际 ${ACTUAL_SHA}"
log "子模块已对齐 gitlink：${ACTUAL_SHA}"

step "3. 编译前状态"
if [ "$DO_CLEAN" -eq 1 ]; then
    warn "--clean：删除 build/ 与 install/"
    rm -rf "${WORKSPACE}/build" "${WORKSPACE}/install"
fi
if [ -f "${WORKSPACE}/build/COLCON_IGNORE" ]; then
    warn "build/COLCON_IGNORE 存在，增量编译会失效"
fi

source_ros
cd "$WORKSPACE"

step "4. rosdep"
if command -v rosdep >/dev/null 2>&1; then
    if ! rosdep install --from-paths src --ignore-src --rosdistro=humble -y; then
        warn "rosdep install 失败（可能是网络问题），继续编译"
    fi
else
    warn "未找到 rosdep，跳过依赖安装"
fi

step "5. colcon build --merge-install (Release)"
log "这一步会决定 CMAKE_BUILD_TYPE；后续打包脚本的增量重编会复用它"
colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release

step "6. 校验 Release 与产物布局"
cache_count=0
bad_count=0
for cache in "${WORKSPACE}"/build/*/CMakeCache.txt; do
    [ -f "$cache" ] || continue
    cache_count=$((cache_count + 1))
    if ! grep -q '^CMAKE_BUILD_TYPE:STRING=Release$' "$cache"; then
        bad_count=$((bad_count + 1))
        warn "非 Release：${cache}（$(grep '^CMAKE_BUILD_TYPE' "$cache" || echo '未设置')）"
    fi
done
[ "$cache_count" -gt 0 ] || die "build/ 下没有 CMakeCache.txt，编译可能没有真正执行"
[ "$bad_count" -eq 0 ] || die "有 ${bad_count} 个 CMake 包不是 Release 构建"

assert_install_layout "${WORKSPACE}/install"
links="$(count_symlinks "${WORKSPACE}/install")"
[ "$links" -eq 0 ] || die "install 内有 ${links} 个符号链接，不能用于生产替换（必须物理拷贝）"
log "install 内符号链接：0"

start_script="${WORKSPACE}/install/${SOP_START_SCRIPT_REL}"
chmod +x "$start_script" || die "无法给启动脚本加执行位：${start_script}"

ws_ver="$(release_info_version "$WORKSPACE" || true)"
inst_ver="$(release_info_version "${WORKSPACE}/install" || true)"
log "release_info：源码 ${ws_ver:-<空>} / install ${inst_ver:-<空>}"
[ -n "$inst_ver" ] || warn "install 内 release_info.yaml 没有版本号（发布前会被 CI 改写，手工打包请自行确认）"

step "7. 单元测试"
if [ "$RUN_TESTS" -eq 1 ]; then
    log "colcon test --packages-select ${TEST_PACKAGES}"
    colcon test --merge-install --packages-select "$TEST_PACKAGES" --event-handlers console_cohesion+
    # 失败必须阻断：不要写死「3 tests / 1 skipped」这类预期
    colcon test-result --verbose --return-code-on-test-failure
    log "测试通过"
else
    warn "未运行测试（加 --test 开启）。未验证的构建不要直接发到生产。"
fi

step "8. 构建摘要"
cat <<EOF
workspace : ${WORKSPACE}
branch    : ${branch:-?} @ ${head_sha:-?}
install   : ${WORKSPACE}/install（$(dir_size_h "${WORKSPACE}/install")，$(find "${WORKSPACE}/install" -type f | wc -l | tr -d ' ') 个文件）
version   : ${inst_ver:-<空>}
symlinks  : 0
EOF

log "下一步：bash scripts/sop/package.sh --version <版本号>"
