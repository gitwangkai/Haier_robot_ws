#!/bin/bash
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
TEMPLATE_DIR="$SCRIPT_DIR/update_package"

DEFAULT_CMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
DEFAULT_FLAVOR="wk-lidar"
DEFAULT_ORIGIN="wk-custom"
DEFAULT_BASE_VERSION="v1.0.65"

usage() {
    cat <<EOF
Usage:
    ./examples/build_update_package.sh <ros_workspace_or_src_dir> [options]

Required:
    <ros_workspace_or_src_dir>     ROS2 workspace root or src directory

Options:
  --version <ver>                Package version, default: timestamp-based version
  --min-version <ver>            Minimum upgradable version, default: 0.0.0
  --arch <arch>                  Target arch, default: host arch normalized to arm64/x86_64
  --output-dir <dir>             Output directory, default: ./dist
  --package-name <name>          Output archive name, default: update_package_<flavor>_<version>.<ext> (or update_package_<version>.<ext> if --flavor "")
  --compressor <gzip|xz|zstd>    Archive compressor, default: gzip (gzip=fast, xz=best ratio, zstd=balanced)
  --config-dir <dir>             Extra config directory copied into package/config
  --service-name <name>          Only printed in summary, default: ros_launch.service
  --health-check-command <cmd>   Only printed in summary for server manifest generation
  --force                        Set force=true in info.json
  --skip-build                   Skip colcon build and package existing install/ directly
  --cmake-build-type <type>      CMake build type for colcon build, default: ${DEFAULT_CMAKE_BUILD_TYPE}
  --flavor <tag>                 Distinction flavor slug for filename/manifest, default: ${DEFAULT_FLAVOR} (pass "" for legacy name)
  --origin <tag>                 Build origin slug for provenance manifest, default: ${DEFAULT_ORIGIN}
  --base-version <ver>           Factory base version recorded in provenance/release_info, default: ${DEFAULT_BASE_VERSION}
  --strict-release-info          Fail if staged release_info.yaml version mismatches or description is empty
  --sync-release-info            Stamp staged release_info.yaml inside package only (never mutates src/ or install/)
  --release-desc <text>          Custom description body used with --sync-release-info
  --help                         Show this help message

Example:
    ./examples/build_update_package.sh ~/ws \
    --version 1.0.66 \
    --min-version 1.0.0 \
    --arch arm64 \
    --output-dir ./dist \
    --skip-build
EOF
}

normalize_arch() {
    case "$1" in
        aarch64|arm64)
            echo "arm64"
            ;;
        x86_64|amd64)
            echo "x86_64"
            ;;
        *)
            echo "$1"
            ;;
    esac
}

ensure_template() {
    local path="$1"
    if [ ! -e "$path" ]; then
        echo "template path not found: $path" >&2
        exit 1
    fi
}

require_command() {
    local cmd="$1"
    if ! command -v "$cmd" >/dev/null 2>&1; then
        echo "required command not found: $cmd" >&2
        exit 1
    fi
}

require_sha256_tool() {
    if ! command -v sha256sum >/dev/null 2>&1 && ! command -v shasum >/dev/null 2>&1; then
        echo "required command not found: sha256sum (or shasum)" >&2
        exit 1
    fi
}

sha256_file() {
    local path="$1"
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum "$path" | awk '{print $1}'
    elif command -v shasum >/dev/null 2>&1; then
        shasum -a 256 "$path" | awk '{print $1}'
    else
        echo "required command not found: sha256sum (or shasum)" >&2
        exit 1
    fi
}

file_size() {
    local path="$1"
    if stat -c '%s' "$path" >/dev/null 2>&1; then
        stat -c '%s' "$path"
    elif stat -f '%z' "$path" >/dev/null 2>&1; then
        stat -f '%z' "$path"
    else
        wc -c < "$path" | tr -d '[:space:]'
    fi
}

escape_json() {
    awk '
        BEGIN { ORS="" }
        {
            gsub(/\\/, "&&")
            gsub(/"/, "\\\"")
            gsub(/\r/, "\\r")
            gsub(/\t/, "\\t")
            if (NR > 1) printf "\\n"
            printf "%s", $0
        }
    ' <<< "$1"
}

validate_slug() {
    local flag="$1"
    local val="$2"
    if [[ ! "$val" =~ ^[A-Za-z0-9._-]*$ ]] || [[ "$val" == *".."* ]]; then
        echo "invalid value for $flag: '$val' (allowed: [A-Za-z0-9._-]* without '..')" >&2
        exit 1
    fi
}

resolve_existing_path() {
    local target="$1"
    if [ -d "$target" ]; then
        (cd -- "$target" && pwd -P)
    elif [ -e "$target" ]; then
        local dir base
        dir="$(dirname -- "$target")"
        base="$(basename -- "$target")"
        printf '%s/%s\n' "$(cd -- "$dir" && pwd -P)" "$base"
    else
        return 1
    fi
}

resolve_workspace_dir() {
    local input_dir="$1"

    if [ -d "$input_dir/src" ]; then
        resolve_existing_path "$input_dir"
        return
    fi

    if [ "$(basename -- "$input_dir")" = "src" ] && [ -d "$(dirname -- "$input_dir")" ]; then
        resolve_existing_path "$(dirname -- "$input_dir")"
        return
    fi

    resolve_existing_path "$input_dir"
}

yaml_get_scalar() {
    local file="$1"
    local key="$2"
    awk -v k="$key" '
        BEGIN { found = 0 }
        $0 ~ ("^" k "[[:space:]]*:") {
            val = $0
            sub("^" k "[[:space:]]*:[[:space:]]*", "", val)
            sub(/[[:space:]]+$/, "", val)
            if (val ~ /^".*"$/) {
                val = substr(val, 2, length(val) - 2)
                gsub(/\\"/, "\"", val)
                gsub(/\\\\/, "\\", val)
            } else if (val ~ /^'\''.*'\''$/) {
                val = substr(val, 2, length(val) - 2)
            } else {
                sub(/[[:space:]]+#.*$/, "", val)
                sub(/[[:space:]]+$/, "", val)
                if (val == "null" || val == "~") val = ""
            }
            print val
            found = 1
            exit
        }
    ' "$file"
}

yaml_get_description() {
    local file="$1"
    awk '
        BEGIN { in_block = 0; indent = -1; out = "" }
        !in_block && /^description[[:space:]]*:/ {
            val = $0
            sub(/^description[[:space:]]*:[[:space:]]*/, "", val)
            sub(/[[:space:]]+$/, "", val)
            if (val ~ /^[|>][-+0-9]*([[:space:]]*#.*)?$/) {
                in_block = 1
                next
            }
            if (val ~ /^".*"$/) {
                val = substr(val, 2, length(val) - 2)
                gsub(/\\"/, "\"", val)
                gsub(/\\\\/, "\\", val)
            } else if (val ~ /^'\''.*'\''$/) {
                val = substr(val, 2, length(val) - 2)
            } else {
                sub(/[[:space:]]+#.*$/, "", val)
                sub(/[[:space:]]+$/, "", val)
                if (val == "null" || val == "~") val = ""
            }
            printf "%s", val
            exit
        }
        in_block {
            if ($0 ~ /^[^[:space:]]/) {
                exit
            }
            if ($0 ~ /^[[:space:]]*$/) {
                if (indent >= 0) {
                    out = out "\n"
                }
                next
            }
            match($0, /^[[:space:]]+/)
            cur_indent = RLENGTH
            if (indent < 0) {
                indent = cur_indent
            }
            line = $0
            if (cur_indent >= indent) {
                line = substr($0, indent + 1)
            } else {
                sub(/^[[:space:]]+/, "", line)
            }
            if (out != "") {
                out = out "\n" line
            } else {
                out = line
            }
        }
        END {
            if (in_block) {
                sub(/\n+$/, "", out)
                printf "%s", out
            }
        }
    ' "$file"
}

build_info_json() {
    local file="$1"
    cat > "$file" <<EOF
{
  "version": "$(escape_json "$VERSION")",
  "min_version": "$(escape_json "$MIN_VERSION")",
  "arch": "$(escape_json "$ARCH")",
  "force": $FORCE
}
EOF
}

build_provenance_json() {
    local file="$1"
    local skip_build_json="false"
    if [ "$SKIP_BUILD" -eq 1 ]; then
        skip_build_json="true"
    fi
    local build_time_utc
    build_time_utc="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
    cat > "$file" <<EOF
{
  "origin": "$(escape_json "$ORIGIN")",
  "flavor": "$(escape_json "$FLAVOR")",
  "ota_version": "$(escape_json "$VERSION")",
  "min_version": "$(escape_json "$MIN_VERSION")",
  "arch": "$(escape_json "$ARCH")",
  "package_name": "$(escape_json "$PACKAGE_NAME")",
  "base_factory_version": "$(escape_json "$BASE_VERSION")",
  "git_branch": "$(escape_json "$GIT_BRANCH")",
  "git_commit": "$(escape_json "$GIT_COMMIT")",
  "git_dirty": $GIT_DIRTY,
  "build_time_utc": "$(escape_json "$build_time_utc")",
  "skip_build": $skip_build_json,
  "cmake_build_type": "$(escape_json "$CMAKE_BUILD_TYPE")",
  "capabilities": [
    "pure_lidar_docking",
    "global_relocalization",
    "nav2_v3",
    "v1.0.65_driver_parity"
  ]
}
EOF
}

sync_staged_release_info() {
    local staged_file="$1"
    local src_file="$WORKSPACE_DIR/src/robot_bringup/param/release_info.yaml"
    local sync_ver="v${VERSION#v}"
    local banner="[WK-S01-LiDAR | ${GIT_COMMIT} | base:${BASE_VERSION}]"
    local raw_desc=""

    if [ -n "$RELEASE_DESC" ]; then
        raw_desc="$RELEASE_DESC"
    elif [ -f "$staged_file" ]; then
        raw_desc="$(yaml_get_description "$staged_file")"
    elif [ -f "$src_file" ]; then
        raw_desc="$(yaml_get_description "$src_file")"
    fi

    # Strip any prior [WK-S01-LiDAR | ...] banner for idempotency
    local body_desc
    body_desc="$(awk '
        NR == 1 {
            sub(/^[[:space:]]*\[WK-S01-LiDAR[[:space:]]*\|[^]]*\][[:space:]]*/, "")
        }
        {
            if (NR > 1) printf "\n"
            printf "%s", $0
        }
    ' <<< "$raw_desc")"

    local trimmed_check
    trimmed_check="$(printf '%s' "$body_desc" | tr -d '[:space:]')"
    if [ -z "$trimmed_check" ]; then
        body_desc="Custom S01 build (${FLAVOR:-standard})"
    fi

    local final_desc="${banner} ${body_desc}"
    local indented_desc
    indented_desc="$(awk '{ print "  " $0 }' <<< "$final_desc")"

    mkdir -p "$(dirname -- "$staged_file")"
    cat > "$staged_file" <<EOF
version: "$(escape_json "$sync_ver")"
commit: "$(escape_json "$GIT_COMMIT")"
branch_or_tag: "$(escape_json "$GIT_BRANCH")"
origin: "$(escape_json "$ORIGIN")"
flavor: "$(escape_json "$FLAVOR")"
base_factory_version: "$(escape_json "$BASE_VERSION")"
description: |
${indented_desc}
EOF

    if [ -f "$src_file" ] && ! cmp -s "$staged_file" "$src_file" >/dev/null 2>&1; then
        echo "[build_update_package] INFO: stamped staged release_info.yaml (src/robot_bringup/param/release_info.yaml differs and was left untouched)"
    else
        echo "[build_update_package] INFO: stamped staged release_info.yaml (version=$sync_ver)"
    fi
}

validate_release_info() {
    local staged_file="$1"
    if [ ! -f "$staged_file" ]; then
        if [ "$STRICT_RELEASE_INFO" -eq 1 ]; then
            echo "[build_update_package] ERROR: --strict-release-info set, but staged release_info.yaml not found: $staged_file" >&2
            exit 1
        fi
        return 0
    fi

    local rel_ver rel_desc norm_rel_ver norm_target_ver trimmed_desc
    rel_ver="$(yaml_get_scalar "$staged_file" "version")"
    rel_desc="$(yaml_get_description "$staged_file")"
    norm_rel_ver="${rel_ver#v}"
    norm_target_ver="${VERSION#v}"
    trimmed_desc="$(printf '%s' "$rel_desc" | tr -d '[:space:]')"

    local ver_ok=0
    if [ -n "$norm_rel_ver" ]; then
        if [ "$norm_rel_ver" = "$norm_target_ver" ]; then
            ver_ok=1
        elif [ -n "$FLAVOR" ] && [ "$norm_rel_ver" = "${norm_target_ver}-${FLAVOR}" ]; then
            ver_ok=1
        fi
    fi

    local failed=0
    if [ "$ver_ok" -ne 1 ]; then
        if [ "$STRICT_RELEASE_INFO" -eq 1 ]; then
            echo "[build_update_package] ERROR: staged release_info.yaml version '${rel_ver:-<empty>}' matches neither '${norm_target_ver}' nor '${norm_target_ver}${FLAVOR:+-${FLAVOR}}'" >&2
            failed=1
        else
            echo "[build_update_package] WARN: staged release_info.yaml version '${rel_ver:-<empty>}' matches neither '${norm_target_ver}' nor '${norm_target_ver}${FLAVOR:+-${FLAVOR}}' (use --sync-release-info to update staged copy)" >&2
        fi
    fi

    if [ -z "$trimmed_desc" ]; then
        if [ "$STRICT_RELEASE_INFO" -eq 1 ]; then
            echo "[build_update_package] ERROR: staged release_info.yaml has empty description (breaks /get_release_info)" >&2
            failed=1
        else
            echo "[build_update_package] WARN: staged release_info.yaml has empty description (breaks /get_release_info)" >&2
        fi
    fi

    if [ "$failed" -ne 0 ]; then
        exit 1
    fi
}

generate_checksum_file() {
    local root_dir="$1"
    local out_file="$2"
    local -a hash_cmd=()

    if command -v sha256sum >/dev/null 2>&1; then
        hash_cmd=(sha256sum)
    elif command -v shasum >/dev/null 2>&1; then
        hash_cmd=(shasum -a 256)
    else
        echo "required command not found: sha256sum (or shasum)" >&2
        exit 1
    fi

    (
        cd "$root_dir"
        if printf 'b\0a\0' | LC_ALL=C sort -z >/dev/null 2>&1; then
            find app config scripts -type f -print0 | LC_ALL=C sort -z | xargs -0 "${hash_cmd[@]}" > "$out_file"
        elif command -v python3 >/dev/null 2>&1; then
            python3 -c '
import os, sys
paths = []
for top in ("app", "config", "scripts"):
    for dirpath, _, filenames in os.walk(top):
        for fn in filenames:
            paths.append(os.path.join(dirpath, fn))
paths.sort()
if paths:
    sys.stdout.buffer.write(b"\0".join(p.encode("utf-8", "surrogateescape") for p in paths) + b"\0")
' | xargs -0 "${hash_cmd[@]}" > "$out_file"
        else
            find app config scripts -type f | LC_ALL=C sort | while IFS= read -r f; do
                "${hash_cmd[@]}" "$f"
            done > "$out_file"
        fi
    )
}

SOURCE_DIR=""
VERSION="$(date +%Y.%m.%d.%H%M%S)"
MIN_VERSION="0.0.0"
ARCH="$(normalize_arch "$(uname -m)")"
OUTPUT_DIR="$PWD/dist"
PACKAGE_NAME=""
CONFIG_DIR=""
SERVICE_NAME="ros_launch.service"
HEALTH_CHECK_COMMAND="systemctl is-active --quiet ros_launch.service"
FORCE="false"
COMPRESSOR="gzip"
SKIP_BUILD=0
CMAKE_BUILD_TYPE="$DEFAULT_CMAKE_BUILD_TYPE"
FLAVOR="$DEFAULT_FLAVOR"
ORIGIN="$DEFAULT_ORIGIN"
BASE_VERSION="$DEFAULT_BASE_VERSION"
STRICT_RELEASE_INFO=0
SYNC_RELEASE_INFO=0
RELEASE_DESC=""

if [ $# -eq 0 ]; then
    usage
    exit 0
fi

while [ $# -gt 0 ]; do
    case "$1" in
        --version)
            [ $# -ge 2 ] || { echo "missing value for --version" >&2; exit 1; }
            VERSION="$2"
            shift 2
            ;;
        --min-version)
            [ $# -ge 2 ] || { echo "missing value for --min-version" >&2; exit 1; }
            MIN_VERSION="$2"
            shift 2
            ;;
        --arch)
            [ $# -ge 2 ] || { echo "missing value for --arch" >&2; exit 1; }
            ARCH="$2"
            shift 2
            ;;
        --output-dir)
            [ $# -ge 2 ] || { echo "missing value for --output-dir" >&2; exit 1; }
            OUTPUT_DIR="$2"
            shift 2
            ;;
        --package-name)
            [ $# -ge 2 ] || { echo "missing value for --package-name" >&2; exit 1; }
            PACKAGE_NAME="$2"
            shift 2
            ;;
        --compressor)
            [ $# -ge 2 ] || { echo "missing value for --compressor" >&2; exit 1; }
            COMPRESSOR="$2"
            shift 2
            ;;
        --config-dir)
            [ $# -ge 2 ] || { echo "missing value for --config-dir" >&2; exit 1; }
            CONFIG_DIR="$2"
            shift 2
            ;;
        --service-name)
            [ $# -ge 2 ] || { echo "missing value for --service-name" >&2; exit 1; }
            SERVICE_NAME="$2"
            shift 2
            ;;
        --health-check-command)
            [ $# -ge 2 ] || { echo "missing value for --health-check-command" >&2; exit 1; }
            HEALTH_CHECK_COMMAND="$2"
            shift 2
            ;;
        --force)
            FORCE="true"
            shift
            ;;
        --skip-build)
            SKIP_BUILD=1
            shift
            ;;
        --cmake-build-type)
            [ $# -ge 2 ] || { echo "missing value for --cmake-build-type" >&2; exit 1; }
            CMAKE_BUILD_TYPE="$2"
            shift 2
            ;;
        --flavor)
            [ $# -ge 2 ] || { echo "missing value for --flavor" >&2; exit 1; }
            FLAVOR="$2"
            shift 2
            ;;
        --origin)
            [ $# -ge 2 ] || { echo "missing value for --origin" >&2; exit 1; }
            ORIGIN="$2"
            shift 2
            ;;
        --base-version)
            [ $# -ge 2 ] || { echo "missing value for --base-version" >&2; exit 1; }
            BASE_VERSION="$2"
            shift 2
            ;;
        --strict-release-info)
            STRICT_RELEASE_INFO=1
            shift
            ;;
        --sync-release-info)
            SYNC_RELEASE_INFO=1
            shift
            ;;
        --release-desc)
            [ $# -ge 2 ] || { echo "missing value for --release-desc" >&2; exit 1; }
            RELEASE_DESC="$2"
            shift 2
            ;;
        --help|-h)
            usage
            exit 0
            ;;
        -*)
            echo "unknown option: $1" >&2
            usage >&2
            exit 1
            ;;
        *)
            if [ -z "$SOURCE_DIR" ]; then
                SOURCE_DIR="$1"
                shift
            else
                echo "unexpected argument: $1" >&2
                usage >&2
                exit 1
            fi
            ;;
    esac
done

if [ -z "$SOURCE_DIR" ]; then
    echo "missing <ros_workspace_or_src_dir>" >&2
    usage >&2
    exit 1
fi

validate_slug "--flavor" "$FLAVOR"
validate_slug "--origin" "$ORIGIN"
validate_slug "--base-version" "$BASE_VERSION"

if [[ "$VERSION" =~ [^0-9.] ]]; then
    echo "[build_update_package] WARN: version '$VERSION' contains non-numeric characters; ota_agent expects dotted numeric versions (e.g. 1.0.66)" >&2
fi

require_command tar
require_sha256_tool
require_command cp
require_command find
require_command awk
if [ "$SKIP_BUILD" -eq 0 ]; then
    require_command colcon
fi

if [ ! -d "$SOURCE_DIR" ]; then
    echo "source directory not found: $SOURCE_DIR" >&2
    exit 1
fi
SOURCE_DIR=$(resolve_existing_path "$SOURCE_DIR")

WORKSPACE_DIR=$(resolve_workspace_dir "$SOURCE_DIR")
INSTALL_DIR="$WORKSPACE_DIR/install"

if [ ! -d "$WORKSPACE_DIR" ]; then
    echo "workspace directory not found: $WORKSPACE_DIR" >&2
    exit 1
fi

ensure_template "$TEMPLATE_DIR/scripts/pre_install.sh"
ensure_template "$TEMPLATE_DIR/scripts/post_install.sh"
ensure_template "$TEMPLATE_DIR/scripts/rollback.sh"
ensure_template "$TEMPLATE_DIR/app/scripts/ros_launch.service"

if [ -n "$CONFIG_DIR" ]; then
    if [ ! -d "$CONFIG_DIR" ]; then
        echo "config directory not found: $CONFIG_DIR" >&2
        exit 1
    fi
    CONFIG_DIR=$(resolve_existing_path "$CONFIG_DIR")
fi

mkdir -p "$OUTPUT_DIR"
OUTPUT_DIR=$(resolve_existing_path "$OUTPUT_DIR")

# Map compressor -> (tar_flag, file_extension, required_command)
case "$COMPRESSOR" in
    gzip)
        COMPRESS_TAR_FLAG="-z"
        COMPRESS_EXT="tar.gz"
        ;;
    xz)
        COMPRESS_TAR_FLAG="-J"
        COMPRESS_EXT="tar.xz"
        require_command xz
        ;;
    zstd)
        COMPRESS_TAR_FLAG="--zstd"
        COMPRESS_EXT="tar.zst"
        require_command zstd
        ;;
    *)
        echo "unsupported --compressor: $COMPRESSOR (expected gzip|xz|zstd)" >&2
        exit 1
        ;;
esac

ARTIFACT_STEM="${FLAVOR:+${FLAVOR}_}${VERSION}"
if [ -z "$PACKAGE_NAME" ]; then
    PACKAGE_NAME="update_package_${ARTIFACT_STEM}.${COMPRESS_EXT}"
fi

if [ "$SKIP_BUILD" -eq 1 ]; then
    echo "Skipping colcon build (--skip-build); packaging existing install/"
    echo "  workspace: $WORKSPACE_DIR"
    echo "  install_dir: $INSTALL_DIR"
    if [ ! -f "$INSTALL_DIR/setup.bash" ]; then
        echo "required install/setup.bash not found for --skip-build: $INSTALL_DIR/setup.bash" >&2
        exit 1
    fi
    if [ ! -f "$INSTALL_DIR/share/robot_bringup/script/ros2_robot_start.bash" ]; then
        echo "[build_update_package] WARN: $INSTALL_DIR/share/robot_bringup/script/ros2_robot_start.bash not found (verify merged install layout)" >&2
    fi
else
    if [ -z "${ROS_DISTRO:-}" ] && [ -f "/opt/ros/humble/setup.bash" ]; then
        echo "[build_update_package] Sourcing /opt/ros/humble/setup.bash"
        set +u
        # shellcheck disable=SC1091
        source "/opt/ros/humble/setup.bash"
        set -u
    fi

    if [ ! -f "$INSTALL_DIR/setup.bash" ]; then
        for ignored_pkg in "src/aid-ros-driver/COLCON_IGNORE" "src/cartographer_ros/COLCON_IGNORE"; do
            if [ -e "$WORKSPACE_DIR/$ignored_pkg" ]; then
                echo "[build_update_package] WARN: $ignored_pkg exists while $INSTALL_DIR/setup.bash is missing — built install/ may be missing core drivers or SLAM!" >&2
            fi
        done
    fi

    COLCON_BASE_PATH="."
    if [ -d "$WORKSPACE_DIR/src" ]; then
        COLCON_BASE_PATH="src"
    fi

    echo "Building ROS workspace with colcon --base-paths $COLCON_BASE_PATH --merge-install (CMAKE_BUILD_TYPE=$CMAKE_BUILD_TYPE)"
    echo "  workspace: $WORKSPACE_DIR"
    (
        cd "$WORKSPACE_DIR"
        colcon build --base-paths "$COLCON_BASE_PATH" --merge-install --cmake-args "-DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}"
    )

    if [ ! -d "$INSTALL_DIR" ]; then
        echo "install directory not found after build: $INSTALL_DIR" >&2
        exit 1
    fi
fi

# Collect git provenance with graceful non-git fallback
GIT_BRANCH="unknown"
GIT_COMMIT="unknown"
GIT_DIRTY="false"
if command -v git >/dev/null 2>&1 && git -C "$WORKSPACE_DIR" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    GIT_COMMIT="$(git -C "$WORKSPACE_DIR" rev-parse --short HEAD 2>/dev/null || echo "unknown")"
    GIT_BRANCH="$(git -C "$WORKSPACE_DIR" symbolic-ref --short HEAD 2>/dev/null || git -C "$WORKSPACE_DIR" describe --tags --exact-match 2>/dev/null || echo "unknown")"
    if [ -n "$(git -C "$WORKSPACE_DIR" status --porcelain --untracked-files=no 2>/dev/null || true)" ]; then
        GIT_DIRTY="true"
    fi
fi

WORK_DIR=$(mktemp -d)
PACKAGE_ROOT="$WORK_DIR/update_package"
mkdir -p "$PACKAGE_ROOT/app" "$PACKAGE_ROOT/scripts" "$PACKAGE_ROOT/config"

trap 'rm -rf "$WORK_DIR"' EXIT

cp -a "$INSTALL_DIR" "$PACKAGE_ROOT/app/install"
mkdir -p "$PACKAGE_ROOT/app/scripts"
cp -a "$TEMPLATE_DIR/app/scripts/." "$PACKAGE_ROOT/app/scripts/"
cp -a "$TEMPLATE_DIR/scripts/." "$PACKAGE_ROOT/scripts/"

if [ -n "$CONFIG_DIR" ]; then
    cp -a "$CONFIG_DIR/." "$PACKAGE_ROOT/config/"
elif [ -d "$TEMPLATE_DIR/config" ]; then
    cp -a "$TEMPLATE_DIR/config/." "$PACKAGE_ROOT/config/" || true
fi

mkdir -p "$PACKAGE_ROOT/config" "$PACKAGE_ROOT/app/install/share/robot_bringup/param"

STAGED_RELEASE_INFO="$PACKAGE_ROOT/app/install/share/robot_bringup/param/release_info.yaml"
if [ "$SYNC_RELEASE_INFO" -eq 1 ]; then
    sync_staged_release_info "$STAGED_RELEASE_INFO"
fi
validate_release_info "$STAGED_RELEASE_INFO"

build_info_json "$PACKAGE_ROOT/info.json"
build_provenance_json "$PACKAGE_ROOT/config/ota_origin.json"
cp "$PACKAGE_ROOT/config/ota_origin.json" "$PACKAGE_ROOT/app/install/share/robot_bringup/param/ota_build_manifest.json"

if [ -d "$PACKAGE_ROOT/app/install/bin" ]; then
    chmod +x "$PACKAGE_ROOT/app/install/bin"/* 2>/dev/null || true
fi

generate_checksum_file "$PACKAGE_ROOT" "$PACKAGE_ROOT/checksum.txt"

PACKAGE_PATH="$OUTPUT_DIR/$PACKAGE_NAME"
(
    cd "$PACKAGE_ROOT"
    COPYFILE_DISABLE=1 tar $COMPRESS_TAR_FLAG -cf "$PACKAGE_PATH" .
)

PACKAGE_SHA256=$(sha256_file "$PACKAGE_PATH")
PACKAGE_SIZE=$(file_size "$PACKAGE_PATH")

cat <<EOF
Package created successfully.

Build metadata:
    workspace: $WORKSPACE_DIR
    install_dir: $INSTALL_DIR
    skip_build: $SKIP_BUILD
    cmake_build_type: $CMAKE_BUILD_TYPE
    origin: $ORIGIN
    flavor: ${FLAVOR:-<none>}
    base_version: $BASE_VERSION
    git_branch: $GIT_BRANCH
    git_commit: $GIT_COMMIT

Output package:
  $PACKAGE_PATH

Package metadata:
  version: $VERSION
  min_version: $MIN_VERSION
  arch: $ARCH
  force: $FORCE
  size: $PACKAGE_SIZE
  sha256: $PACKAGE_SHA256

Suggested OTA server manifest snippet:
{
  "version": "$(escape_json "$VERSION")",
  "min_version": "$(escape_json "$MIN_VERSION")",
  "arch": "$(escape_json "$ARCH")",
  "force": $FORCE,
  "package_url": "https://your-ota-server/path/$(escape_json "$PACKAGE_NAME")",
  "package_size": $PACKAGE_SIZE,
  "sha256": "$PACKAGE_SHA256",
  "health_check_command": "$(escape_json "$HEALTH_CHECK_COMMAND")"
}

Script reminder:
  service_name: $SERVICE_NAME
EOF
