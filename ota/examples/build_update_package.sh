#!/bin/bash
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
TEMPLATE_DIR="$SCRIPT_DIR/update_package"

usage() {
    cat <<'EOF'
Usage:
    ./examples/build_update_package.sh <ros_workspace_or_src_dir> [options]

Required:
    <ros_workspace_or_src_dir>     ROS2 workspace root or src directory

Options:
  --version <ver>                Package version, default: timestamp-based version
  --min-version <ver>            Minimum upgradable version, default: 0.0.0
  --arch <arch>                  Target arch, default: host arch normalized to arm64/x86_64
  --output-dir <dir>             Output directory, default: ./dist
  --package-name <name>          Output archive name, default: update_package_<version>.<ext>
  --compressor <gzip|xz|zstd>    Archive compressor, default: gzip (gzip=fast, xz=best ratio, zstd=balanced)
  --config-dir <dir>             Extra config directory copied into package/config
  --service-name <name>          Only printed in summary, default: ros_launch.service
  --health-check-command <cmd>   Only printed in summary for server manifest generation
  --force                        Set force=true in info.json
  --help                         Show this help message

Example:
    ./examples/build_update_package.sh ~/ws \
    --version 1.0.3 \
    --min-version 1.0.0 \
    --arch arm64 \
    --output-dir ./dist \
    --config-dir ./robot_config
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

build_info_json() {
    local file="$1"
    cat > "$file" <<EOF
{
  "version": "$VERSION",
  "min_version": "$MIN_VERSION",
  "arch": "$ARCH",
  "force": $FORCE
}
EOF
}

resolve_workspace_dir() {
    local input_dir="$1"

    if [ -d "$input_dir/src" ]; then
        realpath "$input_dir"
        return
    fi

    if [ "$(basename "$input_dir")" = "src" ] && [ -d "$(dirname "$input_dir")" ]; then
        realpath "$(dirname "$input_dir")"
        return
    fi

    realpath "$input_dir"
}

SOURCE_DIR="${1:-}"
if [ -z "$SOURCE_DIR" ] || [ "$SOURCE_DIR" = "--help" ] || [ "$SOURCE_DIR" = "-h" ]; then
    usage
    exit 0
fi
shift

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

while [ $# -gt 0 ]; do
    case "$1" in
        --version)
            VERSION="$2"
            shift 2
            ;;
        --min-version)
            MIN_VERSION="$2"
            shift 2
            ;;
        --arch)
            ARCH="$2"
            shift 2
            ;;
        --output-dir)
            OUTPUT_DIR="$2"
            shift 2
            ;;
        --package-name)
            PACKAGE_NAME="$2"
            shift 2
            ;;
        --compressor)
            COMPRESSOR="$2"
            shift 2
            ;;
        --config-dir)
            CONFIG_DIR="$2"
            shift 2
            ;;
        --service-name)
            SERVICE_NAME="$2"
            shift 2
            ;;
        --health-check-command)
            HEALTH_CHECK_COMMAND="$2"
            shift 2
            ;;
        --force)
            FORCE="true"
            shift
            ;;
        --help|-h)
            usage
            exit 0
            ;;
        *)
            echo "unknown option: $1" >&2
            usage >&2
            exit 1
            ;;
    esac
done

require_command tar
require_command sha256sum
require_command cp
require_command find
require_command colcon

SOURCE_DIR=$(realpath "$SOURCE_DIR")
if [ ! -d "$SOURCE_DIR" ]; then
    echo "source directory not found: $SOURCE_DIR" >&2
    exit 1
fi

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
    CONFIG_DIR=$(realpath "$CONFIG_DIR")
    if [ ! -d "$CONFIG_DIR" ]; then
        echo "config directory not found: $CONFIG_DIR" >&2
        exit 1
    fi
fi

mkdir -p "$OUTPUT_DIR"
OUTPUT_DIR=$(realpath "$OUTPUT_DIR")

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

if [ -z "$PACKAGE_NAME" ]; then
    PACKAGE_NAME="update_package_${VERSION}.${COMPRESS_EXT}"
fi

echo "Building ROS workspace with colcon --merge-install"
echo "  workspace: $WORKSPACE_DIR"
(
    cd "$WORKSPACE_DIR"
    colcon build --merge-install
)

if [ ! -d "$INSTALL_DIR" ]; then
    echo "install directory not found after build: $INSTALL_DIR" >&2
    exit 1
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

build_info_json "$PACKAGE_ROOT/info.json"

if [ -d "$PACKAGE_ROOT/app/install/bin" ]; then
    chmod +x "$PACKAGE_ROOT/app/install/bin"/* 2>/dev/null || true
fi

(
    cd "$PACKAGE_ROOT"
    find app config scripts -type f | LC_ALL=C sort | xargs sha256sum > checksum.txt
)

PACKAGE_PATH="$OUTPUT_DIR/$PACKAGE_NAME"
(
    cd "$PACKAGE_ROOT"
    tar $COMPRESS_TAR_FLAG -cf "$PACKAGE_PATH" .
)

PACKAGE_SHA256=$(sha256sum "$PACKAGE_PATH" | awk '{print $1}')
PACKAGE_SIZE=$(stat -c '%s' "$PACKAGE_PATH")

cat <<EOF
Package created successfully.

Build metadata:
    workspace: $WORKSPACE_DIR
    install_dir: $INSTALL_DIR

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
  "version": "$VERSION",
  "min_version": "$MIN_VERSION",
  "arch": "$ARCH",
  "force": $FORCE,
  "package_url": "https://your-ota-server/path/$PACKAGE_NAME",
  "package_size": $PACKAGE_SIZE,
  "sha256": "$PACKAGE_SHA256",
  "health_check_command": "$HEALTH_CHECK_COMMAND"
}

Script reminder:
  service_name: $SERVICE_NAME
EOF