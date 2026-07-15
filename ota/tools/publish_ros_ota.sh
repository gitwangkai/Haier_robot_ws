#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

DEFAULT_BUILD_SCRIPT="${REPO_ROOT}/examples/build_update_package.sh"
DEFAULT_UPLOADER="${REPO_ROOT}/tools/ajx_upload_ros_ota_arm64"
DEFAULT_OUTPUT_DIR="${REPO_ROOT}/dist"
DEFAULT_MODEL="Sflare-H1-Home"
DEFAULT_CHANNEL="dev"
DEFAULT_ARCH="arm64"
DEFAULT_MIN_VERSION="0.0.0"
DEFAULT_HEALTH_CHECK_COMMAND="systemctl is-active --quiet ros_launch.service"
DEFAULT_UPLOAD_BASE_URL="https://s.xingchidongli.com/ota/ros"
DEFAULT_API_URL="https://api.xingchidongli.com/ota/ota/manger/ros_add"

BUILD_SCRIPT="${DEFAULT_BUILD_SCRIPT}"
UPLOADER="${DEFAULT_UPLOADER}"
OUTPUT_DIR="${DEFAULT_OUTPUT_DIR}"
MODEL="${DEFAULT_MODEL}"
CHANNEL="${DEFAULT_CHANNEL}"
ARCH="${DEFAULT_ARCH}"
MIN_VERSION="${DEFAULT_MIN_VERSION}"
HEALTH_CHECK_COMMAND="${DEFAULT_HEALTH_CHECK_COMMAND}"
UPLOAD_BASE_URL="${DEFAULT_UPLOAD_BASE_URL}"
API_URL="${DEFAULT_API_URL}"

ROS_WORKSPACE_DIR=""
VERSION=""
VER_PREFIX=""
PACKAGE_NAME=""
COMPRESSOR="gzip"
CONFIG_DIR=""
SERVICE_NAME="ros_launch.service"
SIGNATURE_MODE="sha256"
EXPLICIT_SIGNATURE=""
IS_FORCE="false"
DRY_RUN=0
SKIP_UPLOAD=0
SKIP_POST=0

usage() {
    cat <<EOF
Usage:
    ./tools/publish_ros_ota.sh <ros_workspace_or_src_dir> --version <ver> [options]

Description:
    Build OTA package from a ROS workspace source directory, upload it with ajx_upload_ros_ota_arm64,
  then POST the final metadata to the ros_add server API.

Required:
    <ros_workspace_or_src_dir>     ROS2 workspace root or src directory
  --version <ver>                OTA package version without prefix, e.g. 1.0.5

Options:
  --min-version <ver>            Minimum upgradable version, default: ${DEFAULT_MIN_VERSION}
  --arch <arch>                  Package arch, default: ${DEFAULT_ARCH}
  --output-dir <dir>             Output directory, default: ${DEFAULT_OUTPUT_DIR}
  --package-name <name>          Tarball name, default: update_package_<version>.<ext>
  --compressor <gzip|xz|zstd>    Archive compressor (gzip=fast, xz=best ratio, zstd=balanced), default: gzip
  --config-dir <dir>             Extra config directory copied into package/config
  --model <name>                 API field model, default: ${DEFAULT_MODEL}
  --channel <name>               API field channel, default: ${DEFAULT_CHANNEL}
  --ver-prefix <prefix>          API version prefix, default: v
  --cmd <command>                API field cmd, default: ${DEFAULT_HEALTH_CHECK_COMMAND}
  --service-name <name>          Passed through to package builder summary, default: ros_launch.service
  --is-force                     Set package/API is_force=true
  --signature <value>            Explicit signature value, default: sha256 digest
  --signature-mode <mode>        sha256 or explicit, default: sha256
  --upload-base-url <url>        Fallback URL base when uploader output has no URL
  --uploader <path>              Uploader binary path, default: ${DEFAULT_UPLOADER}
  --api-url <url>                ros_add API endpoint, default: ${DEFAULT_API_URL}
  --build-script <path>          Package build script, default: ${DEFAULT_BUILD_SCRIPT}
  --skip-upload                  Skip uploader and derive URL from --upload-base-url
  --skip-post                    Skip API POST and only generate payload file
  --dry-run                      Print commands and payload without upload/post side effects
  --help                         Show this help message

Examples:
    ./tools/publish_ros_ota.sh ~/haier-robot-ws \
    --version 1.0.5 \
    --min-version 1.0.0 \
    --arch arm64

    ./tools/publish_ros_ota.sh ~/haier-robot-ws \
    --version 1.0.5 \
    --dry-run
EOF
}

fail() {
    echo "[publish_ros_ota] $*" >&2
    exit 1
}

require_command() {
    local cmd="$1"
    command -v "$cmd" >/dev/null 2>&1 || fail "required command not found: $cmd"
}

resolve_path() {
    local target="$1"

    if command -v realpath >/dev/null 2>&1; then
        realpath -m -- "$target"
        return
    fi

    if command -v readlink >/dev/null 2>&1; then
        readlink -m -- "$target"
        return
    fi

    if [[ -d "$target" ]]; then
        (cd -- "$target" && pwd)
        return
    fi

    local parent
    parent="$(dirname -- "$target")"
    local name
    name="$(basename -- "$target")"
    (cd -- "$parent" && printf '%s/%s\n' "$(pwd)" "$name")
}

escape_json() {
    printf '%s' "$1" | sed ':a;N;$!ba;s/\\/\\\\/g;s/"/\\"/g;s/\n/\\n/g'
}

extract_last_url() {
    local text="$1"
    printf '%s\n' "$text" | grep -Eo 'https?://[^[:space:]"<>]+' | tail -n 1 || true
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --version)
            [[ $# -ge 2 ]] || fail "missing value for --version"
            VERSION="$2"
            shift 2
            ;;
        --min-version)
            [[ $# -ge 2 ]] || fail "missing value for --min-version"
            MIN_VERSION="$2"
            shift 2
            ;;
        --arch)
            [[ $# -ge 2 ]] || fail "missing value for --arch"
            ARCH="$2"
            shift 2
            ;;
        --output-dir)
            [[ $# -ge 2 ]] || fail "missing value for --output-dir"
            OUTPUT_DIR="$2"
            shift 2
            ;;
        --package-name)
            [[ $# -ge 2 ]] || fail "missing value for --package-name"
            PACKAGE_NAME="$2"
            shift 2
            ;;
        --compressor)
            [[ $# -ge 2 ]] || fail "missing value for --compressor"
            COMPRESSOR="$2"
            shift 2
            ;;
        --config-dir)
            [[ $# -ge 2 ]] || fail "missing value for --config-dir"
            CONFIG_DIR="$2"
            shift 2
            ;;
        --model)
            [[ $# -ge 2 ]] || fail "missing value for --model"
            MODEL="$2"
            shift 2
            ;;
        --channel)
            [[ $# -ge 2 ]] || fail "missing value for --channel"
            CHANNEL="$2"
            shift 2
            ;;
        --ver-prefix)
            [[ $# -ge 2 ]] || fail "missing value for --ver-prefix"
            VER_PREFIX="$2"
            shift 2
            ;;
        --cmd)
            [[ $# -ge 2 ]] || fail "missing value for --cmd"
            HEALTH_CHECK_COMMAND="$2"
            shift 2
            ;;
        --service-name)
            [[ $# -ge 2 ]] || fail "missing value for --service-name"
            SERVICE_NAME="$2"
            shift 2
            ;;
        --signature)
            [[ $# -ge 2 ]] || fail "missing value for --signature"
            SIGNATURE_MODE="explicit"
            EXPLICIT_SIGNATURE="$2"
            shift 2
            ;;
        --signature-mode)
            [[ $# -ge 2 ]] || fail "missing value for --signature-mode"
            SIGNATURE_MODE="$2"
            shift 2
            ;;
        --upload-base-url)
            [[ $# -ge 2 ]] || fail "missing value for --upload-base-url"
            UPLOAD_BASE_URL="$2"
            shift 2
            ;;
        --uploader)
            [[ $# -ge 2 ]] || fail "missing value for --uploader"
            UPLOADER="$2"
            shift 2
            ;;
        --api-url)
            [[ $# -ge 2 ]] || fail "missing value for --api-url"
            API_URL="$2"
            shift 2
            ;;
        --build-script)
            [[ $# -ge 2 ]] || fail "missing value for --build-script"
            BUILD_SCRIPT="$2"
            shift 2
            ;;
        --is-force)
            IS_FORCE="true"
            shift
            ;;
        --skip-upload)
            SKIP_UPLOAD=1
            shift
            ;;
        --skip-post)
            SKIP_POST=1
            shift
            ;;
        --dry-run)
            DRY_RUN=1
            shift
            ;;
        --help|-h)
            usage
            exit 0
            ;;
        -*)
            fail "unknown option: $1"
            ;;
        *)
            if [[ -z "$ROS_WORKSPACE_DIR" ]]; then
                ROS_WORKSPACE_DIR="$1"
                shift
            else
                fail "unexpected argument: $1"
            fi
            ;;
    esac
done

[[ -n "$ROS_WORKSPACE_DIR" ]] || fail "missing <ros_workspace_or_src_dir>"
[[ -n "$VERSION" ]] || fail "missing --version"

require_command sha256sum
require_command stat
require_command sed
require_command grep
require_command curl

BUILD_SCRIPT="$(resolve_path "$BUILD_SCRIPT")"
UPLOADER="$(resolve_path "$UPLOADER")"
ROS_WORKSPACE_DIR="$(resolve_path "$ROS_WORKSPACE_DIR")"
OUTPUT_DIR="$(resolve_path "$OUTPUT_DIR")"

[[ -x "$BUILD_SCRIPT" ]] || fail "build script is missing or not executable: $BUILD_SCRIPT"
[[ -d "$ROS_WORKSPACE_DIR" ]] || fail "workspace/source directory not found: $ROS_WORKSPACE_DIR"

if [[ $SKIP_UPLOAD -ne 1 ]]; then
    [[ -x "$UPLOADER" ]] || fail "uploader is missing or not executable: $UPLOADER"
fi

if [[ -n "$CONFIG_DIR" ]]; then
    CONFIG_DIR="$(resolve_path "$CONFIG_DIR")"
    [[ -d "$CONFIG_DIR" ]] || fail "config directory not found: $CONFIG_DIR"
fi

mkdir -p -- "$OUTPUT_DIR"

if [[ -z "$PACKAGE_NAME" ]]; then
    case "$COMPRESSOR" in
        gzip)  PACKAGE_EXT="tar.gz" ;;
        xz)    PACKAGE_EXT="tar.xz" ;;
        zstd)  PACKAGE_EXT="tar.zst" ;;
        *)     fail "unsupported --compressor: $COMPRESSOR (expected gzip|xz|zstd)" ;;
    esac
    PACKAGE_NAME="update_package_${VERSION}.${PACKAGE_EXT}"
fi

PACKAGE_PATH="${OUTPUT_DIR}/${PACKAGE_NAME}"
PAYLOAD_PATH="${OUTPUT_DIR}/ros_add_${VERSION}.json"
UPLOAD_LOG_PATH="${OUTPUT_DIR}/upload_${VERSION}.log"
POST_RESPONSE_PATH="${OUTPUT_DIR}/ros_add_${VERSION}.response.json"

BUILD_CMD=(
    "$BUILD_SCRIPT"
    "$ROS_WORKSPACE_DIR"
    --version "$VERSION"
    --min-version "$MIN_VERSION"
    --arch "$ARCH"
    --output-dir "$OUTPUT_DIR"
    --package-name "$PACKAGE_NAME"
    --compressor "$COMPRESSOR"
    --service-name "$SERVICE_NAME"
    --health-check-command "$HEALTH_CHECK_COMMAND"
)

if [[ -n "$CONFIG_DIR" ]]; then
    BUILD_CMD+=(--config-dir "$CONFIG_DIR")
fi

if [[ "$IS_FORCE" == "true" ]]; then
    BUILD_CMD+=(--force)
fi

echo "[publish_ros_ota] building package: ${PACKAGE_PATH}"
if [[ $DRY_RUN -eq 1 ]]; then
    printf '[publish_ros_ota] dry-run build command:'
    printf ' %q' "${BUILD_CMD[@]}"
    printf '\n'
fi
"${BUILD_CMD[@]}"

if [[ ! -f "$PACKAGE_PATH" ]]; then
    fail "package not found after build: $PACKAGE_PATH"
fi

PACKAGE_SHA256="$(sha256sum "$PACKAGE_PATH" | awk '{print $1}')"
PACKAGE_SIZE="$(stat -c '%s' "$PACKAGE_PATH")"

case "$SIGNATURE_MODE" in
    sha256)
        SIGNATURE="$PACKAGE_SHA256"
        ;;
    explicit)
        [[ -n "${EXPLICIT_SIGNATURE:-}" ]] || fail "--signature-mode explicit requires --signature"
        SIGNATURE="$EXPLICIT_SIGNATURE"
        ;;
    *)
        fail "unsupported --signature-mode: $SIGNATURE_MODE"
        ;;
esac

PACKAGE_URL=""
if [[ $SKIP_UPLOAD -eq 1 ]]; then
    PACKAGE_URL="${UPLOAD_BASE_URL%/}/${PACKAGE_NAME}"
    echo "[publish_ros_ota] skip upload enabled, using derived URL: ${PACKAGE_URL}"
elif [[ $DRY_RUN -eq 1 ]]; then
    PACKAGE_URL="${UPLOAD_BASE_URL%/}/${PACKAGE_NAME}"
    printf '[publish_ros_ota] dry-run uploader command:'
    printf ' %q' "$UPLOADER" "$PACKAGE_PATH"
    printf '\n'
    echo "[publish_ros_ota] dry-run derived URL: ${PACKAGE_URL}"
else
    echo "[publish_ros_ota] uploading package"
    UPLOAD_OUTPUT="$($UPLOADER "$PACKAGE_PATH" 2>&1 | tee "$UPLOAD_LOG_PATH")"
    PACKAGE_URL="$(extract_last_url "$UPLOAD_OUTPUT")"
    if [[ -z "$PACKAGE_URL" ]]; then
        PACKAGE_URL="${UPLOAD_BASE_URL%/}/${PACKAGE_NAME}"
        echo "[publish_ros_ota] uploader output did not contain a URL, fallback to: ${PACKAGE_URL}"
    fi
fi

VER_VALUE="${VER_PREFIX}${VERSION}"
PAYLOAD_CONTENT=$(cat <<EOF
{
  "model": "$(escape_json "$MODEL")",
  "ver": "$(escape_json "$VER_VALUE")",
  "channel": "$(escape_json "$CHANNEL")",
  "url": "$(escape_json "$PACKAGE_URL")",
  "size": ${PACKAGE_SIZE},
  "sha256": "$(escape_json "$PACKAGE_SHA256")",
  "signature": "$(escape_json "$SIGNATURE")",
  "cmd": "$(escape_json "$HEALTH_CHECK_COMMAND")",
  "is_force": ${IS_FORCE}
}
EOF
)

printf '%s\n' "$PAYLOAD_CONTENT" > "$PAYLOAD_PATH"
echo "[publish_ros_ota] payload written to: ${PAYLOAD_PATH}"

if [[ $SKIP_POST -eq 1 ]]; then
    echo "[publish_ros_ota] skip post enabled"
elif [[ $DRY_RUN -eq 1 ]]; then
    echo "[publish_ros_ota] dry-run skipping API POST"
else
    echo "[publish_ros_ota] posting metadata to server"
    API_RESPONSE=$(curl --silent --show-error --fail --location \
        --request POST "$API_URL" \
        --header 'Content-Type: application/json' \
        --data-binary @"$PAYLOAD_PATH")
    printf '%s\n' "$API_RESPONSE" > "$POST_RESPONSE_PATH"
    echo "[publish_ros_ota] server response written to: ${POST_RESPONSE_PATH}"
fi

cat <<EOF
[publish_ros_ota] completed
  package: $PACKAGE_PATH
  url: $PACKAGE_URL
  size: $PACKAGE_SIZE
  sha256: $PACKAGE_SHA256
  payload: $PAYLOAD_PATH
EOF

if [[ -f "$UPLOAD_LOG_PATH" ]]; then
    echo "  upload_log: $UPLOAD_LOG_PATH"
fi

if [[ -f "$POST_RESPONSE_PATH" ]]; then
    echo "  api_response: $POST_RESPONSE_PATH"
fi