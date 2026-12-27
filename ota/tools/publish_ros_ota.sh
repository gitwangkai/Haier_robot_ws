#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

DEFAULT_BUILD_SCRIPT="${REPO_ROOT}/examples/build_update_package.sh"
DEFAULT_UPLOADER="${REPO_ROOT}/tools/ajx_upload_ros_ota_arm64"
DEFAULT_OUTPUT_DIR="${REPO_ROOT}/dist"
DEFAULT_MODEL="Sflare-H1-Home"
DEFAULT_CHANNEL="xcdl"
DEFAULT_VER_PREFIX=""
DEFAULT_FLAVOR="wk-lidar"
DEFAULT_ORIGIN="wk-custom"
DEFAULT_BASE_VERSION="v1.0.65"
DEFAULT_CMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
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
VER_PREFIX="${DEFAULT_VER_PREFIX}"
PACKAGE_NAME=""
COMPRESSOR="gzip"
CONFIG_DIR=""
SERVICE_NAME="ros_launch.service"
SIGNATURE_MODE="sha256"
EXPLICIT_SIGNATURE=""
IS_FORCE="false"
SKIP_BUILD=0
CMAKE_BUILD_TYPE="${DEFAULT_CMAKE_BUILD_TYPE}"
FLAVOR="${DEFAULT_FLAVOR}"
ORIGIN="${DEFAULT_ORIGIN}"
BASE_VERSION="${DEFAULT_BASE_VERSION}"
STRICT_RELEASE_INFO=0
SYNC_RELEASE_INFO=0
RELEASE_DESC=""
PLAN_ONLY=0
DRY_RUN=0
SKIP_UPLOAD=0
SKIP_POST=0
ALLOW_OFFICIAL_FILENAME=0
ALLOW_OFFICIAL_PUBLISH=0

usage() {
    cat <<EOF
Usage:
    ./tools/publish_ros_ota.sh <ros_workspace_or_src_dir> --version <ver> [options]

Description:
    Build OTA package from a ROS workspace source directory, upload it with ajx_upload_ros_ota_arm64,
    then POST the final metadata to the ros_add server API.

Required:
    <ros_workspace_or_src_dir>     ROS2 workspace root or src directory
  --version <ver>                OTA package version without prefix, e.g. 1.0.66

Options:
  --min-version <ver>            Minimum upgradable version, default: ${DEFAULT_MIN_VERSION}
  --arch <arch>                  Package arch, default: ${DEFAULT_ARCH}
  --output-dir <dir>             Output directory, default: ${DEFAULT_OUTPUT_DIR}
  --package-name <name>          Tarball name, default: update_package_<flavor>_<version>.<ext> (or update_package_<version>.<ext> if --flavor "")
  --compressor <gzip|xz|zstd>    Archive compressor (gzip=fast, xz=best ratio, zstd=balanced), default: gzip
  --config-dir <dir>             Extra config directory copied into package/config
  --model <name>                 API field model, default: ${DEFAULT_MODEL}
  --channel <name>               API field channel, default: ${DEFAULT_CHANNEL}
  --ver-prefix <prefix>          API version prefix, default: "${DEFAULT_VER_PREFIX}" (pass --ver-prefix v if backend requires v-prefix)
  --cmd <command>                API field cmd, default: ${DEFAULT_HEALTH_CHECK_COMMAND}
  --service-name <name>          Passed through to package builder summary, default: ros_launch.service
  --is-force                     Set package/API is_force=true
  --skip-build                   Skip colcon build and package existing install/ directly
  --cmake-build-type <type>      Passed to build_update_package.sh, default: ${DEFAULT_CMAKE_BUILD_TYPE}
  --flavor <tag>                 Distinction flavor slug, default: ${DEFAULT_FLAVOR} (pass "" for legacy factory naming)
  --origin <tag>                 Build origin slug, default: ${DEFAULT_ORIGIN}
  --base-version <ver>           Factory base version recorded in provenance, default: ${DEFAULT_BASE_VERSION}
  --strict-release-info          Fail if staged release_info.yaml mismatches or has empty description
  --sync-release-info            Stamp staged release_info.yaml inside package only (never mutates src/)
  --release-desc <text>          Custom description body forwarded to --sync-release-info
  --signature <value>            Explicit signature value, default: sha256 digest
  --signature-mode <mode>        sha256 or explicit, default: sha256
  --upload-base-url <url>        Fallback URL base when uploader output has no URL
  --uploader <path>              Uploader binary path, default: ${DEFAULT_UPLOADER}
  --api-url <url>                ros_add API endpoint, default: ${DEFAULT_API_URL}
  --build-script <path>          Package build script, default: ${DEFAULT_BUILD_SCRIPT}
  --skip-upload                  Skip uploader and derive URL from --upload-base-url
  --skip-post                    Skip API POST and only generate payload file
  --dry-run                      Non-mutating preview: skips colcon build/upload/post and writes preview payload
  --plan-only                    Zero-disk-write dry-run: prints commands and preview payload to stdout only
  --allow-official-filename      Allow uploading bare update_package_<num>.tar.<ext> to official OSS
  --allow-official-publish       Allow uploading/POSTing official channels (dev|prod|release|stable) on xingchidongli.com
  --help                         Show this help message

Examples:
    ./tools/publish_ros_ota.sh ~/haier-robot-ws \
    --version 1.0.66 \
    --min-version 1.0.0 \
    --arch arm64 \
    --skip-build

    ./tools/publish_ros_ota.sh ~/haier-robot-ws \
    --version 1.0.66 \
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

require_sha256_tool() {
    if ! command -v sha256sum >/dev/null 2>&1 && ! command -v shasum >/dev/null 2>&1; then
        fail "required command not found: sha256sum (or shasum)"
    fi
}

sha256_file() {
    local path="$1"
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum "$path" | awk '{print $1}'
    elif command -v shasum >/dev/null 2>&1; then
        shasum -a 256 "$path" | awk '{print $1}'
    else
        fail "required command not found: sha256sum (or shasum)"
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

validate_slug() {
    local flag="$1"
    local val="$2"
    if [[ ! "$val" =~ ^[A-Za-z0-9._-]*$ ]] || [[ "$val" == *".."* ]]; then
        fail "invalid value for $flag: '$val' (allowed: [A-Za-z0-9._-]* without '..')"
    fi
}

resolve_path() {
    local target="$1"

    if command -v realpath >/dev/null 2>&1 && realpath -m -- / >/dev/null 2>&1; then
        realpath -m -- "$target"
        return
    fi

    if command -v readlink >/dev/null 2>&1 && readlink -m -- / >/dev/null 2>&1; then
        readlink -m -- "$target"
        return
    fi

    if [[ -d "$target" ]]; then
        (cd -- "$target" && pwd -P)
        return
    fi

    if [[ -e "$target" ]]; then
        local parent name
        parent="$(dirname -- "$target")"
        name="$(basename -- "$target")"
        printf '%s/%s\n' "$(cd -- "$parent" && pwd -P)" "$name"
        return
    fi

    local cur="$target"
    local suffix=""
    while [[ ! -d "$cur" ]]; do
        local base parent
        base="$(basename -- "$cur")"
        parent="$(dirname -- "$cur")"
        if [[ "$parent" == "$cur" ]]; then
            break
        fi
        suffix="${base}${suffix:+/${suffix}}"
        cur="$parent"
    done

    if [[ -d "$cur" ]]; then
        local base_abs
        base_abs="$(cd -- "$cur" && pwd -P)"
        if [[ "$base_abs" == "/" ]]; then
            printf '/%s\n' "$suffix"
        elif [[ -n "$suffix" ]]; then
            printf '%s/%s\n' "$base_abs" "$suffix"
        else
            printf '%s\n' "$base_abs"
        fi
    else
        printf '%s\n' "$target"
    fi
}

resolve_workspace_root() {
    local input_dir="$1"
    if [[ -d "$input_dir/src" ]]; then
        printf '%s\n' "$input_dir"
    elif [[ "$(basename -- "$input_dir")" == "src" && -d "$(dirname -- "$input_dir")" ]]; then
        dirname -- "$input_dir"
    else
        printf '%s\n' "$input_dir"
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
        --cmake-build-type)
            [[ $# -ge 2 ]] || fail "missing value for --cmake-build-type"
            CMAKE_BUILD_TYPE="$2"
            shift 2
            ;;
        --flavor)
            [[ $# -ge 2 ]] || fail "missing value for --flavor"
            FLAVOR="$2"
            shift 2
            ;;
        --origin)
            [[ $# -ge 2 ]] || fail "missing value for --origin"
            ORIGIN="$2"
            shift 2
            ;;
        --base-version)
            [[ $# -ge 2 ]] || fail "missing value for --base-version"
            BASE_VERSION="$2"
            shift 2
            ;;
        --release-desc)
            [[ $# -ge 2 ]] || fail "missing value for --release-desc"
            RELEASE_DESC="$2"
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
        --skip-build)
            SKIP_BUILD=1
            shift
            ;;
        --strict-release-info)
            STRICT_RELEASE_INFO=1
            shift
            ;;
        --sync-release-info)
            SYNC_RELEASE_INFO=1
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
        --plan-only)
            PLAN_ONLY=1
            shift
            ;;
        --allow-official-filename)
            ALLOW_OFFICIAL_FILENAME=1
            shift
            ;;
        --allow-official-publish)
            ALLOW_OFFICIAL_PUBLISH=1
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

validate_slug "--flavor" "$FLAVOR"
validate_slug "--origin" "$ORIGIN"
validate_slug "--base-version" "$BASE_VERSION"

require_sha256_tool
require_command awk
require_command grep

WILL_UPLOAD=0
WILL_POST=0
if [[ $DRY_RUN -eq 0 && $PLAN_ONLY -eq 0 ]]; then
    if [[ $SKIP_UPLOAD -eq 0 ]]; then
        WILL_UPLOAD=1
    fi
    if [[ $SKIP_POST -eq 0 ]]; then
        WILL_POST=1
    fi
fi

WOULD_UPLOAD=0
WOULD_POST=0
if [[ $SKIP_UPLOAD -eq 0 ]]; then
    WOULD_UPLOAD=1
fi
if [[ $SKIP_POST -eq 0 ]]; then
    WOULD_POST=1
fi

if [[ $WILL_POST -eq 1 ]]; then
    require_command curl
fi

BUILD_SCRIPT="$(resolve_path "$BUILD_SCRIPT")"
UPLOADER="$(resolve_path "$UPLOADER")"
DEFAULT_UPLOADER_RESOLVED="$(resolve_path "$DEFAULT_UPLOADER")"
ROS_WORKSPACE_DIR="$(resolve_path "$ROS_WORKSPACE_DIR")"
OUTPUT_DIR="$(resolve_path "$OUTPUT_DIR")"

[[ -x "$BUILD_SCRIPT" ]] || fail "build script is missing or not executable: $BUILD_SCRIPT"
[[ -d "$ROS_WORKSPACE_DIR" ]] || fail "workspace/source directory not found: $ROS_WORKSPACE_DIR"

if [[ $SKIP_UPLOAD -ne 1 ]]; then
    if [[ $DRY_RUN -eq 1 || $PLAN_ONLY -eq 1 ]]; then
        if [[ ! -x "$UPLOADER" ]]; then
            echo "[publish_ros_ota] WARN: uploader is missing or not executable: $UPLOADER (ignored in dry-run/plan-only)" >&2
        fi
    else
        [[ -x "$UPLOADER" ]] || fail "uploader is missing or not executable: $UPLOADER"
    fi
fi

if [[ -n "$CONFIG_DIR" ]]; then
    CONFIG_DIR="$(resolve_path "$CONFIG_DIR")"
    [[ -d "$CONFIG_DIR" ]] || fail "config directory not found: $CONFIG_DIR"
fi

ARTIFACT_STEM="${FLAVOR:+${FLAVOR}_}${VERSION}"
if [[ -z "$PACKAGE_NAME" ]]; then
    case "$COMPRESSOR" in
        gzip)  PACKAGE_EXT="tar.gz" ;;
        xz)    PACKAGE_EXT="tar.xz" ;;
        zstd)  PACKAGE_EXT="tar.zst" ;;
        *)     fail "unsupported --compressor: $COMPRESSOR (expected gzip|xz|zstd)" ;;
    esac
    PACKAGE_NAME="update_package_${ARTIFACT_STEM}.${PACKAGE_EXT}"
fi

VER_VALUE="${VER_PREFIX}${VERSION}"
if [[ "$VER_VALUE" == vv* ]]; then
    echo "[publish_ros_ota] WARN: computed API ver '$VER_VALUE' starts with 'vv' (check --ver-prefix '$VER_PREFIX' vs --version '$VERSION')" >&2
fi

PACKAGE_PATH="${OUTPUT_DIR}/${PACKAGE_NAME}"
PAYLOAD_PATH="${OUTPUT_DIR}/ros_add_${ARTIFACT_STEM}.json"
UPLOAD_LOG_PATH="${OUTPUT_DIR}/upload_${ARTIFACT_STEM}.log"
POST_RESPONSE_PATH="${OUTPUT_DIR}/ros_add_${ARTIFACT_STEM}.response.json"
DERIVED_PACKAGE_URL="${UPLOAD_BASE_URL%/}/${PACKAGE_NAME}"

# Anti-mispush interlock classification
IS_OFFICIAL_FILENAME=0
if [[ "$PACKAGE_NAME" =~ ^update_package_[0-9]+(\.[0-9]+)*\.tar\.(gz|xz|zst)$ ]]; then
    IS_OFFICIAL_FILENAME=1
fi

IS_OFFICIAL_OSS=0
if [[ "$UPLOADER" == "$DEFAULT_UPLOADER_RESOLVED" ]] || [[ "$UPLOAD_BASE_URL" =~ xingchidongli\.com ]]; then
    IS_OFFICIAL_OSS=1
fi

IS_OFFICIAL_API=0
if [[ "$API_URL" =~ xingchidongli\.com ]]; then
    IS_OFFICIAL_API=1
fi

IS_OFFICIAL_CHANNEL=0
if [[ "$MODEL" == "Sflare-H1-Home" ]]; then
    case "$CHANNEL" in
        dev|prod|release|stable)
            IS_OFFICIAL_CHANNEL=1
            ;;
    esac
fi

# Pre-flight target summary (always printed before build/remote actions)
cat <<EOF
[publish_ros_ota] target summary
  model: $MODEL
  channel: $CHANNEL
  ver: $VER_VALUE
  flavor: ${FLAVOR:-<none>}
  package_name: $PACKAGE_NAME
  url: $DERIVED_PACKAGE_URL
  api_url: $API_URL
EOF

# Guard #1: Official OSS filename overwrite protection
if [[ $WILL_UPLOAD -eq 1 && $IS_OFFICIAL_FILENAME -eq 1 && $IS_OFFICIAL_OSS -eq 1 && $ALLOW_OFFICIAL_FILENAME -eq 0 ]]; then
    fail "BLOCKED (Guard #1): uploading bare official filename '$PACKAGE_NAME' to official OSS risks overwriting factory release; keep --flavor (default: ${DEFAULT_FLAVOR}) or pass --allow-official-filename"
elif [[ ($DRY_RUN -eq 1 || $PLAN_ONLY -eq 1) && $WOULD_UPLOAD -eq 1 && $IS_OFFICIAL_FILENAME -eq 1 && $IS_OFFICIAL_OSS -eq 1 && $ALLOW_OFFICIAL_FILENAME -eq 0 ]]; then
    echo "[publish_ros_ota] WARN (Guard #1): bare official filename '$PACKAGE_NAME' would be blocked on real upload to official OSS without --allow-official-filename" >&2
fi

# Guard #2: Official cloud channel protection
if [[ $IS_OFFICIAL_CHANNEL -eq 1 && (($WILL_UPLOAD -eq 1 && $IS_OFFICIAL_OSS -eq 1) || ($WILL_POST -eq 1 && $IS_OFFICIAL_API -eq 1)) && $ALLOW_OFFICIAL_PUBLISH -eq 0 ]]; then
    fail "BLOCKED (Guard #2): publishing to official channel '${MODEL}/${CHANNEL}' on xingchidongli.com is blocked; use isolated channel (default: ${DEFAULT_CHANNEL}) or pass --allow-official-publish"
elif [[ ($DRY_RUN -eq 1 || $PLAN_ONLY -eq 1) && $IS_OFFICIAL_CHANNEL -eq 1 && (($WOULD_UPLOAD -eq 1 && $IS_OFFICIAL_OSS -eq 1) || ($WOULD_POST -eq 1 && $IS_OFFICIAL_API -eq 1)) && $ALLOW_OFFICIAL_PUBLISH -eq 0 ]]; then
    echo "[publish_ros_ota] WARN (Guard #2): publishing to official channel '${MODEL}/${CHANNEL}' on xingchidongli.com would be blocked on real run without --allow-official-publish" >&2
fi

ACTUAL_WORKSPACE_ROOT="$(resolve_workspace_root "$ROS_WORKSPACE_DIR")"
WORKSPACE_INSTALL_SETUP="${ACTUAL_WORKSPACE_ROOT}/install/setup.bash"

EFFECTIVE_SKIP_BUILD=$SKIP_BUILD
DRY_RUN_NO_BUILD=0

if [[ $PLAN_ONLY -eq 1 ]]; then
    if [[ $EFFECTIVE_SKIP_BUILD -eq 0 && -f "$WORKSPACE_INSTALL_SETUP" ]]; then
        EFFECTIVE_SKIP_BUILD=1
    fi
elif [[ $DRY_RUN -eq 1 ]]; then
    if [[ -f "$WORKSPACE_INSTALL_SETUP" ]]; then
        if [[ $EFFECTIVE_SKIP_BUILD -eq 0 ]]; then
            echo "[publish_ros_ota] dry-run: existing install/setup.bash detected; auto-enabling --skip-build to avoid mutating workspace"
            EFFECTIVE_SKIP_BUILD=1
        fi
    else
        echo "[publish_ros_ota] dry-run: install/setup.bash not found at ${WORKSPACE_INSTALL_SETUP}; skipping build to avoid mutating workspace"
        DRY_RUN_NO_BUILD=1
    fi
fi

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
    --cmake-build-type "$CMAKE_BUILD_TYPE"
    --flavor "$FLAVOR"
    --origin "$ORIGIN"
    --base-version "$BASE_VERSION"
)

if [[ -n "$CONFIG_DIR" ]]; then
    BUILD_CMD+=(--config-dir "$CONFIG_DIR")
fi

if [[ "$IS_FORCE" == "true" ]]; then
    BUILD_CMD+=(--force)
fi

if [[ $EFFECTIVE_SKIP_BUILD -eq 1 ]]; then
    BUILD_CMD+=(--skip-build)
fi

if [[ $STRICT_RELEASE_INFO -eq 1 ]]; then
    BUILD_CMD+=(--strict-release-info)
fi

if [[ $SYNC_RELEASE_INFO -eq 1 ]]; then
    BUILD_CMD+=(--sync-release-info)
fi

if [[ -n "$RELEASE_DESC" ]]; then
    BUILD_CMD+=(--release-desc "$RELEASE_DESC")
fi

render_payload() {
    local pkg_url="$1"
    local pkg_size="$2"
    local pkg_sha256="$3"
    local pkg_sig="$4"
    cat <<EOF
{
  "model": "$(escape_json "$MODEL")",
  "ver": "$(escape_json "$VER_VALUE")",
  "channel": "$(escape_json "$CHANNEL")",
  "url": "$(escape_json "$pkg_url")",
  "size": ${pkg_size},
  "sha256": "$(escape_json "$pkg_sha256")",
  "signature": "$(escape_json "$pkg_sig")",
  "cmd": "$(escape_json "$HEALTH_CHECK_COMMAND")",
  "is_force": ${IS_FORCE}
}
EOF
}

if [[ $PLAN_ONLY -eq 1 ]]; then
    printf '[publish_ros_ota] plan-only build command:'
    printf ' %q' "${BUILD_CMD[@]}"
    printf '\n'

    if [[ $SKIP_UPLOAD -eq 1 ]]; then
        echo "[publish_ros_ota] plan-only upload: skipped (--skip-upload)"
    else
        printf '[publish_ros_ota] plan-only uploader command:'
        printf ' %q' "$UPLOADER" "$PACKAGE_PATH"
        printf '\n'
    fi

    if [[ $SKIP_POST -eq 1 ]]; then
        echo "[publish_ros_ota] plan-only post: skipped (--skip-post)"
    else
        echo "[publish_ros_ota] plan-only post endpoint: ${API_URL}"
    fi

    PLAN_SHA256="<plan-only-not-built>"
    case "$SIGNATURE_MODE" in
        sha256)
            PLAN_SIG="$PLAN_SHA256"
            ;;
        explicit)
            [[ -n "${EXPLICIT_SIGNATURE:-}" ]] || fail "--signature-mode explicit requires --signature"
            PLAN_SIG="$EXPLICIT_SIGNATURE"
            ;;
        *)
            fail "unsupported --signature-mode: $SIGNATURE_MODE"
            ;;
    esac

    echo "[publish_ros_ota] plan-only preview payload (zero disk writes):"
    render_payload "$DERIVED_PACKAGE_URL" 0 "$PLAN_SHA256" "$PLAN_SIG"

    cat <<EOF
[publish_ros_ota] plan-only completed (zero files written)
  model: $MODEL
  channel: $CHANNEL
  ver: $VER_VALUE
  package: $PACKAGE_PATH
  url: $DERIVED_PACKAGE_URL
  payload: $PAYLOAD_PATH
EOF
    exit 0
fi

mkdir -p -- "$OUTPUT_DIR"

if [[ $DRY_RUN_NO_BUILD -eq 1 ]]; then
    printf '[publish_ros_ota] dry-run build command (skipped):'
    printf ' %q' "${BUILD_CMD[@]}"
    printf '\n'
    PACKAGE_SHA256="<dry-run-not-built>"
    PACKAGE_SIZE=0
else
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

    PACKAGE_SHA256="$(sha256_file "$PACKAGE_PATH")"
    PACKAGE_SIZE="$(file_size "$PACKAGE_PATH")"
fi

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
    PACKAGE_URL="$DERIVED_PACKAGE_URL"
    echo "[publish_ros_ota] skip upload enabled, using derived URL: ${PACKAGE_URL}"
elif [[ $DRY_RUN -eq 1 ]]; then
    PACKAGE_URL="$DERIVED_PACKAGE_URL"
    printf '[publish_ros_ota] dry-run uploader command:'
    printf ' %q' "$UPLOADER" "$PACKAGE_PATH"
    printf '\n'
    echo "[publish_ros_ota] dry-run derived URL: ${PACKAGE_URL}"
else
    echo "[publish_ros_ota] uploading package"
    UPLOAD_OUTPUT="$("$UPLOADER" "$PACKAGE_PATH" 2>&1 | tee "$UPLOAD_LOG_PATH")"
    PACKAGE_URL="$(extract_last_url "$UPLOAD_OUTPUT")"
    if [[ -z "$PACKAGE_URL" ]]; then
        PACKAGE_URL="$DERIVED_PACKAGE_URL"
        echo "[publish_ros_ota] uploader output did not contain a URL, fallback to: ${PACKAGE_URL}"
    fi
fi

PAYLOAD_CONTENT="$(render_payload "$PACKAGE_URL" "$PACKAGE_SIZE" "$PACKAGE_SHA256" "$SIGNATURE")"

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
  model: $MODEL
  channel: $CHANNEL
  ver: $VER_VALUE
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
