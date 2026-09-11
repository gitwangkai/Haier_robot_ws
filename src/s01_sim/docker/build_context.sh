#!/usr/bin/env bash
# ==============================================================================
# S01 Simulation Docker Build Context Staging & Materialization Script
#
# Purpose:
#   Prepares an isolated Docker build context containing ONLY authorized packages:
#     - src/haier_robot_urdf
#     - src/aid_robot_msgs
#     - src/s01_sim
#     - src/rohand_lites_urdf_ros2 (MATERIALIZED from symlink via dereferencing)
#
# Constraints & Safety Guardrails:
#   - NEVER modifies the original host symlink src/rohand_lites_urdf_ros2.
#   - Strictly validates target directory:
#       * Explicitly rejects empty, root '/', workspace root '$WS_DIR',
#         workspace 'build' root '$WS_DIR/build', and arbitrary build subdirs.
#       * Only allows the exact dedicated directory '$WS_DIR/build/docker_context'
#         or no argument (which defaults to '$WS_DIR/build/docker_context').
#       * Strictly rejects all caller-supplied temporary targets, '--temp', and
#         all /tmp paths (even with s01 prefixes) with exit 1 before any rm/mkdir.
#       * Exits 1 immediately BEFORE any rm/mkdir if target is unauthorized.
#   - Guarantees zero dangling or absolute host symlinks inside the build context.
#   - Uses unified IMAGE_TAG (default: s01-sim:humble).
#   - Checks Docker daemon connectivity; exits with code 2 (BLOCKED) if daemon is unavailable.
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PKG_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
WS_DIR="$(cd "$PKG_DIR/../.." && pwd)"
IMAGE_TAG="${IMAGE_TAG:-s01-sim:humble}"

if [ $# -gt 1 ]; then
  echo "ERROR: Too many arguments ($#). build_context.sh accepts only the exact path '${WS_DIR}/build/docker_context' or no argument." >&2
  exit 1
fi

if [ $# -eq 1 ]; then
  RAW_TARGET="$1"
else
  RAW_TARGET="${WS_DIR}/build/docker_context"
fi

# ------------------------------------------------------------------------------
# Target Directory Safety Validation
# ------------------------------------------------------------------------------
validate_target_dir() {
  local target="$1"
  if [ -z "$target" ]; then
    echo "ERROR: Context directory path cannot be empty." >&2
    exit 1
  fi

  # Normalize path
  local abs_target
  if [[ "$target" = /* ]]; then
    abs_target="$target"
  else
    abs_target="$(pwd)/$target"
  fi

  # Strip trailing slashes
  while [ "$abs_target" != "/" ] && [[ "$abs_target" == */ ]]; do
    abs_target="${abs_target%/}"
  done

  local dedicated_context_dir="${WS_DIR}/build/docker_context"

  # Use python3 if available to normalize dot segments.  Do not resolve a
  # symlink here: an alias is not the one explicitly authorized target.
  if command -v python3 >/dev/null 2>&1; then
    local check_result
    check_result="$(python3 -c '
import os, sys

target = sys.argv[1]
ws_dir = sys.argv[2]
abs_target = os.path.abspath(target)
dedicated_dir = os.path.abspath(os.path.join(ws_dir, "build", "docker_context"))

# Reject any target that does not match the exact dedicated workspace directory.
# realpath deliberately is not used: a symlink which happens to point at this
# directory is still a caller-supplied alias and must be refused.
if abs_target == dedicated_dir:
    print(dedicated_dir)
    sys.exit(0)

print(f"FORBIDDEN: Target \"{target}\" is rejected. build_context.sh accepts ONLY the exact path \"{dedicated_dir}\" or no argument. Caller-supplied temporary directories and all /tmp paths (even with s01 prefixes) are strictly forbidden.")
sys.exit(1)
' "$abs_target" "$WS_DIR" 2>&1)" || {
      echo "ERROR: Target directory validation failed: $check_result" >&2
      exit 1
    }
    echo "$check_result"
    return 0
  fi

  # Fallback pure-bash validation if python3 is unavailable
  if [ "$abs_target" = "$dedicated_context_dir" ]; then
    echo "$abs_target"
    return 0
  fi

  echo "ERROR: Target directory '$abs_target' is rejected. build_context.sh accepts ONLY the exact path '$dedicated_context_dir' or no argument." >&2
  exit 1
}

CONTEXT_DIR="$(validate_target_dir "$RAW_TARGET")"
LOCK_DIR="${WS_DIR}/build/.s01_docker_context.lock"

# The context is intentionally a single fixed directory.  Serialise its
# cleanup/materialisation so a second invocation cannot delete it mid-copy.
mkdir -p "${WS_DIR}/build"
if ! mkdir "$LOCK_DIR" 2>/dev/null; then
  echo "ERROR: Docker context preparation is already running (lock: $LOCK_DIR). Retry after the active invocation finishes." >&2
  exit 3
fi
trap 'rmdir "$LOCK_DIR" 2>/dev/null || true' EXIT HUP INT TERM

echo "=================================================================="
echo "S01 Simulation Docker Build Context Preparer"
echo "Timestamp:   $(date -u +"%Y-%m-%dT%H:%M:%SZ")"
echo "Workspace:   $WS_DIR"
echo "Target:      $CONTEXT_DIR"
echo "Image Tag:   $IMAGE_TAG"
echo "=================================================================="

# 1. Safely prepare clean context directory
if [ -d "$CONTEXT_DIR" ]; then
  if command -v python3 >/dev/null 2>&1; then
    python3 -c 'import shutil, sys, os; shutil.rmtree(sys.argv[1], ignore_errors=True) if os.path.isdir(sys.argv[1]) else None' "$CONTEXT_DIR" 2>/dev/null || true
  fi
  if [ -d "$CONTEXT_DIR" ]; then
    rm -rf "$CONTEXT_DIR" 2>/dev/null || { sleep 0.1; rm -rf "$CONTEXT_DIR"; }
  fi
fi
mkdir -p "$CONTEXT_DIR/src"

# 2. Materialize authorized packages without mutating original sources
echo "--- [1/4] Materializing packages into isolated build context ---"

# haier_robot_urdf
echo "  -> Copying haier_robot_urdf..."
cp -rL "$WS_DIR/src/haier_robot_urdf" "$CONTEXT_DIR/src/haier_robot_urdf"

# aid_robot_msgs
echo "  -> Copying aid_robot_msgs..."
cp -rL "$WS_DIR/src/aid_robot_msgs" "$CONTEXT_DIR/src/aid_robot_msgs"

# s01_sim
echo "  -> Copying s01_sim..."
cp -rL "$WS_DIR/src/s01_sim" "$CONTEXT_DIR/src/s01_sim"

# rohand_lites_urdf_ros2 (DEREFERENCE symlink into real files/directories)
echo "  -> Materializing rohand_lites_urdf_ros2 (dereferencing symlink)..."
if [ -L "$WS_DIR/src/rohand_lites_urdf_ros2" ] || [ -d "$WS_DIR/src/rohand_lites_urdf_ros2" ]; then
  cp -rL "$WS_DIR/src/rohand_lites_urdf_ros2" "$CONTEXT_DIR/src/rohand_lites_urdf_ros2"
else
  echo "ERROR: src/rohand_lites_urdf_ros2 source not found!" >&2
  exit 1
fi

# Copy Dockerfile to context root
cp "$SCRIPT_DIR/Dockerfile" "$CONTEXT_DIR/Dockerfile"

# 3. Audit build context for symlink purity
echo "--- [2/4] Auditing build context for symlink purity ---"
if [ -L "$CONTEXT_DIR/src/rohand_lites_urdf_ros2" ]; then
  echo "ERROR: rohand_lites_urdf_ros2 is still a symlink in build context!" >&2
  exit 1
else
  echo "  [OK] rohand_lites_urdf_ros2 is a materialized directory."
fi

# Check for any lingering absolute or external symlinks
LINGERING_LINKS=$(find "$CONTEXT_DIR" -type l -print -quit || true)
if [ -n "$LINGERING_LINKS" ]; then
  echo "ERROR: Materialized build context still contains a symbolic link: $LINGERING_LINKS" >&2
  echo "ERROR: Refusing to use a context that could reference host files." >&2
  exit 1
fi

# Verify critical files exist as regular files
test -f "$CONTEXT_DIR/src/rohand_lites_urdf_ros2/package.xml"
test -f "$CONTEXT_DIR/src/haier_robot_urdf/package.xml"
test -f "$CONTEXT_DIR/src/aid_robot_msgs/package.xml"
test -f "$CONTEXT_DIR/src/s01_sim/package.xml"
echo "  [OK] All authorized package.xml manifests verified as regular files."

TOTAL_FILES=$(find "$CONTEXT_DIR" -type f | wc -l | tr -d ' ')
CONTEXT_SIZE=$(du -sh "$CONTEXT_DIR" | cut -f1)
echo "  [OK] Build context prepared: $TOTAL_FILES files, total size $CONTEXT_SIZE."

# 4. Check Docker daemon availability and attempt build if available
echo "--- [3/4] Checking Docker daemon connectivity ---"
if ! command -v docker >/dev/null 2>&1; then
  echo ">>> [BLOCKED] docker CLI not installed in host PATH."
  echo "Context prepared at: $CONTEXT_DIR"
  exit 2
fi

if ! docker info >/dev/null 2>&1; then
  echo ">>> [BLOCKED] Cannot connect to Docker daemon at unix:///var/run/docker.sock or user socket."
  echo "Docker build cannot proceed until Docker daemon is active."
  echo "Context is verified and ready for docker build: docker build -t '$IMAGE_TAG' -f '$CONTEXT_DIR/Dockerfile' '$CONTEXT_DIR'"
  exit 2
fi

echo "--- [4/4] Executing Docker build with materialized context ---"
docker build -t "$IMAGE_TAG" -f "$CONTEXT_DIR/Dockerfile" "$CONTEXT_DIR"
echo ">>> [PASS] Docker build completed successfully with tag $IMAGE_TAG."
exit 0
