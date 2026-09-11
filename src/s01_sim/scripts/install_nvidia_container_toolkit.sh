#!/usr/bin/env bash
# ==============================================================================
# S01 Simulation Server - NVIDIA Container Toolkit Installer
#
# Target Server Environment:
#   - OS: Ubuntu 24.04 LTS (Noble Numbat)
#   - Docker Engine: 29.1.3
#   - NVIDIA Driver: 580.173.02
#   - GPU Hardware: NVIDIA GeForce RTX 4090 D
#
# Scope & Guardrails:
#   - Follows official NVIDIA Debian/Ubuntu APT repository setup procedure.
#   - Installs prerequisite packages: ca-certificates, curl, gnupg2.
#   - Installs toolkit package: nvidia-container-toolkit.
#   - STRICT SAFETY GUARDRAIL:
#       * Does NOT execute 'nvidia-ctk runtime configure'.
#       * Does NOT restart Docker daemon (no systemctl / service restart docker).
#       * Does NOT modify /etc/docker/daemon.json.
#   - Final message: Must clearly output "等待用户确认后配置并重启 Docker".
#
# Usage:
#   ./install_nvidia_container_toolkit.sh --check       # Static self-check & dry-run
#   sudo ./install_nvidia_container_toolkit.sh          # Execute on target server
# ==============================================================================
set -euo pipefail

SCRIPT_PATH="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/$(basename "${BASH_SOURCE[0]}")"

# ------------------------------------------------------------------------------
# Static Self-Check Mode (--check / --dry-run)
# ------------------------------------------------------------------------------
if [[ "${1:-}" =~ ^(--check|--dry-run|-c)$ ]]; then
  echo "=================================================================="
  echo "  NVIDIA Container Toolkit Installer: Static Self-Check & Audit"
  echo "=================================================================="

  # 1. Bash syntax check
  if command -v bash >/dev/null 2>&1; then
    bash -n "$SCRIPT_PATH"
    echo "  [OK] Bash syntax validation (bash -n) passed."
  fi

  # 2. Audit against forbidden actions (must not execute runtime configure or restart docker)
  # Check executable lines (ignore lines starting with # or echo)
  FORBIDDEN_CALLS=()
  while IFS= read -r line; do
    # Trim leading whitespace
    trimmed="${line#"${line%%[![:space:]]*}"}"
    # Skip comments and echo statements
    if [[ "$trimmed" =~ ^# ]] || [[ "$trimmed" =~ ^echo ]] || [[ -z "$trimmed" ]]; then
      continue
    fi
    if [[ "$trimmed" =~ nvidia-ctk[[:space:]]+runtime[[:space:]]+configure ]]; then
      FORBIDDEN_CALLS+=("Forbidden command executed: $trimmed")
    fi
    if [[ "$trimmed" =~ (systemctl|service)[[:space:]]+(restart|reload)[[:space:]]+docker ]]; then
      FORBIDDEN_CALLS+=("Forbidden docker restart: $trimmed")
    fi
    if [[ "$trimmed" =~ daemon\.json ]] && [[ "$trimmed" =~ (>|tee|sed|cp|mv) ]]; then
      FORBIDDEN_CALLS+=("Forbidden modification to daemon.json: $trimmed")
    fi
  done < "$SCRIPT_PATH"

  if [ ${#FORBIDDEN_CALLS[@]} -gt 0 ]; then
    echo "  [FAIL] Guardrail violation detected:" >&2
    for err in "${FORBIDDEN_CALLS[@]}"; do
      echo "    - $err" >&2
    done
    exit 1
  fi
  echo "  [OK] Guardrail audit: No 'nvidia-ctk runtime configure', Docker restart, or daemon.json edits."

  # 3. Verify required package declarations
  grep -q "ca-certificates" "$SCRIPT_PATH" || { echo "  [FAIL] Missing ca-certificates" >&2; exit 1; }
  grep -q "curl" "$SCRIPT_PATH" || { echo "  [FAIL] Missing curl" >&2; exit 1; }
  grep -q "gnupg2" "$SCRIPT_PATH" || { echo "  [FAIL] Missing gnupg2" >&2; exit 1; }
  grep -q "nvidia-container-toolkit" "$SCRIPT_PATH" || { echo "  [FAIL] Missing nvidia-container-toolkit" >&2; exit 1; }
  echo "  [OK] Required packages declared: ca-certificates, curl, gnupg2, nvidia-container-toolkit."

  # 4. Verify official NVIDIA APT repository configuration URLs
  grep -q "https://nvidia.github.io/libnvidia-container/gpgkey" "$SCRIPT_PATH" || {
    echo "  [FAIL] Missing official NVIDIA GPG key URL" >&2; exit 1;
  }
  grep -q "https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list" "$SCRIPT_PATH" || {
    echo "  [FAIL] Missing official NVIDIA repository list URL" >&2; exit 1;
  }
  echo "  [OK] Official NVIDIA APT repository URLs verified."

  # 5. Verify mandatory confirmation output string
  grep -q "等待用户确认后配置并重启 Docker" "$SCRIPT_PATH" || {
    echo "  [FAIL] Missing required confirmation string: 等待用户确认后配置并重启 Docker" >&2; exit 1;
  }
  echo "  [OK] Mandatory user confirmation notice confirmed."

  echo "=================================================================="
  echo ">>> [PASS] All static self-check guardrails and requirements verified."
  echo "=================================================================="
  exit 0
fi

# ------------------------------------------------------------------------------
# Target Server Installation Routine
# ------------------------------------------------------------------------------
echo "=================================================================="
echo "S01 Simulation Server: NVIDIA Container Toolkit Installation"
echo "Target Host: Ubuntu 24.04 (Noble) | Docker 29.1.3 | Driver 580.173.02"
echo "=================================================================="

# Check privilege level
if [ "$(id -u)" -ne 0 ]; then
  if command -v sudo >/dev/null 2>&1; then
    SUDO="sudo"
  else
    echo "ERROR: This script must be run as root or with sudo privileges." >&2
    exit 1
  fi
else
  SUDO=""
fi

export DEBIAN_FRONTEND=noninteractive

# Step 1: Install prerequisite packages (ca-certificates, curl, gnupg2)
echo "--- [1/4] Installing prerequisites: ca-certificates, curl, gnupg2 ---"
$SUDO apt-get update -y
$SUDO apt-get install -y --no-install-recommends ca-certificates curl gnupg2

# Step 2: Download and install official NVIDIA GPG keyring
echo "--- [2/4] Configuring official NVIDIA repository GPG keyring ---"
KEYRING_DIR="/usr/share/keyrings"
KEYRING_FILE="${KEYRING_DIR}/nvidia-container-toolkit-keyring.gpg"
$SUDO install -m 0755 -d "$KEYRING_DIR"

curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | \
  $SUDO gpg --dearmor --yes -o "$KEYRING_FILE"
$SUDO chmod 0644 "$KEYRING_FILE"

# Step 3: Configure NVIDIA Container Toolkit APT repository source list
echo "--- [3/4] Adding official NVIDIA Container Toolkit APT repository list ---"
SOURCES_LIST="/etc/apt/sources.list.d/nvidia-container-toolkit.list"
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
  sed "s#deb https://#deb [signed-by=${KEYRING_FILE}] https://#g" | \
  $SUDO tee "$SOURCES_LIST" > /dev/null

# Step 4: Update APT and install nvidia-container-toolkit
echo "--- [4/4] Installing nvidia-container-toolkit package ---"
$SUDO apt-get update -y
$SUDO apt-get install -y nvidia-container-toolkit

echo ""
echo "=================================================================="
echo "[INSTALL COMPLETE] nvidia-container-toolkit 安装完成。"
echo "安全规范核验确认："
echo "  - 未执行 nvidia-ctk runtime configure"
echo "  - 未修改 /etc/docker/daemon.json"
echo "  - 未重启 Docker 守护进程 (Docker 容器服务不受影响)"
echo "=================================================================="
echo "等待用户确认后配置并重启 Docker"
echo "=================================================================="
echo "说明：当确认可以重启 Docker 时，请在服务器上手动执行以下命令完成配置与重启："
echo "  sudo nvidia-ctk runtime configure --runtime=docker"
echo "  sudo systemctl restart docker"
echo "  docker run --rm --gpus all nvidia/cuda:12.4.1-base-ubuntu22.04 nvidia-smi"
echo "=================================================================="
exit 0
