#!/usr/bin/env bash
set -e

# =========================
# 路径
# =========================
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
CONFIG_FILE="${1:-${SCRIPT_DIR}/conda_deps.conf}"

# =========================
# ARM 判断
# =========================
ARCH=$(uname -m)

if [[ "${ARCH}" != "aarch64" && "${ARCH}" != "arm64" ]]; then
    echo "==> Non-ARM (${ARCH}), skip conda deps"
    exit 0
fi

echo "==> ARM detected: ${ARCH}"

# =========================
# 防 CRLF
# =========================
if command -v sed >/dev/null 2>&1; then
    sed -i 's/\r$//' "${CONFIG_FILE}" 2>/dev/null || true
fi

# =========================
# 加载配置
# =========================
if [ ! -f "${CONFIG_FILE}" ]; then
    echo "==> Config not found: ${CONFIG_FILE}"
    exit 1
fi

source "${CONFIG_FILE}"

echo "==> Target conda env: ${CONDA_ENV}"

# =========================
# conda 初始化
# =========================
#CONDA_BASE="${HOME}/miniforge3"
if [ "$EUID" -eq 0 ]; then
    # site value; override with HAIER_CONDA_BASE (config/site_paths.yaml python.arm_conda_prefix)
    CONDA_BASE="${HAIER_CONDA_BASE:-${HOME}/miniforge3}"
else
    CONDA_BASE="${HOME}/miniforge3"
fi

if [ ! -f "${CONDA_BASE}/etc/profile.d/conda.sh" ]; then
    echo "==> Miniforge not found: ${CONDA_BASE}"
    exit 1
fi

source "${CONDA_BASE}/etc/profile.d/conda.sh"

# =========================
# 检查/创建环境
# =========================
if ! conda env list | awk '{print $1}' | grep -x "${CONDA_ENV}" >/dev/null; then
    echo "==> Conda env not found: ${CONDA_ENV}"
    echo "==> Creating env: ${CONDA_ENV}"

    conda create -y -n "${CONDA_ENV}" python=3.10
fi

# =========================
# 激活环境
# =========================
echo "==> Activating ${CONDA_ENV}"
conda activate "${CONDA_ENV}"

# =========================
# Conda packages
# =========================
echo "==> Checking conda packages..."

for pkg in ${CONDA_PACKAGES}; do
    if conda list | awk '{print $1}' | grep -x "${pkg%=*}" >/dev/null 2>&1; then
        echo "  [OK] ${pkg}"
    else
        echo "  [INSTALL conda-forge] ${pkg}"
        conda install -y -c conda-forge "${pkg}"
    fi
done

# =========================
# Pip packages
# =========================
echo "==> Checking pip packages..."

for pkg in ${PIP_PACKAGES}; do
    if python -m pip show "${pkg}" >/dev/null 2>&1; then
        echo "  [OK] ${pkg}"
    else
        echo "  [INSTALL pip] ${pkg}"
        python -m pip install "${pkg}"
    fi
done

# =========================
# 退出
# =========================
conda deactivate
echo "==> Installing PallasSDK..."

SDK_DIR="${SCRIPT_DIR}/PallasSDK"

if [ -d "${SDK_DIR}" ]; then
    # 删除旧的 .so 文件
    if [ -f "/usr/local/lib/PallasSDK.so" ]; then
        echo "aidlux" | sudo -S rm -f /usr/local/lib/PallasSDK.so
        echo "==> Removed old /usr/local/lib/PallasSDK.so"
    fi

    # 删除旧的 PallasSDK 文件夹
    if [ -d "/usr/local/lib/PallasSDK" ]; then
        echo "aidlux" | sudo -S rm -rf /usr/local/lib/PallasSDK
        echo "==> Removed old /usr/local/lib/PallasSDK/"
    fi

    # 拷贝新的 PallasSDK 文件夹
    echo "aidlux" | sudo -S cp -rf "${SDK_DIR}" /usr/local/lib/
    echo "aidlux" | sudo -S ldconfig
    echo "==> PallasSDK updated"
else
    echo "==> WARNING: PallasSDK folder not found at ${SDK_DIR}"
fi

echo "==> Done (env created/checked + deps installed)"
