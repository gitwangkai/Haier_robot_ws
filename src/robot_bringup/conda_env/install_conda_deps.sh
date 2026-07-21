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
CONDA_BASE="${HOME}/miniforge3"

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
echo "==> Installing PallasSDK.so..."

SDK_FILE="${SCRIPT_DIR}/PallasSDK.so"

if [ -f "${SDK_FILE}" ]; then
    echo "aidlux" | sudo -S cp -f "${SDK_FILE}" /usr/local/lib/PallasSDK.so
    echo "aidlux" | sudo -S ldconfig
    echo "==> PallasSDK.so updated"
else
    echo "==> WARNING: PallasSDK.so not found"
fi

echo "==> Done (env created/checked + deps installed)"