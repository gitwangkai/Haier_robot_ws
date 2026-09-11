#!/bin/bash
# ==============================================================================
# 海尔 S01 机器人 · 3D 动力学检视系统 (macOS 一键双击启动脚本)
# ==============================================================================

# 自动切换到当前脚本所在的工作区根目录
cd "$(dirname "$0")" || exit 1

# 检查系统 Python 环境
if command -v python3 &> /dev/null; then
    python3 launch_viewer.py
elif command -v python &> /dev/null; then
    python launch_viewer.py
else
    echo "=================================================================="
    echo "  ❌ [错误] 未检测到系统 Python 环境！"
    echo "  请安装 Python 3 或检查系统环境变量 PATH。"
    echo "  下载地址: https://www.python.org/downloads/"
    echo "=================================================================="
    read -n 1 -s -r -p "按任意键退出..."
fi
