@echo off
chcp 65001 >nul
title 海尔 S01 机器人 · 3D 动力学检视系统

:: 切换到当前批处理脚本所在的工作区目录
cd /d "%~dp0"

echo ==================================================================
echo   🚀 正在检测运行环境并启动 3D 动力学检视系统...
echo ==================================================================

:: 优先检测 python
python --version >nul 2>&1
if %errorlevel% equ 0 (
    python launch_viewer.py
    goto end
)

:: 其次检测 py 启动器
py --version >nul 2>&1
if %errorlevel% equ 0 (
    py -3 launch_viewer.py
    goto end
)

:: 再次检测 python3
python3 --version >nul 2>&1
if %errorlevel% equ 0 (
    python3 launch_viewer.py
    goto end
)

echo.
echo ❌ [错误] 未在您的 Windows 系统中找到 Python 环境！
echo.
echo 解决方案：
echo 1. 请前往官网下载安装 Python 3 (https://www.python.org/downloads/)；
echo 2. 安装时请务必勾选 "Add python.exe to PATH"（将 Python 添加到系统环境变量）。
echo.
pause

:end
