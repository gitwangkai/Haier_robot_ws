@echo off
:: 保证中文输出不乱码
@chcp 65001 >nul

:: 获取当前脚本所在目录（即项目根目录）
cd /d %~dp0%

echo 当前路径: %cd%

:: 删除旧的 build 文件夹（如果存在）
if exist build (
    echo 删除旧的 build 文件夹...
    rmdir /s /q build >nul 2>&1
)

:: 创建 build 文件夹
echo 创建 build 文件夹...
mkdir build

:: 进入 build 文件夹
cd build

:: 设置 Visual Studio 构建环境（路径请根据实际安装修改）
echo 设置 Visual Studio 构建环境...
call "C:\Program Files (x86)\Microsoft Visual Studio\2019\Community\VC\Auxiliary\Build\vcvarsall.bat" x64

:: 使用 CMake 生成项目（指定源码在项目根目录）
echo 使用 CMake 生成项目...
cmake .. -G "Visual Studio 16 2019" -A x64

:: 检查是否生成了 .sln 文件
if not exist run_demo.sln (
    echo [错误] 没有生成 run_demo.sln，请检查 CMakeLists.txt 和当前路径。
    pause
    exit /b 1
)

:: 编译项目（Release x64）
echo 开始编译 Release x64 模式...
msbuild run_demo.sln /p:Configuration=Release /p:Platform=x64 /consoleloggerparameters:Summary;ErrorsOnly;NoItemAndPropertyList

:: 检查是否生成了可执行文件
if exist "Release\run_demo.exe" (
    echo.
    echo ============ 正在运行 run_demo ============
    echo.
    Release\run_demo.exe
) else (
    echo.
    echo 编译失败，未找到 Release\run_demo.exe
    echo 请检查 CMakeLists.txt 和代码是否有错误。
)

pause