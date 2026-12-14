#!/bin/bash
DIR=$(cd "$(dirname "$0")";pwd)
echo "Project directory: ${DIR}"

if [ -d "${DIR}/build" ]; then
    echo "build文件夹存在，删除"
    rm -rf "${DIR}/build"
fi

mkdir build
cd build
cmake -Wno-dev ..
make
if [ $? -eq 0 ]; then
    echo "构建成功"
else
    echo "构建失败"
    exit 1
fi