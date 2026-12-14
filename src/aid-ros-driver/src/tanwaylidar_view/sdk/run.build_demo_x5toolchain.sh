#!/bin/bash

# 定义 zlib 和 Boost 的路径
ZLIB_ROOT=/your/path/to/zlib/build
BOOST_ROOT=/your/path/to/boost/build
TOOLCHAIN_FILE=/your/path/to/toolchain.cmake

DIR=$(cd "$(dirname "$0")";pwd)
echo "Project directory: ${DIR}"

# 清理并创建新的构建目录
rm -rf build_x5_run_demo
mkdir build_x5_run_demo
cd build_x5_run_demo

cmake \
    -DCMAKE_TOOLCHAIN_FILE=${TOOLCHAIN_FILE} \
    -DCMAKE_CXX_FLAGS="-I${ZLIB_ROOT}/include -I${BOOST_INCLUDE}" \
    -DBOOST_ROOT=${BOOST_ROOT} \
    -DBoost_INCLUDE_DIR=${BOOST_ROOT}/include \
    -DBoost_LIBRARY_DIR=${BOOST_ROOT}/lib \
    -DBoost_NO_SYSTEM_PATHS=ON \
    -DBoost_USE_STATIC_LIBS=ON \
    -DZLIB_ROOT=${ZLIB_ROOT} \
    -DZLIB_INCLUDE_DIR=${ZLIB_ROOT}/include \
    -DZLIB_LIBRARY=${ZLIB_ROOT}/lib/libz.a \
    ${DIR}

make -j8