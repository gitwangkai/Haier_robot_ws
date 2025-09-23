#!/bin/bash

function abspath() {
    # generate absolute path from relative path
    # $1     : relative filename
    # return : absolute path
    if [ -d "$1" ]; then
        # dir
        (cd "$1" || exit; pwd)
    elif [ -f "$1" ]; then
        # file
        if [[ $1 = /* ]]; then
            echo "$1"
        elif [[ $1 == */* ]]; then
            echo "$(cd "${1%/*}" || exit; pwd)/${1##*/}"
        else
            echo "$(pwd)/$1"
        fi
    fi
}

CRUX_DIR=$(abspath "..")


docker run\
    -it \
    --privileged \
    -e DISPLAY="$DISPLAY" \
    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    -e CYCLONEDDS_URI=/root/cyclonedds/cyclonedds.xml \
    -e LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    --network host \
    --device /dev/ttyHS2:/dev/ttyUSB0 \
    -v /etc/localtime:/etc/localtime \
    -v ./../src:/root/ros2_ws/src \
    -v ./../log:/root/ros2_ws/log \
    -v ./../build:/root/ros2_ws/build \
    aidlux/ros_arm64:haier_robot_driver \
    /bin/bash

