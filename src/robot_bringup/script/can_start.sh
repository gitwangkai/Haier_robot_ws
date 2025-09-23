#!/bin/bash

# 定义 CAN 接口名称
INTERFACE="can1"

# 1. 关闭接口（如果已启动）
ip link set $INTERFACE down 2>/dev/null

# 2. 清空错误计数器（通过 sysfs 重置统计文件）

# echo 0 | sudo tee /sys/class/net/$INTERFACE/statistics/rx_errors >/dev/null
# echo 0 | sudo tee /sys/class/net/$INTERFACE/statistics/tx_errors >/dev/null

# 3. 重新配置 CAN 接口（例如设置比特率 500000）
ip link set $INTERFACE type can bitrate 1000000

sleep 1

# 4. 启动接口
ip link set $INTERFACE up

# 验证错误计数器状态
echo -e "\n当前错误计数器状态："
ip -details -statistics link show $INTERFACE 
