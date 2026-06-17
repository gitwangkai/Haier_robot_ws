#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
fish_driver_node.launch.py  —  启动 C++ 硬件驱动节点

对应原 Python hair_arm_control 中 fish_driver_node 的启动配置。
本文件为纯 ROS 2 launch 文件，不依赖 conda/Python SDK。

用法:
    ros2 launch haier_opt_driver fish_driver_node.launch.py
    ros2 launch haier_opt_driver fish_driver_node.launch.py simulation:=true
    # 其余参数 (IP/串口/增益等) 请直接修改 config/fish_driver_node.yaml
"""

import os
import platform
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ── 包路径 ──
    pkg_share = get_package_share_directory('haier_opt_driver')
    default_config = os.path.join(pkg_share, 'config', 'fish_driver_node.yaml')

    # ── 架构检测 ──
    arch = platform.machine().lower()
    is_aarch64 = 'aarch64' in arch or arch.startswith('arm')

    # ── 声明可覆盖的 launch 参数 ──
    config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='fish_driver_node 参数 YAML 文件路径'
    )

    # 仅仿真参数通过 launch 命令行覆盖，其余参数统一走 config YAML
    sim_arg = DeclareLaunchArgument(
        'simulation',
        default_value='false' if is_aarch64 else 'true',
        description='仿真模式:true=不连接真实硬件 (x64默认true, ARM默认false)'
    )

    # ── 节点定义 ──
    # 在 ARM 平台使用 taskset 绑定 CPU 核心; x64 不做绑定
    if is_aarch64:
        prefix = 'taskset -c 3-7'
    else:
        prefix = ''

    fish_driver_node = Node(
        package='haier_opt_driver',
        executable='fish_driver_node',
        name='fish_driver_node',
        output='screen',
        prefix=prefix,
        parameters=[LaunchConfiguration('config_file'), {
            'simulation': LaunchConfiguration('simulation'),
        }],
        emulate_tty=True,
    )

    return LaunchDescription([
        config_arg,
        sim_arg,
        fish_driver_node,
    ])
