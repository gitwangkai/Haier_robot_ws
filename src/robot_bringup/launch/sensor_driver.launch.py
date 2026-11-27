#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    robot_bringup_launch_dir = os.path.join(
        get_package_share_directory('robot_bringup'), 'launch')

    imu_driver_pkg_dir = LaunchConfiguration(
        'imu_driver_pkg_dir',
        default=os.path.join(get_package_share_directory('gy95t_driver'), 'launch'))
    mcu_control_pkg_dir = LaunchConfiguration(
        'mcu_control_pkg_dir',
        default=os.path.join(get_package_share_directory('robot_bringup'), 'launch'))
    dm_motor_pkg_dir = LaunchConfiguration(
        'dm_motor_pkg_dir',
        default=os.path.join(get_package_share_directory('dm_motor'), 'launch'))
    uart_bms_pkg_dir = LaunchConfiguration(
        'uart_bms_pkg_dir', 
        default=os.path.join(get_package_share_directory('uart_bms'), 'launch'))
    hipnuc_imu_pkg_dir = LaunchConfiguration(
        'hipnuc_imu_pkg_dir',
        default=os.path.join(get_package_share_directory('hipnuc_imu'), 'launch'))
    ultrasonic_pkg_dir = LaunchConfiguration(
        'ultrasonic_pkg_dir',
        default=os.path.join(get_package_share_directory('uart_ultrasonics'), 'launch'))


    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    enable_depth_cameras = LaunchConfiguration('enable_depth_cameras', default='false')

    LDS_LAUNCH_FILE = '/udp_lidar.launch'
    lidar_pkg_dir = LaunchConfiguration(
        'lidar_pkg_dir',
        default=os.path.join(get_package_share_directory('bluesea2'), 'launch'))

    return LaunchDescription([
        DeclareLaunchArgument(
            'enable_depth_cameras',
            default_value='false',
            description='Enable aurora_1/aurora_2 depth camera drivers (true/false)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [robot_bringup_launch_dir, "/camera_rear.launch.py"]),
            launch_arguments={}.items(),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [robot_bringup_launch_dir, "/aurora930_multi_launch.py"]),
            launch_arguments={}.items(),
            condition=IfCondition(enable_depth_cameras),
        ),
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(
        #         [ThisLaunchFileDir(), '/robot_state_publisher.launch.py']),
        #     launch_arguments={}.items(),
        # ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([ultrasonic_pkg_dir, "/uart_ultrasonics.launch.py"]),
            launch_arguments={}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([mcu_control_pkg_dir, "/mcu_control.launch.py"]),
            launch_arguments={}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([lidar_pkg_dir, LDS_LAUNCH_FILE]),
            launch_arguments={}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [robot_bringup_launch_dir, "/chassis_driver.launch.py"]),
            launch_arguments={}.items(),
        ),
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource([imu_driver_pkg_dir, "/gy95t.launch.py"]),
        #     launch_arguments={}.items(),
        # ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([hipnuc_imu_pkg_dir, "/hipnuc_imu.launch.py"]),
            launch_arguments={}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([dm_motor_pkg_dir, "/dm_motor.launch.py"]),
            launch_arguments={}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([uart_bms_pkg_dir, "/uart_bms.launch.py"]),
            launch_arguments={
                'serial_port': '/dev/tty_bms',
            }.items(),
        )
    ])
