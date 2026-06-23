import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('arm_action_test')
    default_url = 'http://127.0.0.1:8082'

    return LaunchDescription([
        DeclareLaunchArgument(
            'server_url', default_value=default_url,
            description='hair_arm_control Web 控制接口 SocketIO 地址'),
        DeclareLaunchArgument(
            'timeout', default_value='10.0',
            description='SocketIO 通信超时(秒)'),
        DeclareLaunchArgument(
            'auto_connect', default_value='true',
            description='是否自动连接'),

        Node(
            package='arm_action_test',
            executable='arm_test_node',
            name='arm_test_node',
            output='screen',
            parameters=[{
                'server_url': LaunchConfiguration('server_url'),
                'timeout': LaunchConfiguration('timeout'),
                'auto_connect': LaunchConfiguration('auto_connect'),
            }],
            emulate_tty=True,
        ),
    ])
