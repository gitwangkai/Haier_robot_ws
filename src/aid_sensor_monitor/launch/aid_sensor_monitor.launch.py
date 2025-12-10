import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config_path = os.path.join(
        get_package_share_directory('aid_sensor_monitor'),
        'config',
        'config.yaml'
    )

    node = Node(
        package='aid_sensor_monitor',
        executable='aid_sensor_monitor_node',
        name='aid_sensor_monitor_node',
        parameters=[
            config_path
        ],
        output='screen'
    )

    return LaunchDescription([
        node
    ])
