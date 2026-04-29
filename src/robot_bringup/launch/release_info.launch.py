import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    yaml_path = os.path.join(
        get_package_share_directory('robot_bringup'),
        'param',
        'release_info.yaml'
    )

    return LaunchDescription([
        Node(
            package='robot_bringup',
            executable='release_info_server',
            name='release_info_server',
            parameters=[{'yaml_path': yaml_path}],
            output='screen'
        )
    ])
