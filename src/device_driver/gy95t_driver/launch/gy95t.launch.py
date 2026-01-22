from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('gy95t_driver')
    config_file = os.path.join(pkg_share, 'config', 'params.yaml')

    node = Node(
        package='gy95t_driver',
        executable='gy95t_node',
        name='gy95t_node',
        output='screen',
        parameters=[
            config_file,
        ],
        emulate_tty=True,
    )

    return LaunchDescription([

        node,
    ])
