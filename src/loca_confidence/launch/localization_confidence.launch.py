import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('localization_confidence')
    config_file = os.path.join(pkg_dir, 'config', 'localization_confidence.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='False')
    map_topic    = LaunchConfiguration('map_topic',    default='/map')
    scan_topic   = LaunchConfiguration('scan_topic',   default='scan_undistortion')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='False',
                              description='Use simulation clock if true'),
        DeclareLaunchArgument('map_topic',
                              default_value='/map',
                              description='OccupancyGrid map topic. Use /map (raw static map, values 0/100) '
                                          'NOT the inflated costmap. Costmap inflation causes false-positive hits.'),
        DeclareLaunchArgument('scan_topic',
                              default_value='scan_undistortion',
                              description='LaserScan topic (use the same topic as Cartographer)'),

        Node(
            package='localization_confidence',
            executable='localization_confidence_node',
            name='localization_confidence_node',
            output='screen',
            parameters=[
                config_file,
                {
                    'use_sim_time': use_sim_time,
                    'map_topic':    map_topic,
                    'scan_topic':   scan_topic,
                },
            ],
        ),
    ])
