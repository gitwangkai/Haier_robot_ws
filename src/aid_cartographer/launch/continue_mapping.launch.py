import os
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import ThisLaunchFileDir
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    bringup_dir = get_package_share_directory('robot_bringup')
    aid_cartographer_prefix = get_package_share_directory('aid_cartographer')
    cartographer_configuration_dir = os.path.join(
        get_package_prefix('cartographer_ros'), 'share', 'cartographer',
        'configuration_files')
    if not os.path.isdir(cartographer_configuration_dir):
        # isolated install: cartographer configuration files live under the
        # cartographer package's own prefix, not cartographer_ros's
        cartographer_configuration_dir = os.path.join(
            os.path.dirname(get_package_prefix('cartographer_ros')),
            'cartographer', 'share', 'cartographer', 'configuration_files')
    cartographer_config_dir = LaunchConfiguration('cartographer_config_dir', default=os.path.join(
                                                  aid_cartographer_prefix, 'config'))
    configuration_basename = LaunchConfiguration('configuration_basename',
                                                 default='aid_mapping.lua')
    load_state_filename = LaunchConfiguration('load_state_filename',
                                              default=os.path.join(bringup_dir, 'maps', 'default'))

    resolution = LaunchConfiguration('resolution', default='0.05')
    publish_period_sec = LaunchConfiguration('publish_period_sec', default='1.0')
    occupancy_grid_topic = LaunchConfiguration('occupancy_grid_topic', default='map')

    return LaunchDescription([
        SetEnvironmentVariable(
            'CARTOGRAPHER_CONFIGURATION_FILES_DIRECTORY',
            cartographer_configuration_dir),
        DeclareLaunchArgument(
            'cartographer_config_dir',
            default_value=cartographer_config_dir,
            description='Full path to config file to load'),
        DeclareLaunchArgument(
            'configuration_basename',
            default_value=configuration_basename,
            description='Name of lua file for cartographer'),
        DeclareLaunchArgument(
            'load_state_filename',
            default_value=load_state_filename,
            description='State filename prefix to resume mapping from'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value=use_sim_time,
            description='Use simulation (Gazebo) clock if true'),

        Node(
            prefix=['taskset -c 3-7'],
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=['-configuration_directory', cartographer_config_dir,
                       '-configuration_basename', configuration_basename,
                       '-load_state_filename', [load_state_filename, '.pbstream'],
                       '-load_frozen_state' , 'false',
                       '-start_trajectory_with_default_topics=false',
                       '--ros-args', '--log-level', 'WARN'],
            remappings=[('scan', 'scan_undistortion'),
                        ('imu', 'imu1/data'),
                        ('points2', 'aurora_2/points2_filted')],),

        DeclareLaunchArgument(
            'resolution',
            default_value=resolution,
            description='Resolution of a grid cell in the published occupancy grid'),

        DeclareLaunchArgument(
            'publish_period_sec',
            default_value=publish_period_sec,
            description='OccupancyGrid publishing period'),

        DeclareLaunchArgument(
            'occupancy_grid_topic',
            default_value=occupancy_grid_topic,
            description='OccupancyGrid topic used by the map renderer'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([ThisLaunchFileDir(), '/occupancy_grid.launch.py']),
            launch_arguments={'use_sim_time': use_sim_time, 'resolution': resolution,
                              'occupancy_grid_topic': occupancy_grid_topic,
                              'publish_period_sec': publish_period_sec}.items(),
        ),

        Node(
            package='robot_bringup',
            executable='cartographer_relocalization_bridge',
            output='screen',
            parameters=[{
                'configuration_directory': cartographer_config_dir,
                'configuration_basename': configuration_basename,
                'initialpose_topic': '/initialpose',
            }],
        ),
    ])
