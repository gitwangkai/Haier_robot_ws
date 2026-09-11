"""Simulation-only Nav2 bringup; it never starts hardware drivers."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


def generate_launch_description():
    share = Path(get_package_share_directory('s01_sim'))
    nav2_share = Path(get_package_share_directory('nav2_bringup'))
    backend = LaunchConfiguration('backend')
    headless_rendering = LaunchConfiguration('headless_rendering')
    full_resolution = LaunchConfiguration('full_resolution')
    enable_rgbd_smoke = LaunchConfiguration('enable_rgbd_smoke')
    sim_profile = LaunchConfiguration('sim_profile')
    sim_wrist_camera_mount = LaunchConfiguration('sim_wrist_camera_mount')
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch' / 'sim.launch.py')),
        launch_arguments={
            'backend': backend,
            'headless_rendering': headless_rendering,
            'full_resolution': full_resolution,
            'sim_profile': sim_profile,
            'sim_wrist_camera_mount': sim_wrist_camera_mount,
            'enable_rgbd_smoke': enable_rgbd_smoke,
        }.items())
    navigation = GroupAction(
        actions=[
            SetRemap(src='/cmd_vel', dst='/cmd_vel_nav'),
            SetRemap(src='cmd_vel', dst='/cmd_vel_nav'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(nav2_share / 'launch' / 'bringup_launch.py')),
                launch_arguments={
                    'use_sim_time': 'True', 'autostart': 'True', 'slam': 'False',
                    'map': str(share / 'worlds' / 'showroom.yaml'),
                    'params_file': str(share / 'config' / 'nav2_sim.yaml'),
                }.items()),
        ])
    arbitrator = Node(
        package='s01_sim',
        executable='cmd_vel_arbitrator.py',
        name='cmd_vel_arbitrator',
        parameters=[{
            'use_sim_time': True,
            'teleop_topic': '/cmd_vel_teleop',
            'nav_topic': '/cmd_vel_nav',
            'cmd_vel_out_topic': '/cmd_vel',
            'teleop_timeout_s': 0.5,
            'nav_timeout_s': 0.5,
            'publish_rate': 20.0,
        }],
        output='screen',
    )
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='fortress', choices=['mock', 'fortress']),
        DeclareLaunchArgument('headless_rendering', default_value='true'),
        DeclareLaunchArgument('full_resolution', default_value='false'),
        DeclareLaunchArgument('sim_profile', default_value='balanced', choices=['balanced', 'quality'],
                              description='Performance profile (balanced: 10Hz, quality: 30Hz + shadows)'),
        DeclareLaunchArgument('sim_wrist_camera_mount', default_value='false',
                              description='Original hardware wrist-camera calibration (set true only for the simulation-only unoccluded mount)'),
        DeclareLaunchArgument('enable_rgbd_smoke', default_value='false',
                              description='Enable world-fixed RGB-D camera for diagnostic rendering verification'),
        simulation, navigation, arbitrator,
    ])
