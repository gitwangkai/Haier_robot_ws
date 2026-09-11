"""Start simulation and the local browser dashboard."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('s01_sim'))
    backend = LaunchConfiguration('backend')
    enable_nav2 = LaunchConfiguration('enable_nav2')
    headless_rendering = LaunchConfiguration('headless_rendering')
    full_resolution = LaunchConfiguration('full_resolution')
    enable_rgbd_smoke = LaunchConfiguration('enable_rgbd_smoke')
    stale_timeout_s = LaunchConfiguration('stale_timeout_s')
    sim_profile = LaunchConfiguration('sim_profile')
    sim_wrist_camera_mount = LaunchConfiguration('sim_wrist_camera_mount')
    enable_moveit = LaunchConfiguration('enable_moveit')
    return LaunchDescription([
        DeclareLaunchArgument('host', default_value='0.0.0.0', description='Host address for dashboard HTTP server to bind to'),
        DeclareLaunchArgument('port', default_value='8080'),
        DeclareLaunchArgument('stale_timeout_s', default_value='10.0', description='Stale threshold in seconds for sensor and camera streams (defaults to 10.0s for low-frequency GPU simulation)'),
        DeclareLaunchArgument('enable_nav2', default_value='false'),
        DeclareLaunchArgument('enable_moveit', default_value='false', description='Launch MoveIt 2 move_group node'),
        DeclareLaunchArgument('backend', default_value='mock', choices=['mock', 'fortress']),
        DeclareLaunchArgument('headless_rendering', default_value='true', description='Ignition Gazebo headless rendering for GPU'),
        DeclareLaunchArgument('full_resolution', default_value='false', description='High resolution camera rendering'),
        DeclareLaunchArgument('sim_profile', default_value='balanced', choices=['balanced', 'quality'], description='Performance profile (balanced: 10Hz, quality: 30Hz + shadows)'),
        DeclareLaunchArgument('sim_wrist_camera_mount', default_value='false', description='Use original hardware wrist-camera calibration by default; true enables the simulation-only unoccluded mount'),
        DeclareLaunchArgument('enable_rgbd_smoke', default_value='false', description='Enable world-fixed RGB-D camera for diagnostic rendering verification'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'sim.launch.py')),
            launch_arguments={
                'backend': backend,
                'headless_rendering': headless_rendering,
                'full_resolution': full_resolution,
                'sim_profile': sim_profile,
                'sim_wrist_camera_mount': sim_wrist_camera_mount,
                'enable_rgbd_smoke': enable_rgbd_smoke,
            }.items(),
            condition=UnlessCondition(enable_nav2),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'nav_sim.launch.py')),
            launch_arguments={
                'backend': backend,
                'headless_rendering': headless_rendering,
                'full_resolution': full_resolution,
                'sim_profile': sim_profile,
                'sim_wrist_camera_mount': sim_wrist_camera_mount,
                'enable_rgbd_smoke': enable_rgbd_smoke,
            }.items(),
            condition=IfCondition(enable_nav2),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'moveit.launch.py')),
            launch_arguments={
                'backend': backend,
                'use_sim_time': 'true',
                'sim_wrist_camera_mount': sim_wrist_camera_mount,
            }.items(),
            condition=IfCondition(enable_moveit),
        ),
        Node(
            package='s01_sim', executable='dashboard.py', name='browser_dashboard',
            parameters=[
                {'host': ParameterValue(LaunchConfiguration('host'), value_type=str)},
                {'port': ParameterValue(LaunchConfiguration('port'), value_type=int)},
                {'stale_timeout_s': ParameterValue(LaunchConfiguration('stale_timeout_s'), value_type=float)},
            ],
            output='screen',
        ),
    ])
