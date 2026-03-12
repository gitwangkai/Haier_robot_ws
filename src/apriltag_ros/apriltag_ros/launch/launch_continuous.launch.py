import os
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node, SetParameter
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

PACKAGE_NAME = 'apriltag_ros'

def generate_launch_description():
    # Configs files
    config_file = os.path.join(get_package_share_directory(PACKAGE_NAME), "config", "params.yaml")
    tags_config_file = os.path.join(get_package_share_directory(PACKAGE_NAME), "config", "tags.yaml")

    # Launch arguments
    sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time', 
        default_value='false', 
        description='Parameter use_sim_time')

    # Launch arguments
    sim_time = LaunchConfiguration('use_sim_time')
    container = ComposableNodeContainer(
        name='image_proc_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='image_proc',
                plugin='image_proc::RectifyNode',
                name='rectify_node',
                parameters=[{
                    'use_sim_time': ParameterValue(sim_time, value_type=bool),
                    'interpolation': 1
                }],
                remappings=[
                    ('image', '/rear_camera/image_raw'),
                    ('camera_info', '/rear_camera/camera_info'),
                    ('image_rect', '/rear_camera/image_rect'),
                ]
            )
        ],
        output='screen',
    )
    # Nodes to launch
    node = Node(
        prefix=["taskset -c 3-7"],
        package=PACKAGE_NAME,
        executable='ContinuousDetector', # Other option SingleDetector
        arguments=['--ros-args', '--log-level', 'info'],
        parameters=[config_file, {'use_sim_time': ParameterValue(sim_time, value_type=bool)}],
        output="screen",
        emulate_tty=True,
    )

    return LaunchDescription([
        GroupAction(
            actions=[
                sim_time_arg,
                SetParameter("use_sim_time", sim_time),
                SetParameter("tags_yaml_path", tags_config_file),
                node,
                # container
                
            ]
        )
    ])
