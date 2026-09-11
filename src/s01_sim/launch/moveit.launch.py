"""Expose MoveGroup for the existing 7-joint CAD chains; connects to running simulation controllers."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def setup(context):
    share = Path(get_package_share_directory('s01_sim'))
    backend = LaunchConfiguration('backend').perform(context)
    sim_time_raw = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    sim_time = sim_time_raw if backend != 'mock' else False
    rviz_enabled = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    move_group_enabled = LaunchConfiguration('move_group').perform(context).lower() == 'true'
    sim_wrist_mount = LaunchConfiguration('sim_wrist_camera_mount').perform(context).lower()

    config = (MoveItConfigsBuilder('s01', package_name='s01_sim')
              .robot_description(file_path='urdf/s01.urdf.xacro', mappings={
                  'backend': backend,
                  'sim_wrist_camera_mount': sim_wrist_mount,
              })
              .robot_description_semantic(file_path='config/s01.srdf')
              .robot_description_kinematics(file_path='config/kinematics.yaml')
              .joint_limits(file_path='config/joint_limits.yaml')
              .trajectory_execution(file_path='config/moveit_controllers.yaml')
              .planning_pipelines(pipelines=['ompl'])
              .planning_scene_monitor(
                  # robot_state_publisher owns the public URDF topic.  Publishing
                  # MoveIt's independently-expanded Xacro on the same topic makes
                  # remote visualizers nondeterministically combine the wrong
                  # description with the simulation TF tree.
                  publish_robot_description=False,
                  publish_robot_description_semantic=False,
              )
              .to_moveit_configs())

    move_group_params = [
        config.to_dict(),
        {
            'use_sim_time': sim_time,
            'trajectory_execution.allowed_execution_duration_scaling': 2.0,
            'trajectory_execution.allowed_goal_duration_margin': 1.0,
            'publish_robot_description': False,
            'publish_robot_description_semantic': False,
        },
    ]
    nodes = []
    if move_group_enabled:
        nodes.append(
            Node(package='moveit_ros_move_group', executable='move_group', output='screen',
                 parameters=move_group_params)
        )
    if rviz_enabled:
        rviz_parameters = [
            config.to_dict(),
            config.robot_description,
            config.robot_description_semantic,
            config.robot_description_kinematics,
            config.planning_pipelines,
            {
                'use_sim_time': sim_time,
            },
        ]
        nodes.append(
            Node(
                package='rviz2',
                executable='rviz2',
                arguments=['-d', str(share / 'config' / 's01.rviz')],
                parameters=rviz_parameters,
                output='screen',
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('backend', default_value='fortress', choices=['mock', 'fortress']),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Launch RViz2 with s01.rviz configuration and MotionPlanning'),
        DeclareLaunchArgument('move_group', default_value='true',
                              description='Start move_group; set false when RViz connects to an existing server'),
        DeclareLaunchArgument('sim_wrist_camera_mount', default_value='false',
                              description='Original hardware wrist-camera calibration (set true only for the simulation-only unoccluded mount)'),
        OpaqueFunction(function=setup),
    ])
