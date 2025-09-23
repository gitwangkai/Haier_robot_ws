import launch
import os
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

def generate_launch_description():

    imu_params_dir = os.path.join(
        get_package_share_directory('dm_imu_can'), 'config')
    config_filepath = os.path.join(
        imu_params_dir, 'params.yaml')

        # Define the ros2can_bridge node
    ros2can_bridge_node = Node(
        package='ros2socketcan_bridge',
        executable='ros2can_bridge',
        name = "ros2can0_bridge",
        prefix=["taskset -c 7"],
        output='screen',
        parameters=[config_filepath]
    )

    dm_imu1_can_node =  Node(
            package="dm_imu_can",
            executable="dm_imu_can_node",
            name="dm_imu1_can_node",
            output="screen",
            prefix=["taskset -c 4,5"],
            parameters=[config_filepath]
        )
    dm_imu2_can_node =  Node(
            package="dm_imu_can",
            executable="dm_imu_can_node",
            name="dm_imu2_can_node",
            output="screen",
            prefix=["taskset -c 4,5"],
            parameters=[config_filepath]
        )
    return launch.LaunchDescription([
        # ros2can_bridge_node,
        dm_imu1_can_node,
        dm_imu2_can_node
    ])
