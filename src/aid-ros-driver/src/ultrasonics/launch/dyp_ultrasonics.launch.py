import launch
import os
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression

def generate_launch_description():
    # 使用正确的包名
    ultrasonics_pkg_dir = get_package_share_directory('ultrasonics_can')
    
    #config_filepath = LaunchConfiguration('config_file')
    ultrasonics_dir = os.path.join(
    get_package_share_directory('ultrasonics_can'), 'config')
    config_filepath = os.path.join(
        ultrasonics_dir, 'ultrasonics.yaml')
    
    # 定义 ros2can_bridge 节点
    ros2can_bridge_node = Node(
        package='ros2socketcan_bridge',
        executable='ros2can_bridge',
        name="can1_bridge_node",
        prefix=["taskset -c 7"],
        output='screen',
        parameters=[config_filepath],
        arguments=['--ros-args', '--log-level', 'info']
    )

    dyp_ultrasonics_node = Node(
        package="ultrasonics_can",
        executable="dyp_ultrasonics_node", 
        name="dyp_ultrasonics_node",
        output="screen",
        prefix=["taskset -c 4,5"],
        parameters=[config_filepath],
        arguments=['--ros-args', '--log-level', 'info'],
        condition=IfCondition(PythonExpression(["'", config_filepath, "' != ''"]))
    )
    
    return launch.LaunchDescription([
       # ros2can_bridge_node,
        dyp_ultrasonics_node,
    ])