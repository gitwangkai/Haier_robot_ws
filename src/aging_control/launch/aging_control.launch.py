import os
from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    pkg_share = get_package_share_directory('aging_control')

    battery_config = os.path.join(pkg_share, 'config', 'aging_control.yaml')

    #  节点定义，所有参数从 battery.yaml 读取
    aging_control_node = Node(
        package='aging_control',
        executable='aging_control_node',
        name='aging_control_node',
        # output='screen',
        parameters=[battery_config],
        arguments=[
            '-alsologtostderr=1',
            '-colorlogtostderr=1',
        ],
    )

    return LaunchDescription([
        aging_control_node,
    ])

