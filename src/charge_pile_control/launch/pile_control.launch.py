from launch import LaunchDescription
import launch_ros.actions


def generate_launch_description():
    pile_control_node = launch_ros.actions.Node(
        package='charge_pile_control',
        executable='pile_control_node',
        name='pile_control_node',
        output='screen',
        parameters=[{'max_retries': 20}],
        remappings=[
            ('CAN/can0/transmit', 'CAN/can3/transmit'),
            ('CAN/can0/receive', 'CAN/can3/receive'),
        ])
    set_pile_node = launch_ros.actions.Node(
        package='charge_pile_control',
        executable='set_pile_node',
        name='set_pile_node',
        output='screen',
        remappings=[
            ('CAN/can0/transmit', 'CAN/can3/transmit'),
            ('CAN/can0/receive', 'CAN/can3/receive'),
        ])
    return LaunchDescription([
        pile_control_node,
        set_pile_node,
    ])
