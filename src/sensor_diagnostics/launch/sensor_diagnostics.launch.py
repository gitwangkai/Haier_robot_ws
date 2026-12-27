from launch import LaunchDescription
import launch_ros.actions


def generate_launch_description():
    sensor_diagnostics_node = launch_ros.actions.Node(
        package='sensor_diagnostics',
        executable='sensor_diagnostics_node',
        name='sensor_diagnostics_node',
        output='screen',
        remappings=[('cmd_vel', '/cmd_vel_diag')],
    )

    return LaunchDescription([
        sensor_diagnostics_node,
    ])
