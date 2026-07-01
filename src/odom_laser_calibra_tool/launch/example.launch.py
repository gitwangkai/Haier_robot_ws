from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    laser_topic_arg = DeclareLaunchArgument(
        'laser_topic',
        default_value='/scan',
        description='LaserScan topic name.')
    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic',
        default_value='/joint_states',
        description='Wheel joint states topic name; velocity must be rad/s.')
    left_wheel_joint_name_arg = DeclareLaunchArgument(
        'left_wheel_joint_name',
        default_value='wheel_left_joint',
        description='Left wheel joint name in sensor_msgs/msg/JointState.')
    right_wheel_joint_name_arg = DeclareLaunchArgument(
        'right_wheel_joint_name',
        default_value='wheel_right_joint',
        description='Right wheel joint name in sensor_msgs/msg/JointState.')
    min_scan_count_arg = DeclareLaunchArgument(
        'min_scan_count',
        default_value='100',
        description='Minimum number of laser scans before calibration starts.')
    min_odom_count_arg = DeclareLaunchArgument(
        'min_odom_count',
        default_value='100',
        description='Minimum number of odom samples before calibration starts.')
    max_scan_count_arg = DeclareLaunchArgument(
        'max_scan_count',
        default_value='1000',
        description='Maximum laser scans retained in the online calibration buffer.')
    max_odom_count_arg = DeclareLaunchArgument(
        'max_odom_count',
        default_value='5000',
        description='Maximum odom samples retained in the online calibration buffer.')
    calibration_period_sec_arg = DeclareLaunchArgument(
        'calibration_period_sec',
        default_value='10.0',
        description='Timer period in seconds for checking/running calibration.')
    outliers_iterations_arg = DeclareLaunchArgument(
        'outliers_iterations',
        default_value='4',
        description='Outlier rejection iterations for calibration.')
    continuous_calibration_arg = DeclareLaunchArgument(
        'continuous_calibration',
        default_value='false',
        description='If true, rerun calibration periodically with the latest buffer.')
    output_file_arg = DeclareLaunchArgument(
        'output_file',
        default_value='',
        description='YAML file path for saving successful calibration results. Empty uses ../config beside install.')

    calib_node = Node(
        package='odom_laser_calibra_tool',
        executable='odom_laser_calibra_tool',
        name='online_odom_laser_calib',
        output='screen',
        parameters=[{
            'laser_topic': LaunchConfiguration('laser_topic'),
            'odom_topic': LaunchConfiguration('odom_topic'),
            'left_wheel_joint_name': LaunchConfiguration('left_wheel_joint_name'),
            'right_wheel_joint_name': LaunchConfiguration('right_wheel_joint_name'),
            'min_scan_count': ParameterValue(LaunchConfiguration('min_scan_count'), value_type=int),
            'min_odom_count': ParameterValue(LaunchConfiguration('min_odom_count'), value_type=int),
            'max_scan_count': ParameterValue(LaunchConfiguration('max_scan_count'), value_type=int),
            'max_odom_count': ParameterValue(LaunchConfiguration('max_odom_count'), value_type=int),
            'calibration_period_sec': ParameterValue(LaunchConfiguration('calibration_period_sec'), value_type=float),
            'outliers_iterations': ParameterValue(LaunchConfiguration('outliers_iterations'), value_type=int),
            'continuous_calibration': ParameterValue(LaunchConfiguration('continuous_calibration'), value_type=bool),
            'output_file': LaunchConfiguration('output_file'),
        }],
    )

    return LaunchDescription([
        laser_topic_arg,
        odom_topic_arg,
        left_wheel_joint_name_arg,
        right_wheel_joint_name_arg,
        min_scan_count_arg,
        min_odom_count_arg,
        max_scan_count_arg,
        max_odom_count_arg,
        calibration_period_sec_arg,
        outliers_iterations_arg,
        continuous_calibration_arg,
        output_file_arg,
        calib_node,
    ])
