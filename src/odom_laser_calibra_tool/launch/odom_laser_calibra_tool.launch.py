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
        description='Maximum odom samples retained in the calibration buffer.')
    motion_velocity_threshold_arg = DeclareLaunchArgument(
        'motion_velocity_threshold',
        default_value='0.01',
        description='Wheel angular velocity threshold used to detect robot motion.')
    start_service_name_arg = DeclareLaunchArgument(
        'start_service_name',
        default_value='start_calibration_odom_laser',
        description='Service name for starting calibration.')
    end_service_name_arg = DeclareLaunchArgument(
        'end_service_name',
        default_value='end_calibration_odom_laser',
        description='Service name for ending calibration and returning the result.')
    status_topic_arg = DeclareLaunchArgument(
        'status_topic',
        default_value='odom_laser_calibration_status',
        description='Topic name for publishing calibration task status.')
    outliers_iterations_arg = DeclareLaunchArgument(
        'outliers_iterations',
        default_value='4',
        description='Outlier rejection iterations for calibration.')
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
            'motion_velocity_threshold': ParameterValue(LaunchConfiguration('motion_velocity_threshold'), value_type=float),
            'outliers_iterations': ParameterValue(LaunchConfiguration('outliers_iterations'), value_type=int),
            'start_service_name': LaunchConfiguration('start_service_name'),
            'end_service_name': LaunchConfiguration('end_service_name'),
            'status_topic': LaunchConfiguration('status_topic'),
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
        motion_velocity_threshold_arg,
        outliers_iterations_arg,
        start_service_name_arg,
        end_service_name_arg,
        status_topic_arg,
        output_file_arg,
        calib_node,
    ])
