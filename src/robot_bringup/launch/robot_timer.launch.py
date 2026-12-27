#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

# 臂型（decoupled | differential）：由 ros2_robot_start.bash 探测后传入；
# 留空时 servo_control.launch.py 会回退读 haier_opt_driver 的 yaml。
wrist_model = LaunchConfiguration('wrist_model')

# 回充感知模式（apriltag | lidar）：
# 默认使用纯激光雷达双反光柱回充模式（lidar）；可传参 docking_mode:=apriltag 切回后置红外/AprilTag回充
docking_mode = LaunchConfiguration('docking_mode')
enable_depth_cameras = LaunchConfiguration('enable_depth_cameras')


def sensor_nodes(sequence:list,use_sim_time:LaunchConfiguration,prefix:list):
    sequence += [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(get_package_share_directory('robot_bringup'), 'launch'),
                '/sensor_driver.launch.py'
            ])
        ),
    ]
def normal_nodes(sequence:list,use_sim_time:LaunchConfiguration,prefix:list):
    robot_bringup_launch_dir = os.path.join(
        get_package_share_directory('robot_bringup'), 'launch')
    sequence += [

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [robot_bringup_launch_dir, '/collision_monitor.launch.py']),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'enable_depth_cameras': enable_depth_cameras,
                'params_file': os.path.join(
                    get_package_share_directory('robot_bringup'),
                    'param',
                    'collision_monitor_params.yaml'
                )
            }.items()
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [robot_bringup_launch_dir, '/robot_state_publisher.launch.py']),
            launch_arguments={'wrist_model': wrist_model}.items()
        ),

        # 1. 官方后置红外/AprilTag回充 (可选兼容模式，当 docking_mode 不为 'lidar' 时启用)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                robot_bringup_launch_dir,
                "/robot_docking_with_apriltag_real.launch.py"
            ]),
            condition=UnlessCondition(PythonExpression(["'", docking_mode, "' == 'lidar'"]))
        ),

        # 2. 纯激光雷达回充 (默认模式，当 docking_mode 为 'lidar' 时启用)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                robot_bringup_launch_dir,
                "/robot_docking_with_lidar.launch.py"
            ]),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'docking_params_file': os.path.join(
                    get_package_share_directory('robot_bringup'),
                    'param',
                    'robot_docking_lidar.yaml'
                )
            }.items(),
            condition=IfCondition(PythonExpression(["'", docking_mode, "' == 'lidar'"]))
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(get_package_share_directory('laser_undistortion'), 'launch'),
                "/laser_undistortion.launch.py"
            ])
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(get_package_share_directory('charge_pile_control'), 'launch'),
                "/pile_control.launch.py"
            ])
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(get_package_share_directory('sensor_diagnostics'), 'launch'),
                "/sensor_diagnostics.launch.py"
            ])
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(get_package_share_directory('robot_bringup'), 'launch'),
                "/release_info.launch.py"
            ])
        ),
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource([
        #         os.path.join(get_package_share_directory('arm_action_test'), 'launch'),
        #         "/arm_test.launch.py"
        #     ])
        # ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(get_package_share_directory('aging_control'), 'launch'),
                "/aging_control.launch.py"
            ])
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(get_package_share_directory('odom_laser_calibra_tool'), 'launch'),
                "/odom_laser_calibra_tool.launch.py"
            ])
        ),
        Node(prefix=prefix, package='rgbd_calibration',
             executable='rgbd_pose_calibration_node', output='screen',
             condition=IfCondition(enable_depth_cameras),
             parameters=[{'use_sim_time': use_sim_time}]),

        Node(prefix=prefix, package='rgbd_calibration',
             executable='dual_depth_calibrator_node', output='screen',
             condition=IfCondition(enable_depth_cameras),
             parameters=[{'use_sim_time': use_sim_time}]),

        Node(prefix=prefix, package='robot_bringup',
             executable='robot_pose_pub_node', output='screen',
             parameters=[{'use_sim_time': use_sim_time}]),

        Node(prefix=prefix, package='robot_bringup',
             executable='editor_map_node', output='screen',
             parameters=[{'use_sim_time': use_sim_time}]),

        Node(prefix=prefix, package='robot_bringup',
             executable='robot_status_manager_node', output='screen',
             parameters=[{'use_sim_time': use_sim_time}]),

        Node(prefix=prefix, package='aid_robot_py',
             executable='map_transform_node', output='screen',
             parameters=[{'use_sim_time': use_sim_time}]),

        Node(prefix=prefix, package='robot_bringup',
             executable='forbidden_map_create_node', output='screen',
             parameters=[{'use_sim_time': use_sim_time}]),

        Node(prefix=prefix, package='aid_robot_py',
             executable='waypoint_manage_node', output='screen',
             parameters=[{'use_sim_time': use_sim_time}]),
        # servo_status_node / handle_fixing_operation 已移入 hair_arm_control/launch/servo_control.launch.py
        Node(
            package='aid_robot_py',
            executable='tracker',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}]),
        Node(
            prefix=["taskset -c 3-7"],
            package='aid_robot_py',
            executable='relative_motion_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}]),
        # 外围阻挡监测: 仅在导航中(有新鲜全局路径/导航 action 在执行)时,
        # 1m 内持续有人/障碍 3s -> /block_status = BLOCKED
        Node(
            prefix=["taskset -c 3-7"],
            package='aid_robot_py',
            executable='block_monitor_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(get_package_share_directory('hair_arm_control'), 'launch'),
                "/servo_control.launch.py"
            ]),
            launch_arguments={
                'wrist_model': wrist_model,
                'use_sim_time': use_sim_time,
            }.items(),
        ),
    ]

def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time')
    prefix = ["taskset -c 3-7"]
    robot_bringup_launch_dir = os.path.join(
        get_package_share_directory('robot_bringup'), 'launch')


    sensor_sequence = []
    timed_actions = []

    timed_actions.append(
        TimerAction(
            period=0.0,
            actions=[
                Node(prefix=prefix, package='aid_sensor_monitor',
                    executable='system_init_manager.py', output='screen',
                    parameters=[{'use_sim_time': use_sim_time}]),
                # 前端在 rosbridge 起来后会立即查询当前地图/地图列表，map_manager
                # 必须先于 rosbridge 启动，否则前端会收到 service does not exist
                Node(prefix=prefix, package='aid_robot_py',
                    executable='map_manager_node', output='screen',
                    parameters=[{'use_sim_time': use_sim_time}]),
            ]
        )
    )
  
    timed_actions.append(
        TimerAction(
            period=0.5,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource([
                        robot_bringup_launch_dir,
                        "/rosbridge_websocket_launch.py"
                    ])
                )
            ]
        )
    )

    sensor_nodes(sequence=sensor_sequence,use_sim_time=use_sim_time,prefix=prefix)
    interval = 3.0
    for index, action in enumerate(sensor_sequence):
        timed_actions.append(
            TimerAction(
                period=index * interval,
                actions=[action]
            )
        )
    sensor_time = len(sensor_sequence)*interval #4*3.0
    normal_sequence = []
    normal_nodes(sequence=normal_sequence,use_sim_time=use_sim_time,prefix=prefix)
    interval = 0.5
    sensor_time += 0.5

    for index, action in enumerate(normal_sequence):
        timed_actions.append(
            TimerAction(
                period= sensor_time + index * interval,
                actions=[action]
            )
        )

    total_time = sensor_time + len(normal_sequence)*interval + interval #12.5 + 13*0.5 + 0.5
    timed_actions.append(
        TimerAction(
            period= total_time + 5.0,
            actions=[
                Node(prefix=prefix, package='aid_robot_py',
                executable='launch_manager_node', output='screen',
                parameters=[{'use_sim_time': use_sim_time}]),
            ]
        )
    )
    total_time = total_time + 5.0
    timed_actions.append(
        TimerAction(
            period= total_time,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource([
                        os.path.join(get_package_share_directory('aid_sensor_monitor'), 'launch'),
                        "/aid_sensor_monitor.launch.py"
                    ])
                ),
            ]
        )
    )
    # 人体跟踪 + 跟随（最后启动：/scan、脖子电机此时都已就绪）
    # 跟踪默认关闭，需要手动使能：
    #   ros2 service call /person_tracker/enable std_srvs/srv/SetBool "{data: true}"
    #   ros2 service call /person_tracker/start  std_srvs/srv/Trigger   # 停止用 /stop
    # 使能跟踪会一并使能跟随规划器，一条命令启动整体。
    # 头部相机按需启动：使能跟踪或 APP 预览（/person_tracker/preview）时才由
    # launch_manager 拉起，空闲时释放 /dev/video_header 给其它程序。
    person_tracker_launch = os.path.join(
        get_package_share_directory('aid_person_follow'), 'launch',
        'person_tracker.launch.py')
    if os.path.exists(person_tracker_launch):
        timed_actions.append(
            TimerAction(
                period= total_time,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(person_tracker_launch),
                        launch_arguments={
                            'enable': 'false',              # 默认不跟踪
                            'start_path_follower': 'true',  # 跟随器一起起（idle）
                            'start_cloud_merge': enable_depth_cameras,
                        }.items(),
                    ),
                ]
            )
        )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='False'),
        DeclareLaunchArgument(
            'wrist_model', default_value='',
            description='臂型: decoupled | differential（留空=回退读驱动 yaml）'
        ),
        DeclareLaunchArgument(
            'docking_mode', default_value='lidar',
            description='充电桩回充感知模式: lidar (纯激光雷达双反光柱回充，默认) | apriltag (官方后置红外/AprilTag回充)'
        ),
        DeclareLaunchArgument(
            'enable_depth_cameras', default_value='false',
            description='是否启用深度相机相关标定与点云过滤/融合节点'
        ),
        *timed_actions,  # 依次启动
    ])
