import os
import platform
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # choose default conda prefix based on CPU architecture
    arch = platform.machine().lower()
    is_aarch64 = 'aarch64' in arch or arch.startswith('arm')

    # External dependency (Pinocchio in a conda env); registered in
    # config/site_paths.yaml as python.arm_conda_prefix, not vendored.
    if is_aarch64:
        default_prefix = os.environ.get('HAIER_ARM_CONDA', '/home/aidlux/miniforge3/envs/pinoc')
    else:
        default_prefix = os.environ.get('HAIER_ARM_CONDA', '/home/ros2/miniconda3/envs/pino')

    default_conda_prefix = os.environ.get('CONDA_PREFIX', default_prefix)

    conda_python_bin = os.path.join(default_conda_prefix, 'bin/python3')
    conda_site_packages = os.path.join(default_conda_prefix, 'lib/python3.10/site-packages')
    conda_lib = os.path.join(default_conda_prefix, 'lib')

    pkg_share = get_package_share_directory('hair_arm_control')
    config_file = os.path.join(pkg_share, 'config', 'servo_control.yaml')

    # x86 用 mock SDK，aarch64 用真实 PallasSDK
    pallas_mock = '0' if is_aarch64 else '1'
    common_env = {
        'PALLAS_MOCK': pallas_mock,
        'PYTHONDONTWRITEBYTECODE': '1'  # 强制节点内部也不写缓存
    }
    node = Node(
        prefix=f"taskset -c 3-7 {conda_python_bin} -B -u",
        package='hair_arm_control',
        executable='servo_control_node',
        name='servo_control_node',
        output='screen',
        parameters=[config_file],
        emulate_tty=True,
        additional_env=common_env
    )

    fish_driver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('haier_opt_driver'),
            '/launch/fish_driver_node.launch.py',
        ]),
    )
    fisheye_bluetooth_node = Node(
        prefix=f"taskset -c 3-7",
        package='hair_arm_control',
        executable='fisheye_bluetooth_node',
        name='fisheye_bluetooth_node',
        output='screen',
        emulate_tty=True
    )

    # pico 模式：启动 pico_reader_node（TCP → pico_pose_shm + 按键新协议服务）
    pico_reader_node = Node(
        package='hair_arm_control',
        executable='pico_reader_node',
        name='pico_reader_manager',
        output='screen',
        parameters=[config_file],
        emulate_tty=True,
    )

    # 末端位姿正解发布节点 (C++ 版, 订阅 /arm_joint_states + /arm_joint_command, KDL 正解)
    tcp_pose_node = Node(
        package='haier_opt_driver',
        executable='tcp_pose_publisher',
        name='tcp_pose_publisher',
        output='screen',
        emulate_tty=True,
        additional_env=common_env
    )

    # servo_control_node 延迟 3 秒启动，确保其他节点先就绪
    delayed_node = TimerAction(period=3.0, actions=[node])

    actions = [
        # 1. 添加禁止生成字节码的变量
        SetEnvironmentVariable(
            name='PYTHONDONTWRITEBYTECODE',
            value='1'
        ),
        SetEnvironmentVariable(
            name='PYTHONPATH',
            value=[conda_site_packages, ':', os.environ.get('PYTHONPATH', '')]
        ),
        SetEnvironmentVariable(
            name='LD_LIBRARY_PATH',
            value=[conda_lib, ':', os.environ.get('LD_LIBRARY_PATH', '')]
        ),
        
        fish_driver_launch,
        tcp_pose_node,
        pico_reader_node,
        delayed_node,
    ]
    if is_aarch64:
        actions.insert(-1, fisheye_bluetooth_node)
    return LaunchDescription(actions)
