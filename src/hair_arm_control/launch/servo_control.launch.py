import os
import platform
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 驱动 yaml 里读不到时的代码默认值
DEFAULT_WRIST_MODEL = 'differential'

# 差速腕方向系数默认值（真机实测：pitch 两臂相同，roll 左右相反）
DEFAULT_WRIST_SIGNS = {
    'left_wrist_sign_pitch': 1.0, 'left_wrist_sign_roll': -1.0,
    'left_wrist_sign_m1': 1.0, 'left_wrist_sign_m2': -1.0,
    'right_wrist_sign_pitch': 1.0, 'right_wrist_sign_roll': 1.0,
    'right_wrist_sign_m1': 1.0, 'right_wrist_sign_m2': -1.0,
}


def _read_driver_yaml_wrist_model(default: str = DEFAULT_WRIST_MODEL) -> str:
    """从 haier_opt_driver 的 yaml 读取 wrist_model（单一真源）。"""
    try:
        import yaml
        driver_yaml = os.path.join(
            get_package_share_directory('haier_opt_driver'),
            'config', 'fish_driver_node.yaml')
        with open(driver_yaml, 'r') as f:
            cfg = yaml.safe_load(f) or {}
        return str(cfg.get('fish_driver_node', {}).get('ros__parameters', {})
                   .get('wrist_model', default))
    except Exception as exc:  # 读不到就退回默认（不影响启动）
        print(f'[servo_control.launch] read driver wrist_model failed: {exc}')
        return default


def _read_driver_yaml_wrist_signs() -> dict:
    """从 haier_opt_driver 的 yaml 读取左右臂差速腕方向系数（单一真源）。"""
    out = dict(DEFAULT_WRIST_SIGNS)
    try:
        import yaml
        driver_yaml = os.path.join(
            get_package_share_directory('haier_opt_driver'),
            'config', 'fish_driver_node.yaml')
        with open(driver_yaml, 'r') as f:
            cfg = yaml.safe_load(f) or {}
        params = cfg.get('fish_driver_node', {}).get('ros__parameters', {}) or {}
        for key, default in DEFAULT_WRIST_SIGNS.items():
            try:
                out[key] = float(params.get(key, default))
            except (TypeError, ValueError):
                out[key] = default
    except Exception as exc:  # 读不到就退回默认（不影响启动）
        print(f'[servo_control.launch] read driver wrist signs failed: {exc}, '
              f'use defaults')
    return out


def _build(context, *args, **kwargs):
    # ── 臂型：launch 参数 > 驱动 yaml > 代码默认 ──
    #    driver / servo / tcp_pose_publisher 三处必须一致，这里统一解析后分发
    launch_value = LaunchConfiguration('wrist_model').perform(context).strip()
    wrist_model = launch_value or _read_driver_yaml_wrist_model()
    source = 'launch 参数' if launch_value else '驱动 yaml'
    print(f'[servo_control.launch] wrist_model={wrist_model} (来源: {source})')

    # 差速腕方向系数：左右臂分开，同样以驱动 yaml 为单一真源
    wrist_signs = _read_driver_yaml_wrist_signs()
    print('[servo_control.launch] wrist_signs '
          f"L(pitch={wrist_signs['left_wrist_sign_pitch']:+.0f} "
          f"roll={wrist_signs['left_wrist_sign_roll']:+.0f} "
          f"m1={wrist_signs['left_wrist_sign_m1']:+.0f} "
          f"m2={wrist_signs['left_wrist_sign_m2']:+.0f}) "
          f"R(pitch={wrist_signs['right_wrist_sign_pitch']:+.0f} "
          f"roll={wrist_signs['right_wrist_sign_roll']:+.0f} "
          f"m1={wrist_signs['right_wrist_sign_m1']:+.0f} "
          f"m2={wrist_signs['right_wrist_sign_m2']:+.0f})")

    use_sim_time = LaunchConfiguration('use_sim_time')

    # choose default conda prefix based on CPU architecture
    arch = platform.machine().lower()
    is_aarch64 = 'aarch64' in arch or arch.startswith('arm')

    if is_aarch64:
        default_prefix = '/home/aidlux/miniforge3/envs/pinoc'
    else:
        default_prefix = '/home/ros2/miniconda3/envs/pino'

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
        parameters=[config_file, {'wrist_model': wrist_model}, wrist_signs],
        emulate_tty=True,
        additional_env=common_env
    )

    fish_driver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('haier_opt_driver'),
            '/launch/fish_driver_node.launch.py',
        ]),
        launch_arguments={'wrist_model': wrist_model}.items(),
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
        parameters=[{'wrist_model': wrist_model}, wrist_signs],
        additional_env=common_env
    )

    # servo_control_node 延迟 3 秒启动，确保其他节点先就绪
    delayed_node = TimerAction(period=3.0, actions=[node])

  
    web_nodes = [
        Node(
            prefix=['taskset -c 3-7'],
            package='hair_arm_control',
            executable='servo_status_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}]),
        Node(
            prefix=['taskset -c 3-7'],
            package='hair_arm_control',
            executable='handle_fixing_operation',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            remappings=[('/cmd_vel', '/cmd_vel_handle')]),
    ]

    actions = [
        *web_nodes,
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
            value=['/lib/aarch64-linux-gnu:', os.environ.get('LD_LIBRARY_PATH', ''), ':', conda_lib]
        ),
        
        fish_driver_launch,
        tcp_pose_node,
        pico_reader_node,
        delayed_node,
    ]
    if is_aarch64:
        actions.insert(-1, fisheye_bluetooth_node)
    return [GroupAction(scoped=True, actions=actions)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'wrist_model',
            default_value='',
            description='臂型: decoupled | differential（留空 = 读驱动 yaml）'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='False',
            description='是否使用仿真时间（由 robot_timer.launch.py 透传）'
        ),
        OpaqueFunction(function=_build),
    ])
