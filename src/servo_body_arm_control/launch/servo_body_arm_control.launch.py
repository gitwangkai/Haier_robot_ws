import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # --- 1. 动态获取环境路径 (防止硬编码) ---
    default_conda_prefix = os.environ.get('CONDA_PREFIX', '/home/ros2/miniconda3/envs/pino')
    
    # 自动推导 python 解释器和 site-packages
    # 这样即使以后升级 Python 3.11，路径也能自动匹配
    conda_python_bin = os.path.join(default_conda_prefix, 'bin/python3')
    
    # 获取 site-packages (使用通配思想，或者保持你现在的精确路径)
    conda_site_packages = os.path.join(default_conda_prefix, 'lib/python3.10/site-packages')

    pkg_share = get_package_share_directory('servo_body_arm_control')
    config_file = os.path.join(pkg_share, 'config', 'config.yaml')

    node = Node(
        package='servo_body_arm_control',
        executable='servo_body_arm_control',
        name='servo_body_arm_control',
        output='screen',
        # 强制使用无缓冲输出，并指定 conda 环境
        prefix=[conda_python_bin, ' -u'],
        parameters=[
            config_file,
        ],
        emulate_tty=True
    )

    return LaunchDescription([
        SetEnvironmentVariable(
            name='PYTHONPATH',
            value=[conda_site_packages, ':', os.environ.get('PYTHONPATH', '')]
        ),
        node,
    ])