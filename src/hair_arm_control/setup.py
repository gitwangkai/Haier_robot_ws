from setuptools import find_packages, setup, Extension
from setuptools.command.install import install
from Cython.Build import cythonize
import os
import sys
import shutil



package_name = 'hair_arm_control'

# 1. 收集需要编译的文件
extensions = []
py_to_remove = [] 
for root, dirs, files in os.walk(package_name):
    for f in files:
        if f.endswith('.py') and f not in ('__init__.py', 'launchers.py'):
            file_path = os.path.join(root, f)
            module_name = file_path.replace(os.path.sep, '.').replace('.py', '')
            extensions.append(Extension(module_name, [file_path]))
            py_to_remove.append(f)

# 2. 编译判定
ext_modules = []
if any(arg in sys.argv for arg in ('build', 'install', 'bdist_wheel')):
    root_build_dir = os.path.abspath(os.path.join(os.getcwd(), "../../build/cython_temp"))
    ext_modules = cythonize(
        extensions,
        compiler_directives={'language_level': '3'},
        build_dir=root_build_dir,
        quiet=True
    )

# --- 自定义安装命令，实现自动清理源码及缓存 ---
class CustomInstallCommand(install):
    def run(self):
        # 1. 先执行标准的安装过程
        super().run()
        
        # 2. 安装完成后，定位 install 中的包目录
        install_lib = self.install_lib
        pkg_install_dir = os.path.join(install_lib, package_name)
        
        if os.path.exists(pkg_install_dir):
            print(f"\n--- 正在执行安全清理: {pkg_install_dir} ---")
            
            # 遍历安装后的目录
            for root, dirs, files in os.walk(pkg_install_dir, topdown=False):
                # A. 删除源码 .py 文件
                for f in files:
                    if f in py_to_remove:
                        py_path = os.path.join(root, f)
                        os.remove(py_path)
                        print(f"已移除源码: {py_path}")
                
                # B. 删除 __pycache__ 文件夹
                for d in dirs:
                    if d == '__pycache__':
                        cache_path = os.path.join(root, d)
                        shutil.rmtree(cache_path)
                        print(f"已清理缓存目录: {cache_path}")

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    ext_modules=ext_modules,
    cmdclass={
        'install': CustomInstallCommand,
    },
    zip_safe=False,
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/motor_arm_control.launch.py',
                                                 'launch/servo_control.launch.py',
                                                 'launch/pico_servo.launch.py',
                                                 'launch/rosbridge_websocket_launch.py',
                                                 'launch/test_fisheye.launch.py']),
        ('share/' + package_name + '/config', ['config/servo_control.yaml', 
                                                'config/motor_config.yaml',
                                                'config/pico_servo_config.yaml',
                                                'config/robot_actions.yaml']),
    ],
    install_requires=['setuptools', 'Cython'],
    entry_points={
        'console_scripts': [
            'motor_control_node = hair_arm_control.launchers:run_motor_control',
            'pico_reader_node = hair_arm_control.launchers:run_pico_reader',
            'fisheye_arm_node = hair_arm_control.launchers:run_fisheye_arm',
            "fisheye_gamepad_node = hair_arm_control.launchers:run_fisheye_gamepad",
            'servo_control_node = hair_arm_control.launchers:run_servo_control',
            "handle_fixing_operation = hair_arm_control.launchers:run_hand_fixing_operation",
            "test_fisheye = hair_arm_control.launchers:run_test_fisheye",
        ],
    },
)