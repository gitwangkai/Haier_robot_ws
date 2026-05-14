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
        # 1. 先执行标准安装
        super().run()
        
        install_lib = self.install_lib
        pkg_install_dir = os.path.join(install_lib, package_name)
        
        # 定义需要保护的文件白名单
        protected_files = ['__init__.cpython-310.pyc', 'launchers.cpython-310.pyc']
        
        if os.path.exists(pkg_install_dir):
            print(f"\n--- 正在执行精细化清理: {pkg_install_dir} ---")
            
            for root, dirs, files in os.walk(pkg_install_dir, topdown=False):
                # A. 删除源码 .py 文件 (Cython 编译后不再需要)
                for f in files:
                    if f in py_to_remove:
                        py_path = os.path.join(root, f)
                        try:
                            os.remove(py_path)
                            print(f"已移除源码: {py_path}")
                        except Exception as e:
                            print(f"跳过源码移除 (权限不足): {py_path}")

                # B. 精细清理 __pycache__ 内部的文件，但不删除目录和白名单文件
                if os.path.basename(root) == '__pycache__':
                    for f in files:
                        # 如果文件不在保护白名单里，才尝试删除
                        if f not in protected_files:
                            file_path = os.path.join(root, f)
                            try:
                                # 检查父目录是否有写权限，避免直接报错
                                if os.access(root, os.W_OK):
                                    os.remove(file_path)
                                    print(f"已清理冗余缓存: {f}")
                                else:
                                    # 如果没权限，静默跳过，不报 error 终止编译
                                    pass
                            except Exception:
                                pass
                    
                    # 注意：这里不再执行 shutil.rmtree(root)，从而保留了 __pycache__ 目录
setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(),   
    package_data={
        package_name: ['web_static/*'],
    },
    ext_modules=ext_modules,
    cmdclass={
        'install': CustomInstallCommand,
    },
    zip_safe=False,
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/servo_control.launch.py',
                                                 'launch/rosbridge_websocket_launch.py',
                                                 'launch/dual_arm_control.launch.py']),
        ('share/' + package_name + '/config', ['config/servo_control.yaml', 
                                                'config/robot_actions.yaml']),
    ],
    install_requires=['setuptools', 'Cython'],
    entry_points={
        'console_scripts': [
            "fish_driver_node = hair_arm_control.launchers:run_fish_driver",
            "fisheye_bluetooth_node = hair_arm_control.launchers:run_fisheye_bluetooth",
            'servo_control_node = hair_arm_control.launchers:run_servo_control',
            "handle_fixing_operation = hair_arm_control.launchers:run_hand_fixing_operation",
            "dual_arm_control_node = hair_arm_control.launchers:run_dual_arm_control",
            "servo_status_node = hair_arm_control.launchers:run_servo_status",
        ],
    },
)