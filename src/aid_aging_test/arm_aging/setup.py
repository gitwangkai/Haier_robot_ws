from setuptools import find_packages, setup

package_name = 'arm_action_test'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/arm_test.launch.py']),
        ('share/' + package_name + '/config', ['config/arm_actions.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'arm_test_node = arm_action_test.arm_test_node:main',
            'arm_test_client = arm_action_test.arm_test_client:main',
        ],
    },
)
