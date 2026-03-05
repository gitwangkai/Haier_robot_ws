from setuptools import setup, find_packages
package_name = 'servo_body_arm_control'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        #  (f"share/{package_name}/launch", glob.glob("launch/*.launch.py")),
        ('share/' + package_name + '/launch', ['launch/servo_body_arm_control.launch.py',
                                                'launch/motor_arm_control.launch.py',
                                                'launch/test_servo.launch.py',
                                                ]),
        ('share/' + package_name + '/config', ['config/config.yaml',
                                               'config/motor_config.yaml',
                                               'config/test_config.yaml',
                                               'config/robot_actions.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ros2',
    maintainer_email='ros2@example.com',
    description='Servo body arm control node driven by VR input and Pinocchio IK.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'servo_body_arm_control = servo_body_arm_control.servo_body_arm_control_node:main',
            'motor_arm_control = servo_body_arm_control.motor_arm_control_node:main',
            'test_opt_driver = servo_body_arm_control.opt.test_opt_driver:main',
            'motor_arm_server = servo_body_arm_control.motor.motor_arm_server:main',
            'test_motor_arm = servo_body_arm_control.motor.test_motor_arm:main',
            "servo_control_node = servo_body_arm_control.servo_control_node:main",
            "handle_fixing_operation = servo_body_arm_control.web_view.handle_fixing_operation:main",
        ],
    },
)
