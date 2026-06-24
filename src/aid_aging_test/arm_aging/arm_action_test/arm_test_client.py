#!/usr/bin/env python3
"""机械臂动作测试客户端 CLI

方便从命令行直接调用 arm_test_node 提供的 ROS2 服务。

使用示例:
  ros2 run arm_action_test arm_test_client -- --action home
  ros2 run arm_action_test arm_test_client -- --action execute --name SHAKE
  ros2 run arm_action_test arm_test_client -- --action start
  ros2 run arm_action_test arm_test_client -- --action status
  ros2 run arm_action_test arm_test_client -- --action list
"""

import argparse
import json
import sys

import rclpy
from rclpy.node import Node
from aid_robot_msgs.srv import ArmControl


SERVICE_MAP = {
    'connect':   '/arm_test/connect',
    'start':     '/arm_test/start_system',
    'stop':      '/arm_test/stop_system',
    'execute':   '/arm_test/execute_action',
    'stop_action': '/arm_test/stop_action',
    'status':    '/arm_test/get_status',
    'list':      '/arm_test/get_actions',
    'wait':      '/arm_test/wait_complete',
    'home':      '/arm_test/home',
    'shake':     '/arm_test/shake',
    'wave_hand': '/arm_test/wave_hand',
    'ready':     '/arm_test/ready',
    'pick':      '/arm_test/pick',
}


def call_service(node: Node, srv_name: str, request_str: str, timeout: float = 30.0) -> str:
    client = node.create_client(ArmControl, srv_name)
    if not client.wait_for_service(timeout_sec=5.0):
        return json.dumps({'success': False, 'error': f'服务 {srv_name} 不可用'})

    req = ArmControl.Request()
    req.request = request_str

    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)

    if future.result() is not None:
        return future.result().response
    else:
        return json.dumps({'success': False, 'error': '服务调用超时'})


def main():
    parser = argparse.ArgumentParser(description='机械臂动作测试客户端')
    parser.add_argument(
        '--action', '-a',
        choices=list(SERVICE_MAP.keys()),
        required=True,
        help='要执行的操作',
    )
    parser.add_argument(
        '--name', '-n',
        default='',
        help='动作名称 (用于 execute 操作，如 SHAKE, HOME)',
    )
    parser.add_argument(
        '--loop-mode', '-l',
        choices=['once', 'loop'],
        default='once',
        help='动作执行模式',
    )
    parser.add_argument(
        '--timeout', '-t',
        type=float,
        default=30.0,
        help='等待超时时间(秒)',
    )

    args, unknown = parser.parse_known_args()

    rclpy.init()
    node = Node('arm_test_client')

    try:
        srv_name = SERVICE_MAP[args.action]

        # 构造请求内容
        request_str = ''
        if args.action == 'execute':
            if not args.name:
                print('错误: execute 操作需要指定 --name 参数')
                sys.exit(1)
            request_str = json.dumps({
                'action': args.name,
                'loop_mode': args.loop_mode,
            })
        elif args.action == 'wait':
            request_str = str(args.timeout)

        print(f'调用服务: {srv_name}')
        if request_str:
            print(f'请求内容: {request_str}')

        result = call_service(node, srv_name, request_str, timeout=args.timeout)

        # 格式化输出
        try:
            parsed = json.loads(result)
            print(json.dumps(parsed, indent=2, ensure_ascii=False))
        except (json.JSONDecodeError, ValueError):
            print(result)

    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
