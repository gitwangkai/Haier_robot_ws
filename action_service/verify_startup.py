"""Read-only startup observer: no SDK calls, publishers or action requests."""
import sys
import time


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init()
    node = Node('emi_deployment_status_observer')
    received = []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscription = node.create_subscription(
        String, '/dual_arm_xcdl_action_status',
        lambda msg: received.append(msg.data), qos)
    try:
        deadline = time.monotonic() + 8.0
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.25)
        if not received:
            print('未收到状态话题，启动验收未通过', file=sys.stderr)
            return 1
        print('STATUS=' + received[-1], flush=True)
        return 0
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
