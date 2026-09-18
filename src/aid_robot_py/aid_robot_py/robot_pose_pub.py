import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformListener
from tf2_ros.buffer import Buffer
from tf2_ros import TransformException
from geometry_msgs.msg import PoseStamped

class TransformPublisher(Node):
    def __init__(self):
        super().__init__('transform_publisher')
        self.publisher_ = self.create_publisher(PoseStamped, '/base_link_pose', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # 适当降低频率，根据实际需求调整
        self.timer_ = self.create_timer(0.2, self.publish_transformed_pose)  # 5Hz

    def publish_transformed_pose(self):
        try:
            # 使用当前时间而不是时间为0的时间戳
            now = self.get_clock().now()
            
            # 添加超时和查找最近可用变换
            transform_out = self.tf_buffer.lookup_transform(
                'map',
                'base_link',
                now,
                timeout=Duration(seconds=0.1)  # 添加超时
            )
            
            pose_out = PoseStamped()
            pose_out.header.stamp = now.to_msg()
            pose_out.header.frame_id = 'map'  # 通常设置为目标坐标系
            
            pose_out.pose.position.x = transform_out.transform.translation.x
            pose_out.pose.position.y = transform_out.transform.translation.y
            pose_out.pose.position.z = transform_out.transform.translation.z
            
            pose_out.pose.orientation.x = transform_out.transform.rotation.x
            pose_out.pose.orientation.y = transform_out.transform.rotation.y
            pose_out.pose.orientation.z = transform_out.transform.rotation.z
            pose_out.pose.orientation.w = transform_out.transform.rotation.w
            
            self.publisher_.publish(pose_out)
            
        except TransformException as e:
            self.get_logger().warn(f'Transform not available: {e}')
        except Exception as e:
            self.get_logger().error(f'Unexpected error: {e}')

def main(args=None):
    rclpy.init(args=args)
    transform_publisher = TransformPublisher()
    
    try:
        rclpy.spin(transform_publisher)
    except KeyboardInterrupt:
        pass
    except ExternalShutdownException:
        # 外部(进程组/launch)已触发 shutdown，属正常退出
        pass
    finally:
        transform_publisher.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()