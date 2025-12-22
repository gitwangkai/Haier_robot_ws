#!/usr/bin/env python3
"""
发布 map -> carto_map 的静态变换
补偿 base_footprint 到 imu_body_link 的高度偏移
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import tf2_ros


class MapToCartoMapPublisher(Node):
    def __init__(self):
        super().__init__('map_to_cartomap_publisher')
        
        self.tf_broadcaster = TransformBroadcaster(self)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # 等待TF树建立
        self.get_logger().info('等待 base_footprint -> imu_body_link 变换...')
        
        # 尝试获取高度偏移
        self.timer = self.create_timer(0.1, self.publish_transform)
        
    def publish_transform(self):
        try:
            # 获取 base_footprint 到 imu_body_link 的变换
            transform = self.tf_buffer.lookup_transform(
                'base_footprint', 
                'imu_body_link',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.5)
            )
            
            # 创建 map -> carto_map 的静态变换
            # Z轴取负值以补偿IMU的高度
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'map'
            t.child_frame_id = 'carto_map'
            
            # X, Y 保持为0（水平对齐）
            t.transform.translation.x = 0.0
            t.transform.translation.y = 0.0
            # Z轴补偿IMU的高度（取负值将carto_map降低到base_footprint水平）
            t.transform.translation.z = transform.transform.translation.z
            
            # 姿态保持一致
            t.transform.rotation.x = 0.0
            t.transform.rotation.y = 0.0
            t.transform.rotation.z = 0.0
            t.transform.rotation.w = 1.0
            
            self.tf_broadcaster.sendTransform(t)
            
        except Exception as e:
            # 在获取到TF之前会一直报错，这是正常的
            pass


def main(args=None):
    rclpy.init(args=args)
    node = MapToCartoMapPublisher()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
