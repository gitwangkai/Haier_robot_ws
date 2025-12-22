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
        
        # 保存获取到的Z轴偏移
        self.z_offset = None
        self.tf_acquired = False
        
        # 先以较慢频率尝试获取TF
        self.timer = self.create_timer(0.1, self.try_get_transform)
        
    def try_get_transform(self):
        """尝试获取TF变换，成功后切换到静态发布模式"""
        if self.tf_acquired:
            return
            
        try:
            # 获取 base_footprint 到 imu_body_link 的变换
            transform = self.tf_buffer.lookup_transform(
                'base_footprint', 
                'imu_body_link',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.5)
            )
            
            # 保存Z轴偏移
            self.z_offset = transform.transform.translation.z
            self.tf_acquired = True
            
            self.get_logger().info(f'成功获取TF变换，Z偏移: {self.z_offset:.4f}m，切换到100Hz静态发布模式')
            
            # 销毁旧定时器，创建新的100Hz定时器
            self.timer.cancel()
            self.timer = self.create_timer(0.01, self.publish_static_transform)  # 100Hz
            
        except Exception as e:
            # 在获取到TF之前会一直报错，这是正常的
            pass
    
    def publish_static_transform(self):
        """以100Hz频率发布静态变换"""
        if not self.tf_acquired or self.z_offset is None:
            return
            
        # 创建 map -> carto_map 的静态变换
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'carto_map'
        
        # X, Y 保持为0（水平对齐）
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        # Z轴补偿IMU的高度
        t.transform.translation.z = self.z_offset
        
        # 姿态保持一致
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = 0.0
        t.transform.rotation.w = 1.0
        
        self.tf_broadcaster.sendTransform(t)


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
