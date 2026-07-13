#!/usr/bin/env python3
"""深度相机点云到局部地图延迟测试.

测量管线各阶段延迟:
  1. 相机驱动延迟:  raw cloud header.stamp -> raw cloud 到达 (相机发布延迟)
  2. 滤波处理延迟:  raw cloud 到达 -> filtered cloud 到达 (PointCloudFilter)
  3. 代价地图延迟:  filtered cloud 到达 -> costmap 到达 (voxel_layer)
  4. 端到端延迟:    raw cloud header.stamp -> costmap 到达

管线:
  /aurora_2/points2 (raw) --[PointCloudFilter]--> /aurora_2/points2_filted
  /aurora_2/points2_filted + /aurora_1/points2 --[voxel_layer]--> /local_costmap/costmap

PointCloudFilter 保留原始 header.stamp, 可按时间戳匹配 raw/filtered.
局部代价地图 update_frequency=10Hz, publish_frequency=5Hz.
注: costmap_updates 仅在代价地图变化时发布, 静态环境无数据;
    /local_costmap/costmap (OccupancyGrid) 按 publish_frequency 稳定发布.

运行: ros2 run aid_robot_py pointcloud_latency_test
可选参数:
  --ros-args -p raw_topic:=/aurora_2/points2 \\
              -p filtered_topic:=/aurora_2/points2_filted \\
              -p costmap_topic:=/local_costmap/costmap \\
              -p stats_period:=5.0 -p verbose:=false
"""
import threading
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid


class LatencyStats:
    """滚动窗口统计: count/min/max/avg/p95."""

    def __init__(self, name, window=300):
        self.name = name
        self._lock = threading.Lock()
        self._samples = deque(maxlen=window)

    def add(self, value_sec):
        with self._lock:
            self._samples.append(value_sec)

    def summary(self):
        with self._lock:
            if not self._samples:
                return None
            vals = sorted(self._samples)
            n = len(vals)
            avg = sum(vals) / n
            p95_idx = min(int(n * 0.95), n - 1)
            return {
                'count': n,
                'min_ms': vals[0] * 1000.0,
                'max_ms': vals[-1] * 1000.0,
                'avg_ms': avg * 1000.0,
                'p95_ms': vals[p95_idx] * 1000.0,
            }


class PointCloudLatencyTest(Node):
    def __init__(self):
        super().__init__('pointcloud_latency_test')

        self.declare_parameter('raw_topic', '/aurora_2/points2')
        self.declare_parameter('filtered_topic', '/aurora_2/points2_filted')
        self.declare_parameter('costmap_topic', '/local_costmap/costmap')
        self.declare_parameter('stats_period', 5.0)
        self.declare_parameter('match_timeout', 2.0)
        self.declare_parameter('verbose', False)

        raw_topic = self.get_parameter('raw_topic').value
        filtered_topic = self.get_parameter('filtered_topic').value
        costmap_topic = self.get_parameter('costmap_topic').value
        stats_period = float(self.get_parameter('stats_period').value)
        self._match_timeout = float(self.get_parameter('match_timeout').value)
        self._verbose = bool(self.get_parameter('verbose').value)

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # raw stamp_ns -> {stamp_ns, arrival_ns, filtered_arrival_ns}
        self._raw_times = {}
        self._lock = threading.Lock()
        self._latest_matched = None  # 最新已匹配 filtered 的 raw entry

        self.stats_driver = LatencyStats('相机驱动 (stamp->raw到达)')
        self.stats_filter = LatencyStats('滤波处理 (raw到达->filtered到达)')
        self.stats_costmap = LatencyStats('代价地图 (filtered到达->costmap到达)')
        self.stats_e2e = LatencyStats('端到端 (stamp->costmap到达)')

        self._raw_count = 0
        self._filtered_count = 0
        self._costmap_count = 0
        self._missed_filter = 0  # filtered 到达但找不到匹配 raw 的次数

        self.create_subscription(PointCloud2, raw_topic, self._raw_cb, sensor_qos)
        self.create_subscription(
            PointCloud2, filtered_topic, self._filtered_cb, sensor_qos)
        # costmap: nav2 publisher uses RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1)
        costmap_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(
            OccupancyGrid, costmap_topic, self._costmap_cb, costmap_qos)

        self._stats_timer = self.create_timer(stats_period, self._print_stats)

        self.get_logger().info(
            f'延迟测试启动:\n'
            f'  raw:      {raw_topic}\n'
            f'  filtered: {filtered_topic}\n'
            f'  costmap:  {costmap_topic}\n'
            f'  统计周期: {stats_period:.1f}s')

    @staticmethod
    def _stamp_ns(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def _raw_cb(self, msg):
        now_ns = self.get_clock().now().nanoseconds
        stamp_ns = self._stamp_ns(msg.header.stamp)
        driver_latency = (now_ns - stamp_ns) / 1e9
        self.stats_driver.add(driver_latency)
        self._raw_count += 1

        with self._lock:
            self._raw_times[stamp_ns] = {
                'stamp_ns': stamp_ns,
                'arrival_ns': now_ns,
                'filtered_arrival_ns': None,
            }
            # 清理超时条目
            cutoff = now_ns - int(self._match_timeout * 1e9)
            expired = [k for k, v in self._raw_times.items()
                       if v['arrival_ns'] < cutoff]
            for k in expired:
                if self._raw_times[k]['filtered_arrival_ns'] is None:
                    self._missed_filter += 1
                del self._raw_times[k]

        if self._verbose:
            self.get_logger().info(
                f'[raw] stamp={stamp_ns / 1e9:.3f} '
                f'driver={driver_latency * 1000:.1f}ms '
                f'points={msg.width * msg.height}')

    def _filtered_cb(self, msg):
        now_ns = self.get_clock().now().nanoseconds
        stamp_ns = self._stamp_ns(msg.header.stamp)
        self._filtered_count += 1

        with self._lock:
            entry = self._raw_times.get(stamp_ns)
            if entry is not None and entry['filtered_arrival_ns'] is None:
                filter_latency = (
                    now_ns - entry['arrival_ns']) / 1e9
                self.stats_filter.add(filter_latency)
                entry['filtered_arrival_ns'] = now_ns
                self._latest_matched = entry

                if self._verbose:
                    self.get_logger().info(
                        f'[filtered] stamp={stamp_ns / 1e9:.3f} '
                        f'filter={filter_latency * 1000:.1f}ms '
                        f'points={msg.width * msg.height}')
            else:
                self._missed_filter += 1
                if self._verbose:
                    self.get_logger().warn(
                        f'[filtered] 无匹配 raw, stamp={stamp_ns / 1e9:.3f}')

    def _costmap_cb(self, msg):
        now_ns = self.get_clock().now().nanoseconds
        self._costmap_count += 1

        with self._lock:
            entry = self._latest_matched

        if entry is not None and entry['filtered_arrival_ns'] is not None:
            costmap_latency = (
                now_ns - entry['filtered_arrival_ns']) / 1e9
            self.stats_costmap.add(costmap_latency)

            e2e_latency = (now_ns - entry['stamp_ns']) / 1e9
            self.stats_e2e.add(e2e_latency)

            if self._verbose:
                self.get_logger().info(
                    f'[costmap] costmap={costmap_latency * 1000:.1f}ms '
                    f'e2e={e2e_latency * 1000:.1f}ms '
                    f'w={msg.info.width} h={msg.info.height}')

    def _print_stats(self):
        self.get_logger().info(
            f'===== 延迟统计 (raw={self._raw_count} '
            f'filt={self._filtered_count} '
            f'costmap={self._costmap_count} '
            f'missed={self._missed_filter}) =====')
        for stats in (self.stats_driver, self.stats_filter,
                      self.stats_costmap, self.stats_e2e):
            s = stats.summary()
            if s is None:
                self.get_logger().info(f'  {stats.name}: 无数据')
            else:
                self.get_logger().info(
                    f'  {stats.name}:\n'
                    f'    n={s["count"]}  '
                    f'min={s["min_ms"]:.1f}ms  '
                    f'avg={s["avg_ms"]:.1f}ms  '
                    f'p95={s["p95_ms"]:.1f}ms  '
                    f'max={s["max_ms"]:.1f}ms')


def main(args=None):
    rclpy.init(args=args)
    node = PointCloudLatencyTest()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info('KeyboardInterrupt, 关闭中...')
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
