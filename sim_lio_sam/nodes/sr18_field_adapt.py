#!/usr/bin/env python3
"""SR18 adapter: Gazebo multi-ring LaserScan -> LIO-SAM Ouster PointCloud2.

gz-sim8's gpu_lidar publishes a `gz.msgs.LaserScan` carrying ALL 18 vertical
rings in one message: `count`=600 horizontal samples and `ranges` is the
flattened ring-major array of count*vertical_count = 600*18 = 10800 values.
robs_gz_bridge converts it to ROS 2 `sensor_msgs/msg/LaserScan`, which HAS
NO `count` field and drops the vertical_count/vertical_angle fields. The
ranges array keeps all 10800 values, so:
  - horizontal count = ranges.size / n_scans
  - horizontal step  = msg.angle_increment
  - vertical FOV     = hardcoded to SR18 spec (-8deg..+40deg, 18 rings)

Output layout (20 bytes/point), same as before so LIO-SAM OUSTER path runs:
  x float32 @0   y float32 @4   z float32 @8
  ring uint8 @12 (3 bytes pad)   t uint32 ns @16
"""
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2, PointField


class SR18FieldAdapt(Node):
    def __init__(self):
        super().__init__('sr18_field_adapt')
        self.declare_parameter('n_scans', 18)
        self.declare_parameter('horizon', 600)
        self.declare_parameter('scan_rate_hz', 5.0)
        self.n_scans = int(self.get_parameter('n_scans').value)
        self.horizon = int(self.get_parameter('horizon').value)
        self.scan_rate_hz = float(self.get_parameter('scan_rate_hz').value)

        # SR18 vertical FOV edges (degrees), fixed by sensor spec
        self.elev_min_deg = -8.0
        self.elev_max_deg = 40.0
        self.elev_min_rad = np.radians(self.elev_min_deg)
        self.elev_max_rad = np.radians(self.elev_max_deg)
        # vertical angle step per ring
        self.vert_step = (self.elev_max_rad - self.elev_min_rad) / (self.n_scans - 1)
        # relative scan period in ns (kept < uint32 max)
        self.scan_period_ns = int(1e9 / self.scan_rate_hz)

        hz = self.scan_rate_hz
        self.get_logger().info(
            'SR18 adapter ready: n_scans=%d horizon=%d rate=%.2f Hz' %
            (self.n_scans, self.horizon, hz))

        self.create_subscription(LaserScan, '/sr18/points', self.on_scan, 50)
        self.pub = self.create_publisher(PointCloud2, '/sr18/points_adapted', 50)

    def on_scan(self, msg):
        try:
            out = self._adapt(msg)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error('adapt failed: %s' % e)
            return
        if out is not None:
            self.pub.publish(out)

    def _adapt(self, msg):
        ranges = np.array(msg.ranges, dtype=np.float64)
        # ROS 2 LaserScan has no `count` field — derive horizontal count
        # from the flattened ring-major ranges array: count = total / n_scans
        if ranges.size == 0 or ranges.size % self.n_scans != 0:
            self.get_logger().warn(
                'bad scan: ranges=%d not divisible by n_scans=%d' %
                (ranges.size, self.n_scans))
            return None
        count = ranges.size // self.n_scans
        if count <= 0:
            self.get_logger().warn('bad scan: count=0')
            return None
        n = self.n_scans
        ranges = ranges[:count * n].reshape(n, count)

        angle_min = float(msg.angle_min)
        # ROS 2 LaserScan uses angle_increment (not angle_step)
        angle_step = float(msg.angle_increment)
        if angle_step <= 0.0:
            # fallback: derive from FOV span
            angle_max = float(msg.angle_max) if msg.angle_max is not None else \
                angle_min + 2.0 * np.pi
            angle_step = (angle_max - angle_min) / max(count - 1, 1)
        rmin = float(msg.range_min) if msg.range_min is not None else 0.0
        rmax = float(msg.range_max) if msg.range_max is not None else 30.0
        rmin = rmin if rmin > 0 else 0.0
        rmax = rmax if rmax > rmin else 30.0

        # horizontal angles (az) and vertical angles (elev)
        az = angle_min + np.arange(count) * angle_step          # (count,)
        elev = self.elev_min_rad + np.arange(n) * self.vert_step  # (n,)

        valid = np.isfinite(ranges) & (ranges >= rmin * 0.5) & (ranges < rmax * 0.999)
        r = np.where(valid, ranges, 0.0)

        cos_elev = np.cos(elev)[:, None]                        # (n,1)
        x = r * cos_elev * np.cos(az)[None, :]
        y = r * cos_elev * np.sin(az)[None, :]
        z = r * np.sin(elev)[:, None]

        total = count * n
        x = x.ravel()
        y = y.ravel()
        z = z.ravel()

        # ring index (0..n-1) repeating per horizontal line, ring-major
        ring = np.repeat(np.arange(n, dtype=np.uint8), count)

        # t: relative acquisition time within the scan, driven by horizontal
        # sweep position (all rings at the same az are measured together).
        # Prefer the message's own time_increment (s between horizontal
        # samples); fall back to uniform estimate over one scan period.
        i_idx = np.tile(np.arange(count, dtype=np.float64), n)
        ti = float(msg.time_increment)
        if ti > 0.0:
            t_ns = i_idx * ti * 1e9
        else:
            t_ns = (i_idx / count) * self.scan_period_ns
        t = np.minimum(np.rint(t_ns), 2.0**31 - 1).astype(np.uint32)  # clamp

        out_dt = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                           ('ring', '<u1'), ('pad', '<u1', (3,)), ('t', '<u4')])
        arr = np.zeros(total, dtype=out_dt)
        arr['x'] = x.astype('<f4')
        arr['y'] = y.astype('<f4')
        arr['z'] = z.astype('<f4')
        arr['ring'] = ring
        arr['t'] = t

        out_msg = PointCloud2()
        out_msg.header = msg.header
        out_msg.height = 1
        out_msg.width = total
        out_msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='ring', offset=12, datatype=PointField.UINT8, count=1),
            PointField(name='t', offset=16, datatype=PointField.UINT32, count=1),
        ]
        out_msg.is_bigendian = False
        out_msg.point_step = 20
        out_msg.row_step = 20 * total
        out_msg.data = arr.tobytes()
        out_msg.is_dense = True
        return out_msg


def main(args=None):
    rclpy.init(args=args)
    node = SR18FieldAdapt()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
