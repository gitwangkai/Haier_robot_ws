#!/usr/bin/env python

import rospy
from sensor_msgs.msg import PointCloud2
import numpy as np

class PointCloudListener:
    """点云订阅与解析类：
    - 首帧构造并缓存 numpy dtype
    - 打印前N个点
    - is_array: True 则返回numpy 二维数组， 否则返回原始结构
    """
    def __init__(self, topic: str, print_points=5, is_array=False):
        self.topic = topic
        self.print_points = print_points
        self._dtype: Optional[np.dtype] = None
        self._signature: Optional[Tuple] = None
        self._f_names = []
        self._is_array = is_array
        self.sub = rospy.Subscriber(self.topic, PointCloud2, self.callback, queue_size=1)
        rospy.loginfo("PointCloudListener 已订阅: %s", self.topic)

    # ---------- 构造dtype ----------
    def _build_dtype(self, msg: PointCloud2) -> np.dtype:
        endian = '>' if msg.is_bigendian else '<'
        type_map = {
            1: ('i1', 1), 2: ('u1', 1), 3: ('i2', 2), 4: ('u2', 2),
            5: ('i4', 4), 6: ('u4', 4), 7: ('f4', 4), 8: ('f8', 8)
        }
        names, formats, offsets = [], [], []
        max_end = 0
        for f in msg.fields:
            if f.datatype not in type_map:
                continue
            base_code, size = type_map[f.datatype]
            shape = () if f.count in (0,1) else (f.count,)
            fmt = endian + base_code
            names.append(f.name)
            formats.append((fmt, shape) if shape else fmt)
            offsets.append(f.offset)
            end_pos = f.offset + size * (1 if not shape else np.prod(shape))
            max_end = max(max_end, end_pos)
        itemsize = msg.point_step if msg.point_step > 0 else max_end
        dtype = np.dtype({'names': names, 'formats': formats, 'offsets': offsets, 'itemsize': itemsize})
        return dtype

    def _ensure_dtype(self, msg: PointCloud2) -> np.dtype:
        sig = (msg.is_bigendian, msg.point_step,
               tuple((f.name, f.offset, f.datatype, f.count) for f in msg.fields))
        if self._dtype is None:
            self._dtype = self._build_dtype(msg)
            self._signature = sig
            self._f_names = [f.name for f in msg.fields]
            rospy.loginfo("首次构造dtype: %s", self._dtype)
        elif sig != self._signature:
            rospy.logwarn("PointCloud2字段签名变化，沿用旧dtype; 旧:%s 新:%s", self._signature, sig)
        return self._dtype

    # ---------- 解析 ----------
    def parse_numpy(self, msg: PointCloud2):
        dtype = self._ensure_dtype(msg)
        total = len(msg.data)
        if msg.point_step <= 0:
            rospy.logerr("point_step<=0，无法解析")
            return np.array([])
        if total % msg.point_step != 0:
            rospy.logwarn("data长度(%d)不是point_step(%d)整数倍", total, msg.point_step)
        arr = np.frombuffer(msg.data, dtype=dtype, count= total // msg.point_step)
        if self._is_array:
            points = np.hstack((arr['x'].reshape(-1, 1), arr['y'].reshape(-1, 1), arr['z'].reshape(-1, 1)))
            for f_name in self._f_names:
                if f_name in ('x', 'y', 'z'):
                    continue
                points = np.hstack((points, arr[f_name].reshape(-1, 1)))
            return points
        else:
            return arr

    # ---------- 回调 ----------
    def callback(self, msg: PointCloud2):
        pts = self.parse_numpy(msg)
        if pts.size == 0:
            return
        show_n = min(self.print_points, pts.shape[0])
        rospy.loginfo_once("字段: %s", self._f_names)
        #打印时间戳
        rospy.loginfo("时间戳: %s", msg.header.stamp)
        rospy.loginfo("点云: width=%d height=%d total=%d(点)", msg.width, msg.height, pts.shape[0])
        if self._is_array:
            for i in range(show_n):
                rospy.loginfo("点%d: %s", i+1, pts[i])
        else:
            for i in range(show_n):
                row = {name: pts[name][i] for name in pts.dtype.names}
                rospy.loginfo("点%d: %s", i+1, row)


def main():
    rospy.init_node("tanway_pointcloud_listener")
    topic = rospy.get_param("~topic", "/tanwaylidar_pointcloud")
    print_points = rospy.get_param("~print_points", 5)
    PointCloudListener(topic, print_points, is_array=True)
    rospy.loginfo("点云订阅节点已启动，监听 %s", topic)
    rospy.spin()

if __name__ == "__main__":
    main()
