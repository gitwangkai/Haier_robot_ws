std_msgs/Header header

# 阻挡状态
int32 STATUS_UNKNOWN = -1   # 传感器数据缺失, 无法判断
int32 STATUS_CLEAR = 0      # 无阻挡 (绕障成功 / 障碍物离开 / 当前不在导航)
int32 STATUS_BLOCKED = 1    # 导航中有人或障碍物持续阻挡

int32 block_status          # 上述三个值之一
bool navigating             # 当前是否在导航中(有新鲜全局路径或导航 action 在执行)
bool obstacles_present      # 当前检测半径内是否有点云/激光点 (瞬时值)
float32 nearest_distance    # 最近障碍物到 base_footprint 的水平距离(m), 无则 -1
float32 blocked_seconds     # 本次持续阻挡已累计时长(s), 未阻挡为 0
int32 obstacle_count        # 检测半径内的有效点数 (瞬时值)