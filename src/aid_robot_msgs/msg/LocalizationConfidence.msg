std_msgs/Header header

# 最终判定：定位是否可信
bool trusted

# 平滑后的置信度分数 [0.0, 1.0]
float32 score

# 状态枚举
uint8 state
uint8 STATE_NOT_EVALUABLE = 0   # 无法评估（无地图/TF/激光）
uint8 STATE_TRUSTED       = 1   # 可信
uint8 STATE_NOT_TRUSTED   = 2   # 不可信

# 原因码
uint8 reason
uint8 REASON_OK              = 0
uint8 REASON_NO_MAP          = 1   # 地图未到达
uint8 REASON_TF_FAILED       = 2   # TF 获取失败
uint8 REASON_FEW_POINTS      = 3   # 有效激光点不足
uint8 REASON_LASER_TIMEOUT   = 4   # 激光数据超时
uint8 REASON_LOW_SCORE       = 5   # 命中率低于阈值
uint8 REASON_MAP_TOO_UNKNOWN = 6   # 地图未知区域占比过高

# 调试字段
uint32 valid_points   # 参与统计的有效点数
uint32 hit_points     # 命中障碍物的点数

# 基础可用性标志
bool map_available
bool tf_available
