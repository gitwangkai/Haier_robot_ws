# odom_laser_calibra_tool

ROS2 Humble 版本的里程计-激光雷达在线标定工具。

该节点订阅实时激光和轮速数据，缓存一段时间后自动执行：

1. 激光帧间 CSM/ICP 匹配
2. 激光匹配结果与轮速数据时间同步
3. 里程计内参和激光外参标定
4. 在终端输出标定结果和不确定度

## 1. 依赖

- Ubuntu 22.04
- ROS2 Humble
- Eigen3
- `rclcpp`
- `sensor_msgs`
- `geometry_msgs`
- `nav_msgs`
- `rosbag2_cpp`

## 2. 输入话题

默认订阅：

| 参数 | 默认值 | 类型 | 说明 |
| --- | --- | --- | --- |
| `laser_topic` | `/scan` | `sensor_msgs/msg/LaserScan` | 2D 激光雷达数据 |
| `odom_topic` | `/joint_states` | `sensor_msgs/msg/JointState` | 左右轮关节速度 |
| `left_wheel_joint_name` | `wheel_left_joint` | `string` | 左轮关节名称 |
| `right_wheel_joint_name` | `wheel_right_joint` | `string` | 右轮关节名称 |

`odom_topic` 中轮速按 `name` 字段匹配：

- `wheel_left_joint` 对应左轮角速度，读取同下标 `velocity[i]`，单位为 `rad/s`
- `wheel_right_joint` 对应右轮角速度，读取同下标 `velocity[i]`，单位为 `rad/s`

标定算法使用左右轮角速度估计轮半径和轮距，因此这里必须使用 `rad/s`，不要使用 `m/s`。

支持左右轮分别发布为两条 `JointState` 消息，节点会缓存左右轮最新角速度并合成一条标定用轮速数据。

如果实际机器人关节名称不同，通过 launch 参数修改即可。

## 3. 编译

在本机已安装 ROS2 Humble 时：

```bash
cd ~/code/haier-robot-ws
source /opt/ros/humble/setup.bash
colcon build --packages-select odom_laser_calibra_tool
source install/setup.bash
```

使用 Docker 编译：

```bash
docker run --rm \
  -v "$PWD":/root/ros2_ws \
  -w /root/ros2_ws \
  osrf/ros:humble-desktop-full \
  bash -lc 'source /opt/ros/humble/setup.bash && colcon build --packages-select odom_laser_calibra_tool'
```

## 4. 运行在线标定

```bash
ros2 launch odom_laser_calibra_tool example.launch.py
```

指定话题：

```bash
ros2 launch odom_laser_calibra_tool example.launch.py \
  laser_topic:=/scan \
  odom_topic:=/joint_states \
  left_wheel_joint_name:=wheel_left_joint \
  right_wheel_joint_name:=wheel_right_joint
```

## 5. 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `min_scan_count` | `100` | 开始标定前需要缓存的最少激光帧数 |
| `min_odom_count` | `100` | 开始标定前需要缓存的最少轮速数据数量 |
| `max_scan_count` | `1000` | 在线缓存中保留的最大激光帧数 |
| `max_odom_count` | `5000` | 在线缓存中保留的最大轮速数据数量 |
| `calibration_period_sec` | `10.0` | 定时检查/执行标定的周期，单位秒 |
| `outliers_iterations` | `4` | 标定异常值剔除迭代次数 |
| `continuous_calibration` | `false` | 是否持续周期性使用最新缓存重复标定 |
| `output_file` | 空字符串 | 标定成功后保存结果的 YAML 文件路径；为空时自动保存到 `install` 同级的 `config/odom_laser_calibration.yaml` |

示例：

```bash
ros2 launch odom_laser_calibra_tool example.launch.py \
  min_scan_count:=300 \
  min_odom_count:=1000 \
  max_scan_count:=1500 \
  max_odom_count:=8000 \
  calibration_period_sec:=15.0 \
  continuous_calibration:=true
```

如需手动指定保存路径：

```bash
ros2 launch odom_laser_calibra_tool example.launch.py \
  output_file:=/home/dongfang/code/haier-robot-ws/config/odom_laser_calibration.yaml
```

## 6. 输出

标定结果直接打印到终端，并在标定成功后保存到 `output_file` 指定的 YAML 文件。

`output_file` 为空时，节点会读取 `COLCON_PREFIX_PATH` 的第一个路径，取其父目录作为工作区根目录，然后保存到 `install` 同级的 `config` 目录：

```text
<workspace>/config/odom_laser_calibration.yaml
```

例如当前工作区通常保存为：

```text
/home/dongfang/code/haier-robot-ws/config/odom_laser_calibration.yaml
```

保存内容包括：

- `odom.wheel_radius_left`：左轮半径
- `odom.wheel_radius_right`：右轮半径
- `odom.wheel_separation`：轮距
- `laser_to_odom.x`、`laser_to_odom.y`、`laser_to_odom.yaw`：激光到里程计坐标系外参
- `metadata`：保存时间、样本数量、轮速单位和使用的话题/关节名称

终端输出包括：

- 轮距 `Axle between wheels`
- 激光到里程计坐标系的外参：`x`、`y`、`yaw`
- 左右轮半径
- 标定不确定度

## 7. 注意事项

- 在线标定需要机器人运动过程中持续发布激光和左右轮速度。
- 激光和轮速消息必须带有有效时间戳。
- 运动轨迹需要包含足够的平移和旋转，否则矩阵可能奇异，标定会失败。
- 默认只标定一次；如需持续在线更新，设置 `continuous_calibration:=true`。

## 8. References

Censi, Andrea, Franchi, Antonio, Marchionni, Luca & Oriolo, Giuseppe (2013). Simultaneous calibration of odometry and sensor parameters for mobile robots. IEEE Transactions on Robotics, 29, 475-492.
