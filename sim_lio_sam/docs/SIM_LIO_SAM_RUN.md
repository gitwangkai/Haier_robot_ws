# H01 仿真 SR18 LIO-SAM 建图 · 运行与验收

本文档说明如何部署 `sim_lio_sam` 并在仿真中验收 LIO-SAM 建图。方案仅面向
**ROS 2 Jazzy + gz-sim8** 仿真环境，不面向真实机器人。

## 1. 环境依赖

| 组件 | 版本/来源 | 说明 |
|---|---|---|
| OS | Ubuntu 24.04 | 已验证 |
| ROS 2 | **Jazzy**（`/opt/ros/jazzy`） | sr18_gz_direct 构建片段硬编码 Jazzy gz 库路径 |
| gz | gz-sim8（ros_gz_sim） | SR18 以 `gpu_lidar` 传感器注入 |
| 物理引擎 | DART | H01 仿真底座 |
| LIO-SAM | GitHub `TixiaoShan/LIO-SAM` 的 **ros2** 分支 | 包名 `lio_sam`，需单独 clone + 编译 |
| 依赖包 | GTSAM、PCL、OpenCV、cv_bridge | LIO-SAM 编译所需 |

> **跨版本注意**：本方案依赖 Jazzy 的 gz 库路径（`/opt/ros/jazzy/opt` 下的
> vendor 包）。若移植到 Humble，必须同步调整 `sr18_node_cmake_snippet.cmake`
> 中 gz 库的版本目录后缀，不能直接套用。

## 2. 部署步骤

### 2.1 准备目标工作区

在仿真机准备两个工作区（或合为一个）：

```bash
# LIO-SAM 包（独立 clone ros2 分支）
mkdir -p ~/lio_sam_ws/src
cd ~/lio_sam_ws/src
git clone https://gh-proxy.com/https://github.com/TixiaoShan/LIO-SAM.git -b ros2
cd LIO-SAM && git checkout 08af3f3   # 验证通过的提交

# H01 仿真底座（h01_description 等包）
mkdir -p ~/h01_gazebo_ws/ros2_ws/src
# 将 h01_description 等底座包放入，含 URDF、hardware.json、worlds/h01_lab.sdf
```

### 2.2 放置 SR18 适配节点

将 `sim_lio_sam` 的内容落到 h01_description 包内：

```bash
# 节点源码 → h01_description/src/
cp sim_lio_sam/nodes/sr18_gz_direct.cpp  ~/h01_gazebo_ws/ros2_ws/src/h01_description/src/
cp sim_lio_sam/nodes/sr18_field_adapt.py ~/h01_gazebo_ws/ros2_ws/src/h01_description/scripts/

# launch → h01_description/launch/
cp sim_lio_sam/launch/lio_sim.launch.py  ~/h01_gazebo_ws/ros2_ws/src/h01_description/launch/

# SR18 定标参数 → lio_sam/config/
cp sim_lio_sam/config/params_sr18.yaml  ~/lio_sam_ws/src/LIO-SAM/config/
```

### 2.3 集成 SR18 节点构建

将 `sim_lio_sam/cmake/sr18_node_cmake_snippet.cmake` 的构建逻辑并入
`h01_description/CMakeLists.txt`（在 `ament_package()` 之前），并确保
`install(PROGRAMS scripts/sr18_field_adapt.py ...)` 已存在。

### 2.4 校验 URDF 前提

确认 `h01_description/urdf/h01.urdf` 满足
[urdf/urdf_prerequisites.md](../urdf/urdf_prerequisites.md)：存在 `lidar_link`，
经 `lidar_joint`（fixed）连接 `base_link`，位姿
`0.142637576, 0, 0.16640501861572266`，与 launch、params 三处一致。

### 2.5 编译

```bash
# 两个 workspace 分别编译（或统一 source）
cd ~/lio_sam_ws && colcon build --packages-select lio_sam
cd ~/h01_gazebo_ws/ros2_ws && colcon build --packages-select h01_description
```

### 2.6 启动仿真

```bash
source ~/lio_sam_ws/install/setup.bash
source ~/h01_gazebo_ws/ros2_ws/install/setup.bash
ros2 launch h01_description lio_sim.launch.py
```

后台运行（便于日志留存）：

```bash
nohup ros2 launch h01_description lio_sim.launch.py > /tmp/lio_sim.log 2>&1 &
```

## 3. 验收标准

启动后逐项核对，全部满足即为验收通过：

| # | 验收项 | 验证方法 | 通过标准 |
|---|---|---|---|
| 1 | 无 LIO-SAM 报错 | `grep -cE "laser_data_frame\|No data to copy\|Not enough features" /tmp/lio_sim.log` | 计数为 **0** |
| 2 | SR18 点云发布 | 日志出现 `published 10800 points (rings=18 x 600)` | 18 环 × 600 线 |
| 3 | odometry 持续发布 | `ros2 topic hz /lio_sam/mapping/odometry` | ~5 Hz |
| 4 | odometry 随运动增长 | 见下方端到端脚本 | 位姿位移 > 0.3 m |
| 5 | 地图累积 | `ros2 topic echo /lio_sam/mapping/map_global --field width` | 点数持续增长 |

### 3.1 端到端运动验证（验收项 4）

驱动机器人运动，观察 odometry 位姿增长：

```bash
ros2 topic pub --once /base_controller/cmd_vel \
  geometry_msgs/msg/TwistStamped \
  "{header: {stamp: {sec: 0, nanosec: 0}, frame_id: 'base_link'}, \
   twist: {linear: {x: 0.4, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}}"
```

> 需持续发布若干秒。odometry 的 QoS 为 best_effort，用 Python 订阅时注意
> QoS 匹配（见下）。

**验证脚本要点**（完整版可参考会话中的 `e2e_test.py`）：

```python
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
# 订阅须用 BEST_EFFORT，否则与 LIO-SAM 发布端 QoS 不兼容、收不到消息
qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=10)
node.create_subscription(Odometry, '/lio_sam/mapping/odometry', on_odom, qos)
```

记录运动前后位姿，位移 `dist = hypot(dx, dy)` 显著大于 0 即通过。

## 4. 已知问题与排障

### 4.1 主因：LIO-SAM 配置从未被加载（已修复）

**现象**：三类错误并发——
- `"laser_data_frame" passed to lookupTransform ... does not exist`
- `[pcl::fromPCLPointCloud2] No data to copy`
- `Not enough features! Only 0 edge and 0 planar features`

**根因**：LIO-SAM 的 `ParamServer`（`utility.hpp`）只对每个参数做
`declare_parameter(name, 默认值)`，**从不读取 `params_path`**。若 launch 把
YAML 路径当作普通参数字符串传入（`{'params_path': lio_params}`），所有参数
回退到硬编码默认值（`lidarFrame` 回退为 `"laser_data_frame"`、`N_SCAN=64`、
`Horizon_SCAN=512`），与实际 SR18（18/600）不符，引发连锁错误。

**修复**：launch 中 4 个 LIO-SAM 节点的参数改为直接传 YAML 路径字符串，
让 ROS2 在节点构造前加载参数值：

```python
# 修复前（错误）
parameters=[{'params_path': lio_params}, {'use_sim_time': True}]
# 修复后（正确）
parameters=[lio_params, {'use_sim_time': True}]
```

> 本仓库 `lio_sim.launch.py` 已采用修复后的写法。

### 4.2 次要：TF 树分叉（结论：无需处理）

`lidar_link` 理论上存在两个父帧：静态 `base_link -> lidar_link`（URDF）与
动态 `odom -> lidar_link`（mapOptimization 发布）。

**实测结论**：TF 树中 `lidar_link` 的父帧**仅 `odom`**，静态边被动态 TF
覆盖、未出现在树中，整棵树连通无分叉。`lidar_link -> base_link` 经
`lidar_link -> odom -> base_link` 解析正常。**主修复后该分叉不实际影响
建图，无需修改 `mapOptmization.cpp`。**

### 4.3 QoS 不兼容导致收不到 odometry

订阅 `/lio_sam/mapping/odometry` 时若用默认（reliable）QoS，会提示
`incompatible QoS ... RELIABILITY` 且收不到消息。LIO-SAM 以 best_effort
发布，订阅端须匹配（见 3.1）。

### 4.4 进程清理

重启仿真前需彻底清理旧进程，避免端口/资源冲突：

```bash
pkill -f "ros2 launch h01_description lio_sim.launch.py"
# 若残留，按 PID 精确 kill（pgrep -af lio_sim 定位）
```

## 5. 验证记录

本方案已于 2026-11-13 在仿真机（172.168.101.64，Jazzy）端到端验证通过：

- 三类错误计数 0；SR18 发布 10800 点；odometry ~5 Hz 持续发布
- 运动前后位姿 (31.291, 487.383) → (103.945, 4.999)，位移 487.8 m
- 全局地图 `map_global` 累积 188,224 点
