# 海尔 S01 机器人 — 服务器端 RViz2 全景可视化操作手册

本文档详细说明如何从独立可视化计算服务器（Ubuntu 24.04）连接并启动海尔 S01 具身服务机器人的 RViz2 三维全景监控与交互工作台。

---

## 1. 硬件架构与通信拓扑

| 节点类型 | 主机 IP | 操作系统 / 架构 | ROS 2 版本 | DDS 中间件配置 |
| :--- | :--- | :--- | :--- | :--- |
| **机器人机载主板** | `172.168.100.172` | Android / Aidlux (高通 8 核 ARM64) | ROS 2 Humble | Eclipse CycloneDDS (`ROS_DOMAIN_ID=15`) |
| **独立显示服务器** | `172.168.101.64` | Ubuntu 24.04 LTS (x86_64) | ROS 2 Jazzy | Eclipse CycloneDDS (`ROS_DOMAIN_ID=15`) |

### DDS 通信对齐原则
* **DDS 实现**：两端统一强制采用 `rmw_cyclonedds_cpp`；
* **域 ID 隔离**：两端严格统一指定为 `ROS_DOMAIN_ID=15`；
* **跨子网通信**：通过 `/home/user/cyclonedds.xml` 配置文件，在 `<Peers>` 中配置单播对等点 `172.168.100.172`，彻底打通跨网段 ROS 2 话题自动发现。

---

## 2. 极简一键启动方式（日常使用推荐）

### 方式一：服务器桌面双击启动（最便捷）
1. 打开服务器桌面（通过物理显示器、向日葵远程控制、VNC 或 AnyDesk 接入 `172.168.101.64`）；
2. 在桌面上找到并双击 **`海尔S01机器人 RViz2`** 快捷方式图标（文件名为 `RViz2-Robot.desktop`）；
3. 系统将自动清理残留进程、加载 URDF 3D 动力学网格并拉起 RViz2 监控界面。

---

### 方式二：服务器终端一键脚本启动
在服务器终端中直接运行预置封装脚本：
```bash
/home/user/dock_viewer/start_rviz.sh
```

---

### 方式三：通过 SSH 远程拉起服务器屏幕画面
如果您通过 SSH 登录到服务器 `user@172.168.101.64`，希望将 RViz2 直接渲染在服务器的物理/虚拟桌面（`:0`）上供现场人员观察，可执行：
```bash
DISPLAY=:0 nohup /home/user/dock_viewer/start_rviz.sh > /home/user/dock_viewer/rviz.log 2>&1 < /dev/null &
```

---

## 3. 从零手动启动全流程（底层命令与排障模式）

如果您需要在新的终端窗口中调试或自建启动流，请严格按以下步骤依次执行：

### 步骤 1：加载 ROS 2 环境与通信变量
```bash
# 1. 加载 ROS 2 Jazzy 底层环境
source /opt/ros/jazzy/setup.bash

# 2. 绑定 ROS 域 ID（必须为 15）
export ROS_DOMAIN_ID=15

# 3. 指定中间件实现为 CycloneDDS
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# 4. 指定 CycloneDDS 跨网段对等点配置文件
export CYCLONEDDS_URI=/home/user/cyclonedds.xml

# 5. 追加机器人 URDF 与 3D 传感器 Mesh 网格资源包搜索路径
export AMENT_PREFIX_PATH="/opt/ros/jazzy:/home/user/dock_viewer/install"

# 6. 指定 X11 图形显示端口（本地终端启动通常为 :0）
export DISPLAY="${DISPLAY:-:0}"
```

### 步骤 2：启动 RViz2 并载入预置工程
```bash
# 清理可能残留的死锁进程
pkill -9 -f "rviz2" 2>/dev/null || true
sleep 0.5

# 启动 RViz2
rviz2 -d /home/user/dock_viewer/full_robot.rviz
```

---

## 4. 关键图层与通信 QoS 策略配置（避坑关键）

在 RViz2 的左侧 **Displays** 面板中，预置工程已经为您配置好所有核心图层。若后续手动添加图层，**必须严格遵循以下通信策略**，否则会出现“无画面”、“不更新”或“报错红标”：

| 监控项目 | 对应图层类型 (Class) | 监听话题 (Topic) | 必须配置的 QoS 策略 | 作用与避坑说明 |
| :--- | :--- | :--- | :--- | :--- |
| **机器人 3D 结构体** | `RobotModel` | `/robot_description` | **`Durability Policy: Transient Local`** | **核心踩坑点**！机器人底层仅在开机时锁存发布一次模型。若配为 `Volatile`，打开 RViz 时将永远显示不出车体模型。 |
| **2D 激光雷达点云** | `LaserScan` | `/scan` | **`Reliability Policy: Reliable`** | **核心踩坑点**！激光雷达驱动为 Reliable 模式，若 RViz 配为 `Best Effort`，点云数据将被 DDS 通信层全部静默丢弃。 |
| **SLAM / 导航全局地图** | `Map` | `/map` | **`Durability Policy: Transient Local`** | 地图数据为静态/慢速广播，必须使用历史锁存拉取。 |
| **双反光条与中轴线 3D 标牌** | `MarkerArray` | `/dock_detector_markers` | 默认 QoS | 实时显示回充算法解算的反光柱拟合球体、中轴法向量与停靠参考线。 |
| **算法解算桩位姿态** | `Pose` | `/detected_dock_pose` | 默认 QoS | 实时显示纯激光算法检测到的桩面中心姿态箭头。 |
| **反光条聚类高反点云** | `PointCloud2` | `/dock_reflector_cloud` | 默认 QoS | 高亮显示回充算法过滤出的高反射强度点云。 |
| **实时位姿与坐标系** | `TF` | `/tf` / `/tf_static` | 默认 QoS | 监控底盘 63 个物理与算法坐标系的树状转换关系。 |
| **全局规划路径** | `Path` | `/plan` | 默认 QoS | 显示 Nav2 全局规划器生成的导航路径。 |
| **局部避障轨迹** | `Path` | `/transformed_global_plan` | 默认 QoS | 显示控制器跟踪时的实时局部前瞻轨迹。 |

---

## 5. 视角切换与地图交互操作技巧

进入 RViz2 界面后，在右侧的 **`Views`** 面板中，已为您预设好 3 种最佳视图模式：

### 1. `2D TopDown View`（二维俯视平移视角 - 日常建图与导航推荐）
* **操作方式**：**直接按住鼠标左键拖拽**，即可平移整张室内地图；
* **缩放方式**：滚动鼠标滚轮前后推拉；
* **特点**：消除 3D 透视变形，类似高德地图/百度地图的操作体验，非常适合观察全局巡航路线。

### 2. `Follow Robot`（锁定跟随机器人视角）
* **操作方式**：画面中心始终与小车底盘 `base_link` 绑定；小车在室内移动时，视角自动平滑跟随，适合近距离观察底盘避障与回充姿态调整细节。

### 3. `3D Orbit View`（三维自由环绕视角）
* **操作方式**：
  * **按住鼠标左键拖动**：三维空间自由旋转视角；
  * **按住 Shift + 鼠标左键拖动**（或按住鼠标中键）：平移画面；
  * **滚动鼠标滚轮**：缩放视角；
* **特点**：用于全方位观察机器人 3D 关节、头部屏幕、机械臂、前后避空槽及传感器网格空间装配关系。

---

## 6. 在地图上点选下发导航目标（2D Goal Pose）

如需通过 RViz 直接指挥机器人导航到房间任意位置：
1. 确认机器人已完成建图与定位，在 Displays 面板中确认 `/map` 与 `RobotModel` 正常渲染；
2. 在 RViz2 顶部工具栏中，点击高亮 **`2D Goal Pose`** 按钮；
3. 将鼠标移动到地图中的目标点，**按住鼠标左键不要松开**；
4. 拖动鼠标拉出一个**绿色方向箭头**（箭头的指向即为小车到达终点后的车头朝向）；
5. 松开鼠标左键，Nav2 导航栈将立刻规划路径，机器人底盘随即启动平稳驶向目标点。

---

## 7. 常见故障排查（FAQ）

### Q1：打开 RViz2 后，RobotModel 状态显示红色 Error，视口内看不到机器人？
* **原因**：RViz2 的 QoS 策略配成了 `Volatile`，未向机器人底层请求开机锁存数据。
* **解决方法**：在左侧展开 `RobotModel` -> `Description Topic`，将 **`Durability Policy`** 改为 **`Transient Local`**。

### Q2：激光点云 `/scan` 没有绿点，Displays 中 LaserScan 报 Warning？
* **原因**：雷达 QoS 策略失配。
* **解决方法**：在左侧展开 `LaserScan` -> `Topic`，将 **`Reliability Policy`** 改为 **`Reliable`**。

### Q3：通过 SSH 远程启动时提示 `could not connect to display` 或 `xcb error`？
* **原因**：未指定 X11 桌面渲染端口。
* **解决方法**：在启动命令前显式指定 `DISPLAY=:0`（例如 `DISPLAY=:0 /home/user/dock_viewer/start_rviz.sh`）。

### Q4：网络通信异常，看不到任何话题（Topic 列表为空）？
* **原因**：DDS 环境变量未生效或网络防火墙阻断。
* **排查步骤**：
  1. 在服务器执行 `echo $ROS_DOMAIN_ID`，必须输出 `15`；
  2. 测试机器人连通性：`ping 172.168.100.172`；
  3. 检查 CycloneDDS 单播配置：查看 `cat /home/user/cyclonedds.xml` 中是否存在 `<Peer address="172.168.100.172" />`；
  4. 验证雷达话题：`source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=15 && ros2 topic hz /scan`，正常应输出稳定的 ~15Hz 频率。
