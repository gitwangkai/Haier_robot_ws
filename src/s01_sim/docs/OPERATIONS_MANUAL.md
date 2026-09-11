# 海尔 S01 仿真系统服务器部署与运维操作手册

**适用平台**：Ubuntu 22.04 LTS (Jammy) / ROS 2 Humble / Gazebo Fortress 6.18.0 / NVIDIA GPU (CUDA + EGL Headless)  
**基准工作区路径**：`/home/user/Haier_robot_ws`  
**容器镜像名称**：`s01-sim:humble`  
**文档版本**：v1.2.0  
**发布时间**：2026-09-08  

---

## 目录
1. [系统架构与网络拓扑](#1-系统架构与网络拓扑)
2. [环境准备与镜像构建](#2-环境准备与镜像构建)
3. [服务器仿真启动流程](#3-服务器仿真启动流程)
4. [局域网网络与监控访问配置](#4-局域网网络与监控访问配置)
5. [Local Dashboard (8080) 监控看板操作](#5-local-dashboard-8080-监控看板操作)
6. [Foxglove Studio (8765) 三维点云与交互配置](#6-foxglove-studio-8765-三维点云与交互配置)
7. [Nav2 仿真自主导航与航点巡检](#7-nav2-仿真自主导航与航点巡检)
8. [自动化校验体系 (verify_container.sh)](#8-自动化校验体系-verify_containersh)
9. [世界级 RGB-D 诊断探针 (Smoke Test) 使用指南](#9-世界级-rgb-d-诊断探针-smoke-test-使用指南)
10. [核心故障诊断与排查速查表](#10-核心故障诊断与排查速查表)
11. [仿真停止、清理与资源释放流程](#11-仿真停止清理与资源释放流程)

---

## 1. 系统架构与网络拓扑

S01 仿真系统采用完全容器化、环境隔离的微架构设计。宿主机仅需提供 Docker 与 NVIDIA Container Toolkit，所有 ROS 2 Humble、Gazebo Fortress 渲染、控制器及看板逻辑均封装于容器内部。

```
┌─────────────────────────────────────────────────────────────────────────────┐
│ 宿主机 (Server): /home/user/Haier_robot_ws                                  │
│ NVIDIA Driver (CUDA + EGL)                                                  │
│                                                                             │
│  ┌───────────────────────────────────────────────────────────────────────┐  │
│  │ Docker 容器: s01-sim (网络隔离 / ROS_DOMAIN_ID=15 / CycloneDDS)       │  │
│  │                                                                       │  │
│  │  [Gazebo Fortress 6.18] ──(EGL Headless)── GPU 物理仿真 & Ogre2 渲染   │  │
│  │        │                                                              │  │
│  │        ├── /camera/depth_down/image_raw, /depth/image_raw             │  │
│  │        ├── /camera/depth_up/image_raw, /depth/image_raw               │  │
│  │        ├── /camera/head/image_raw, /camera/wrist/image_raw            │  │
│  │        ├── /scan, /sim/ultrasonic_scan, /odom, /clock                 │  │
│  │        ▼                                                              │  │
│  │  [ros_gz_bridge] ── ros2_control (diff_drive + joint controllers)     │  │
│  │        │                                                              │  │
│  │        ├── [depth_image_proc] ──> /camera/depth_{down,up}/points      │  │
│  │        ├── [Nav2 Stack] ───────> /cmd_vel, 规划路径与代价地图         │  │
│  │        ├── [Foxglove Bridge] ──> WebSocket 端口 8765                 │  │
│  │        └── [Dashboard.py] ─────> HTTP Web 看板 端口 8080              │  │
│  └───────────────────────────────────────────────────────────────────────┘  │
│           ▲                                         ▲                       │
│           │                                         │                       │
│   端口映射: 8080:8080                      端口映射: 8765:8765              │
└───────────┼─────────────────────────────────────────┼───────────────────────┘
            │                                         │
            ▼                                         ▼
   [局域网浏览器客户端]                      [Foxglove Studio 客户端]
   http://<SERVER_IP>:8080/                  ws://<SERVER_IP>:8765
```

### 核心服务端口与协议对照

| 服务 | 容器内端口 | 宿主映射端口 | 协议 | 用途说明 |
| :--- | :--- | :--- | :--- | :--- |
| **Browser Dashboard** | `8080` | `8080` | HTTP / REST | 轻量无依赖 Web 遥测看板、四路图像/深度流查看 |
| **Foxglove Bridge** | `8765` | `8765` | WebSocket | 工业级可视化套件，查看 TF 树、3D 点云与激光雷达 |
| **ROS 2 CycloneDDS** | 动态单播 | 容器回环 (`lo`) | UDP / RTPS | Domain ID: 15，严格启用 `ROS_LOCALHOST_ONLY=1` |

---

## 2. 环境准备与镜像构建

### 2.1 依赖检查
在服务器宿主机上确认驱动正常：
```bash
# 验证 NVIDIA GPU 与容器驱动运行时
nvidia-smi
docker run --rm --gpus all nvidia/cuda:11.7.1-base-ubuntu22.04 nvidia-smi
```

### 2.2 进入工作区
```bash
cd /home/user/Haier_robot_ws
```

### 2.3 构建专用 Docker 镜像
使用安全实体化构建脚本，自动规避软链接断链并隔离上下文：
```bash
# 执行上下文物化与 Docker 镜像构建
IMAGE_TAG=s01-sim:humble ./src/s01_sim/docker/build_context.sh /home/user/Haier_robot_ws/build/docker_context

# 检查镜像构建结果
docker images | grep s01-sim
```

---

## 3. 服务器仿真启动流程

`scripts/run.sh` 是最高优先级的标准化入口。支持纯 CPU Mock 模式与全 GPU Fortress 真实物理渲染模式。

### 3.1 模式 A：GPU Fortress 真实仿真模式（推荐生产使用）
启动完整的物理碰撞引擎、Ogre2 无头渲染管线、双路 RGB-D 点云重建与 Web 监控看板：
```bash
cd /home/user/Haier_robot_ws

# 默认安全模式（仅监听服务器 127.0.0.1，通过 SSH 隧道转发）
./src/s01_sim/scripts/run.sh gpu

# 局域网广播模式（允许同一内网 IP 直接访问看板）
BIND_ADDR=0.0.0.0 ./src/s01_sim/scripts/run.sh gpu
```

### 3.2 模式 B：Mock 快速验证模式（无 GPU 依赖）
无需 GPU 或物理引擎，仅启动 ROS 2 Control 与模拟里程计，适用于低资源环境测试控制器逻辑：
```bash
cd /home/user/Haier_robot_ws
BIND_ADDR=0.0.0.0 ./src/s01_sim/scripts/run.sh mock
```

### 3.3 模式 C：进入容器交互式调试终端
```bash
cd /home/user/Haier_robot_ws
./src/s01_sim/scripts/run.sh bash
```
进入容器后可执行标准 ROS 2 检查：
```bash
ros2 topic list
ros2 node list
ros2 topic hz /camera/depth_down/image_raw
ros2 topic hz /camera/depth_down/depth/image_raw
```

---

## 4. 局域网网络与监控访问配置

服务器通常部署在机房或实验区，客户端在工控机、开发笔记本或移动平板上通过局域网连接。

假设服务器内网 IP 为：`172.168.101.64`

### 方式 1：局域网直接访问（推荐实验室局域网）
在服务器端以 `BIND_ADDR=0.0.0.0` 启动容器后，同网段客户端直接访问：
- **Web 监控看板**：`http://172.168.101.64:8080/`
- **Foxglove 连接地址**：`ws://172.168.101.64:8765`

若无法打开，请在服务器宿主机检查防火墙放行：
```bash
# 检查端口监听状态
sudo ss -tulpn | grep -E '8080|8765'

# 若启用 UFW，允许局域网端口访问
sudo ufw allow 8080/tcp
sudo ufw allow 8765/tcp
```

### 方式 2：SSH 端口转发（高安全性 / 跨网段云服务器）
当服务器禁止对外暴露高位端口，或者默认以 `BIND_ADDR=127.0.0.1` 启动时，使用客户端 SSH 本地隧道：
```bash
# 在客户端笔记本终端执行（将服务器回环映射至本地）：
ssh -N -L 8080:127.0.0.1:8080 -L 8765:127.0.0.1:8765 user@172.168.101.64
```
连接建立后，客户端直接打开：
- **Web 监控看板**：`http://localhost:8080/`
- **Foxglove 连接地址**：`ws://localhost:8765`

---

## 5. Local Dashboard (8080) 监控看板操作

Dashboard 是纯前端内嵌、0 外部 CDN 依赖的轻量实时遥测看板，具有“绝对真实性契约（Strict Truthfulness）”——绝不伪造数据，断流时明确提示。

### 5.1 界面功能布局
打开 `http://<SERVER_IP>:8080/` 后，主界面包含四大模块：
1. **System Health & Telemetry**：
   - 节点与仿真时钟（Sim Time / Clock）健康度
   - 2D 激光雷达（Scan）：有效光束数量、最近距离与最远距离
   - 双路 RGB-D 点云计数：`depth_down/points` 与 `depth_up/points` 接收点数
   - 超声波测距（Ultrasonic）与平面底盘航向（Yaw / Odometry）
   - Nav2 导航状态（`IDLE` 或 `NAVIGATING`）
2. **Camera Viewports (4路相机并发监控)**：
   - **Head Camera**：头部广角 RGB 可视图像
   - **Wrist Camera**：右臂手腕操作 RGB 图像
   - **Depth Down (RGB & Depth)**：机器人下视地面避障相机（RGB 实时图 + 32FC1 伪彩色深度图）
   - **Depth Up (RGB & Depth)**：机器人上视高空避障相机（RGB 实时图 + 32FC1 伪彩色深度图）

### 5.2 状态判定说明
- **绿色 [ACTIVE]**：话题正常接收中，实时更新。
- **灰色 [UNAVAILABLE]**：话题尚未发布，系统进入等待状态，相机返回带状态文本的矢量占位图。
- **橙色 [STALE]**：话题曾在过去发布，但超出了 `3.0s` 未有新帧到达，显示已停流时长。

---

## 6. Foxglove Studio (8765) 三维点云与交互配置

Foxglove Studio 用于三维空间交互、高精度点云审查与机器人 TF 坐标系查看。

### 6.1 连接配置步骤
1. 下载并安装 [Foxglove Studio](https://foxglove.dev/download)。
2. 打开客户端，点击 **Open Connection**。
3. 选择协议类型：**Foxglove WebSocket**。
4. 输入连接 URL：`ws://172.168.101.64:8765`（或隧道模式 `ws://localhost:8765`）。
5. 点击 **Open** 确认连接。

### 6.2 常用面板（Panel）添加建议
- **3D 面板 (3D View)**：
  - Frame：选择 `base_footprint` 或 `odom`
  - 显示组件：
    - `PointCloud`：订阅 `/camera/depth_down/points`（颜色模式可按 Height 或 Intensity）
    - `PointCloud`：订阅 `/camera/depth_up/points`
    - `LaserScan`：订阅 `/scan`
    - `RobotModel`：订阅 `/robot_description`，查看三维机器人模型姿态与关节旋转
    - `TF`：打开坐标系轴线显示
- **Image 面板 (Image View)**：
  - Panel 1：`/camera/depth_down/image_raw`
  - Panel 2：`/camera/depth_down/depth/image_raw`
- **Plot 面板**：
  - 订阅 `/odom/twist/twist/linear/x` 与 `/cmd_vel/linear/x` 对比跟踪曲线。

---

## 7. Nav2 仿真自主导航与航点巡检

### 7.1 启动 Nav2 导航仿真系统
如需开启包含局部代价地图、全局规划器及 DWB 轨迹跟踪的导航系统：
```bash
cd /home/user/Haier_robot_ws

# 在容器内启动 Nav2 导航模式
docker exec -it s01-sim bash -c "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && ros2 launch s01_sim nav_sim.launch.py backend:=fortress"
```
或者直接在宿主机启动包含 Nav2 的复合容器：
```bash
BIND_ADDR=0.0.0.0 docker run --rm --name s01-sim-nav --gpus all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib \
  -e ROS_DOMAIN_ID=15 \
  -e ROS_LOCALHOST_ONLY=1 \
  -e CYCLONEDDS_URI=file:///ws/src/s01_sim/config/cyclonedds.xml \
  -p 8080:8080 -p 8765:8765 \
  s01-sim:humble ros2 launch s01_sim dashboard.launch.py backend:=fortress enable_nav2:=true
```

### 7.2 发布单点导航目标 (2D Goal Pose)
通过容器终端发布导航目标点（以展厅地图坐标系 `map` 为参考）：
```bash
# 导航至展厅中央茶几前方坐标 (x=1.0, y=0.0, yaw=0.0)
docker exec -it s01-sim ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}"
```

### 7.3 执行多航点自动循环巡检
内置的航点巡检脚本可在展厅关键地标之间自动导航：
```bash
# 启动自动航点巡航任务
docker exec -it s01-sim /ws/install/s01_sim/lib/s01_sim/guide_waypoints.py
```

---

## 8. 自动化校验体系 (verify_container.sh)

为保证容器环境完好、URDF 语法一致及各组件接口防劣化，本系统配备自动化离线与在线多模式回归测试套件。

```
+-----------------------------------------------------------------------+
|                 verify_container.sh 自动化校验架构                     |
+-----------------------------------------------------------------------+
|  1. Python 离线单元测试 (49 项测试: 几何光轴、自遮挡净空、TF对齐、通信协议)  |
|  2. Mock 模式 Xacro 宏展开测试 (验证 mock 控制器与传感器定义)          |
|  3. Fortress 模式 Xacro 宏展开测试 (验证 EGL 插件、RGB-D 深度配置)       |
|  4. 原始物理标定宏展开对比测试 (sim_down_rgbd_mount:=false 追溯测试)    |
+-----------------------------------------------------------------------+
```

### 8.1 离线模式测试（宿主机无需 GPU，极速运行）
```bash
cd /home/user/Haier_robot_ws
./src/s01_sim/scripts/verify_container.sh offline
```
**通过标准**：
- Python Offline & Behavioral Tests: **PASS** (49/49 passed)
- Xacro Expand (backend:=mock): **PASS**
- Xacro Expand (backend:=fortress): **PASS**
- Xacro Expand (sim_down_rgbd_mount:=false raw calib): **PASS**
- 总体退出码：`0`

### 8.2 容器全量在线验证（需 GPU 环境）
```bash
cd /home/user/Haier_robot_ws
./src/s01_sim/scripts/run.sh verify all
```
该命令将测试控制器启动、真实 `/clock` 物理时钟同步、里程计计算、点云话题重投影及 Nav2 图层构建。

---

## 9. 世界级 RGB-D 诊断探针 (Smoke Test) 使用指南

当遇到深度点云或图像全黑/全 NaN 异常时，可启用世界固定式诊断传感器，快速判定问题属于**底层渲染引擎故障**还是**机器人本体模型网格自遮挡**。

### 9.1 探针工作机制
- **诊断模型**：固定在世界坐标 `(0.5, 0, 1.0)`，俯仰角 `15.35°`，视线直射展厅中央实木桌及地板，不经过任何机器人 Link 或 Mesh。
- **独立话题**：
  - `/s01/diagnostic_rgbd/image`
  - `/s01/diagnostic_rgbd/depth_image`
  - `/s01/diagnostic_rgbd/camera_info`

### 9.2 启动带探针的 GPU 仿真
只需传入环境变量 `ENABLE_RGBD_SMOKE=true` 即可，零修改代码：
```bash
cd /home/user/Haier_robot_ws
ENABLE_RGBD_SMOKE=true BIND_ADDR=0.0.0.0 ./src/s01_sim/scripts/run.sh gpu
```

### 9.3 故障归属判定法则
在容器内查看诊断相机的深度输出：
```bash
# 查看诊断相机数据频率与有效性
docker exec -it s01-sim ros2 topic hz /s01/diagnostic_rgbd/depth_image
```
- **情形 1**：探针深度有效像素达 `140000+`（测量值约 `0.45m ~ 5.0m`），而机器人自身相机深度全 NaN。  
  👉 **结论**：Fortress GPU / EGL 渲染管线完全正常！故障属于机器人自身 Mesh 自遮挡（检查相机挂载原点 $x$ 坐标及近切面）。
- **情形 2**：探针深度也全为 NaN 或无有效像素。  
  👉 **结论**：属于底层 NVIDIA 驱动、EGL 上下文或 Fortress 深度着色器系统级故障，无需排查机器人模型。

---

## 10. 核心故障诊断与排查速查表

| 症状现象 | 根本原因 | 标准对策 / 解决步骤 |
| :--- | :--- | :--- |
| **启动报错**：`lo the same interface may not be selected twice` | CycloneDDS 在 `ROS_LOCALHOST_ONLY=1` 下已被默认绑定回环网卡，若 XML 再次显式声明 `<NetworkInterface name="lo"/>` 会导致重复选择冲突。 | 检查 `config/cyclonedds.xml`，保留 `AllowMulticast=false` 与 `MaxAutoParticipantIndex=64`，移除显式 `<NetworkInterface>` 节点。 |
| **控制器超时报错**：`Controller manager timed out waiting for service` 或找不到动态库 | Fortress 插件搜索路径未包含 ROS 安装库目录，导致 `libign_ros2_control-system.so` 加载失败。 | 确认容器环境变量 `IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib` 已正确注入（`entrypoint.sh` 与 `run.sh` 均已内置该配置）。 |
| **相机画面全灰白** (`std=0`)、**深度图全 NaN** (`valid=0`) | 相机原点位于底盘或机身 STL 网格内，传感器视口前方距表面小于近切面距离（`near clip=0.10m`），产生本体自遮挡。 | 将相机固定关节在 `sensors_frames.xacro` 中的仿真挂载点 $x$ 调整至 `0.35m`，使前向净空大于 `0.10m`（已在当前版本解决）。 |
| **浏览器打不开看板** (`ERR_CONNECTION_REFUSED`) | 启动脚本默认 `BIND_ADDR=127.0.0.1` 保护，未暴露给宿主机外部网卡。 | 启动时显式指定：`BIND_ADDR=0.0.0.0 ./src/s01_sim/scripts/run.sh gpu`，并在服务器端放行 `8080` 端口。 |
| **Dashboard 相机区域显示** `UNAVAILABLE` | ROS 仿真节点尚未就绪或时钟未同步。 | 检查容器内 `ros2 node list` 与 `ros2 topic list`；确保容器内 `sim_time` 正常更新（查看 `/clock` 话题是否保持在发布状态）。 |
| **Docker 运行无 GPU 权限** (`Failed to initialize NVML`) | 宿主机没有正确安装 NVIDIA Container Toolkit 或 NVIDIA 驱动版本不匹配。 | 宿主机安装 `nvidia-container-toolkit` 并重启 docker 守护进程：`sudo systemctl restart docker`。 |

---

## 11. 仿真停止、清理与资源释放流程

为了防止后台僵尸进程占用 GPU 显存或占据 `8080/8765` 端口，应严格按规范流程停止容器。

### 11.1 正常停止容器
若在前台终端运行，直接按下快捷键：
`Ctrl + C`
容器将接收 `SIGINT` 信号并由入口脚本平滑优雅退出。

### 11.2 后台停止与强制清理
若容器处于后台脱机运行，或因异常未释放：
```bash
# 1. 停止运行中的仿真容器
docker stop s01-sim 2>/dev/null || true

# 2. 若依然存在残留进程，强制销毁
docker rm -f s01-sim 2>/dev/null || true

# 3. 检查是否有残留端口占用
sudo ss -tulpn | grep -E '8080|8765'

# 4. 检查是否有失控的 GPU 渲染进程
nvidia-smi
```

### 11.3 临时目录与构建锁清理
如果构建过程异常中断导致文件锁未释放：
```bash
cd /home/user/Haier_robot_ws
rm -f build/docker_context/.s01_docker_context.lock
```

---
*(手册完，更新维护责任团队：S01 Simulation Infrastructure Team)*
