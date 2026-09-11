# 海尔 S01 仿真系统完整 AI 交接、部署与改造手册

**文档日期**：2026-09-11
**适用工程**：`/Users/wk/Sflare/gemini/Haier_robot_ws`
**服务器工程**：`/home/user/Haier_robot_ws`
**ROS 版本**：ROS 2 Humble
**仿真后端**：Gazebo Fortress / Ignition Gazebo
**主包**：`s01_sim`
**主容器名**：`s01-sim`
**ROS_DOMAIN_ID**：`15`

> 这是给下一位智能体和工程人员的完整交接入口。先读第 1、2、10、14、15 节，再进行任何修改。
> 文中把“源码存在”“离线通过”“服务器在线通过”“视觉验收通过”严格分开。历史成功不自动代表当前容器仍处于同一状态。
> 本文不保存服务器密码、Token、Cookie、Xauthority 内容或其他凭证。连接凭证应由用户在当前会话临时提供，或通过安全环境变量注入。

---

## 1. 一页接管摘要

### 1.1 项目目标

在不修改真实机器人硬件启动链的前提下，建立一个独立的 S01 ROS 2 仿真包，支持：

- 完整 S01 底盘、头部、双 7 关节机械臂和左右 ROHand LiteS 五指视觉模型；
- Gazebo Fortress 物理仿真；
- `ros2_control` 底盘、头部、左右臂控制器；
- Nav2 定位、规划、控制和地图显示；
- MoveIt 2 双臂规划与轨迹执行；
- 激光、超声波、IMU、悬崖、RGB、RGB-D、点云、里程计数据；
- 浏览器 Dashboard、Gazebo GUI、RViz；
- Docker GPU 服务器部署、回滚和自动化验证。

### 1.2 代码与服务器当前状态

截至 2026-09-11 最近一次读取：

| 项目 | 当前事实 | 证据等级 |
|---|---|---|
| 本地分支 | `dev-dvt` | 已读取 |
| `src/s01_sim` Git 状态 | 整个目录显示为 `?? src/s01_sim/`，尚未被当前 Git 索引跟踪 | 已读取，迁移高风险 |
| 最新本地修复 | 默认保留实机腕相机外参，同时隐藏未验证的腕相机 CAD 外壳与碰撞体 | 已实现、离线验证 |
| 最新镜像 | `s01-sim:camera-model-fix-20260911`，镜像 ID 前缀 `5a0482c2f0be` | 已构建、镜像内 88 测试通过 |
| 当前活动容器 | `s01-sim` | 在线读取 |
| 当前活动镜像 | **`s01-sim:nav-moveit-fix-20260910`**，不是最新镜像 | 在线读取，状态漂移 |
| 当前 Dashboard | `http://127.0.0.1:8080` 返回 HTTP 200 | 在线验证 |
| 当前控制器 | 底盘、头部、左右臂、joint state 共 5 个 active | 在线验证 |
| 当前 Nav2 | `amcl`、`planner_server`、`controller_server`、`bt_navigator` 均 active `[3]` | 在线验证 |
| 当前 ROS 图规模 | 55 个 node、109 个 topic（会随启动时间变化） | 在线快照 |
| 当前 GUI 容器 | 最近一次 `docker ps -a` 未看到 `s01-gazebo-gui`、`s01-rviz` | 待重新启动 |

### 1.3 最重要的状态结论

1. 最新源码和最新镜像已经包含腕相机外壳隐藏修复。
2. 服务器当前活动容器后来又回到了旧镜像 `nav-moveit-fix-20260910`。
3. 因此不能声称最新模型修复已经在当前活动 Gazebo 中完成视觉验收。
4. 下一智能体的第一项部署任务是：确认用户允许切换后，把活动容器切到 `camera-model-fix-20260911`，再启动 Gazebo/RViz GUI 做近景验收。
5. `src/s01_sim` 尚未进入当前 Git 索引。迁移前必须建立 Git 提交或至少生成带哈希的归档，否则目录可能在换分支、清理或重新克隆时丢失。

---

## 2. 接管边界与安全原则

### 2.1 保持隔离

- 仿真改动限定在 `src/s01_sim`，以及被该包显式依赖的模型资源。
- 不要把仿真专用参数写回真实机器人 `robot_bringup` 或硬件启动文件。
- 不要改真实机器人关节名、话题名、`aid_robot_msgs` 类型或硬件协议来迁就仿真。
- Gazebo Fortress 使用 `ros_gz_sim`、`ros_gz_bridge` 和 `ign_ros2_control`，不要混入 Gazebo Classic 插件。

### 2.2 证据等级

后续报告必须使用以下措辞：

- **已实现**：代码或配置存在，尚不代表可以运行。
- **静态/离线通过**：Xacro、URDF、SDF、Python 测试通过，不代表 GPU/Gazebo/ROS 图正常。
- **镜像内通过**：在目标 Docker 镜像中通过，不代表活动容器使用该镜像。
- **在线通过**：活动容器中节点、话题、控制器、TF 或 HTTP 有真实数据。
- **视觉通过**：Gazebo/RViz/Dashboard 截图由人或视觉模型检查通过。
- **运动通过**：实际目标执行成功，并有轨迹、速度、里程计和最终误差证据。

### 2.3 禁止把以下现象当作成功

- topic 名存在，但没有消息；
- HTTP 200，但相机返回 SVG 占位图；
- `/clock` 有数据，但控制器或传感器未工作；
- Nav2 lifecycle active，但机器人没有到达目标；
- RViz 能显示 RobotModel，但 MoveIt 不能规划/执行；
- Docker `run -d` 返回容器 ID，但容器随后 Restarting/Exited；
- 新镜像构建成功，但活动容器仍运行旧镜像；
- 静态手模型显示五指，但没有手指驱动控制器。

---

## 3. 工程目录与依赖关系

### 3.1 工作区

本机：

```text
/Users/wk/Sflare/gemini/Haier_robot_ws
```

GPU 服务器：

```text
/home/user/Haier_robot_ws
```

### 3.2 主要依赖包

| 包/目录 | 用途 | 注意事项 |
|---|---|---|
| `src/s01_sim` | 当前全部仿真、Dashboard、Nav2、MoveIt、验证逻辑 | 当前 Git 未跟踪 |
| `src/haier_robot_urdf` | 原始 S01 CAD 网格和供体 URDF | 与硬件骨架存在参数差异 |
| `src/haier_robot_urdf/urdf/haier_robot_5dof_hand.urdf` | 带 ROHand LiteS 五指的供体整机 URDF | 用于视觉网格和装配变换比对 |
| `src/rohand_lites_urdf_ros2` | 左右五指手原始网格/描述 | 本地可能是符号链接；构建上下文会实体化 |
| `src/aid_robot_msgs` | 与现有机器人消息接口兼容 | 不要在仿真中发明替代消息类型 |
| `src/robot_bringup/urdf/robot.urdf` | 真实机器人 TF/传感器骨架参考 | 不具备完整仿真惯性/碰撞，不应直接作为 Gazebo 模型 |

### 3.3 `s01_sim` 文件索引

#### URDF/Xacro

- `urdf/s01.urdf.xacro`：整机入口和模型开关。
- `urdf/body.xacro`：组合 core、双臂、传感器 frame。
- `urdf/core.xacro`：底盘、轮子、躯干、头部、基础 Gazebo 属性。
- `urdf/arms.xacro`：左右 7 关节机械臂、腕相机 link、相机外参、五指宏入口。
- `urdf/hands.xacro`：左右 ROHand LiteS 五指模型。
- `urdf/sensors_frames.xacro`：雷达、IMU、RGB-D、后置相机、超声波、悬崖 frame。
- `urdf/sensors.xacro`：Fortress sensor 插件。
- `urdf/control.xacro`：`ros2_control` 接口与 `ign_ros2_control-system`。

#### Launch

- `launch/dashboard.launch.py`：推荐组合入口；仿真 + 可选 Nav2 + 可选 MoveIt + Dashboard。
- `launch/sim.launch.py`：Gazebo、robot_state_publisher、控制器、桥接、点云。
- `launch/nav_sim.launch.py`：`sim.launch.py` + Nav2 + `/cmd_vel` 仲裁。
- `launch/moveit.launch.py`：MoveGroup 和可选 RViz MotionPlanning。

#### 配置

- `config/controllers.yaml`：底盘、头部和双臂控制器。
- `config/nav2_sim.yaml`：AMCL、控制器、规划器、局部/全局 costmap。
- `config/sensors.yaml`：Ignition 到 ROS 2 话题映射与 frame override。
- `config/cyclonedds.xml`：容器内 CycloneDDS 设置。
- `config/s01.rviz`：RViz 显示和交互工具。
- `config/s01.srdf`：MoveIt 规划组、命名姿态和自碰撞豁免。
- `config/kinematics.yaml`：运动学求解器。
- `config/joint_limits.yaml`：MoveIt 关节速度/加速度限制。
- `config/moveit_controllers.yaml`：MoveIt 到 FollowJointTrajectory 控制器映射。
- `config/ompl_planning.yaml`：OMPL 规划配置。
- `config/pilz_cartesian_limits.yaml`：笛卡尔限制。

#### 脚本

- `scripts/dashboard.py`：浏览器 Dashboard 和 ROS 订阅。
- `scripts/range_adapter.py`：超声波/悬崖数据适配。
- `scripts/cmd_vel_arbitrator.py`：teleop 高优先级、Nav2 次优先级、超时归零。
- `scripts/teleop_keyboard.py`：低速键盘控制。
- `scripts/guide_waypoints.py`：导航航点示例。
- `scripts/open_gui.sh`：容器内 Gazebo/RViz GUI 入口。
- `scripts/verify_live.py`：只读在线检查。
- `scripts/verify_container.sh`：offline/mock/fortress/all 验证。
- `scripts/prepare_model.py`：模型准备和审计。
- `scripts/generate_hand_collision_meshes.py`：五指简化碰撞网格。
- `scripts/audit_srdf_collisions.py`：MoveIt 自碰撞豁免审计。
- `scripts/validate_sdf.py`：SDF 转换检查。
- `scripts/vla_contract.py`：VLA/Octo 风格观察输入契约。
- `scripts/run.sh`：构建并启动 mock/GPU/verify/bash 模式。

#### Docker 与场景

- `docker/Dockerfile`：完整 Humble/Fortress/Nav2/MoveIt 镜像。
- `docker/Dockerfile.hotfix`：复用依赖层的热修复构建方案。
- `docker/build_context.sh`：只复制四个授权包，并实体化手部符号链接。
- `worlds/showroom.sdf`：质量场景。
- `worlds/showroom_balanced.sdf`：关闭高成本效果的平衡场景。
- `worlds/showroom_smoke.sdf`：带独立 RGB-D 诊断相机的场景。
- `worlds/showroom.yaml`、`showroom.pgm`：Nav2 地图。

#### 测试与证据

- `tests/test_offline.py`：主要结构、行为、模型、Dashboard、Nav2、MoveIt 回归。
- `tests/test_hand_names.py`：手部 link/joint 命名冲突检查。
- `tests/test_sdf_validation.py`：SDF 错误检查。
- `docs/model_audit.json`：模型准备审计。
- `docs/hand_collision_audit.json`：五指碰撞网格审计。
- `docs/evidence/`：历史构建与测试输出；只能作为对应日期证据。

---

## 4. 模型架构与已知几何事实

### 4.1 模型来源

- 真实硬件 `robot.urdf` 适合接口和 TF 参考，但缺少完整质量、惯性和碰撞。
- `haier_robot_urdf.urdf` 提供 CAD 物理模型，但与硬件骨架在轮距、命名和部分传感器位姿上不完全一致。
- 仿真使用独立 `s01_sim` Xacro 组合，避免污染硬件工程。

### 4.2 底盘与轮子

当前 `controllers.yaml`：

```yaml
wheel_separation: 0.3615
wheel_radius: 0.065
base_frame_id: base_footprint
odom_frame_id: odom
enable_odom_tf: true
linear.x.max_velocity: 0.5
angular.z.max_velocity: 1.0
```

风险：

- CAD 轮距约 `0.3615 m`，历史硬件骨架约 `0.2942 m`，两者冲突尚未用实物测量冻结。
- 当前仿真按 CAD 轮距运行；导航运动可用不等于实机动力学可信。
- 轮子和雷达位置曾根据截图调整，但尚无正式尺寸链、CAD 基准坐标或实机测量报告作为最终验收依据。

### 4.3 双臂

- 左右臂各保留 7 个活动关节。
- 控制器：`left_arm_controller`、`right_arm_controller`。
- 控制接口：position；状态接口：position + velocity。
- 机械臂控制只覆盖 7 个臂关节，不包含五指内部关节。

### 4.4 五指手

当前设计：

- 左右手各 26 个 link，共 52 个 link。
- 五类手指：IF（食指）、MF（中指）、RF（无名指）、LF（小指）、TH（拇指）。
- `arms.xacro` 只调用一次 `s01_hands`。
- 可见网格与 `haier_robot_5dof_hand.urdf` 逐项一致。
- 50 个内部手指 joint 固定在零姿态，避免没有控制器时 Gazebo 物理解算发散。
- `balanced` profile 使用简化凸碰撞网格；`quality` profile 使用原始碰撞网格。

边界：

- 当前是完整五指**视觉模型**，不是可驱动灵巧手。
- 五指内部滑块、连接杆和关节结构属于 ROHand 原始模型，不应仅凭“看起来像多余结构”直接删除。
- 若要驱动五指，需要重新设计关节类型、mimic/传动、限位、控制接口和控制器，并验证供体 URDF 的动力学含义。

### 4.5 腕部相机修复

历史问题分成两类：

1. 仿真无遮挡挂载把相机移到 J6，画面更干净，但不对应实机安装。
2. 恢复实机 J5 外参后，原始腕相机 CAD 外壳在 Gazebo 中表现为尺寸/朝向不可信的突出结构，并可能干扰画面。

当前源码策略：

- `sim_wrist_camera_mount:=false` 为默认，使用原始实机 J5 外参。
- `sim_wrist_camera_mount:=true` 仍保留为显式的无遮挡仿真实验模式。
- `render_wrist_camera_housing:=false` 为默认：保留相机 link、sensor、TF 和话题，但不渲染未验证 CAD 外壳，也不让它参与碰撞。
- 显式 `render_wrist_camera_housing:=true` 可用于 CAD 对照，但目前没有从顶层 launch 暴露该参数；如确有需要，应完整贯穿 `dashboard/sim/nav/moveit` launch 后再使用。
- 隐藏碰撞体后，`s01.srdf` 中对应的 56 条相机/手部失效豁免已删除。

已添加回归：

- 默认腕相机外参必须匹配原始硬件 URDF；
- 默认腕相机 link 不得含 visual/collision；
- 五指 52 个可见网格与全部零位装配变换必须匹配供体五指 URDF。

---

## 5. 传感器与 ROS 2 接口

### 5.1 图像流

七个实体相机、八路图像：

| 设备 | ROS 2 话题 | Dashboard 路径 |
|---|---|---|
| 头部 RGB | `/camera/head/image_raw` | `/image/head` |
| 左腕 RGB | `/camera/left_wrist/image_raw` | `/image/left_wrist` |
| 右腕 RGB | `/camera/wrist/image_raw` | `/image/wrist` |
| 下视 RGB | `/camera/depth_down/image_raw` | `/image/depth_down_rgb` |
| 下视 Depth | `/camera/depth_down/depth/image_raw` | `/image/depth_down_depth` |
| 上视 RGB | `/camera/depth_up/image_raw` | `/image/depth_up_rgb` |
| 上视 Depth | `/camera/depth_up/depth/image_raw` | `/image/depth_up_depth` |
| 后置 RGB | `/rear_camera/image_raw` | `/image/rear` |

### 5.2 其他主要话题

| 功能 | 话题 |
|---|---|
| 仿真时钟 | `/clock` |
| 里程计 | `/odom` |
| 底盘命令 | `/cmd_vel` |
| Nav2 速度输入仲裁 | `/cmd_vel_nav` |
| 手动速度输入仲裁 | `/cmd_vel_teleop` |
| 2D 激光 | `/scan` |
| 超声波 Range | `/ultrasonic/range` |
| 超声兼容别名 | `/ultrasonic_front` |
| 下视点云 | `/camera/depth_down/points` |
| 上视点云 | `/camera/depth_up/points` |
| 关节状态 | `/joint_states` |
| 机器人描述 | `/robot_description` |
| TF | `/tf`、`/tf_static` |
| 地图 | `/map` |
| 定位 | `/amcl_pose`、`/particle_cloud` |
| Nav2 目标 | `/navigate_to_pose` action |

### 5.3 超声波与悬崖

- Gazebo 原始 ultrasonic LaserScan：`/sim/ultrasonic_scan`。
- `range_adapter.py` 转为 `/ultrasonic/range`。
- 四路 cliff 原始话题位于 `/sim/cliff_* /scan`。
- 适配器具有过期检测和仿真时钟回跳处理。
- `aid_robot_msgs/BoolSensor.data` 是控制板原始布尔/状态语义，不要臆造 ADC 距离阈值。

### 5.4 点云

`sim.launch.py` 使用 `depth_image_proc::PointCloudXyzNode` 将两路 depth + camera_info 转为点云：

```text
/camera/depth_down/points
/camera/depth_up/points
```

---

## 6. Dashboard

### 6.1 服务

- 默认容器内部监听：`0.0.0.0:8080`。
- Docker 默认只映射到服务器回环：`127.0.0.1:8080:8080`。
- 页面：`GET /`。
- 遥测：`GET /api/telemetry`。
- 图像：`GET /image/<camera>`，兼容 `/stream/<camera>`。

### 6.2 Dashboard 已实现能力

- 八路图像轮询显示；
- 16UC1/32FC1 深度图转换；
- 深度图动态分位数着色和无效像素区分；
- LaserScan、点云、超声波、里程计摘要；
- Nav2 action 状态；
- Nav2 lifecycle 异步查询和 transition 订阅；
- unavailable/stale/ok 状态；
- 没有数据时返回 SVG 占位图，而不是伪造图像；
- 页面头部按真实 freshness 统计 LIVE STREAMS。

### 6.3 Dashboard 验收重点

HTTP 200 不够。每个图像响应还必须：

- `Content-Type` 是 `image/jpeg` 或 `image/png`；
- 尺寸显著大于占位 SVG；
- 接收时间持续推进；
- 页面显示与 ROS 原始 topic 对应；
- 腕相机视角需要与实机标定目标一致，而不仅是无遮挡。

---

## 7. Nav2 与底盘控制

### 7.1 启动关系

```text
dashboard.launch.py
  └─ enable_nav2:=true
      └─ nav_sim.launch.py
          ├─ sim.launch.py
          ├─ nav2_bringup/bringup_launch.py
          └─ cmd_vel_arbitrator.py
```

不要再单独启动第二套 `nav2_bringup`，否则可能出现重复 lifecycle、action、TF、costmap 和速度发布者。

### 7.2 速度仲裁

```text
/cmd_vel_teleop ── priority 1 ┐
                              ├─ cmd_vel_arbitrator ──> /cmd_vel ──> base_controller
/cmd_vel_nav ───── priority 2 ┘
```

- teleop 和 Nav2 超时默认均为 `0.5 s`；
- 无有效输入时输出零速度；
- 键盘控制按键释放后约 `0.25 s` 自动停止；
- 键盘最大线速度 `0.30 m/s`，最大角速度 `0.60 rad/s`。

### 7.3 当前 Nav2 关键参数

- AMCL：`map` → `base_footprint`；里程计 `/odom`。
- Controller frequency：`20 Hz`。
- DWB 最大线速度：`0.5 m/s`。
- DWB 最大角速度：`1.0 rad/s`。
- footprint：约 `0.5 m × 0.5 m` 方形。
- local costmap：`odom`，5 m × 5 m，0.05 m 分辨率。
- global costmap：`map`，0.05 m 分辨率。
- 当前源码的 voxel layer 配置写有 `observation_sources: scan depth_down depth_up`。

### 7.4 需要重点复核的 Nav2 风险

当前源码与此前“仅使用 scan 以避免深度点云阻塞/误障碍”的历史修复描述存在不一致。下一智能体必须确认：

1. `depth_down`、`depth_up` 对应块是否仍完整、topic/data_type 是否匹配；
2. costmap 是否持续更新，是否把机器人自身或桌面误标为障碍；
3. 导航慢/不到达是 RTF 低、costmap、局部规划、里程计、速度仲裁还是控制器问题；
4. 不要仅根据 lifecycle active 判定导航成功。

### 7.5 导航运动验收

至少记录：

- 目标 pose；
- action 最终状态；
- `/cmd_vel_nav`、`/cmd_vel`；
- `/odom` 路径和最终位置误差；
- local/global costmap 截图；
- 仿真实时率 RTF；
- 到达耗时、是否振荡、是否恢复行为；
- 同一目标重复 5 次的成功率。

---

## 8. MoveIt 2 与机械臂

### 8.1 已实现

- `s01.srdf` 定义左右臂规划组、命名姿态和 virtual joint。
- `moveit.launch.py` 启动 MoveGroup，并可选启动带 MotionPlanning 的 RViz。
- MoveIt 参数显式提供 `robot_description`、`robot_description_semantic`、运动学、OMPL、joint limits 和控制器。
- 轨迹执行映射到左右 `JointTrajectoryController`。
- 规划场景发布 robot description 和 semantic description。
- 已修复外部 RViz 缺少 `robot_description_semantic` 导致 SRDF 空文档的问题。
- `move_group:=false` 可让 RViz 连接已经运行的 MoveGroup，避免重复节点。

### 8.2 使用流程

1. 启动带 `enable_moveit:=true` 的主仿真容器。
2. 启动 RViz 客户端容器。
3. 打开 MotionPlanning 面板。
4. `Planning Group` 选择 `left_arm` 或 `right_arm`。
5. `Start State` 选择 Current State。
6. 使用 Interact 工具拖动末端交互标记。
7. 先点 Plan；轨迹无碰撞且姿态合理后再点 Execute 或 Plan & Execute。
8. 观察 FollowJointTrajectory action、控制器状态和 Gazebo 机械臂真实运动。

### 8.3 未完成

- 尚无系统化的左右臂末端位姿执行验收记录；
- 尚未冻结末端 link、规划组和实机机械臂标定一致性；
- 尚未完成双臂同时规划、互碰、躯干碰撞和恢复策略验证；
- 五指不能在 MotionPlanning 中作为可控手指使用；
- `recognize_objects` 不存在通常只是感知 action 未启用，不是 MoveIt 主故障。

---

## 9. 性能档位

### 9.1 balanced

- 摄像头 10 Hz；
- 激光 10 Hz；
- 使用 `showroom_balanced.sdf`；
- 使用简化五指碰撞网格；
- 目标是减轻 GPU/物理负载。

### 9.2 quality

- 摄像头 30 Hz；
- 激光 15 Hz；
- 使用 `showroom.sdf`；
- 使用原始手部碰撞网格；
- 保留更完整的视觉质量和阴影，负载更高。

### 9.3 性能事实与待办

- 历史一次 GUI + 全传感器运行 RTF 约 `0.2463`，未达到实时。
- 后续虽加入 balanced world、低帧率和简化手部碰撞，但尚无最新活动镜像的正式 RTF 对比报告。
- 必须分别测量 headless、Gazebo GUI、RViz、Dashboard、多相机、Nav2、MoveIt 开关组合。
- 记录 CPU、GPU、显存、内存、RTF、传感器实际 Hz 和是否掉帧。

---

## 10. 从零构建

### 10.1 环境检查

在服务器执行：

```bash
cd /home/user/Haier_robot_ws
uname -a
cat /etc/os-release | sed -n '1,10p'
nvidia-smi
sudo docker version
sudo docker info | grep -E 'Runtimes|Default Runtime'
sudo docker run --rm --gpus all ubuntu:24.04 nvidia-smi
```

### 10.2 源码同步前检查

本机：

```bash
cd /Users/wk/Sflare/gemini/Haier_robot_ws
git status --short
sha256sum \
  src/s01_sim/urdf/arms.xacro \
  src/s01_sim/urdf/s01.urdf.xacro \
  src/s01_sim/config/s01.srdf \
  src/s01_sim/tests/test_offline.py
```

服务器先备份：

```bash
cd /home/user/Haier_robot_ws
backup_file="/home/user/s01-sim-backup-$(date +%Y%m%d-%H%M%S).tar.gz"
tar -czf "$backup_file" src/s01_sim
echo "$backup_file"
```

同步时不要把密码写进命令历史或文档。可使用 SSH key，或由当前智能体通过临时环境变量执行 `scp`。

### 10.3 构建隔离上下文和镜像

```bash
cd /home/user/Haier_robot_ws
sudo env IMAGE_TAG=s01-sim:camera-model-fix-20260911 \
  ./src/s01_sim/docker/build_context.sh \
  /home/user/Haier_robot_ws/build/docker_context
```

`build_context.sh` 只允许固定目标 `build/docker_context`，并复制：

- `haier_robot_urdf`；
- `aid_robot_msgs`；
- `s01_sim`；
- 实体化后的 `rohand_lites_urdf_ros2`。

### 10.4 镜像内离线验收

```bash
sudo docker run --rm --entrypoint bash \
  s01-sim:camera-model-fix-20260911 -lc '
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
python3 -m unittest discover -s /ws/src/s01_sim/tests -v
'
```

2026-09-11 该镜像记录为：`Ran 88 tests ... OK`。

也可使用：

```bash
sudo docker run --rm \
  s01-sim:camera-model-fix-20260911 \
  /ws/src/s01_sim/scripts/verify_container.sh offline
```

---

## 11. 推荐主容器启动命令

### 11.1 切换前确认

```bash
sudo docker ps -a --format 'table {{.Names}}\t{{.Image}}\t{{.Status}}'
sudo docker image inspect s01-sim:camera-model-fix-20260911 --format '{{.Id}}'
```

当前旧镜像回滚标签：

```text
s01-sim:rollback-camera-model-20260911
```

### 11.2 停止依附旧主容器网络的 GUI

```bash
sudo docker rm -f s01-rviz 2>/dev/null || true
sudo docker rm -f s01-gazebo-gui 2>/dev/null || true
```

### 11.3 替换主容器

这是有中断的部署操作；先获得用户授权，再执行：

```bash
sudo docker rm -f s01-sim

sudo docker run -d \
  --name s01-sim \
  --restart unless-stopped \
  --gpus all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib \
  -e IGN_PARTITION=s01_sim \
  -e ROS_DOMAIN_ID=15 \
  -e ROS_LOCALHOST_ONLY=1 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e CYCLONEDDS_URI=file:///ws/src/s01_sim/config/cyclonedds.xml \
  -p 127.0.0.1:8080:8080 \
  -p 127.0.0.1:8765:8765 \
  s01-sim:camera-model-fix-20260911 \
  ros2 launch s01_sim dashboard.launch.py \
    backend:=fortress \
    enable_nav2:=true \
    enable_moveit:=true \
    headless_rendering:=true \
    full_resolution:=false \
    enable_rgbd_smoke:=false \
    sim_profile:=balanced \
    sim_wrist_camera_mount:=false \
    host:=0.0.0.0 \
    port:=8080
```

检查：

```bash
sudo docker ps --filter name=s01-sim
sudo docker logs --tail 200 s01-sim
```

启动前几秒出现 `odom/map` transform missing/extrapolation 可能是 discovery 和 sim time 预热；如果持续超过 30–60 秒，必须诊断，不可当成正常。

### 11.4 `run.sh` 方式

当前 `scripts/run.sh gpu` 已传递 `enable_nav2:=true`，并支持：

```bash
IMAGE_TAG=s01-sim:camera-model-fix-20260911 \
ENABLE_MOVEIT=true \
SIM_PROFILE=balanced \
SIM_WRIST_CAMERA_MOUNT=false \
./src/s01_sim/scripts/run.sh gpu
```

注意：runner 为安全起见，发现同名 `s01-sim` 已存在时会拒绝替换，需要人工明确停止/重命名旧容器。

---

## 12. 打开 Dashboard、Gazebo 与 RViz

### 12.1 Dashboard

在服务器桌面：

```bash
xdg-open http://127.0.0.1:8080
```

### 12.2 Gazebo GUI 独立容器

主容器是 headless server。GUI 需在服务器图形桌面的新终端启动：

```bash
export DISPLAY=${DISPLAY:-:1}
export XAUTHORITY=${XAUTHORITY:-$HOME/.Xauthority}
xhost +SI:localuser:root

sudo docker rm -f s01-gazebo-gui 2>/dev/null || true
sudo docker run -d \
  --name s01-gazebo-gui \
  --gpus all \
  --network container:s01-sim \
  -e DISPLAY="$DISPLAY" \
  -e XAUTHORITY=/tmp/.Xauthority \
  -e QT_X11_NO_MITSHM=1 \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e IGN_PARTITION=s01_sim \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$XAUTHORITY":/tmp/.Xauthority:ro \
  s01-sim:camera-model-fix-20260911 \
  ign gazebo -g
```

如果 `XAUTHORITY` 为空或不可读，不要硬编码未知路径。先执行：

```bash
printf 'DISPLAY=%s\nXAUTHORITY=%s\nSESSION=%s\n' \
  "$DISPLAY" "$XAUTHORITY" "$XDG_SESSION_TYPE"
test -S "/tmp/.X11-unix/X${DISPLAY#:}"
```

### 12.3 RViz + MotionPlanning 独立容器

```bash
export DISPLAY=${DISPLAY:-:1}
export XAUTHORITY=${XAUTHORITY:-$HOME/.Xauthority}

sudo docker rm -f s01-rviz 2>/dev/null || true
sudo docker run --rm --name s01-rviz \
  --network container:s01-sim \
  --gpus all \
  -e DISPLAY="$DISPLAY" \
  -e XAUTHORITY=/tmp/.Xauthority \
  -e QT_X11_NO_MITSHM=1 \
  -e ROS_DOMAIN_ID=15 \
  -e ROS_LOCALHOST_ONLY=1 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e CYCLONEDDS_URI=file:///ws/src/s01_sim/config/cyclonedds.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$XAUTHORITY":/tmp/.Xauthority:ro \
  s01-sim:camera-model-fix-20260911 \
  bash -lc '
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
ros2 launch s01_sim moveit.launch.py \
  backend:=fortress rviz:=true move_group:=false use_sim_time:=true
'
```

### 12.4 RViz 推荐显示

- Fixed Frame：`map`；
- RobotModel：`/robot_description`；
- Map：`/map`；
- LaserScan：`/scan`；
- TF：`/tf` + `/tf_static`；
- PointCloud2：两路 `/camera/*/points`；
- Odometry：`/odom`；
- Global/Local costmap；
- MotionPlanning 面板。

### 12.5 Foxglove 现状

- Docker 映射了 8765，但当前 launch 没有自动启动 Foxglove Bridge。
- 映射端口不等于服务存在。
- 如要使用，需新增/启动 `foxglove_bridge` 并验证 WebSocket，再记录为完成。

---

## 13. 控制和功能验证命令

### 13.1 快速在线检查

```bash
sudo docker exec s01-sim bash -lc '
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash

ros2 node list
ros2 topic list
ros2 control list_controllers
for n in amcl planner_server controller_server bt_navigator; do
  timeout 10 ros2 lifecycle get "/$n"
done
'
```

### 13.2 关键 topic 消息检查

```bash
sudo docker exec s01-sim bash -lc '
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash

topics=(
  /clock /odom /scan /ultrasonic/range
  /camera/depth_down/points /camera/depth_up/points
  /camera/head/image_raw
  /camera/left_wrist/image_raw
  /camera/wrist/image_raw
  /camera/depth_down/image_raw
  /camera/depth_down/depth/image_raw
  /camera/depth_up/image_raw
  /camera/depth_up/depth/image_raw
  /rear_camera/image_raw
)

for topic in "${topics[@]}"; do
  if timeout 15 ros2 topic echo "$topic" --once >/dev/null 2>&1; then
    echo "PASS $topic"
  else
    echo "FAIL $topic"
  fi
done
'
```

### 13.3 Dashboard 图像响应

```bash
curl -fsS -o /dev/null -w 'dashboard HTTP=%{http_code}\n' \
  http://127.0.0.1:8080/

for camera in head left_wrist wrist depth_down_rgb depth_down_depth depth_up_rgb depth_up_depth rear; do
  curl -fsS -o "/tmp/${camera}.img" \
    -w "$camera HTTP=%{http_code} TYPE=%{content_type} SIZE=%{size_download}\n" \
    "http://127.0.0.1:8080/image/$camera"
done
```

`image/svg+xml` 表示占位图，不是正常相机画面。

### 13.4 键盘移动底盘

```bash
sudo docker exec -it s01-sim bash -lc '
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
ros2 run s01_sim teleop_keyboard.py
'
```

常用键：`w/a/s/d`，空格停止，`u` 加速，`m` 减速，`q` 退出。

### 13.5 小范围 Nav2 目标

先确认地图内目标无障碍，再执行：

```bash
sudo docker exec -it s01-sim bash -lc '
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
ros2 action send_goal --feedback \
  /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}"
'
```

### 13.6 运行时确认腕相机外壳隐藏

在活动容器使用最新镜像后运行：

```bash
sudo docker exec s01-sim bash -lc '
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
python3 - <<"PY"
import subprocess
from xml.etree import ElementTree as ET
raw = subprocess.check_output(
    ["ros2", "param", "get", "/robot_state_publisher", "robot_description"],
    text=True,
)
xml = raw.split(":", 1)[1].strip().replace("\\n", "\n")
root = ET.fromstring(xml)
for name in ("left_arm_camer_Link", "right_arm_camer_Link"):
    link = root.find(f".//link[@name=\"{name}\"]")
    print(name,
          "visual=" + str(link.find("visual") is not None),
          "collision=" + str(link.find("collision") is not None))
PY
'
```

期望：两侧均为 `visual=False collision=False`。

---

## 14. 已完成内容

### 14.1 模型和接口

- 独立 `s01_sim` 包已建立；
- 整机 Xacro、碰撞网格、Fortress sensor 和 ros2_control 已接入；
- 保留现有 ROS 关节和话题兼容；
- 旧三指模型已替换为双 ROHand LiteS 五指视觉模型；
- 五指 link/joint 命名冲突已处理；
- 五指碰撞网格已简化并有 containment 审计；
- 双腕、头部、上下 RGB-D、后置相机已接入；
- 雷达、IMU、超声波、悬崖、点云、里程计已接入；
- 腕相机默认外参恢复为原始实机标定；
- 未验证的腕相机外壳默认隐藏并退出碰撞。

### 14.2 控制与导航

- 五个 ros2_control 控制器可 active；
- Nav2 标准 bringup 已集成；
- AMCL 固定场景初始位姿已配置；
- `/cmd_vel_nav` 和 `/cmd_vel_teleop` 仲裁已实现；
- 低速键盘控制和超时停车已实现；
- 当前服务器旧活动镜像中四个关键 Nav2 lifecycle 节点在线 active。

### 14.3 MoveIt/RViz

- 双臂规划组、SRDF、运动学、OMPL、关节限制和控制器映射已接入；
- RViz 配置包含地图、模型、激光、点云、导航和 MotionPlanning；
- MoveIt description/semantic 参数缺失问题已修复；
- 支持外部 RViz 以 `move_group:=false` 接入主容器 MoveGroup。

### 14.4 Dashboard 与验证

- Dashboard 八路图像和传感器摘要已实现；
- 深度图转换、stale 状态、Nav2 lifecycle truthfulness 已修复；
- `verify_container.sh` 提供 offline/mock/fortress/all；
- 2026-09-11 本地完整测试：88 项通过，1 项仅因本机沙箱禁止 loopback listener 而跳过；
- `camera-model-fix-20260911` 镜像内：88 项全部通过；
- 最新源码同步时四个关键文件本地/服务器 SHA-256 一致。

---

## 15. 未完成、风险和后续待办

### P0：迁移与运行状态

1. **把 `src/s01_sim` 纳入 Git 或制作正式归档。** 当前整个目录未跟踪，是最大迁移风险。
2. **解决活动镜像漂移。** 当前运行 `nav-moveit-fix-20260910`，最新 `camera-model-fix-20260911` 仅存在于镜像库。
3. 切换后核对容器 inspect、镜像 ID、运行中 `/robot_description`，不能只看镜像列表。
4. 保存最新部署日志、在线验证输出和截图到新的证据目录。

### P0：模型视觉验收

1. 在最新镜像中启动 Gazebo GUI，近距离检查左右手腕：
   - 异常腕相机外壳消失；
   - 五指仍完整；
   - 手腕与手掌不穿模；
   - 左右安装方向正确；
   - 模型运动后不散架。
2. 在 RViz 检查 RobotModel 与 Gazebo 一致。
3. 在 Dashboard 对比左右腕相机画面与真实机器人标定目标。
4. 如果实机画面本身会被手腕遮挡，应接受真实遮挡；若坐标仍不一致，需要真实标定数据，而不是再次凭视觉随意移动相机。

### P0：导航运动闭环

1. 当前 lifecycle active 不等于可到达目标。
2. 对“移动很慢/无法到达”建立可复现目标并同时采集 RTF、cmd_vel、odom、action、costmap。
3. 复核 `nav2_sim.yaml` 中 depth_down/depth_up observation source 是否应启用。
4. 完成 5 次相同目标和多方向目标测试，给出成功率和终点误差。
5. 区分仿真慢导致的墙钟时间长与 ROS 仿真时间控制失败。

### P1：几何和动力学标定

1. 冻结真实轮距、轮半径、轮子中心、激光安装位姿。
2. 用原始 CAD/实测尺寸建立基准表，不再只靠截图调整。
3. 检查惯性、质量、摩擦、控制增益与实际机器人合理性。
4. 当前右臂底座曾使用 1 g 数值代理避免物理退化；它不是实机动力学标定。

### P1：MoveIt 执行验收

1. 左右臂分别执行至少 5 个安全末端目标；
2. 验证 Plan、Execute、Plan & Execute；
3. 验证碰撞拒绝、关节限位、控制器 action 和最终误差；
4. 测试双臂互碰与躯干碰撞；
5. 记录失败原因，不把 RViz 交互标记能拖动当作执行成功。

### P1：性能

1. 测量最新镜像 balanced/quality 的 RTF；
2. 分离 GUI、RViz、Nav2、MoveIt、多相机开关的成本；
3. 记录实际图像/激光 Hz 与丢帧；
4. 优先优化传感器频率、阴影、点云和碰撞复杂度，保留真实接口；
5. 给出“最低可用”“开发默认”“高质量演示”三个 profile。

### P2：功能扩展

1. 自动启动 Foxglove Bridge，并加端口/服务回归；
2. 为五指设计真实驱动模型和控制器；
3. 增加 Bag 录制与一键验收报告；
4. 增加导航与机械臂端到端测试；
5. 把服务器部署命令固化为受审查脚本或 Compose，减少人工状态漂移。

---

## 16. 故障排查索引

### 16.1 网页全是 unavailable/SVG

依次检查：

1. `docker ps` 是否 Up；
2. `docker logs s01-sim` 是否 Gazebo/create/controller 失败；
3. `/clock` 是否有消息；
4. Ignition topic 是否存在；
5. ROS bridge node 是否存在；
6. ROS image topic 是否真的有消息；
7. Dashboard stale timeout；
8. `/image/...` content type 是否 SVG。

### 16.2 `controller_manager` 不可达

- 先检查 Gazebo create 是否成功；
- 检查 `IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib`；
- 检查 URDF 插件名仍为 `ign_ros2_control-system`；
- 检查模型是否因重复 link/joint/frame 名转换失败；
- 不要无限等待 `ros2 control list_controllers`，使用 timeout 并查看主日志。

### 16.3 `odom` frame 不存在

- 检查 `base_controller` 是否 active；
- 检查 `/odom` 是否发布；
- 检查 `enable_odom_tf: true`；
- 检查仿真时钟和 controller use_sim_time；
- 启动头几秒短暂缺失可以预热，持续缺失必须修复。

### 16.4 RViz SRDF 空文档

症状：

```text
Could not find parameter robot_description_semantic
Unable to parse SRDF
Robot model not loaded
```

使用 `moveit.launch.py` 注入完整 MoveIt 参数；外部 RViz 使用 `move_group:=false`，不要只执行裸 `rviz2 -d ...`。

### 16.5 X11 断开或授权失败

- 检查真实 `DISPLAY`、`XAUTHORITY`、X11 socket；
- GUI 容器必须与主容器共享网络；
- 使用当前桌面的授权文件；
- `xhost +SI:localuser:root` 用完后执行 `xhost -SI:localuser:root`；
- 不要把固定 `DISPLAY=:1` 当作所有机器的事实。

### 16.6 Gazebo 手部异常

- 先区分五指原始滑块/连杆、腕相机外壳、机械臂腕部和碰撞可视化；
- 运行 Xacro 展开，确认 `s01_hands` 只调用一次；
- 确认五指共 52 link/52 joint；
- 确认活动容器镜像不是旧版；
- 确认 `left/right_arm_camer_Link` 默认无 visual/collision；
- 只有在最新镜像仍复现时，才改五指装配变换。

### 16.7 导航慢或不到达

- 记录 RTF；
- 对比仿真时间与墙钟时间；
- 检查 `/cmd_vel_nav` 是否发布；
- 检查仲裁器输出 `/cmd_vel`；
- 检查 base_controller 接收与 `/odom`；
- 检查 local costmap 是否被自身深度点云堵塞；
- 检查目标是否在 map 内、AMCL 初始位置是否正确；
- 获取 action result，不只看 RViz 箭头。

---

## 17. 回滚

### 17.1 镜像回滚

当前已知回滚标签之一：

```text
s01-sim:rollback-camera-model-20260911
```

回滚仍需使用第 11.3 节完整 `docker run` 参数，只替换镜像名。旧镜像可能重新引入已知问题，因此回滚只能用于恢复服务和对比，不等于健康版本。

### 17.2 源码备份

已知备份：

```text
/home/user/s01-five-finger-backup-20260909-213532
/home/user/s01-sim-backup-20260911-091326.tar.gz
/home/user/s01-backup-20260910-codex/
```

恢复规则：

1. 先给当前源码创建新归档；
2. 将旧归档解压到独立目录；
3. 用 `diff -ru` 或 Git 比较；
4. 只选择性恢复目标文件；
5. 重新构建和验收；
6. 不要直接覆盖唯一的新源码副本。

---

## 18. 下一智能体建议执行顺序

### 阶段 A：冻结与确认

1. 阅读本文件和当前源码。
2. 运行 `git status --short`，保护用户未提交内容。
3. 读取服务器 `docker ps -a`、`docker inspect s01-sim` 和镜像列表。
4. 记录当前容器、镜像 ID、启动参数和端口。

完成标准：明确“本地源码版本、新镜像版本、活动容器版本”三者是否一致。

### 阶段 B：迁移保护

1. 把 `src/s01_sim` 纳入 Git 分支或生成正式 tar + SHA-256 清单。
2. 保存 `rohand_lites_urdf_ros2` 的真实目标和实体化副本。
3. 检查所有 package URI 在新机器可解析。

完成标准：重新克隆或解压后可独立构建，不依赖原 Mac 的绝对符号链接。

### 阶段 C：部署最新模型

1. 镜像内 88 测试通过。
2. 备份当前容器与源码。
3. 切换到 `camera-model-fix-20260911`。
4. 检查运行中 URDF 相机 link 无 visual/collision。

完成标准：活动容器 inspect 显示新镜像，关键 ROS/HTTP 检查通过。

### 阶段 D：视觉验收

1. 启动 Gazebo GUI 和 RViz。
2. 获取左右手腕近景、整机正侧后视、Dashboard 八路画面。
3. 核对五指、手腕、相机、雷达、轮子。

完成标准：用户确认模型外观和腕相机画面；保存截图及时间戳。

### 阶段 E：运动验收

1. 键盘控制底盘。
2. Nav2 重复目标测试。
3. MoveIt 左右臂规划执行。
4. 记录 RTF、动作结果和误差。

完成标准：不是“界面可点”，而是底盘和机械臂动作有完整闭环证据。

### 阶段 F：工程化

1. 修复 Git 未跟踪状态。
2. 将部署过程脚本化。
3. 统一证据目录和自动报告。
4. 更新本文“当前状态”，保留历史，不覆盖证据边界。

---

## 19. 当前关键文件 SHA-256

以下为 2026-09-11 本地源码快照，用于迁移比对：

```text
06b2310d07ee10c424647399a9efb0f161e7f747e84952c3081bdc63d4f264b4  urdf/arms.xacro
ea49976a58b4fc3bb97616f15472a216a27b5756ec61f3b7ce266318668708b8  urdf/body.xacro
0caa7e65691efdee83465e24125786975b03839f46e489f2478d90e7faaf17d1  urdf/control.xacro
bf9a8442480e5519a2874e9cbaca7d068d11492b6d7f8b00deb7a34ec4cef1c5  urdf/core.xacro
33a50724be2362cc68d4e79a49582ebb0e50c611169c5a1ccfd07a36b1de070f  urdf/hands.xacro
37b05c3056501b80f04b934b7b8a413233ff2af7fcffc5faa48e23e1c60d979c  urdf/s01.urdf.xacro
e97c10953d3ef55d37cecf8809b9fe716d75bf01e1ed6e1e52725ea513842c9d  urdf/sensors.xacro
530c815153427c56d043af28f055cd56015f84a75cc5261bf387437b848ded42  urdf/sensors_frames.xacro
2c97d17858ac9fb7122d752e9dcd27844b53c2017c35f99d91fafffa49e8c2ca  launch/dashboard.launch.py
8bef7193a77a892da2ac4fef1925249a543e9bb0e0a6dd1a4e80102992b94bbc  launch/moveit.launch.py
e9dfd3fd4b1b416535613a27efaf6546af163fdc0e500ce99ebe32518bedf2ad  launch/nav_sim.launch.py
25c32165da954b66e4c721c279b437c58dc6da4afb53430eaf1679caeac053c4  launch/sim.launch.py
16dac200ad4d2140f9f358ce527357b131f388c4ab42f13d2bf90308d9e69b99  config/nav2_sim.yaml
4b055493df6e851fdf46e232699b8f9ffd0fe88d18f6c01c55c22f456842cd14  config/s01.srdf
f9f71f97a578039395544c0b59638e37128dc3da98a5976020293dd094754e99  tests/test_offline.py
```

这些哈希会随后续修改变化。每次交接应重新生成，不要把旧哈希强行当作目标版本。

---

## 20. 历史文档

继续调查具体历史时再读取：

- `docs/AI_HANDOFF_AND_SERVER_RUNBOOK_2026-09-09.md`：五指替换前后的第一版服务器 runbook。
- `docs/SERVER_DEPLOY_VERIFICATION_2026-09-10.md`：第一轮完整服务器图像/控制器/Nav2 验证。
- `docs/S01_SIM_OPERATION_GUIDE.md`：操作指南。
- `docs/OPERATION_AND_INTERACTION_GUIDE.md`：相机、控制与交互说明。
- `docs/EXECUTION_REPORT.md`：执行记录。
- `docs/REMOTE_BUILD_READINESS.md`：远端构建准备。
- `docs/SUPERVISION.md`、`docs/SUPERVISOR_REVIEW.md`：审查记录。

历史文档可能包含已经变化的镜像名、哈希、测试数量和默认参数。以当前源码、当前容器 inspect 和本文第 1.2 节的时间戳为准。

---

## 21. 最终交付判定

只有以下条件同时满足，才能把当前阶段标记为“仿真改造完成”：

- `src/s01_sim` 已进入可迁移的版本控制或正式归档；
- 新机器可从零构建；
- 活动容器明确运行目标镜像；
- offline/mock/fortress 目标测试通过；
- 五个控制器 active；
- Nav2 lifecycle active 且导航目标实际到达；
- 八路图像为真实 JPEG/PNG 且持续更新；
- `/scan`、超声波、两路点云、`/odom` 有消息；
- Gazebo/RViz 中轮子、雷达、双臂、五指、相机位置经视觉和尺寸共同确认；
- 腕相机视角与真实标定目标一致；
- MoveIt 左右臂至少完成单臂规划与执行；
- RTF 和资源占用达到约定指标；
- 回滚命令和证据归档可用；
- 用户完成最终视觉与运动验收。

在上述条件没有全部满足前，正确状态应写成“已实现/部分在线通过，仍待视觉、运动或工程化验收”，不要写成“全部完成”。
