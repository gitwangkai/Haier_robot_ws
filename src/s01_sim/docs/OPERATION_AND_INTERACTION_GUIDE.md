# S01 仿真交互与运行操作指南

本文档全面说明 S01 机器人在 Gazebo Fortress + ROS 2 Humble 仿真环境下的四大核心交互模块：
1. **腕部相机无遮挡安装方案与参数切换**
2. **仿真性能 Profile 切换 (balanced / quality)**
3. **RViz 三类交互配置（导航工具、MoveIt 规划、交互标记）**
4. **底盘低速键盘遥控与速度仲裁机制 (cmd_vel arbitration)**

---

## 1. 腕部相机安装方案与视线优化

### 1.1 背景与遮挡根因分析
在 S01 原始实机标定配置中，双臂腕部相机挂载在小臂关节 `left_arm_J5_Link` 与 `right_arm_J5_link` 上，其标定外参为：
```xml
xyz="0.0 -0.06 -0.1177" rpy="0.0 1.570796 0.0"
```
由于 Gazebo 遵循标准的相机坐标系约定（**+X 为前向光轴，+Z 为光轴法线**），当俯仰角（Pitch）设为 `+pi/2` (+1.570796 rad) 时，相机的 +X 光轴直接转向小臂的 `-Z` 方向。然而，机械臂远端腕部关节（`left_arm_J6_wrist_1_Link`）位于小臂坐标系下方 $z = -0.1448\text{ m}$，且末端手部延伸至 $z \approx -0.28\text{ m}$。这导致相机的物理原点紧贴手腕连接件，且距离手腕碰撞网格仅 2.7 cm，处于 Gazebo 相机近裁剪面（Near Clip = 0.05 m）之内。

结果：在 Gazebo 中，腕部相机光轴完全射入机械臂自身网格内部，画面被机器人本体完全遮蔽。

### 1.2 可选的仿真无遮挡方案 (`sim_wrist_camera_mount:=true`)
为了在仿真中获得有效的末端视觉反馈（如桌面抓取、工具操作），我们设计了仿真专用的无遮挡安装方案：
- **挂载关节**：直接挂载在远端腕部关节 `left_arm_J6_wrist_1_Link` / `right_arm_J6_wrist_1_Link` 上。
- **挂载外参**：
  - 左臂：`xyz="0.045 0.038 -0.04" rpy="0.0 0.261799 0.0"`
  - 右臂：`xyz="0.045 -0.038 -0.04" rpy="0.0 0.261799 0.0"`
- **几何与视线特性**：
  - 前向位移 $x = 0.045\text{ m}$，完全超越了手腕第一节碰撞网格前沿（网格最大 $x = 0.0399\text{ m}$），留出 $>5\text{ mm}$ 的完全无碰撞裕度。
  - 俯仰角设置为 $+15^\circ$ ($+0.2618\text{ rad}$)，使光轴自然俯视前方操作工作区。
  - ROS 2 对应的 `left_arm_camer_optical_frame` 严格遵循标准光学坐标系变换（`rpy="-pi/2 0 -pi/2"`），确保点云与图像发布的光轴完全对齐。

### 1.3 原始标定保留与无缝切换
仿真环境严格支持参数化回退，绝不通过假纹理或伪造图像掩盖遮挡问题。

- **默认模式（原始实机标定）**：
  ```bash
  ros2 launch s01_sim dashboard.launch.py backend:=fortress sim_wrist_camera_mount:=false
  ```
- **仿真无遮挡实验模式（仅用于实验）**：
  ```bash
  ros2 launch s01_sim dashboard.launch.py backend:=fortress sim_wrist_camera_mount:=true
  ```
- **环境变量控制（通过 run.sh 启动）**：
  ```bash
  # 原始实机标定（默认）
  SIM_WRIST_CAMERA_MOUNT=false bash src/s01_sim/scripts/run.sh gpu

  # 开启无遮挡仿真挂载（仅用于实验）
  SIM_WRIST_CAMERA_MOUNT=true bash src/s01_sim/scripts/run.sh gpu
  ```

---

## 2. 仿真性能 Profile 切换 (balanced / quality)

### 2.1 性能瓶颈与设计原则
在服务器端实测基线数据：
- **GPU (RTX 4090 D)**：负载约 **36%**；
- **Gazebo Server (后台物理与渲染引擎)**：CPU 占用高达 **368%**（约 4 核满载）；
- **Gazebo GUI (界面渲染)**：CPU 占用约 **111%**；
- **RViz**：CPU 占用约 **39%**；
- **采样实时率 (RTF)**：仅约 **0.236**。

**瓶颈分析**：
在同时运行 8 路 640x360 相机时，默认的 30 Hz 更新率会导致每秒产生：
$$8 \times 30 = 240\text{ 次相机渲染 Pass}$$
叠加 OGRE2 渲染引擎对太阳方向光的动态阴影贴图（Shadow Map）计算，以及每秒双路深度点云投影（$2 \times 230,400\text{ 点} \times 30\text{ Hz}$）所消耗的巨大 CPU/内存带宽，使得 Gazebo Server 线程长期处于饱和状态，RTF 严重降频至 0.236。

**我们的性能优化严正承诺**：
- **绝不禁用网格碰撞**：所有底盘、连杆、机械臂关节碰撞几何体全部保持生效。
- **绝不篡改物理时间**：Gazebo 物理步长保持标准的 `max_step_size = 0.001 s`，目标实时率因子保持 `real_time_factor = 1.0`。
- **完整保留所有传感器**：全部 8 路相机图像与 2 路深度点云均持续发布，不被裁减。

### 2.2 性能档位配置对比

| 参数 / 特性 | balanced (推荐默认) | quality |
| :--- | :--- | :--- |
| **适用场景** | 日常导航、MoveIt 交互规划、远程 Dashboard 调试 | 高保真光影演示、视觉算法离线录制 |
| **手部碰撞代理 (`hand_collision_profile`)** | **`simplified` (低面数凸包代理，624 三角形，-99.88%)** | **`raw` (原始视觉 STL，521,762 三角形)** |
| **相机更新率 (`camera_fps`)** | **10 Hz** | **30 Hz** |
| **激光雷达更新率 (`lidar_fps`)** | **10 Hz** | **10 Hz** |
| **动态阴影** | **关闭 (`cast_shadows: false`)** | **开启 (`cast_shadows: true`)** |
| **仿真世界文件** | `showroom_balanced.sdf` | `showroom.sdf` |
| **实时率 (RTF)** | 显著提升（大幅减少物理碰撞与光栅化负载） | 依赖重度 GPU 与多核 CPU 算力 |
| **物理时间步长** | 0.001 s (1000 Hz) | 0.001 s (1000 Hz) |
| **碰撞体积计算** | 100% 完整物理碰撞（52 关节全部参与） | 100% 完整物理碰撞（52 关节全部参与） |

### 2.3 手部独立低面数凸包碰撞代理 (Hand Collision Proxies)
- **碰撞负载根因**：`hands.xacro` 中的 52 个手部连杆（左右手各 26 连杆）原先直接复用了视觉 STL，合计 **521,762 个三角形**（仅两只手掌 `base_link` 就各占约 7 万三角形，指尖各约 2.3 万三角形）。在 Gazebo 1ms 物理周期（1000 Hz）下，物理引擎（DART/ODE）对 52 万三角形的接触检测导致 Gazebo Server CPU 负载高达 368%。
- **生成脚本与产物**：
  - 生成工具：`src/s01_sim/scripts/generate_hand_collision_meshes.py`（严格限制在 `s01_sim` 内部）；
  - 产物目录：`src/s01_sim/meshes/collision/hands/left/` 与 `right/`（共 52 个轻量凸包碰撞网格）；
  - 审计报告：`src/s01_sim/docs/hand_collision_audit.json`；
  - 三角形数量从 **521,762** 骤降至 **624**（减幅达 **99.88%**）。
- **三大约束与无损原则**：
  1. **视觉保真**：`<visual>` 标签 100% 保持原有高模不变；
  2. **惯量守恒**：`<inertial>` 质心、质量及惯性张量完全不变；
  3. **完整碰撞**：所有 52 个连杆碰撞体均参与物理接触；
  4. **Quality 回退**：在 `sim_profile:=quality` 下自动回退至原始 521,762 三角形高模碰撞，或通过 `hand_collision_profile:=raw` 手动强制指定。

### 2.4 启动与切换方法

- **使用 `balanced` 模式启动（默认）**：
  ```bash
  ros2 launch s01_sim dashboard.launch.py backend:=fortress sim_profile:=balanced
  ```
  或者：
  ```bash
  SIM_PROFILE=balanced bash src/s01_sim/scripts/run.sh gpu
  ```

- **切换至 `quality` 高画质模式**：
  ```bash
  ros2 launch s01_sim dashboard.launch.py backend:=fortress sim_profile:=quality
  ```
  或者：
  ```bash
  SIM_PROFILE=quality bash src/s01_sim/scripts/run.sh gpu
  ```

---

## 3. RViz 三类交互配置指南

S01 仿真环境在 `src/s01_sim/config/s01.rviz` 中预装配了全套交互工具与 MoveIt 2 可视化插件。

### 3.1 核心交互工具与面板
打开 RViz 后，配置中已集成以下核心工具与交互面板：
- **Panels 面板区**：
  - **Navigation 2 面板**（插件类名：`nav2_rviz_plugins/Navigation 2`）：提供 Nav2 生命周期状态显示、导航起停及路点序列管理。
  - **Displays & Views**：显示与视图管理器。
- **Tools 交互工具栏**：
  - **Interact**（快捷键 `i`）：用于在 3D 视图中直接拖拽机械臂末端 6-DoF 交互标记（Interactive Markers）。
  - **MoveCamera**（快捷键 `m`）：视角旋转与平移。
  - **Select**（快捷键 `s`）：选中场景中的连杆或物体并查看属性。
  - **2D Pose Estimate** (`SetInitialPose`)：向话题 `/initialpose` 发布位姿估计，重置 AMCL 定位。
  - **2D Goal Pose** (`nav2_rviz_plugins/GoalTool` 与 `SetGoal`)：向话题 `/goal_pose` 发布导航目标点，直接触发 Nav2 规划与移动。

### 3.2 MoveIt 2 运动规划与末端拖拽交互
系统配置了符合 ROS 2 控制标准的单一数据流，将 MoveIt 2 `move_group` 直接与 Gazebo Fortress 真实控制器对接。

#### 零冗余控制器架构
- **控制器复用**：MoveIt 规划的轨迹直接由 Gazebo 内运行的真实控制器执行：
  - 左臂：`/left_arm_controller/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`)
  - 右臂：`/right_arm_controller/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`)
- **MoveGroup Action 提供**：当启动 MoveIt 后，`move_group` 节点对外提供标准的 `/move_action` (`moveit_msgs/action/MoveGroup`) 和 `/execute_trajectory` action 服务，供上层调度、RViz 插件及 VLA/行为树调用。
- **Robot Description 广播机制**：在 `moveit.launch.py` 中，通过 Humble `MoveItConfigsBuilder.planning_scene_monitor(publish_robot_description=True, publish_robot_description_semantic=True)` 显式开启广播。`move_group` 会自动向 RViz 发布完整的机器人模型与 SRDF 语义配置，无需在 MoveIt 中重复启动 `robot_state_publisher`。
#### 完整 MoveIt 参数配置与机械限位守则
#### 完整 MoveIt 参数配置与 RViz 参数穿透机制
- **RViz 节点参数穿透（Kinematics 完整性保证）**：
  - 在 ROS 2 Humble MoveIt 2 中，RViz 的 `MotionPlanning` 插件是在 RViz 进程内部独立初始化并调用运动学求解器（KDLKinematicsPlugin）的。若仅启动 `move_group` 而未向 `rviz2` 节点显式传入 `robot_description_kinematics` 参数，用户在 RViz 中拖拽末端 6-DoF Interactive Marker 时将立即遭遇报错：`No kinematics solver found for group 'left_arm'. Check kinematics.yaml.`
  - `moveit.launch.py` 严格向 `rviz2` 节点同时传入完整字典配置：
    ```python
    rviz_parameters = [
        config.to_dict(),
        config.robot_description,
        config.robot_description_semantic,
        config.robot_description_kinematics,
        config.planning_pipelines,
        {
            'use_sim_time': sim_time,
        },
    ]
    ```
  - 这保证了 RViz 既能通过 `/monitored_planning_scene` 订阅来自 `move_group` 的规划场景更新，又能在本地实例化 KDL 求解器进行实时逆运动学（IK）解算与末端交互拖拽。

- **MoveIt 配置文件体系**：
  - `config/joint_limits.yaml`：覆盖双臂 14 个关节（`left_arm_J1_joint` ~ `left_arm_J6_wrist_2_joint`，`right_arm_J1_joint` ~ `right_arm_J6_wrist_2_joint`）与头部 `bozi_joint` 的最大速度（1.5 rad/s）与加速度（3.0 rad/s²）限制。
  - **机械限位绝不篡改**：服务器 `/joint_states` 实测 J2/J4 关节处于 0.1 rad。在 URDF 中，`J2_joint` 限位为 $[0.052, 1.744]\text{ rad}$，`J4_joint` 限位为 $[0.035, 1.57]\text{ rad}$，0.1 rad 处于完全合法的机械行程区间内。`joint_limits.yaml` 严格继承 URDF 的物理位置限位，绝不设置收紧的 position limits，杜绝因限位冲突导致规划报错。
  - `config/pilz_cartesian_limits.yaml`：补全笛卡尔规划管道的速度与加速度边界（最大线速度 1.0 m/s，最大角速度 1.57 rad/s）。
  - `config/kinematics.yaml`：配置 `kdl_kinematics_plugin/KDLKinematicsPlugin`，包含求解超时 0.1s、搜索精度 0.005 与重试次数 3。
  - `config/ompl_planning.yaml`、`config/moveit_controllers.yaml` 全部配齐。

#### 机械臂 7 自由度运动学链与远端手腕拓扑深度剖析
在 S01 工业设计中，机械臂远端手腕采用了紧凑的正交双万向销轴（2-Axis Gimbal）结构，其在 URDF 中的命名与拓扑存在特定的工程映射关系，必须严格遵循：

```
[ 基座与肩肘 5 自由度 ]
  base_link
    └─ (fixed) left_arm_base_joint
        └─ left_arm_base_Link
            └─ (revolute) left_arm_J1_joint [肩转/Pan]
                └─ left_arm_J1_link
                    └─ (revolute) left_arm_J2_joint [肩抬/Lift]
                        └─ left_arm_J2_link
                            └─ (revolute) left_arm_J3_joint [肘转/Roll]
                                └─ left_arm_J3_link
                                    └─ (revolute) left_arm_J4_joint [肘弯/Pitch]
                                        └─ left_arm_J4_Link
                                            └─ (revolute) left_arm_J5_joint [小臂转/Roll]
                                                └─ left_arm_J5_Link

[ 远端正交手腕 2 自由度 Gimbal 与灵巧手挂载 ]
                                                left_arm_J5_Link
                                                    │
                                                    ├─ (revolute) left_arm_J6_wrist_1_joint [第一转动销轴]
                                                    │   └─ left_arm_J6_wrist_2_Link  <-- 注意中间连杆为 wrist_2_Link!
                                                    │       └─ (revolute) left_arm_J6_wrist_2_joint [第二正交销轴]
                                                    │           └─ left_arm_J6_wrist_1_Link  <-- 远端末端法兰体!
                                                    │               ├─ (fixed) left_joint8
                                                    │               │   └─ left_joint8_Link  <-- MoveIt 规划链末端 Tip!
                                                    │               ├─ (fixed) rohand_left_base_joint
                                                    │               │   └─ rohand_l_base_link  <-- 5指灵巧手安装基座!
                                                    │               └─ (fixed) left_arm_camer_joint
                                                    │                   └─ left_arm_camer_Link [腕部相机]
```

**两大关键拓扑事实澄清**：
1. **`left_arm_J6_wrist_1_Link` 绝非直接父接 `left_arm_J5_Link`**：
   - 中间存在过渡销轴连杆 `left_arm_J6_wrist_2_Link`。连接关系为：`J5_Link` 经由 `left_arm_J6_wrist_1_joint` 连接至 `J6_wrist_2_Link`，再经由 `left_arm_J6_wrist_2_joint` 连接至 `J6_wrist_1_Link`。两关节均为 `revolute`（旋转）关节，分别提供俯仰与偏航自由度。
2. **`rohand_l_base_link` 绝非直接挂接在小臂 `left_arm_J5_Link` 上**：
   - 五指灵巧手的物理安装法兰面位于远端腕部连杆 `left_arm_J6_wrist_1_Link` 上，通过 `rohand_left_base_joint` 固定关节刚性固联。同理，MoveIt 规划链末端点 `left_joint8_Link` 亦挂接在此法兰体上。
3. **严格 7-DoF 自由度核验**：
   - 规划链从 `left_arm_base_Link` 延伸至 `left_joint8_Link`，途中仅包含 **J1, J2, J3, J4, J5, J6_wrist_1, J6_wrist_2** 共 7 个旋转副，其余均为 fixed 关节，构建出标准的 7 自由度空间冗余机械臂，右臂同理呈对称拓扑。
4. **SRDF 两对物理外壳重叠例外（`EXPLICIT_ADJACENT_EXCEPTIONS`）的几何物理机理**：
   - 在零位/Home 姿态下，由于小臂壳体（`left_arm_J5_Link`）与远端法兰壳体（`left_arm_J6_wrist_1_Link`）及灵巧手掌面底座（`rohand_l_base_link`）在几何物理空间上极其贴近，产生微小机械面接触。由于它们在运动树上隔了万向节关节，非直接父子连杆，因此在 SRDF 碰撞规则中被列入精简白名单（仅 2 对），杜绝大范围随意放开自碰撞的安全隐患。

#### SRDF 碰撞矩阵拓扑设计（URDF 父子关节 + fixed 刚体子树并查集）
- **排除规则严守运动学与拓扑原则**：
  1. **URDF 真实 Parent-Child 父子连杆对（`reason="Adjacent"`）**：
     - 包含运动树上通过 Joint 直接连接的所有碰撞连杆对（固定关节与活动关节）。
  2. **同一刚体构件内的碰撞连杆对（fixed-joint 并查集 Union-Find，`reason="Adjacent"`）**：
     - 通过 fixed 关节刚性固联在一起的连杆构件（如手部 26 连杆刚体骨架、底盘刚性固联传感器阵列等）。由于相对位姿永远固定不可变，属于物理同一刚体，无需进行冗余的自碰撞计算。
  3. **非同刚体且非直接相邻的连杆一律开启碰撞检测**：
     - 杜绝一切无依据排除；跨活动关节的非直接相邻构件 100% 保持碰撞检测生效。
- **真自碰撞检测 100% 保持生效**：
  - **左臂与右臂之间**：所有连杆碰撞检测全部开启（0 排除），防止双臂交叠穿模；
  - **机械臂与底盘/轮子/头部之间**：碰撞检测全部开启（0 排除），防止撞击车体或屏幕；
  - **同侧臂非相邻连杆之间**：碰撞检测全部开启，防止手臂过度折叠自撞。
- **轻量自动化审计工具**：
  - `src/s01_sim/scripts/audit_srdf_collisions.py` 基于纯 ElementTree + xacro + Union-Find 实现，无外部庞大依赖，一键验证 `srdf_pairs == allowed_set` 严格集合相等。

#### 启动 MoveIt
- **方式一（独立启动）**：
  ```bash
  # 在已启动 Fortress 仿真的容器内或宿主机终端运行：
  ros2 launch s01_sim moveit.launch.py backend:=fortress use_sim_time:=true
  ```
- **方式二（随仿真一键启动）**：
  ```bash
  ENABLE_MOVEIT=true bash src/s01_sim/scripts/run.sh gpu
  ```

#### 末端交互操作步骤
1. 打开 RViz，在 Displays 面板中确认 **MotionPlanning** 插件处于启用状态。
2. 切换顶部交互工具为 **Interact**。
3. 机械臂末端（`left_arm_J6_wrist_1_Link` 或 `right_arm_J6_wrist_1_Link` 处的交互标记）将出现 6 自由度交互球（Interactive Marker）。
4. 用鼠标拖动箭头或旋转圆环至期望的抓取/工作位姿，Planning 场景中会即时高亮显示目标末端位置。
5. 在 MotionPlanning 面板的 **Commands** 标签页中：
   - 点击 **Plan**：MoveIt 调用 OMPL 规划算法计算无碰撞关节轨迹。
   - 点击 **Execute**：将规划生成的轨迹下发至 `/left_arm_controller/follow_joint_trajectory`，Gazebo 中的真实机械臂将平滑运动至目标位姿。
   - 或者直接点击 **Plan & Execute** 进行连续规划与运动。

---

## 4. Nav2 仿真闭环、双深度点云 Marking 与 DWB 控制器配置

S01 仿真环境配套完整的自主导航栈，专为室内复杂展厅环境设计。

### 4.1 导航启动链与话题统一 (`nav_sim.launch.py`)
- **零硬件依赖**：`nav_sim.launch.py` 纯净依赖 Gazebo 传感器桥接与 `nav2_bringup`，不启动任何物理实机驱动。
- **`/scan` 话题全局统一**：
  - 激光雷达传感器仿真配置（`sensors.yaml`）将 Gazebo 雷达桥接至 `/scan`；
  - AMCL 定位节点配置 `scan_topic: /scan`；
  - Costmap 局部/全局地图层订阅 `topic: /scan`；
  - 网页控制台 `dashboard.py` 与 RViz 均直接监听 `/scan`，实现数据链条单点真值（Single Source of Truth）。

### 4.2 代价地图多源融合与深度点云 Marking 机制
在 `config/nav2_sim.yaml` 与 `scripts/nav_params.py` 中，局部（`local_costmap`）与全局（`global_costmap`）的 `voxel_layer` 均配置了三路障碍物观测源：
```yaml
voxel_layer:
  plugin: nav2_costmap_2d::VoxelLayer
  enabled: true
  origin_z: 0.0
  z_resolution: 0.1
  z_voxels: 16
  max_obstacle_height: 1.6
  mark_threshold: 0
  observation_sources: scan depth_down depth_up
  scan:
    topic: /scan
    data_type: LaserScan
    marking: true
    clearing: true
    min_obstacle_height: 0.05
    max_obstacle_height: 1.6
    obstacle_max_range: 4.5
    raytrace_max_range: 5.0
  depth_down:
    topic: /camera/depth_down/points
    data_type: PointCloud2
    marking: true
    clearing: true
    min_obstacle_height: 0.05
    max_obstacle_height: 1.6
    obstacle_max_range: 3.0
    raytrace_max_range: 3.5
    obstacle_min_range: 0.25
    raytrace_min_range: 0.25
  depth_up:
    topic: /camera/depth_up/points
    data_type: PointCloud2
    marking: true
    clearing: true
    min_obstacle_height: 0.05
    max_obstacle_height: 1.6
    obstacle_max_range: 3.0
    raytrace_max_range: 3.5
    obstacle_min_range: 0.25
    raytrace_min_range: 0.25
```

**关键设计参数解析**：
- **`marking: true` & `clearing: true`**：两路 3D RGB-D 深度点云直接参与 3D 体素地图（Voxel Grid）的动态标记与光线投射清除，能够精准感知激光雷达高度盲区内的低矮障碍物（如脚踏凳、电线槽、散落物品）与高处悬垂物（如桌板、伸出的机械臂）。
- **`obstacle_min_range: 0.25`**：有效滤除紧贴相机镜头的机器人自身机壳反射，防止自标记（Self-Marking）导致代价地图原点虚假膨胀。
- **`min_obstacle_height: 0.05`**：过滤地面点云噪声，防止平整地面被误判为障碍物。

### 4.3 DWB 局部规划器与 BaseObstacle 评价器权重
DWB 控制器（`FollowPath`）集成了 `BaseObstacle` 碰撞评分器：
- **评价器配置**：
  ```yaml
  critics:
    - RotateToGoal
    - Oscillation
    - BaseObstacle
    - GoalAlign
    - PathAlign
    - PathDist
    - GoalDist
  BaseObstacle.scale: 0.02
  ```
- **作用机制**：`BaseObstacle` 根据轨迹上所有采样姿态在 Costmap 中的足迹代价（Footprint Cost）进行打分。`BaseObstacle.scale: 0.02` 为标准平衡权重，既赋予机器人对动态和未建图障碍物极强的敏捷避障能力，又避免因权重过高导致机器人在狭窄走廊或展位通道中产生停滞不前的拒动现象。

---

## 5. 底盘低速键盘遥控与速度仲裁 (cmd_vel Arbitrator)

为了解决人工遥控与 Nav2 自主导航同时发布速度命令时可能发生的底层执行器争抢与振荡问题，系统实现了严格的优先级速度仲裁器。

### 4.1 速度仲裁器架构 (`cmd_vel_arbitrator.py`)
仲裁机制位于导航堆栈与底盘驱动之间：
```
 [ 键盘控制台 teleop_keyboard.py ]  ----( 优先级 1: /cmd_vel_teleop )----+
                                                                        |
                                                                        v
 [ 自主导航堆栈 Nav2 Controller ]   ----( 优先级 2: /cmd_vel_nav )----+---> [ cmd_vel_arbitrator ] ---> [ 底盘控制器 /cmd_vel ]
```

- **优先级规则**：
  - **Priority 1 (最高)**：`/cmd_vel_teleop`（人工手动遥控）
  - **Priority 2**：`/cmd_vel_nav`（Nav2 导航自主命令）
- **动态抢占与恢复**：
  - 当手动遥控开始发布速度命令时，仲裁器在 $<1\text{ ms}$ 内瞬时抢占输出，完全屏蔽 Nav2 命令。
  - 仲裁器为手动输入配置了 **0.5 秒看门狗定时器**。一旦手动停止按键超过 0.5 秒，仲裁器自动释放抢占，恢复放行 Nav2 导航命令。
  - 若手动遥控与导航均未激活，仲裁器向底盘发布平滑零速包，确保底盘不发生溜车。

### 4.2 底盘低速键盘控制工具 (`teleop_keyboard.py`)
专为 S01 室内服务机器人设计的安全低速遥控节点：

#### 启动方法
在容器或本地终端执行：
```bash
ros2 run s01_sim teleop_keyboard.py
```

#### 按键映射与操作说明
```
--------------------------------------------------
                 S01 安全遥控控制台
--------------------------------------------------
         w (前进)
  a (左转)  s (停止)  d (右转)
         x (后退)

速度调节按键：
  q / z : 增加 / 减小 线速度步长 (每次 10%)
  e / c : 增加 / 减小 角速度步长 (每次 10%)
  空格键 : 紧急制动（线速度与角速度瞬间清零）
  Ctrl+C : 安全退出程序
--------------------------------------------------
```

#### 安全机制与参数规范
1. **严格限速**：
   - 最大线速度限制：$0.3\text{ m/s}$（防止室内发生剧烈冲撞）
   - 最大角速度限制：$0.6\text{ rad/s}$（平滑转向）
   - 默认初始基准速度：线速度 $0.15\text{ m/s}$，角速度 $0.3\text{ rad/s}$
2. **松键即停看门狗 (Dead-man's Watchdog)**：
   - 节点内置 0.25 秒输入超时看门狗。若用户松开按键停止输入，节点立即主动发布零速命令包。
3. **退出零速守护**：
   - 当捕获到退出信号（Ctrl+C 或 'k' 退出）时，节点在终止前连续向 `/cmd_vel_teleop` 发布 3 次高频零速停止包，彻底杜绝因节点关闭导致底盘维持上一帧速度的失控隐患。

---

## 5. 本地离线与自动化回归测试

在无 GPU 或无需启动 Gazebo 的本地开发环境中，可通过纯 Python 环境对上述所有功能进行严格的离线回归测试。

### 5.1 运行测试命令
```bash
PYTHONPATH=/private/tmp/s01-audit-deps \
/Users/wk/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/bin/python3 \
-m unittest discover -s src/s01_sim/tests -v
```

### 5.2 核心覆盖测试项说明（共 85 项测试）
- `GeometricLineOfSightTests`：
  - 严格验证腕部相机在 `sim_wrist_camera_mount:=true` 时挂载于 J6 远端关节，且前向延伸裕度完全超越碰撞网格。
  - 验证原始标定在 J5 时会被正确检测出视线遮挡。
- `SimulationPerformanceProfileTests`：
  - 验证 `balanced` 与 `quality` 两种 profile 下的 SDF 文件、阴影设置及相机/雷达帧率配置。
  - 验证两种 profile 下均 100% 保留 8 路相机与 2 路点云数据流，且物理步长不变。
  - 严格断言 52 组手部碰撞网格面数削减 >90% (实际 99.88%)，且 AABB 包络穿透深度 $\le 10^{-5}\text{ m}$ (实测 $0.00\text{ m}$，100% 包裹)。
- `RvizAndMoveItInteractionTests`：
  - 验证 `s01.rviz` 工具列表中存在 `Interact`、`MoveCamera`、`Select`、`SetInitialPose`、`SetGoal` 等交互工具。
  - 验证 `s01.srdf` 中机械臂动力学链、`ready` / `home` 姿态。
  - 严格断言 SRDF 碰撞矩阵与 URDF 拓扑 allowed_set 完全严格一致（srdf_pairs == allowed_set），绝对排除双臂跨肢自碰撞失活。
  - 验证 `moveit.launch.py` 对接 Fortress 真实 `FollowJointTrajectory` 控制器，且在 mock 下强制 `use_sim_time=false`。
- `VelocityArbitrationAndTeleopTests`：
  - 验证仲裁器优先级逻辑（Teleop 抢占 Nav2）、0.5 秒看门狗超时恢复机制、零速平滑停止。
  - 验证键盘控制器的限速保护（线速 $\le 0.3$，角速 $\le 0.6$）以及退出三连发零速保护机制。
