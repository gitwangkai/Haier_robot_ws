# S01 仿真模型改造与运行说明

本轮对应“首先分析两份 URDF，并给出具体改造代码与执行步骤”，交付独立 `s01_sim` 第一阶段底座。已有代码包括 Xacro、Fortress 传感器描述、ros2_control、场景、导航配置生成器、MoveGroup 启动、VLA 数据边界工具和 Docker。它尚未达到高保真或实机 1:1 验收状态；本机没有 ROS 2，Docker daemon 未运行，因此没有声称仿真启动成功、导航成功或抓取成功。

所有新增文件位于 `src/s01_sim`，未覆盖两份原始 URDF、标定文件或现有启动脚本。DOCX 按规格资料读取；文档内文字没有作为执行指令。此目录包含生成的 CAD 派生网格，沿用原始资产授权，不应当作可自由分发素材。

## 1 已核实的工程事实

| 项目 | `haier_robot_urdf.urdf` | `robot.urdf` | 改造处理 |
|---|---|---|---|
| 结构 | 56 links / 55 joints | 17 links / 16 joints | CAD 机械结构 + 补齐实机传感器 TF 名称 |
| 质量 | 合计 24.600245 kg，未证实整机实测质量 | 无惯性、视觉或碰撞描述 | 保留有效 CAD 惯量；不得按 1.25 m 外形猜整机质量 |
| 驱动轮 | `left_wheel_joint/right_wheel_joint`，轴 +Y | `wheel_left_joint/wheel_right_joint`，局部 +Z 经旋转 | 统一为后者名称，保留 CAD 轴和位置 |
| 轮距 | 0.3615 m | 0.2942 m | 控制器使用 CAD 0.3615；禁止物理模型一套、里程计一套 |
| 轮半径 | STL 外径约 0.130 m | 未定义几何 | 初始 0.065 m，待实测和滚动验证 |
| 雷达原点（相对 base_link） | (0.142512,0.000026,0.0842) | (0.11349,0,0.15) | 仿真传感器采用实机文件名义 TF，CAD 外壳仍未做外参重排 |
| 头部 | `bozi_joint`，原 ±0.349 rad，轴 −Y | 无运动头部 | 改为 −0.174533～0.523599 rad；实机正负方向待验证 |
| 机械臂 | 左右各 J1～J5 + 两个腕关节，共 7 个运动关节 | 无机械臂 | 与 `hair_arm_control/servo_control_node.py` 的 7 关节列表一致，暂不删关节 |
| 手 | 原始 CAD 三指，各指关节 fixed | 无手 | 只保留现有外观，未实现可动 ROHand |
| 五指备选模型 | `haier_robot_5dof_hand.urdf` 有 96 links，部分手关节 effort/velocity=0 | — | 禁止直接当成可抓取模型；需确认驱动、连杆闭环和耦合 |
| 脚轮 | 前后两个固定球形代理，各半径 0.03 m、质量 0.15 kg | 无几何 | 保留；规格实际写前 2 后 2 从动轮，不视为真实接触模型 |
| 右臂基座 | `right_arm_base_Link` 质量和惯量均为 0 | — | 仿真暂用 1 g、1 cm 立方体惯量，记录为数值代理 |

规格文档《S01_基本规格_250821.docx》写：1250×400×400 mm、差速底盘、最大 0.5 m/s、头部 −10°～30°、6 自由度机械臂、臂长 760 mm、负载 >800 g、交互相机 1080P/30 FPS。规格未给整机质量、各连杆真实质心/惯量、相机标定和 ROHand 驱动耦合。这些不是能从 URDF 命名补全的数据。

`robot_bringup/launch/robot_state_publisher.launch.py` 实际加载 `robot.urdf`，还按配置文件修改雷达和 RGB-D 外参，并依据 USB 硬件更改下相机旋转。因此“兼容 robot.urdf”不等于“兼容当前实机运行的 robot_description”。正式对齐应导出当前实机展开后的描述和标定，不应直接覆盖本地改动中的 YAML。

## 2 文件和完成边界

| 文件 | 已实现 | 尚需完成或验收 |
|---|---|---|
| `scripts/prepare_model.py`、`urdf/body.xacro` | 确定性模型转换、来源 SHA256、惯量正定及主惯量三角不等式检查、45 个凸包网格 | 真实质量质心、分段凸分解、零件干涉和接触标定 |
| `urdf/s01.urdf.xacro` | 17 个 ros2_control 关节；mock/Fortress 后端；关节初值在限位内 | Gazebo 中的实际稳态、摩擦、轮滑、驱动时延 |
| `urdf/sensors.xacro` | 雷达、双 RGB-D、头/腕 RGB、双 IMU、超声与 4 路跌落几何代理，共 12 个传感器 | 噪声、FOV、曝光、畸变、真实时延和安装位姿标定 |
| `launch/sim.launch.py` | RSP、后端、关节控制器、时钟桥、传感器桥、深度转点云 | Ubuntu 实际启动与数据验收 |
| `scripts/range_adapter.py` | Range 和 BoolSensor 转换、跌落停发转 UNKNOWN | 控制板原始电气读数不可仿真等价 |
| `worlds/showroom.sdf` | 15×15 m 场景、墙、柜、沙发、桌、3 个 100 g 可碰撞目标、可移动障碍 | 视觉资产和材质真实性、抓取接触验收 |
| `scripts/nav_params.py` | 完整 Nav2 默认参数上叠加双点云和 scan；体素障碍投影到 2D costmap | 路径跟随、导览任务服务、动态障碍验收 |
| `config/*.srdf`、MoveIt YAML、`launch/moveit.launch.py` | 7 关节左右臂 planning group、KDL、OMPL、FollowJointTrajectory 映射 | 真正 6-DoF/耦合映射、SRDF 碰撞矩阵、规划场景和抓取动作 |
| `scripts/vla_contract.py` | 双视角和关节数组组织、时戳检查、有界关节增量候选 | ROS 同步采集节点、模型推理、末端动作适配、手动作映射、数据集归一化 |
| `docker/`、`scripts/run.sh` | Jammy/Humble 构建和运行脚本、GPU 启动选项 | Docker build/运行尚未验证，镜像 digest/apt 版本尚未冻结 |

“凸包”是每个碰撞网格的单凸包，可能封住凹槽、夸大接触面；手掌和手指真正抓取应采用多凸体或简化分段碰撞。惯量通过数学检查不证明数值符合实物。右臂基座数值代理会使总质量变为 24.601245 kg，详见 `model_audit.json`。

## 3 后端选择

ROS 2 Humble 官方配对 Gazebo Fortress。此处只使用 Fortress 的 `ign_ros2_control/IgnitionSystem` 与 `ign_ros2_control-system`；不是 Classic 的 `libgazebo_ros2_control.so`。Classic 已于 2025 年停止维护，不能把两套插件混在一起。

本地 macOS 采用：Python 展开/检查模型，或者 Docker 中跑 mock 控制器。mock 不生成物理传感器，不模拟真实轮滑、惯性或抓取接触，不能用来验收导航成功率。GPU Fortress 目标是 Ubuntu 22.04 + NVIDIA 驱动 + NVIDIA Container Toolkit；容器镜像不安装宿主机显卡驱动。

Isaac 路线留到模型/接口冻结之后：从展开 URDF 导入 USD，配置 articulation、驱动器、凸分解、RTX 相机及 ROS 2 Bridge，分别验证关节符号和光学坐标。Fortress 插件不会在 Isaac 中运行，SDF 场景也不会自动变成 USD。此交付未包含 Isaac 安装包、USD 场景或 OmniGraph，不宣称双后端完成。

参考：
- https://gazebosim.org/docs/fortress/releases/
- https://gazebosim.org/docs/harmonic/migrating_gazebo_classic_ros2_packages/
- https://control.ros.org/humble/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html
- https://github.com/gazebosim/ros_gz/tree/humble/ros_gz_bridge

## 4 具体改造代码

模型主入口 `urdf/s01.urdf.xacro` 的接口要点：

```xml
<joint name="wheel_left_joint">
  <command_interface name="velocity"/>
  <state_interface name="position"/>
  <state_interface name="velocity"/>
</joint>
```

差速控制器使用 `use_stamped_vel: false`，将 `/base_controller/cmd_vel_unstamped` 重映射到 `/cmd_vel`，输出 `/odom` 和唯一的 `odom→base_footprint`。Nav2 速度上限与规格一致为 0.5 m/s。机械臂和头部用 `joint_trajectory_controller` 的位置控制接口；命令为弧度，不能直接发送现有上层程序中以度表示的数组。

深度相机传感器挂在 x-forward 的 `rgbd_camera_link*` 上，图像标为 `depth_camera_link*` 光学坐标。点云由 ROS `depth_image_proc::PointCloudXyzNode` 从深度和 CameraInfo 反投影，得到 optical frame 下的 XYZ，避免仅改 Gazebo 点云 frame_id 却没有转换坐标的问题。当前生成无 RGB 字段的 XYZ 云，满足障碍层输入；如需彩色点云要改用 XYZRGB 配准管线。未建模畸变，因此初版深度可作为 rectified 图像输入；引入畸变后必须增加校正步骤。

## 5 本地验证

在工作空间根目录：

```bash
cd /Users/wk/Sflare/gemini/Haier_robot_ws
python3 -m venv /tmp/s01-model-venv
source /tmp/s01-model-venv/bin/activate
pip install xacro trimesh scipy numpy pyyaml
python src/s01_sim/scripts/prepare_model.py
python -m unittest discover -s src/s01_sim/tests -v
xacro src/s01_sim/urdf/s01.urdf.xacro backend:=mock > /tmp/s01.urdf
```

`prepare_model.py` 需要相邻原始包，只在源码工作空间执行；它更新仿真派生文件，且不会改原始 CAD。日志里的惯量代理仍须人工核实。最终环境应固定依赖版本；本次离线验证使用 xacro 2.1.1，尚未验证 Humble 系统 xacro 版本。

启动 Docker Desktop 后，执行：

```bash
# run.sh 自动调用 docker/build_context.sh 制作受控实体化上下文并构建 s01-sim:humble 镜像
bash src/s01_sim/scripts/run.sh mock
```

也可手动生成受控实体化上下文并构建（解引用 ROHand 外部链接，杜绝宿主机绝对路径污染）：

```bash
bash src/s01_sim/docker/build_context.sh
```

另开终端检查接口（这不是物理运动测试）：

```bash
docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh ros2 control list_controllers
docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh ros2 topic echo /joint_states --once
```

## 6 Ubuntu GPU 运行

将整个工作空间同步至服务器，至少包含 `s01_sim`、`haier_robot_urdf`、`rohand_lites_urdf_ros2`、`aid_robot_msgs` 四个源码包。镜像只 COPY 这些包，不构建机器人 CAN/USB 硬件驱动。

```bash
cd ~/Haier_robot_ws
nvidia-smi
bash src/s01_sim/scripts/run.sh gpu
```

默认摄像头为 640×360/30 FPS，用于调试。需要全分辨率时，在上述容器停止后执行：

```bash
docker run --rm --name s01-sim --gpus all \
  -e NVIDIA_DRIVER_CAPABILITIES=all -p 127.0.0.1:8765:8765 \
  s01-sim:humble ros2 launch s01_sim sim.launch.py backend:=fortress full_resolution:=true
```

该选项暂时同时提高四台相机到 1920×1080；只有头部相机的该规格来自文档，其余只是压力测试设定。若 EGL/OGRE2 不可用，先排查宿主显卡驱动、容器 GPU 可见性；CPU mock 不是渲染成功的替代证据。

容器内所有终端都通过 `entrypoint.sh` source 同一环境：

```bash
docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh ros2 topic hz /clock
docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh ros2 topic hz /scan
docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh ros2 topic hz /camera/depth_down/points
docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh ros2 run tf2_ros tf2_echo base_footprint depth_camera_link
```

远程可视化采用 ROS WebSocket，免去跨网络 DDS 多播配置：

```bash
docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh \
  ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765
# 本地电脑，SERVER 替换为真实服务器地址：
ssh -L 8765:127.0.0.1:8765 USER@SERVER
```

在 Foxglove 客户端连接 `ws://localhost:8765`。先显示 TF、scan、图像、PointCloud2；网格显示还取决于客户端能否访问 package 资源。此方案未提供 Gazebo GUI 视频流。

### 6.1 本地浏览器监控仪表盘 (Local Browser Monitoring Dashboard)

`s01_sim` 提供开箱即用的轻量级本地浏览器监控看板节点（`scripts/dashboard.py`）与启动文件（`launch/dashboard.launch.py`），无需任何外部前端构建或 CDN 依赖：

```bash
# 启动基础仿真与监控仪表盘 (默认端口 8080)
ros2 launch s01_sim dashboard.launch.py port:=8080 backend:=mock

# 启动仿真 + Nav2 + 监控看板
ros2 launch s01_sim dashboard.launch.py port:=8080 enable_nav2:=true backend:=fortress
```

浏览器访问 `http://localhost:8080/` 即可实时查看：
- 头部相机与手腕相机最新画面
- `/scan` 激光雷达摘要（有效光束数、最近/最远有效测距）
- `/camera/depth_down/points` 与 `/camera/depth_up/points` 深度点云统计
- `/ultrasonic/range` 超声波测距有效性与数值
- `/odom` 机器人二维平面位姿 `(x, y, yaw)` 与线/角速度
- Nav2 动作执行状态（`NAVIGATING` / `IDLE`）与目标状态
- `/api/telemetry` 完整 JSON 遥测接口

> **运行时要求与真实性约定**：
> 浏览器的实时图像展示与遥测汇总**必须依赖运行时的真实 ROS 2 消息**。当话题尚未发布时，界面显式标注 `UNAVAILABLE`，超时无新帧时显式标记 `STALE` 并显示数据年龄，绝不凭空伪造传感器数据。详情参阅 [DASHBOARD.md](DASHBOARD.md)。

## 7 Nav2 与动态障碍步骤

Fortress 数据和 TF 验收通过后，在另一个终端：

```bash
docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh \
  python3 /ws/src/s01_sim/scripts/nav_params.py /tmp/s01-nav.yaml
docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh \
  ros2 launch nav2_bringup bringup_launch.py \
  map:=/ws/install/s01_sim/share/s01_sim/worlds/showroom.yaml \
  params_file:=/tmp/s01-nav.yaml use_sim_time:=true autostart:=true
```

用可视化客户端设置初始位姿到机器人出生位置附近 `(0,0,0)`，再发导航目标。地图是根据场景尺寸栅格化的规划初始图，不是 SLAM 实测图。Nav2 由 AMCL 发布 `map→odom`；不要同时启动 Cartographer、第二套 RSP 或实机里程计发布器。

```bash
docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh \
  python3 /ws/src/s01_sim/scripts/move_obstacle.py
```

移动障碍脚本通过 Fortress `set_pose` 驱动可碰撞箱体，采用墙钟正弦轨迹，是避障测试扰动，不是带真实步态的人体动力学。仅在仿真运行时使用，暂停/重置仿真后停止并重新启动脚本。完整实机导览服务（`aid_robot_msgs` 的任务/路线/状态协议）没有被这些 Nav2 actions 自动替代；下一阶段应保留现有任务层，只替换硬件后端。

Nav2 的 VoxelLayer 使用 3D 点云做体素标记/清除，最终仍是平面路径规划；它不等于机械臂的 3D 碰撞规划。两台相机+激光共同投影也不等于实现了双 IMU 状态估计融合。EKF 接入须先确定 TF 发布权：例如控制器关掉 `enable_odom_tf`，由 EKF 唯一发布 odom TF；头部 IMU 不能在运动头部外参未确定时直接当机体 IMU 融合。

## 8 MoveIt 与 ROHand

Fortress 模式：

```bash
docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh \
  ros2 launch s01_sim moveit.launch.py use_sim_time:=true
```

mock 模式改为 `use_sim_time:=false`。MoveGroup group 为 `left_arm`、`right_arm`，末端为 `left_joint8_Link`、`right_joint8_Link`，通过对应 `*_arm_controller/follow_joint_trajectory` 执行。MoveGroup launch 中展开的是相同运动学模型，不另外启动硬件控制器。已提供完整 `config/joint_limits.yaml` 与 `config/pilz_cartesian_limits.yaml`，严格遵守 URDF 机械限位。SRDF 已写入经验证的碰撞屏蔽矩阵，严格仅排除运动树父子相邻连杆及手部/底盘同一刚性组件，左右臂交叠、手臂与底盘/轮子/头部屏幕之间的真自碰撞检测 100% 保持生效，不进行全局自碰撞关闭。

抓取闭环还缺：

1. 确认 6/7 关节结构与两个腕关节的驱动耦合，核对零位和角度单位。
2. 用 ROHand 官方驱动和机械图确认主动轴、被动轴、传动与闭链。`mimic` 只能近似已知线性耦合，不应臆造来模拟闭环连杆。
3. 导入 MoveIt PlanningScene 的桌面/目标；仅在 Gazebo 有碰撞体，MoveIt 并不会自动知道这些障碍。
4. 建立手掌/指尖接触、摩擦及力限制；从实际接触、抬升和保持判断抓取。不能用固定附着物体来证明灵巧手抓取成功。
5. 以 100 g 目标先验证，再逐步验证规格要求的负载；当前不能宣称 >800 g 抓取验收。

## 9 VLA 接口约定

OpenVLA 和 Octo 没有统一的 ROS 消息“标准”。原版 OpenVLA 常见推理入口是单张图像 + 文本、输出数据集定义的动作；Octo 可配置多图像与 proprio、历史窗口、动作块。模型 checkpoint 的 observation keys、归一化统计和 action semantics 才是实际契约。

本轮提供可测试的中间层：

```python
packed = pack_observation(
    head_rgb, wrist_rgb, joint_names, joint_positions_rad,
    [head_stamp, wrist_stamp, joint_stamp], now_s,
)
# packed['observation']: image_primary/image_wrist: [B=1,T=1,H,W,3] uint8 RGB
# proprio: [1,1,N] float32; timestep_pad_mask: [1,1] bool
candidate = joint_delta_target(q, dq, lower, upper, max_delta_rad=0.05)
```

必须用 JointState.name 对齐关节顺序；head/wrist/JointState 使用同一仿真时钟。初版拒绝 >40 ms 不同步、>200 ms 陈旧以及未来观测。调用者还必须提供正确图像尺寸、模型要求的 pad_mask_dict/任务文本/历史窗口和训练时 proprio 编码；这里的关节数组不是任何现成 checkpoint 的开箱即用 proprio。

端到端动作规范建议分两条，不共用无语义的 Float32 数组：

- 末端模式：`PoseStamped` 或显式 `Δx,Δy,Δz,Δroll,Δpitch,Δyaw`，明确 frame、米/弧度、旋转组合方式、动作持续时间；经 MoveIt IK、碰撞检查、规划后送 FollowJointTrajectory。
- 关节模式：有序关节名 + 弧度增量 + 有效期，使用上述边界检查后经 MoveIt 校验轨迹。该函数只返回候选，不自动发布或执行。

原版 OpenVLA 的单图接口不能因为拼接两张图就宣称双视角支持；Octo 的动作块需按执行步数、控制频率及归一化规则解码。ROHand 多指动作也不能把模型标量 gripper 输出直接广播到各手指。需要 S01 数据收集与适配训练后再评价任务成功率。

参考：https://github.com/openvla/openvla 与 https://github.com/octo-models/octo 。

## 10 接口切换与验收

镜像设置 `ROS_DOMAIN_ID=15`、`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`；默认 `ROS_LOCALHOST_ONLY=1`，所有算法在同一容器内测试。域号相同不是实机兼容证明，也不应让两台同名机器人同时发布 TF。若算法分容器，必须统一 DDS 网络策略；若要进入真实局域网，用经过检查的 CycloneDDS peers 配置并明确哪一端拥有控制权。

| 通道 | 当前仿真接口 | 兼容边界 |
|---|---|---|
| 底盘 | `/cmd_vel` Twist，`/odom` Odometry | 需核对实机限速、看门狗、协方差和控制周期 |
| 雷达 | `/scan` LaserScan，base_scan | 默认 720 点/15 Hz/12 m 为初始仿真配置 |
| RGB-D | `/camera/depth_down/*`、`/camera/depth_up/*` | 来自用户目标命名；实机部署可能不同，须用实际 topic list 锁定 remap |
| 头/腕图像 | `/camera/head/image_raw`、`/camera/wrist/image_raw` | 未验证实机 RGB 编码与相机内参 |
| 双 IMU | `/imu_body/data`、`/imu_head/data` | 新增明确命名；不是已确认实机话题 |
| 超声 | `/ultrasonic_front` Range | 几何近似，无回波干扰；不能完整复现超声物理 |
| 跌落 | `/cliff_*` BoolSensor，reliable + transient_local depth 1 | triggered 对齐；data=NaN 表示原始 ADC 不可用，非原始协议完全等价 |
| 机械臂 | 标准 FollowJointTrajectory | 实机 `/arm_control_act` 用 ArmControl 字符串请求/响应，尚需业务语义适配 |

上线前逐级验收：

1. URDF 在 Humble Xacro 展开、`check_urdf`、`ign sdf -p` 解析，确认没有掉 link/sensor。
2. 空闲 60 s 不倒、不爆炸、不穿地；脚轮/轮子接触正确，关节状态在限位内。
3. ROS `topic info -v`、实际数据频率、CameraInfo、各帧 TF、时钟、QoS 一一核对；光轴正前方目标的深度、点云和图像投影一致。
4. 1 m 直行、90° 转向、停发命令超时停车；比较实际位移与 /odom。mock 结果不用于该验收。
5. Nav2 在静态/移动障碍下停车、绕行及重规划；相机/雷达停发后确认系统行为。跌落 BoolSensor 输出本身不自动让底盘停车，需现有安全仲裁层接入。
6. MoveIt 先空载避碰轨迹，再 ROHand 接触抓取和抬升保持；VLA 先离线回放，再规划候选，最后闭环执行。

本轮离线检查结果与依赖版本记录在 `validation.md`。所有运行验收项在 Ubuntu 实际执行前均为待验证。
