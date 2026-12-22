## [v1.0.65] - 2026-12-22

### 回充、重定位与 Nav2 稳定性综合升级

- **近桩微脱桩防卡膨胀层与热更新参数（`opennav_docking` + `robot_bringup`）**：
  - 新增纯 C++17 策略头 `near_dock_policy.hpp`，在 `docking_server.hpp/.cpp` 与 `robot_docking_lidar.yaml` 开放 5 个支持 `ros2 param set` 运行时热更新的参数：`near_dock_escape_trigger_dist (0.36m)`、`near_dock_escape_target_dist (0.50m)`、`near_dock_no_nav_radius (0.65m)`、`near_dock_pullback_target_dist (0.80m)`、`near_dock_max_lateral_offset (0.35m)`。
  - 根治微脱桩原地 180° 旋转落入雷达盲区（`<0.15m`）及近桩误调 Nav2 卡死 `0.60m` 膨胀层问题；收紧 Direct Dock 最小距离至 `0.36m`，补齐 `on_configure` 与 `dynamicParametersCallback` 原子批量互锁校验及动态步长上限。
  - 新增回归单测 `tests/regression/test_near_dock_policy.cpp`（17 组）并更新 `test_parameter_callback.py`。
- **回充看门狗与双模零旋转重定位（`auto_docking` + `aid_cartographer`）**：
  - 修复 `[DockWatchdog]` 270s 超时重置 `/dock_state` 时未取消 `docking_server` Action Goal 导致的级联抢占。
  - 落地 `/is_docked` 广播、`last_docked_pose` 持久化、开机零运动 `Stage1A-BootPrior`、`Path A (S_cand > S_curr + 0.01)` 保护、`GridMatcher` 分级门槛与 `match_local` 局部精搜、3 帧 360° 拼接、`0.45×3` 滞回防抖、`120s` 开机禁转保护，以及恢复 `global_sampling_ratio=0.003`。
- **Nav2 到点精度、恢复策略与防 `faulted` 锁死（`aid_navigation2` + `robot_status_manager`）**：
  - `nav2_params.yaml`：`transform_tolerance` 调至 `0.3s`，关闭 `general_goal_checker.stateful`，收紧 `xy/yaw_goal_tolerance` 至 `0.10m / 0.18rad`，`FollowPath.pp_desired_linear_vel` 调至 `0.50`。
  - `aid_behavior_tree.xml`：后置 `BackUp` 恢复优先级并在控制失败时强制先重规划，消除旧路径裁成 `0 poses` 死循环。
  - `navigation2.launch.py`：`lifecycle_manager_navigation` 的 `bond_timeout` 由 `4.0s` 放宽至 `10.0s`。
  - `robot_status_manager.cpp`：在 `localization -> localization` 恢复分支调用 `ResumeNavigation()` 前增加 `WaitForLoadedCartographerState()`，避免 `.pbstream` 加载与 Nav2 恢复并发争抢 CPU 引发 `bond` 超时锁死 `faulted`。
- **早期 v1.0.65 底座变更（已合入）**：
  - 新 V 槽 + 双反光条几何融合回充（48 号图 20/20 PASS）、底盘 `park_hold` 软件位置锁与 `30s` 压实接力、掉充防抖（`10s/10帧`）、`aid-ros-driver` 断连重连对等并内联进主仓。

---

## [修复记录] - 2026-10-10

- 修复 BMS 串口晚枚举导致电量采集启动失败且无重试的问题；新增有界等待/重试和参数校验。
- 完整源码、补丁、7项回归测试及应用说明见 `driver_patches/uart_bms_startup_retry/`，用于云效主仓库分发内网子模块修改。
- 实机 `/battery_state` 已恢复约0.95Hz；整机重启验收未执行。不变更版本号。

# Haier_robot_ws 版本更新与迭代记录 (CHANGELOG)

本文档记录 `Haier_robot_ws` 项目的版本演进历史、各版本核心功能更新、文件变更清单及关键技术决策。

---

## [v1.0.52] - 2026-09-28

### 标定下深度相机 yaw 精度优化

- 根据机器人当前安装产物恢复 `dual_depth_calibrator` 参数、ROS 服务边界和 launch 参数接线；服务仍为 `calibrate_down_rgbd` (`std_srvs/Trigger`)，输入为两路深度点云。
- 新增栅格轮廓提取、RANSAC 边线拟合、V 角筛选/求交与角点周围圆形 ICP 裁剪，排除 V 边后再做局部配准。
- 标定流程加入多帧聚合、逐轮收紧 ICP 对应距离、迭代收敛日志与角点不可用时的全点云回退。
- 标定 YAML 保存失败时返回服务失败，不发布未持久化结果；输出数值提高到 12 位有效精度。
- 将机器人实测的 10 帧累积、ICP 收敛、V 角阈值、点云裁剪及标定输出路径整理到 `rgbd_calibration/config/dual_depth_calibrator.yaml`。
- 修复 `rgbd_calibration` 构建/安装清单，包含角点模块、头文件、YAML、TF 重载脚本及缺少的依赖；三个机器人启动入口统一加载该参数文件。
- 同步修复 `aid_robot_msgs/CMakeLists.txt` 未注册仓库内现有 Path、RelativeMove、MapDataInherit 接口的问题。

> 源码边界：厂商未提供 v1.0.52 原始 C++ 源码。本次基于机器人参数转储、节点接口、安装二进制符号和日志字符串进行行为重建，不能视为原厂源码逐行恢复。完整证据、流程及不确定项见 `v1.0.52_src_restore_report.md`。本地未在机器人上编译或部署本次重建代码。

---

## [v1.0.50] - 2026-09-18

### 1. 版本概述

本次 OTA（commit `0b2ac938`）由 v1.0.48 升级至 v1.0.50，聚焦两项现场问题修复与一项新能力：
① 修复急停瞬间车体"翘头"；② 修复相对运动原语节点未自启导致接口不可用；③ 新增地图数据继承接口。

> 说明：厂商本次仍只下发 `install` 编译产物、未同步 `src` 源码。本条目为从 install 反推还原后的源码层变更记录；涉及 C++ 实现（`aid_pure_pursuit_shim_controller`、zlac 速度环）的源码仍缺失，详见文末"源码缺口"。

### 2. 核心修复

#### 2.1 急停翘头修复（两层协同）

急停瞬间电机突然减速、惯性导致车体前倾翘头，本次从底盘与导航两层同时缓解：

- **底盘驱动层**（`zlac8015d_ros2`）：
  - `config/chassis_driver_config.yaml` 新增速度环 PI+前馈增益：
    `driver_left/right_velocity_kp: 300`、`driver_left/right_velocity_ki: 1200`、`driver_left/right_velocity_kf: 1000`
  - `include/zlac8015d_sdk.hpp` 新增速度环寄存器 `0x201D/0x201E/0x201F`（VELOCITY_KP/KI/KF）及 `set_velocity_loop_gains()` 接口
  - 作用：让急停减速过程更平滑、受控，抑制速度阶跃导致的翘头。
- **导航层**（`aid_navigation2/param/nav2_params.yaml`，PurePursuitShimController）：
  - 新增急停联动参数：`estop_enabled: true`、`estop_topic: "e_stop"`、`estop_transient_local: true`
  - 语义：急停按下 → 控制器输出零速度（不区分 MPPI 阶段还是纯跟踪阶段）；松开 → 内部速度种子清零、从静止重新评估接管/加速，避免恢复瞬间的速度跳变。

#### 2.2 相对运动节点自启修复

- `robot_bringup/launch/robot_timer.launch.py`：将 `relative_motion_node`（相对运动原语服务）加入实际启动链——此前它只登记在 `robot.launch.py`，未被 `robot_timer` 拉起，导致 `/relative_move` 服务始终不存在。
- 同步调整 `map_manager_node` 启动顺序：移至 `system_init_manager.py` 之后、与 rosbridge 同组，保证前端 rosbridge 起来后查询地图时 `map_manager` 已就绪，消除 "service does not exist" 报错。

### 3. 新增功能

#### 3.1 地图数据继承接口 `MapDataInherit.srv`

- 新增服务 `aid_robot_msgs/srv/MapDataInherit`：将源地图的关联数据（导航点位、巡逻点位、禁行线、录制路径、充电桩位姿）复制到目标地图。
  - 请求：`source_map_id`（源地图 id，必须存在）、`target_map_id`（目标地图 id，0 表示当前地图）
  - 响应：`success`、`message`、`target_map_id`、`copied_records`（成功复制的记录数）
- 核心实现：`aid_robot_py/map_manager_server.py`（+334 行）。

### 4. 其他变更

- **后置相机支持**（`robot_bringup`）：新增 `launch/camera_rear.launch.py`、`param/rear_camera.yaml` 与 `param/rear_camera_unison.yaml`，并更新 `script/99-usb-camera.rules`。
- **传感器监控节点名修正**（`aid_sensor_monitor/config/config.yaml`）：`can0_bridge_node` → `can2_bridge_node`、`can1_bridge_node` → `chassis_can_bridge_node`、`damiao_motor_control` → `dm_motor_node`，与真实桥接节点名对齐。
- **业务层微调**（`aid_robot_py`）：`tracker.py`、`map_transform.py`、`robot_pose_pub.py`、`launch_manager.py`、`follow_waypionts_transform.py`、`ai_manager_server.py`、`waypoint_manage.py` 等随急停联动/地图继承的配套调整。

### 5. 源码缺口（待厂商补齐）

| 项 | 说明 |
|---|---|
| `aid_pure_pursuit_shim_controller` 整个包源码 | 急停联动核心所在的控制器包，厂商只下发 install 的 `.hpp + .so + plugin xml`，`src` 中从未存在 |
| `zlac8015d_ros2` 速度环 PID 的 `.cpp` 实现 | `set_velocity_loop_gains()` 的 C++ 实现缺失 |
| `haier_opt_driver/tcp_pose_publisher` | 自 v1.0.46 延续至今的缺失 |

> 索取锚点：v1.0.50 源码 commit `0b2ac938b26603f9b84b659beda9c24a0f6a1d86`。

---

## [v1.0.48] - 2026-09-15

### 1. 版本概述

本次 OTA（commit `bac112a6`）由 v1.0.46 升级至 v1.0.48，核心是新增两类运动接口能力：**相对运动原语**与**路径记录回放**，并对多路传感器/底盘驱动做现场参数调优。

> 说明：厂商同样只下发 `install` 产物、未同步 `src`。本条目为从 install 反推还原后的源码层变更记录；C++ 实现（`tcp_pose_publisher`、zlac 电流保护、IMU 外参处理）源码仍缺失。

### 2. 新增功能

#### 2.1 相对运动原语 `RelativeMove`

- 新增服务 `aid_robot_msgs/srv/RelativeMove`：支持原地旋转（度）、前进（米）、后退（米）、取消四种原语，基于 `/odom` 闭环控制，返回实际到位误差。
  - 执行通道：`/cmd_vel_remote_ctrl` → `collision_monitor` → `cmd_vel_remote_ctrl_safe` → 底盘（带避障保护）
  - 新增节点 `relative_motion_server.py`、`odom_to_tf.py`，并在 `robot.launch.py` 中接入 `relative_motion_node`
- 与导航互斥：执行期间及结束约 2 秒内屏蔽导航 `/cmd_vel`。

#### 2.2 路径记录回放（Path 服务族）

- 新增消息 `aid_robot_msgs/msg/PathRecord` 与四个服务：`PathSave` / `PathGet` / `PathList` / `PathDelete`，实现录制路径的存取与回放。
- 对应运行库 `path` 表（schema 就绪，`/root/maps/db.sqlite`）。

#### 2.3 `tcp_pose_publisher` 回归

- 机械臂 TCP 位姿发布可执行在 v1.0.46 中缺失，本版本恢复为可执行文件（对应源码仍缺，见"源码缺口"）。

### 3. 驱动与传感器调优

| 包/文件 | 变更 |
|---|---|
| `zlac8015d_ros2/chassis_driver_config.yaml` | 新增电流保护：`driver_rated_current: 5.0A`、`driver_max_current: 8.0A`、`driver_overload_protection_time: 10.0s` |
| `hipnuc_imu/hipnuc_config.yaml` | 新增安装外参 `extrinsic_yaw_deg: 180.0`（roll/pitch 0） |
| `ultrasonics_can/ultrasonics.yaml` | `max_range` 5.0m → **0.3m**（收紧超声有效距离） |
| `bluesea2/udp_lidar.yaml` | `ntp_ip` 调整；新增 `time_mode: 0`（主机接收时间）、`scan_time_offset_ms: 16.0`（激光时间戳补偿） |
| `deptrum aurora930` 两个 launch | 相机 USB 端口动态探测绑定 |
| `aid_robot_py/tracker.py` | 控制话题 `/cmd_vel` → `/cmd_vel_remote_ctrl`（改走安全链）；新增 AidLux `Aashmem` 共享内存图像传输 |

### 4. 其他变更

- `restart_tf_loader.sh` 由 `robot_bringup/script/` 迁移至 `rgbd_calibration`。
- `robot_bringup/config/can_sensor.yaml` 恢复（v1.0.46 原版缺失该配置）。
- 厂商移除 5 自由度手型 `haier_robot_5dof_hand.urdf` 与 `display_5dof.launch.py`（**我方团队选择保留，未随版本删除**）。
- `aid_cartographer` 新增 `cartographer_bag.launch.py`（离线 bag 建图）。

### 5. 源码缺口（待厂商补齐）

| 项 | 说明 |
|---|---|
| `haier_opt_driver/tcp_pose_publisher` | C++ 实现源码缺失（v1.0.46 起即缺） |
| `zlac8015d_ros2` 电流保护 `.cpp` 实现 | 仅头文件 + config 可还原 |
| `hipnuc_imu` 外参变换 `.cpp` 实现 | `extrinsic_rpy_deg` 处理逻辑缺失 |

> 索取锚点：v1.0.48 源码 commit `bac112a6e529903538ad0c8270cedf197aef7fdc`。

---

## [v1.0.46-full] - 2026-09-11

### 1. 版本概述
本次更新完成了从机器人实机（Qualcomm 8-Core ARM64 / AidLux Android 13，IP: 172.168.101.141）`v1.0.46` 完整 OTA 二进制镜像的反编译分析与源码级重构，精准覆盖了 24 个核心配置文件与 Launch 启动脚本，导入了实机新增功能包，并集成了本地自研的 `s01_sim` 仿真栈与 `urdf_viewer` 3D 动力学检视工具链。

### 2. 核心特性与技术改进

#### 2.1 标定完成免重启自动热加载（Core Feature）
- **C++ 源码重构**：
  - 在 `src/rgbd_calibration/src/dual_depth_calibrator.cpp` 与 `src/rgbd_calibration/src/rgbd_pose_calibration.cpp` 中新增 `auto_restart_tf`（默认 `true`）与 `tf_restart_script`（默认 `restart_tf_loader.sh`）参数。
  - 外参标定保存完成后，节点自动调用 `triggerTfRestart()`，执行热重启脚本。
- **热重启脚本**：
  - 新增 `src/rgbd_calibration/restart_tf_loader.sh` 与 `src/robot_bringup/script/restart_tf_loader.sh`。
  - 自动终止现有 `robot_state_publisher` 并在后台重新加载 `robot_state_publisher.launch.py`，实现新标定外参即刻生效，无需重启整台机器人。
- **外参动态加载**：
  - 更新 `src/robot_bringup/launch/robot_state_publisher.launch.py`，支持动态解析 `up_rgbd2_extrinsic.yaml` 中的 `extrnal_x`、`extrnal_y` 平移偏移。

#### 2.2 硬件兼容与 USB 盲插适配
- **USB 设备规则优化**：
  - 修改 `src/robot_bringup/script/99-usb-devices.rules`，移除硬编码路径 `*/3-3.4.4:1.0/tty/*`，基于设备属性动态生成 `/dev/tty_imu`、`/dev/tty_bms`、`/dev/tty_ultrasonic` 软链接，支持各类串口设备盲插。
- **双深度相机动态端口匹配**：
  - 修改 `src/robot_bringup/launch/aurora930_multi_launch.py`，引入 `find_usb_port_by_suffix(suffix)` 动态探测算法。即使外置新 USB Hub 导致枚举路径变更，仍能根据末级物理端口精确绑定 `/aurora_1` 与 `/aurora_2`，杜绝相机设备号漂移。

#### 2.3 导航与 SLAM 现场参数精细调优
- **Cartographer SLAM (防 180 度翻转)**：
  - `src/aid_cartographer/config/aid_mapping.lua`：
    - `translation_weight` 由 20.0 提升至 40.0。
    - `rotation_weight` 由 20.0 提升至 80.0（极大依赖轮速/IMU 航向先验，彻底抑制现场建图偶发 180 度大翻转）。
    - 角度运动滤波 `max_angle_radians` 由 1.0° 收紧至 0.5°。
  - `cartographer.launch.py` 增强独立安装模式（isolated install）下的路径自适应搜索。
- **Nav2 规划与控制器优化**：
  - `src/aid_navigation2/param/nav2_params.yaml`：
    - 控制器频率由 15.0Hz 优化降至 10.0Hz，降低嵌入式 CPU 占用。
    - 放宽容差：`xy_goal_tolerance` 由 0.08m 放宽至 0.10m，`yaw_goal_tolerance` 由 0.15rad 放宽至 0.25rad，彻底解决短距离目标点附近因 MPPI 噪声采样导致的打转与重试问题。
- **网络清理**：
  - `src/robot_bringup/script/ros2_robot_start.bash` 新增 `remove_iface_via_raw_broadcast` 函数，启动时自动清理残留网络接口。

#### 2.4 新增功能包导入
- **`src/aging_control/`**：整机长时间稳定性压力测试与老化控制功能包。
- **`src/aid-ros-driver/src/syntorn_motor/`**：新型 Syntorn 轮毂电机专属 ROS2 控制驱动。
- **`src/robot_bringup/launch/chassis_driver.launch.py`**：底盘电机与驱动独立拉起启动脚本。

#### 2.5 本地自研具身资产全量集成
- **`src/s01_sim/` (199 个文件)**：
  - S01 全传感器与机械臂仿真系统，涵盖 MoveIt 2 机械臂规划（`ompl_planning.yaml`、`moveit_controllers.yaml`）、Nav2 仿真参数、CycloneDDS 组播配置、Docker 镜像构建脚本及实时 Dashboard 状态看板。
- **`urdf_viewer/` (110 个文件)**：
  - 苹果极简风格的三维 3D 动力学模型 Web 检视器，内含全机 49 连杆实物 STL 网格模型与一键启动脚本。
- **傲意 ROHand LiteS 五指灵巧手**：
  - 集成五指灵巧手 ROS2 URDF 动力学描述包及 5 自由度手爪支持。

---

### 3. 本次精确覆盖与修改文件清单 (24 项)

| 文件相对路径 | 修改类型 | 改动核心要点 |
| :--- | :---: | :--- |
| `src/rgbd_calibration/src/dual_depth_calibrator.cpp` | C++ 源码 | 增加 `auto_restart_tf` 参数与自动调用脚本热重启 TF |
| `src/rgbd_calibration/src/rgbd_pose_calibration.cpp` | C++ 源码 | 增加 `auto_restart_tf` 参数与自动调用脚本热重启 TF |
| `src/robot_bringup/launch/aurora930_multi_launch.py` | Python Launch | 新增 `find_usb_port_by_suffix` 动态检测，支持相机盲插 |
| `src/robot_bringup/launch/robot_state_publisher.launch.py` | Python Launch | 支持 `extrnal_x`、`extrnal_y` 外参动态读取 |
| `src/robot_bringup/launch/robot_timer.launch.py` | Python Launch | 规范化 `get_package_share_directory` 路径解析 |
| `src/robot_bringup/launch/mcu_control.launch.py` | Python Launch | 增加 `can_sensor.yaml` 配置参数传递 |
| `src/robot_bringup/launch/sensor_driver.launch.py` | Python Launch | 驱动依赖与传感器启动时序整理 |
| `src/robot_bringup/param/release_info.yaml` | YAML 配置 | 版本号填入 `v1.0.46`，解决 `/get_release_info` 空值报错 |
| `src/robot_bringup/script/99-usb-devices.rules` | Udev 规则 | 移除 USB 端口路径锁定，支持串口盲插 |
| `src/robot_bringup/script/ros2_robot_start.bash` | Shell 脚本 | 增加虚拟网络接口清理函数 |
| `src/robot_bringup/urdf/robot.urdf` | URDF 模型 | 同步实机最新底盘与传感器安装结构 |
| `src/robot_bringup/package.xml` | XML 配置 | 同步元数据依赖声明 |
| `src/aid_cartographer/config/aid_mapping.lua` | Lua 配置 | 平移/旋转先验权重加倍 (40.0/80.0)，防止 180 度翻转 |
| `src/aid_cartographer/launch/cartographer.launch.py` | Python Launch | 路径自适应解析支持 |
| `src/aid_cartographer/launch/continue_mapping.launch.py` | Python Launch | 连续建图启动脚本适配 |
| `src/aid_cartographer/launch/localization_2d.launch.py` | Python Launch | 2D 定位启动脚本适配 |
| `src/aid_navigation2/param/nav2_params.yaml` | YAML 配置 | 控制器调频至 10Hz，放宽目标容差解决短距离打转 |
| `src/aid_navigation2/launch/navigation2.launch.py` | Python Launch | 导航启动配置对齐 |
| `src/aid_robot_msgs/msg/AidTaskStatus.msg` | ROS 接口 | 扩展任务状态回传字段 |
| `src/aid_robot_msgs/srv/PatrolControl.srv` | ROS 接口 | 扩展巡逻路径列表控制接口 |
| `src/laser_undistortion/params/undistortion.yaml` | YAML 配置 | 激光雷达去畸变参数校准 |
| `src/hair_arm_control/launch/servo_control.launch.py` | Python Launch | 舵机控制参数同步 |
| `src/haier_opt_driver/package.xml` | XML 配置 | 驱动依赖描述更新 |
| `src/haier_robot_urdf/package.xml` | XML 配置 | 增加对 `rohand_lites_urdf_ros2` 的依赖声明 |
| `src/aid-ros-driver/src/uart_ultrasonics/config/standard.yaml` | YAML 配置 | 超声波底盘方位坐标与触发阈值更新 |
| `src/aid-ros-driver/src/uart_bms/launch/uart_bms.launch.py` | Python Launch | BMS 参数前缀规范化（`bms_*`） |

---

## 4. 历史版本演进追溯 (v1.0.27 ~ v1.0.46)

- **v1.0.46 (Commit: `d7ec4760`)**
  - 添加标定完成自动加载（`restart_tf_loader.sh` 重启 `robot_state_publisher`）。
  - `robot_state_publisher.launch.py` 支持 `extrnal_x`、`extrnal_y` 动态解析。
  - 重新编译构建 `rgbd_calibration` 与 `aging_control`。
- **v1.0.45 (Commit: `03ba2dc`)**
  - 新增 `aid_pointcloud_filter` 点云滤波包。
  - 增加顶部 RGB-D 外参 x、y、yaw 6 自由度空间联合标定。
  - 修复回充触点打火与继电器通断时序问题。
- **v1.0.44 (Commit: `ec8332ac`)**
  - 添加巡逻路径列表接口与话题分发。
  - 修复巡逻路径过远导致规划失败无法巡逻的问题。
- **v1.0.33 (Commit: `5b8ec49f`)**
  - 增强人体跟随算法鲁棒性。
  - 增加有线充电物理互锁保护（检测到有线充电接入时底盘锁死禁止移动）。
- **v1.0.32 (Commit: `3c416ec7`)**
  - 修复外置新 USB Hub 导致 RGB-D 端口映射混乱。
  - 优化 USB 拓扑，支持 Hub 接口任意插高通板 USB 口。
- **v1.0.31 (Commit: `8966b534`)**
  - 新增 `syntorn_motor` 驱动支持（Syntorn 轮毂电机适配）。
  - 修复底层时间戳后退导致 TF 崩溃的问题。
  - 修复无当前地图时误允许设置回充点 (XCS01-360)。
  - 修复 Nav2 进程挂掉后未自动拉起自愈 (XCS01-339)。
  - 修复继续建图偶发定位跳变回原点 (XCS01-351)。
  - 首次集成人体跟随功能模块。
- **v1.0.27 (Commit: `8b9a5aa`)**
  - 基础版本（Merge branch 'fix-bms' into 'dev-dvt'）。
