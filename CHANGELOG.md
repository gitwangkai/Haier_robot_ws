# Haier_robot_ws 版本更新与迭代记录 (CHANGELOG)

本文档记录 `Haier_robot_ws` 项目的版本演进历史、各版本核心功能更新、文件变更清单及关键技术决策。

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
