# 海尔 S01：停用上下深度相机，改用纯激光回充

这是**改造前的代码地图，不是上车操作指令**。依据：2026-11-18 Mac 本地 `M4-lio-sam` 工作树（HEAD `d446f3fc`，含尚未提交的启动与回充修改）。不是对云端分支、146 当前安装版本或实物的验收。本次只新增本文。

## 1. 先分清四种设备

| 设备 | 原来干什么 | 建议目标 |
|---|---|---|
| 上、下两台 Aurora 深度相机 | 输出有距离的三维点（点云），供避障、融合等使用 | 两台驱动都不启动；不是仅隐藏 RViz 画面。软件停流不等于 USB 已断电 |
| 后置相机 | 原方案看桩上的 AprilTag 标签来确定桩的位置 | 不再参与回充；若还需要后视预览，驱动与识别分开控制 |
| 头部 R04M 相机 | 看人、预览，与后置和两台 Aurora 不是同一设备 | 不随上述相机一起关；看得到人不等于能安全跟人走 |
| 2D 激光雷达 | 输出一圈距离数据；新回充方案从中识别双反光柱 | 保留雷达驱动、扫描数据、雷达安装标定；确认桩具备匹配的反光柱 |

**“纯激光回充”只指用什么找桩。** 不等于整车只留一个传感器，更不等于取消急停、碰撞保护、超声、电池反馈或充电确认。

## 2. 找代码：从开机入口顺着读

以下路径均相对仓库根目录，行号针对本次工作树。

| 看什么 | 入口和证据 | 改造时如何处理 |
|---|---|---|
| 默认开哪种模式 | `src/robot_bringup/script/ros2_robot_start.bash:228` 调 timer 未传模式；`src/robot_bringup/launch/robot_timer.launch.py:52–75,304` 两种回充二选一，默认 apriltag | 让实际生产入口显式选 lidar；保留旧配置可回退。另一个 `robot.launch.py:61` 和仿真 `robot_sim.launch.py:61` 仍引用标签方案，不要假定共用开关 |
| 三台相机谁打开 | `src/robot_bringup/launch/sensor_driver.launch.py:47,53` 分别无条件包含后置和双 Aurora；同文件还拉起其他硬件 | 切换 lidar **不会自动关相机**。只给两个 include 分别加条件，不要停整个 sensor_driver |
| 双深度设备对应关系 | `src/robot_bringup/launch/aurora930_multi_launch.py:118–139`：两个 aurora930_node，命名空间 aurora_1 / aurora_2，USB 后缀 3 / 4；第二路引用 up_rgbd2 外参 | 配置指向第二路为上相机；实物接线以设备身份复核。保留驱动包、USB 配置与标定，不删源码 |
| 后摄与标签检测 | `src/robot_bringup/launch/camera_rear.launch.py:49–98` 按设备选 rear_camera 系列 YAML；`robot_docking_with_apriltag_real.launch.py:41–62` 启动回充和 AprilTag 检测；源包 `src/apriltag_ros` | 不起标签识别即可退出视觉回充；只有明确不再需要后视画面时，才连后摄驱动一起关。保留设备规则供回退 |
| 激光找桩 | `src/robot_bringup/launch/robot_docking_with_lidar.launch.py:22–52`；`src/robot_bringup/src/dock_pose_detector.cpp:107` 调用 `include/robot_bringup/lidar_dock_detector_core.hpp`；同包 `tests/lidar_dock_detector_test.cpp` | /scan → 双反光柱检测 → detected_dock_pose（桩位姿） → 回充服务。需核对雷达强度、反光柱几何和雷达到车体的 TF；不能把算法测试当进桩验收 |
| 共用回充执行与反馈 | `src/robot_bringup/param/robot_docking_lidar.yaml:19–20,48,84–105`；`src/opennav_docking/opennav_docking/src/docking_server.cpp:1104` | 激光配置关闭 use_camera_detector，代码会跳过 enable_detection 服务；另设 enable_pile_control=false、use_battery_status=true。核对与目标桩硬件兼容；保留 opennav_docking、auto_docking 和电池反馈 |
| 标定与模型 | `src/robot_bringup/launch/robot_timer.launch.py:119–124` 启动两个标定节点；`src/rgbd_calibration/src/`；`robot_state_publisher.launch.py:241–267` 将外参应用到模型 | 深度标定服务可按模式停用，校准文件留存。模型上有相机、TF 中有安装位置，都不代表相机还在采集。不要停整个模型发布器 |

## 3. 哪些功能会受影响

| 功能 | 当前依赖及关键代码 | 停深度后的处理 |
|---|---|---|
| 导航绕障 | `src/aid_navigation2/param/nav2_params.yaml:313–495,533–674`。局部和全局代价地图（规划器眼里的障碍地图）有激光障碍层，也有消费两路点云的体素层；点云用于添加和清除障碍 | 新建不依赖深度的参数档；从启用的插件和观测源两处核对，保留激光、禁行区及适用的近距保护。同目录 single_goal_test、candidate 是变体，不代表生产实际加载 |
| 防撞停车 | `src/robot_bringup/launch/collision_monitor.launch.py`；`src/robot_bringup/param/collision_monitor_params.yaml:6–8,35–60`。遥控速度保护同时看 scan、两路点云、超声；导航配置 `nav2_params.yaml:959` 另有 scan + pointcloud | **两条速度通路分开查。不要关掉碰撞监视器来消除缺数据告警。** 保留有效源与失效停车策略，检查缺深度不会误锁车、缺必需雷达时不会放行 |
| 点云过滤及生命周期 | `src/aid_pointcloud_filter/cfg/pointcloud_filter.yaml:8–10,48–50`、同包 `src/pointcloud_filter_node.cpp`；`collision_monitor.launch.py:58` 启动上点云过滤；导航 YAML 也配置过滤器 | 原始点云没了，过滤后的话题也没数据。不启动专用过滤器时还要同步其 lifecycle manager 管理清单，否则可能等待不存在的节点 |
| 建图、定位 | `src/aid_cartographer/launch/{cartographer,localization_2d,continue_mapping}.launch.py` 有 points2 重映射；`config/aid_mapping.lua:19` 和 `aid_localization.lua:19` 均为 num_point_clouds=0 | 有话题名字不等于正在使用。若实际运行的正是这两份 Lua，不能据重映射认定停相机会破坏 SLAM；保留激光、里程计及 TF，仍需测定位 |
| 人体跟踪、人体跟随 | `robot_timer.launch.py:272–295` 引入外部 aid_person_follow，默认 enable=false，但启动空闲跟随器。下节给出安装包证据 | 头摄看人和底盘跟人是两件事。停深度后不承诺距离估计、避障或跟随仍正常；第一版建议不放开跟随运动 |
| 自检、诊断、APP 状态 | `src/aid_sensor_monitor/config/config.yaml:6,57–68` 登记后摄、双点云、标签节点；`src/sensor_diagnostics/src/sensor_diagnostics_node.cpp:42–54,249–263` 实际订阅双点云并评估频率，后摄图像订阅在此文件中已注释 | 将“配置为不装/停用”与“应在线却失联”分开。不要用假数据、常量健康值或全局关闭告警。同步查 APP 对这些状态和后视预览的展示 |
| RViz、仿真和工具 | `src/s01_sim` 是独立仿真路径；`src/aid_robot_py/aid_robot_py/pointcloud_latency_test.py` 专测深度链路 | 测试工具无数据是预期，不等于主系统故障。RViz 隐藏点云只改显示；仿真和真机是否启用传感器要分开配置 |

### 人体跟随：容易漏掉的外部包

主仓通过 ROS 安装索引找 `aid_person_follow`，不是按名字去启动 `aid_waypoint_follower`（后者是航点跟随）。本次另查到本机 **11 月 16 日发布包副本** 的 [person_tracker.launch.py](</Users/wk/Sflare/导航相关/打包文件/update_package_2026.11.16.104345/app/install/share/aid_person_follow/launch/person_tracker.launch.py>)：

- 头部图像默认来自 `/header_camera/image_raw/compressed`，不是后置回充相机。
- 第 168、254、307、478 行：默认启动点云融合，目标点云为 `/merged_points`，另有腿部扫描输入 `/scan`；直接深度图开关 `depth_enable` 默认 false。**关了直接深度图，不代表跟随不依赖 Aurora**：融合链仍配置为使用上下点云和激光。
- 是否能在两路深度都缺失时持续输出可信的人体距离，还须核对目标安装版本的融合节点、超时与失目标停车行为。不能因为能显示人框、有 /scan，就宣布可继续自主跟随。也不要靠删除外部包禁用：主启动先查包再判断 launch 文件存在，缺包可能影响整套启动。

## 4. 推荐改造顺序与验收

1. **留旧档、建新档。** 记录目标机器实际启动入口、参数文件、包版本、设备身份和原始话题；旧的视觉回充配置不覆盖。把“双深度是否启动”“找桩用激光还是标签”“后摄是否供预览”做成三个独立选择。
2. **离线验证配置。** 在独立环境展开新启动配置：两个深度驱动、相应标定和专用过滤器不再被启动；只有激光找桩器，无 AprilTag 检测器；定位、防撞、电池与急停仍保留。跟随第一版维持禁用运动。核对每个生命周期组不等待已停用节点。
3. **先静止验证。** 在授权维护窗口核实实际发布者与订阅者，不只看节点名称。确认雷达扫描和强度、超声、TF、电池均有新数据；桩位姿只由预期检测器产出；遮挡或移开反光目标时不能把旧桩位姿当新目标。核对无反复拉起摄像头和无虚假健康状态。
4. **再分别验收三个功能。** 绕障/停车、自动回充、人体跟随分别签收。二维雷达只看一个扫描平面，低于或高于平面的障碍及落差不能默认可见；在受控场地按实物覆盖验证，不以人充当测试障碍。回充从发现桩、丢桩停止，到对接、真实充电反馈逐项确认。若保留跟随，须单独验证距离估计、丢人停车和避障。未通过前不放开相应运动功能。
5. **回退标准。** 出现定位/防撞异常、桩识别不可靠、充电未确认或跟随失目标不停，终止对应测试，恢复经验证的原配置；不以放宽安全阈值代替修复。

**尚未核实**：146 实际使用哪份 install、外部跟随包是否与本机副本一致、APP 是否另行拉起后摄、目标桩反光柱条件，以及停深度后的实际盲区。静态盘点不能替代这些检查。


---

## 2026-11-27 落地记录：纯开关方式停用双深度相机（保留源码与随时切回能力）

> 原则：**零 C++ 源码修改**，仅修改 YAML 布尔开关与 Launch 条件参数，146 上所有原文件均已保留 `.bak_20261127` 备份。后期插回深度相机时，将下表 4 处开关改回“有深度相机值”并同步到 `install/` 即可恢复。

| 文件路径（`src/` 与 `install/share/` 需同步） | 参数 / 开关 | 纯激光停用值 | 恢复双深度相机值 | 生效方式 |
| :--- | :--- | :---: | :---: | :--- |
| `src/aid_navigation2/param/nav2_params.yaml` | `local_costmap.stvl_voxel_layer.enabled` & `global_costmap.stvl_voxel_layer.enabled` | `false` | `true` | 热重载 `navigation2.launch.py` 立即生效 |
| `src/robot_bringup/param/collision_monitor_params.yaml` | `pointcloud1.enabled` (`/aurora_1/points2`) & `pointcloud2.enabled` (`/aurora_2/points2_filted`) | `False` | `True` | 重启 `ros_launch.service` 或 `collision_monitor` 生效 |
| `src/aid_sensor_monitor/config/config.yaml` | `pointcloud2."0".switch`（下方深度相机）& `pointcloud2."1".switch`（上方深度相机） | `false` | `true` | 重启 `ros_launch.service` 或 `aid_sensor_monitor` 生效 |
| `src/robot_bringup/launch/sensor_driver.launch.py` | Launch 参数 `enable_depth_cameras`（`IfCondition` 控制 `aurora930_multi_launch.py`） | `'false'` | `'true'` | 重启 `ros_launch.service` 生效，或启动时传 `enable_depth_cameras:=true` |

### 146 快速切回双深度相机命令（已验证）
```bash
# 恢复 4 份配置（或手动把上述开关改回 true）后，同步到 install 并重启 ros_launch.service：
cp /home/aidlux/Haier_robot_ws/src/aid_navigation2/param/nav2_params.yaml \
   /home/aidlux/Haier_robot_ws/install/share/aid_navigation2/param/nav2_params.yaml
cp /home/aidlux/Haier_robot_ws/src/robot_bringup/param/collision_monitor_params.yaml \
   /home/aidlux/Haier_robot_ws/install/share/robot_bringup/param/collision_monitor_params.yaml
cp /home/aidlux/Haier_robot_ws/src/aid_sensor_monitor/config/config.yaml \
   /home/aidlux/Haier_robot_ws/install/share/aid_sensor_monitor/config/config.yaml
cp /home/aidlux/Haier_robot_ws/src/robot_bringup/launch/sensor_driver.launch.py \
   /home/aidlux/Haier_robot_ws/install/share/robot_bringup/launch/sensor_driver.launch.py
```
