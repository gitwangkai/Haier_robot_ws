# 2D 激光回充选型与 Haier 导航融合建议

日期：2026-10-20。状态：GitHub 一手资料检索及本地静态审计；未编译、未部署、未发运动指令。

## 结论

推荐保留已有 opennav_docking / Nav2 调度与控制框架，加入独立 2D 雷达几何桩检测器。首选评估 Fetch 衍生的梯形桩检测；若现有实体桩是 V 形，则先用真实 LaserScan 回放评估现有 V 形算法，再决定修复或移植。不要叠加第二套独立回充控制器。

“纯激光”指充电桩定位与精对接不用相机、AprilTag、红外或 UWB；仍使用底盘里程计、TF 和 BMS 进行控制与充电确认。若要求连里程计也禁用，这是另一项需要重新设计的约束。激光可测几何位置，不能证明电接触已充电。

## GitHub 选型

| 方案 | 证据与适用性 | 本项目建议 |
| --- | --- | --- |
| [Open Navigation docking](https://github.com/open-navigation/opennav_docking) | 通用回充框架；Humble 用 humble 分支；支持 Nav2 预停靠导航、插件、重试、退桩。不是现成的雷达检测算法 | 主框架，项目已内置；先对比本地定制与上游接口 |
| [Fetch open auto dock](https://github.com/fetchrobotics/fetch_open_auto_dock) | Fetch 实机产品路线的公开实现；公开仓库是 ROS1 melodic-devel，README 仍列控制与互斥待改进 | 作为激光轮廓识别算法参考，不整包搬入 Humble |
| [Synapse lidar_auto_docking](https://github.com/SynapseProgramming/lidar_auto_docking) | Fetch 衍生，声明有 Humble 分支；梯形前面 300mm、两侧各100mm且45度；需单独消息包，依赖 Nav2 | 最匹配的 ROS2 感知参考，但仓库可用不等于海尔实机成熟；避免其控制器与本地框架并行 |
| [v_dock](https://github.com/hazeezadebayo/v_dock) | V形检测，RANSAC+ICP；首页标题写ROS1/ROS2，但主要使用说明仍是ROS1/catkin/move_base | V形几何参考，不能按即插即用 Humble 包认定 |
| [docking-demo](https://github.com/chngyicheng/docking-demo) | TurtleBot3/Nav2、RANSAC墙面检测与近场相对控制的演示 | 演示与对照，不作为成熟回充主方案 |

[Fetch 官方使用说明](https://fetchrobotics.github.io/docs/docking.html)明确使用扫描雷达识别桩轮廓，且要求桩两侧在雷达高度有空间；其控制器没有避障。工程上应把“有实机来源”“ROS2可移植”“本机已验收”分开。

## 已核查本地接口与阻断点

源码根目录：`/Users/wk/Sflare/gemini/Haier_robot_ws`。

1. `src/opennav_docking/` 已存在，服务端提供 `dock_robot`、`undock_robot`，可复用预停靠导航和精对接阶段。
2. `src/robot_bringup/src/dock_pose_detector.cpp` 已订阅 `/scan`，以双直线 RANSAC 检测 V 形，发布 `geometry_msgs/PoseStamped` 到 `detected_dock_pose`，保持输入 scan 的时间与坐标系。ICP 主要逻辑被注释；循环会发布每个满足角度的候选，没有实际最佳候选选择。输入仅排除 inf，需补 NaN/有效量程校验、ROI、尺寸/拟合质量、多帧一致性与目标关联。
3. 检测器实际节点名为 `optimized_v_shape_detector`，YAML 参数节却是 `dock_pose_detector`；须通过显式节点重命名或匹配参数命名修正，不能假定 theta 已生效。
4. `src/robot_bringup/launch/robot.launch.py` 引入 `robot_docking_with_apriltag_real.launch.py`；后者实际启动 AprilTag 检测，不是雷达检测器。
5. 本地 `opennav_docking/src/docking_server.cpp` 在初始检测前强制调用 `SetApriltagDetector(true)`，内部依赖 `enable_detection` 服务。只换 launch 仍会失败；需改为通用检测生命周期接口或为雷达模式取消这项相机特定依赖，同时完善 action 失败结果返回。
6. `robot_docking.yaml` 当前 `dock_backwards: true`、`base_frame: base_link`、`fixed_frame: odom`；Nav2 多处使用 `base_footprint`。需核对静态TF和后向激光视场，明确桩法向与接触点偏移符号。home_dock 的 `[0,0,0]` 是待标定配置，不能当真实桩坐标。
7. 配置当前关闭 controller 碰撞检测、外部检测超时为20秒、最小线速度0.05m/s。都应重新评估；丢目标停速时间需按扫描周期和制动距离确定，不能把20秒旧位姿当实时闭环。
8. `SimpleChargingDock` 与 `auto_docking.cpp` 都以 `BatteryState.charge` 判充电。当前 `uart_bms_kvms_node.cpp` 将正电流复制到 charge，是项目的非标准约定；拟统一使用 current / power_supply_status，并核验实际符号、满电状态、连续确认和数据新鲜度，不可只改字段名。
9. Nav2 launch 中 controller/behavior 输出 `cmd_vel_nav`，平滑器输出 `cmd_vel`；docking_server 直接发布 `cmd_vel`。集成需建立互斥控制权和统一安全出口，防止导航、回充与遥控抢速度；取消/异常必须释放控制权并发停速。

## 推荐融合链路

Cartographer 定位与现有 Nav2 → 预停靠点 → 激光 ROI/聚类 → 梯形或V形拟合 → 候选质量与时序校验 → detected_dock_pose → 现有 docking 插件 → 回充速度仲裁与安全出口 → 底盘；BMS反馈作为成功与退桩判据。

全局地图用于找回充区域，最后阶段使用雷达相对桩位姿并在 odom 下控制，减少 map 定位跳变影响。可对比 `/scan` 与 `/scan_undistortion` 的时间、频率与几何质量后选择检测输入；不预设去畸变一定更优。

## 分阶段实施与验收

1. **硬件与输入核查**：确认雷达型号、角分辨率/盲区、安装高度、前后视场、实际桩形状/尺寸、触点位置与允许误差；录制有TF、odom、scan、BMS的只读数据。桩没有独特可见轮廓时，优先加装被动V形/梯形板。普通平墙只能约束距离和朝向，沿墙方向容易歧义。
2. **离线感知**：新建独立候选包（建议 `aid_lidar_docking`），先只发布姿态和诊断，不发速度。回放多个距离、偏角、遮挡、墙角、相似物体和多桩数据；测误检、漏检、位姿误差、延迟和失锁。以触点机械容差定义误差阈值，不预先承诺毫米精度。
3. **框架接入**：新增纯雷达 launch/YAML；抽离 AprilTag 强依赖；修正参数命名、姿态约定与 BMS 成功判据；接入速度互斥。保留旧入口用于回滚。无相机启动时检查 action、TF、检测超时、取消和失败返回。
4. **仿真与故障验证**：前进/后退对接、过期 scan/TF/BMS、目标丢失、假桩、障碍物、取消、充不上电、退出重试；确保每种失败都停速并返回原因。
5. **授权后实机受控验收**：先停在触点前验证误差，再低速真实接触及BMS确认、退桩；按距离/偏角/光滑地面等条件统计重复成功率、最大偏差、耗时和失败原因。一次成功或服务 active 不等于回充验收。

## 待确认事实

优先提供雷达型号及安装高度、桩在雷达扫描平面内的轮廓/尺寸、是否允许加被动几何板，以及后退接触时雷达能否一直看见目标。以上不阻塞当前选型，但决定采用梯形还是V形检测及最终接近策略。

## 上游源码补核

[独立补核笔记](lidar_docking_upstream_notes_20261020.md)：Synapse humble-main 的 perception.cpp 中 getPose 超时检查被注释；autodock.cpp 用距离阈值置 charging_=true，充电条件检查仍TODO；package.xml license 为TODO、version 0.0.0，该分支CI仍面向Foxy。因此只选取感知算法参考，不把该整包认定为成熟生产回充方案；商用复用前须明确代码许可证。
