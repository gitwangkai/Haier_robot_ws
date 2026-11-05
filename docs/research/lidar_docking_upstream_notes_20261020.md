# 2D 激光回充候选：上游核验补充

核验日期：2026-10-20。仅核验公开 README、源码与构建文件；未构建、未仿真、未实机验证。以下成熟度判断是静态研究结论。

| 候选 | 适用条件与可复用部分 | 限制与融合判断 |
|---|---|---|
| [SynapseProgramming/lidar_auto_docking humble-main](https://github.com/SynapseProgramming/lidar_auto_docking/tree/humble-main) | README 明确 Humble 分支、Nav2、LaserScan、map→odom→base_link，另需 lidar_auto_docking_messages。采用梯形地标：正面 300 mm、两侧各 100 mm、45°，须位于雷达扫描平面。perception/ICP/滤波可作为 ROS2 感知候选。 | 不宜整包直接接生产：到桩成功由距离阈值置 charging_，并非电气充电确认；感知超时检查被注释；匹配模型和多项阈值硬编码；package.xml license 仍是 TODO；本分支 CI 仍指定 Foxy，不能视为已证明 Humble CI 通过。 |
| [fetchrobotics/fetch_open_auto_dock melodic-devel](https://github.com/fetchrobotics/fetch_open_auto_dock/tree/melodic-devel) | Fetch 官方开放充电对接实现，LaserScan 聚类 + 梯形模型 ICP + 低通滤波。带 dock/undock action 和部分单元测试，可作为算法来源与错误处理参考。 | ROS1 catkin/actionlib/tf，并依赖 Fetch 专有消息。使用 charger.supply_voltage > 30 V 判断接触是 Fetch 专属条件，不能照搬。README 明列减少硬碰、dock/undock 互斥、move_base 前置点支持仍待完善。LGPLv3。不能直接作为 Humble 包接入。 |
| [hazeezadebayo/v_dock main](https://github.com/hazeezadebayo/v_dock) | RANSAC 初始位姿 + ICP 精配准；V 或 -v- 地标；有 save/dock/undock/status 服务。适合研究 V 形目标检测与录制扫描模板。 | About 虽写 ros1/ros2，main README 与 catkin 构建实际是 ROS1 Noetic、move_base；尚不能据此宣称 Humble 开箱即用。V 各边约 30–50 cm，角度及间隙有约束；到桩以距离判断，不等于充电。未见可依赖的生产质量声明或完整验收数据。 |

## 直接代码证据

- Synapse [README](https://github.com/SynapseProgramming/lidar_auto_docking/blob/humble-main/README.md)、[perception.cpp](https://github.com/SynapseProgramming/lidar_auto_docking/blob/humble-main/src/perception.cpp)：ideal_cloud_ 中构建固定梯形，getPose 的超时检查为注释；聚类间距固定为 0.04 m。
- Synapse [autodock.cpp](https://github.com/SynapseProgramming/lidar_auto_docking/blob/humble-main/src/autodock.cpp)：dock_x_distance 小于阈值时置 charging_=true；checkDockChargingConditions 留为 TODO。
- Synapse [package.xml](https://github.com/SynapseProgramming/lidar_auto_docking/blob/humble-main/package.xml)、[CI](https://github.com/SynapseProgramming/lidar_auto_docking/blob/humble-main/.github/workflows/workflow.yaml)：版本 0.0.0、license TODO；workflow 的 ROS 目标为 Foxy。
- Fetch [perception.cpp](https://github.com/fetchrobotics/fetch_open_auto_dock/blob/melodic-devel/src/perception.cpp)、[auto_dock.cpp](https://github.com/fetchrobotics/fetch_open_auto_dock/blob/melodic-devel/src/auto_dock.cpp)、[package.xml](https://github.com/fetchrobotics/fetch_open_auto_dock/blob/melodic-devel/package.xml)：有 0.35 s 感知过期检查、Fetch 电源状态订阅及不充电超时，但不能推导为其他底盘已验证。
- v_dock [README](https://github.com/hazeezadebayo/v_dock/blob/main/README)、[package.xml](https://github.com/hazeezadebayo/v_dock/blob/main/package.xml)：ROS1 使用与依赖证据；ROS2 必须单独核对具体分支和源码。

## 对当前导航融合的建议

以项目既有导航/回充状态机为主，独立输出带时间戳与质量指标的 dock_pose；优先验证 Synapse 梯形感知，保留 V 形方案作为地标几何备选。上线前补齐数据过期退出、目标歧义拒绝、速度仲裁、障碍停止、有限重试和真实 BMS/触点成功确认。所谓“纯雷达”可限定为对接定位只用雷达；是否已经充电仍需电气状态确认。是否兼容本地扫描质量、雷达安装高度与充电桩机械尺寸需项目审计和实测决定。
