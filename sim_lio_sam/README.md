# sim_lio_sam —— H01 仿真 SR18 LIO-SAM 建图方案

本目录是一套**独立、仅用于仿真运行**的 LIO-SAM 建图方案：在 H01 机器人
Gazebo 仿真（gz-sim8）中，将 SR18（Benewake 18 环 3D 激光雷达）的点云接入
LIO-SAM（Ouster 模式），实现实时三维建图。

> **定位**：仅仿真运行，不集成进 Haier_robot_ws 的 `src/`，不面向真实机器人。
> 真实机器人（Humble）的 SR18 点云由雷达驱动直接发布，无需本方案中的
> gz 订阅适配节点。

## 目录结构

```
sim_lio_sam/
├── README.md                          # 本文件，入口与目录说明
├── launch/
│   └── lio_sim.launch.py              # 自包含仿真 launch（gz sim + SR18 + LIO-SAM）
├── nodes/
│   ├── sr18_gz_direct.cpp             # C++ 节点：直订阅 gz transport，重建 Ouster 点云（主力，已验证）
│   └── sr18_field_adapt.py            # Python 备选节点：订阅 bridge 后的 LaserScan 做字段适配
├── config/
│   └── params_sr18.yaml               # LIO-SAM SR18 定标参数（18 环/600 线/外参）
├── cmake/
│   └── sr18_node_cmake_snippet.cmake  # SR18 节点构建片段（并入 h01_description 的 CMakeLists）
├── urdf/
│   └── urdf_prerequisites.md          # URDF 前提（lidar_link 位姿一致性校验）
└── docs/
    └── SIM_LIO_SAM_RUN.md             # 运行与验收文档（部署步骤、验收标准、排障）
```

## 核心链路

```
gz-sim8 gpu_lidar (SR18, 18x600)
        │  gz transport /sr18/points (gz.msgs.LaserScan, 10800 ranges)
        ▼
sr18_gz_direct  ──重建 Ouster PointCloud2──▶ /sr18/points_adapted
        │
        ▼
LIO-SAM (imuPreintegration / imageProjection / featureExtraction / mapOptimization)
        │
        ▼
/lio_sam/mapping/odometry  ·  /lio_sam/mapping/map_global（累积点云地图）
```

## 快速入口

部署与验收的完整步骤见 **[docs/SIM_LIO_SAM_RUN.md](docs/SIM_LIO_SAM_RUN.md)。

## 验证状态

本方案已在 **ROS 2 Jazzy + gz-sim8 + DART** 仿真环境（172.168.101.64）
端到端验证通过：

- 三类历史错误（`laser_data_frame` 缺失 / `No data to copy` / `Not enough features`）计数为 0
- `/lio_sam/mapping/odometry` 以 ~5 Hz 持续发布，位姿随机器人运动增长
- 全局地图 `/lio_sam/mapping/map_global` 累积 188,224 点
