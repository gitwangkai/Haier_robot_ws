# URDF 前提说明

本仿真方案的 SR18 传感器（`sr18_lidar`）**不在 URDF 中静态声明**，而是由
`lio_sim.launch.py` 在运行时动态注入到生成的 SDF 里（见 launch 中
`# SR18 3D lidar` 段落）。因此部署时**不需要为 SR18 单独 patch URDF 传感器**。

## 必需的 URDF 前提

目标工作区的 `h01_description` 包 URDF（`urdf/h01.urdf`）必须满足：

1. **存在 `lidar_link`**，且通过一个 fixed joint（`lidar_joint`）连接到
   `base_link`，位姿为：
   ```
   origin xyz="0.142637576 0 0.16640501861572266" rpy="0 0 0"
   ```
   该位姿与 `params_sr18.yaml` 的 `extrinsicTrans` 一致，是 SR18 雷达在
   车体上的安装位置。LIO-SAM 的 `lidarFrame` 即指向此帧。

2. **存在 `base_link`**，作为整车基座，IMU、相机、2D 激光等传感器均挂载
   其上。

## 位姿一致性校验

三处位姿必须一致，否则会出现 TF 错位、点云飘移：

| 位置 | 位姿 (x, y, z) |
|---|---|
| URDF `lidar_joint` origin | `0.142637576, 0, 0.16640501861572266` |
| launch 中 SR18 `sr18_pose` | `0.142637576, 0.0, 0.16640501861572266` |
| `params_sr18.yaml` `extrinsicTrans` | `-0.142637576, 0.0, -0.03640501861572266`（= IMU 位 - 雷达位） |

## 说明

- SR18 的 `gpu_lidar` 传感器、`gz_frame_id=lidar_link`、18 环 × 600 线的
  扫描参数均由 launch 动态注入，无需改 URDF。
- `map -> odom` 的静态 TF 由 launch 中的 `static_transform_publisher` 提供，
  与 URDF 无关。
