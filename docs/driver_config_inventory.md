# 现场驱动差异与配置归档（rework_v6 item5）

状态：**离线归档完成；与现机的逐项差异比对 UNTESTED**（机器人本轮不可达，172.168.100.172
认证未放行、192.168.144.240 用户指示本轮不连）。本文件**只归档，不覆盖任何标定**。

## 1. 归档口径

候选里的驱动/标定配置有两个来源，必须分开看：

| 来源提交 | 时间 | 内容 |
|---|---|---|
| `0d06e57` `sync(robot)` | 2026-10-09 16:46 | 从**实机**同步的标定与驱动配置（odom/laser 标定、RGBD 外参、URDF、servo 控制、fish_driver、release_info） |
| `c923c7c` `fix(calib)` | 2026-10-27 15:29 | 采用机上 917 样本标定（优先于本地 534 样本）替换 `config/odom_laser_calibration.yaml`，并同步 URDF 传感器安装位 |

因此候选值**不是凭空写的**，但"自 10-09 同步以来现场是否又改过"本轮无法证明——这正是下述
现场只读 diff 要回答的问题。

### 1.1 受保护的标定值（禁止被候选覆盖）

`config/odom_laser_calibration.yaml` 当前值（c923c7c，metadata.sample_count=917）：

| 项 | 值 |
|---|---|
| wheel_radius_left | 0.06439805022953608 m |
| wheel_radius_right | 0.0641006128119264 m |
| wheel_separation | 0.3663207346059021 m |
| laser_to_odom x / y / yaw | 0.1352827599048825 / 0.004719065086308962 / 0.002163652732955676 |
| stamp_sec | 1791784034.330944 |

用户裁决（D-P3）：接受当前现场标定值进入私有候选，**后续重新标定**。任何部署脚本、
`colcon` 覆盖、OTA 包**不得**用仓库值反向覆盖机上文件——机上为准。

### 1.2 清单（sha256 前 16 位，机器可读版 `docs/driver_config_manifest.tsv`）

| 文件 | 类别 | sha256(16) | 说明 |
|---|---|---|---|
| `config/down_rgbd2_extrinsic.yaml` | calibration | `c6a7f948f7512e86` | 下 RGBD 外参 |
| `config/odom_laser_calibration.yaml` | calibration | `9f67d7a6f69544fd` | 轮径/轮距/激光外参；917 样本，c923c7c 采用实机值 |
| `config/robot.yaml` | calibration | `08243a5ff7745952` | 机器人总体参数 |
| `config/up_rgbd2_extrinsic.yaml` | calibration | `27cb0c65d4433175` | 上 RGBD 外参 |
| `src/aid-ros-driver/src/dm_imu_can/config/params.yaml` | driver | `6774870fdc3f1494` | 驱动参数（现场有效值需与机器人逐项比对） |
| `src/aid-ros-driver/src/dm_motor/config/params.yaml` | driver | `4bc345957302fa84` | 驱动参数（现场有效值需与机器人逐项比对） |
| `src/aid-ros-driver/src/gy95t_driver/config/params.yaml` | driver | `550672b9dc6a0888` | 驱动参数（现场有效值需与机器人逐项比对） |
| `src/aid-ros-driver/src/uart_ultrasonics/config/standard.yaml` | driver | `8ede6a79366159d7` | 驱动参数（现场有效值需与机器人逐项比对） |
| `src/aid-ros-driver/src/ultrasonics/config/ultrasonics.yaml` | driver | `7435dc9714ba9864` | 驱动参数（现场有效值需与机器人逐项比对） |
| `src/aid-ros-driver/src/usb_cam/config/camera_info.yaml` | driver | `c142cd2f6305b369` | 驱动参数（现场有效值需与机器人逐项比对） |
| `src/aid-ros-driver/src/usb_cam/config/params_1.yaml` | driver | `afc1eab3b42d7401` | 驱动参数（现场有效值需与机器人逐项比对） |
| `src/aid-ros-driver/src/usb_cam/config/params_2.yaml` | driver | `9401c29132e72af5` | 驱动参数（现场有效值需与机器人逐项比对） |
| `src/aid_navigation2/param/aid_robot.yaml` | nav2/arm | `e16414fbc5f4a22b` | 运行参数；e_stop 与保压相关项见 docs/estop_chain.md |
| `src/aid_navigation2/param/nav2_params.yaml` | nav2/arm | `b30403175a7e2794` | 运行参数；e_stop 与保压相关项见 docs/estop_chain.md |
| `src/haier_opt_driver/config/fish_driver_node.yaml` | nav2/arm | `33bcbfa5c95d9aef` | 运行参数；e_stop 与保压相关项见 docs/estop_chain.md |
| `src/hair_arm_control/config/servo_control.yaml` | nav2/arm | `c5a70febff1c9aae` | 运行参数；e_stop 与保压相关项见 docs/estop_chain.md |
| `src/rgbd_calibration/config/dual_depth_calibrator.yaml` | nav2/arm | `80d32f8ba0c19855` | 运行参数；e_stop 与保压相关项见 docs/estop_chain.md |
| `src/teb_local_planner/teb_local_planner/params/teb_params.yaml` | nav2/arm | `d55c352797e1aaf8` | 运行参数；e_stop 与保压相关项见 docs/estop_chain.md |
| `config/site_paths.yaml` | site | `bd2217d9bf166448` | 现场路径配置 |
| `src/aid-ros-driver/src/zlac_diff_drive_controller/config/chassis_driver_config.yaml` | driver | `fe734ca70b48dca4` | zlac 底盘分支配置（chassis_motor_type=zlac 时生效） |
| `src/aid-ros-driver/src/hipnuc_imu/hipnuc_imu/config/hipnuc_config.yaml` | driver | `7943b4d702cbebd3` | IMU 驱动参数 |
| `src/aid-ros-driver/src/hipnuc_imu/hipnuc_gnss/config/hipnuc_config.yaml` | driver | `e20ece1bd2105382` | GNSS 驱动参数 |
| `src/aid-ros-driver/src/uart_bms/config/uart_bms.yaml` | driver | `548a91a583e97eae` | BMS 串口参数（充电状态判定链） |

> 说明：`src/**/*.yaml` 中另有 43 个导航/仿真/工具类 YAML（`s01_sim`、`teb` 测试参数等）不在本清单，
> 它们不参与底盘/传感器标定；`syntorn_motor/config/chassis_driver_config.yaml` 属缺失实现的一部分，
> 见 `docs/syntorn_motor_analysis.md`。

## 2. 现场只读 diff 程序（G6 前执行，需用户协助）

不写、不覆盖、不重启：

```bash
# 1) 机上清单（只读）
ssh aidlux@<robot> "cd ~/Haier_robot_ws && find config src -name '*.yaml' | sort | xargs sha256sum" > /tmp/robot_cfg.sha
# 2) 候选清单（本机）
cd candidate/main && shasum -a 256 $(awk -F'\t' 'NR>1{print $1}' docs/driver_config_manifest.tsv) > /tmp/cand_cfg.sha
# 3) 逐项差异（只比较同名文件；机上多出的单独列出）
diff <(awk '{print $2, $1}' /tmp/robot_cfg.sha | sort) <(awk '{print $2, $1}' /tmp/cand_cfg.sha | sort)
```

判读规则：

- **机上与候选哈希不同** → 机上为正在运行的现场值，登记差异，**不覆盖**；由用户决定是否回灌候选。
- **候选有、机上无** → 候选新增文件，部署时才落地。
- **机上有、候选无** → 现场本地改动或未归档文件，登记（可能含现场调参）。

## 3. 未验证项（诚实边界）

| 项 | 状态 |
|---|---|
| 与现机的逐文件差异 | **UNTESTED**：需 §2 的只读采集 |
| `release_info.yaml` 版本字段与现机 v1.0.46 是否一致 | **UNTESTED**（离线只看到仓库值） |
| 机上 `/etc/systemd/system` drop-in 与候选 unit 的差异 | 见 `docs/cold_boot_service_audit.md`（G-2/G-3 仍待现场取证） |
| 标定数值的物理正确性（轮径/轮距是否与实物一致） | 不在本轮范围；用户已裁决"接受现场值，后续重新标定" |

## 4. 纪律

- 本轮零写操作：没有执行 §2 的任何 ssh 命令（机器人不可达），没有改动任何 `config/` 文件。
- `tests/shell/test_config_manifest.py` 校验清单与文件哈希一致：任何标定/驱动配置被误改都会
  在这里失败，从而无法"顺手覆盖"。
