# zlac8015d_ros2

基于 ROS 2 的 [ZLAC8015D](https://www.zlbrmotor.com/) 双轮差速驱动控制器(CANopen / CiA 301 协议)驱动包。

该包通过 SocketCAN 与 ZLAC8015D 驱动器通信,实现底盘的速度控制、里程计(Odometry)发布、IMU 航向融合、急停(E-Stop)以及遥控安全限速等功能。

## 目录结构

```
zlac_diff_drive_controller/
├── CMakeLists.txt
├── package.xml
├── README.md
├── config/
│   └── chassis_driver_config.yaml      # 底盘参数配置
├── include/
│   └── zlac8015d_sdk.hpp               # ZLAC8015D SDK 头文件
├── launch/
│   └── chassis_control.launch.py       # 启动 CAN 桥 + 差速控制节点
└── src/
    ├── zlac8015d_sdk.cpp               # ZLAC8015D CANopen 通信 SDK
    └── differential_drive_node.cpp     # 差速底盘控制节点
```

## 依赖

### ROS 2 包

- `rclcpp`
- `geometry_msgs`
- `nav_msgs`
- `sensor_msgs`
- `std_msgs`
- `tf2_ros`
- `can_msgs`
- `aid_robot_msgs`(自定义消息/服务包,提供 `SetString` 服务)
- `ros2socketcan_bridge`(CAN 桥接节点,需单独构建)

### 第三方库

- `yaml-cpp`(加载里程计标定文件)

### 系统依赖

- SocketCAN 内核支持
- 已配置好的 CAN 接口(如 `can3`),例如:
  ```bash
  sudo ip link set can3 type can bitrate 250000
  sudo ip link set can3 up
  ```

## 编译

在工作空间根目录执行:

```bash
colcon build --packages-select zlac8015d_ros2
source install/setup.bash
```

## 运行

### 一键启动(CAN 桥 + 控制节点)

```bash
ros2 launch zlac8015d_ros2 chassis_control.launch.py \
    can_socket_interface:=can3 can_bitrate:=250000
```

支持的 launch 参数:

| 参数                    | 默认值    | 说明                              |
| ----------------------- | --------- | --------------------------------- |
| `frame_id`              | `body`    | 里程计 / TF 的 frame_id           |
| `rate`                  | `200.0`   | 控制循环频率(Hz)                 |
| `enable_on_start`       | `true`    | 启动时是否自动使能电机            |
| `disable_on_end`        | `true`    | 退出时是否自动失能电机            |
| `can_socket_interface`  | `can3`    | SocketCAN 接口名                  |
| `can_bitrate`           | `250000`  | CAN 波特率                        |

### 仅启动控制节点

```bash
ros2 run zlac8015d_ros2 differential_drive_node \
    --ros-args -p can_interface:=can3 \
               -p node_id:=1
```

## 节点接口

### Subscriptions(订阅)

| 话题                          | 类型                          | 说明                                       |
| ----------------------------- | ----------------------------- | ------------------------------------------ |
| `cmd_vel`                     | `geometry_msgs/msg/Twist`     | 导航/规划下发的速度指令                    |
| `cmd_vel_remote_ctrl_safe`    | `geometry_msgs/msg/Twist`     | 遥控速度指令(带超时与限速保护)           |
| `/e_stop`                     | `std_msgs/msg/Int32`          | 急停信号(非 0 触发)                       |
| `<imu_topic>`(默认 `/imu/data`) | `sensor_msgs/msg/Imu`        | IMU 数据,用于航向角融合                   |

### Publications(发布)

| 话题                | 类型                            | 说明                          |
| ------------------- | ------------------------------- | ----------------------------- |
| `odom`              | `nav_msgs/msg/Odometry`         | 差速里程计                    |
| `joint_states`      | `sensor_msgs/msg/JointState`    | 左右轮关节状态                |
| `zlac8015d/status`  | `std_msgs/msg/String`           | 驱动器状态字解析结果          |
| `zlac8015d/error`   | `std_msgs/msg/String`           | 驱动器故障码解析结果          |
| `/CAN/<iface>/transmit` | `can_msgs/msg/Frame`        | 发往驱动器的 CAN 帧           |

### TF

- 广播 `odom` → `body`(或配置的 `frame_id`)的变换。

### Services(服务)

| 服务             | 类型                            | 说明                                            |
| ---------------- | ------------------------------- | ----------------------------------------------- |
| `set_motor_mode` | `aid_robot_msgs/srv/SetString`  | 切换电机模式,字符串取值:`velocity`/`position`/`torque` |

## 参数

节点参数定义见 [config/chassis_driver_config.yaml](config/chassis_driver_config.yaml),完整列表:

| 参数                              | 类型     | 默认值            | 说明                                                |
| --------------------------------- | -------- | ----------------- | --------------------------------------------------- |
| `can_interface`                   | string   | `can0`            | SocketCAN 接口名(launch 中默认 `can3`)             |
| `node_id`                         | int      | `1`               | 驱动器 CANopen 节点 ID(用于生成各 CAN COB-ID)     |
| `wheelbase`                       | double   | `0.36`            | 轮距(m)                                            |
| `wheel_radius`                    | double   | `0.065`           | 轮半径(m)                                          |
| `calibration_file`                | string   | `""`              | 里程计标定文件;为空时自动加载工作空间下 `config/odom_laser_calibration.yaml` |
| `max_rpm`                         | double   | `300.0`           | 电机最大转速(RPM)                                  |
| `max_acceleration_time`           | int      | `10`              | 最大加减速时间(ms)                                 |
| `driver_offline_protection_time`  | double   | `1.0`             | 通信离线保护时间(s);0 关闭                         |
| `use_imu_for_yaw`                 | bool     | `true`            | 是否使用 IMU 融合航向角                            |
| `imu_topic`                       | string   | `/imu/data`       | IMU 话题                                           |
| `max_accel_lin`                   | double   | `0.5`             | 最大线加速度(m/s²)                                |
| `max_accel_ang`                   | double   | `1.0`             | 最大角加速度(rad/s²)                               |
| `remote_cmd_timeout`              | double   | `2.0`             | 遥控指令超时时间(s)                                |
| `control_period`                  | double   | `0.05`            | 控制循环周期(s)                                    |
| `remote_linear_x_limit`           | double   | `0.3`             | 遥控线速度上限(m/s)                                |
| `remote_angular_z_limit`          | double   | `0.5`             | 遥控角速度上限(rad/s)                              |
| `min_executable_linear_x`         | double   | `0.01`            | 最小可执行线速度(m/s),低于则视为停止              |
| `min_executable_angular_z`        | double   | `0.05`            | 最小可执行角速度(rad/s)                            |
| `estop_brake_duration`            | double   | `1.0`             | 急停制动持续时间(s)                                |

## CAN 通信

驱动通过 `ros2socketcan_bridge` 节点与硬件交互,ROS 话题:

- 发送:`/CAN/<can_interface>/transmit`
- 接收:`/CAN/<can_interface>/receive`

所有 CAN ID 均基于 `node_id`(设为 $n$)按 CANopen 约定生成:

| CAN ID           | 方向        | 类型 | 用途                                                  |
| ---------------- | ----------- | ---- | ----------------------------------------------------- |
| `0x000`          | 主机→电机   | NMT  | 网络管理:启动(`0x01`)/停止(`0x80`)                  |
| `0x180 + n`      | 电机→主机   | TPDO1| 速度反馈(左/右轮 RPM × 0.1)                          |
| `0x280 + n`      | 电机→主机   | TPDO2| 转矩反馈(左/右轮 × 0.1)                             |
| `0x300 + n`      | 主机→电机   | PDO  | 位置/转矩控制指令下发                                |
| `0x580 + n`      | 电机→主机   | SDO  | 状态字 / 故障码 / SDO 读回复                          |
| `0x600 + n`      | 主机→电机   | SDO  | 配置与控制(模式、控制字、加减速、PDO 映射等)         |

> 例:`node_id = 1` 时,SDO 请求 ID 为 `0x601`,速度反馈 ID 为 `0x181`。

TPDO1(速度)/TPDO2(转矩)的自动反馈周期在节点启动时通过 `set_velocity_auto_feedback(50)` / `set_torque_auto_feedback(50)` 配置为 50ms。

## 主要对象字典(OD)索引

| 索引     | 名称                              |
| -------- | --------------------------------- |
| `0x2000` | 通信离线保护时间                  |
| `0x1A00` | TPDO1 映射(速度反馈)            |
| `0x1A01` | TPDO2 映射(转矩反馈)            |
| `0x6040` | 控制字(Control Word)            |
| `0x6041` | 状态字(Status Word)             |
| `0x6060` | 工作模式(Operation Mode)        |
| `0x6061` | 工作模式反馈                     |
| `0x606C` | 实际速度(Actual Velocity)      |
| `0x6077` | 实际转矩(Actual Torque)        |
| `0x6083` | 加速度(Profile Acceleration)    |
| `0x6084` | 减速度(Profile Deceleration)    |
| `0x60FF` | 目标速度(Target Velocity)       |
| `0x603F` | 故障码(Error Code)              |

支持的工作模式:

| 模式     | 值     | 说明       |
| -------- | ------ | ---------- |
| 位置模式 | `0x01` | `ZLAC_MODE_POSITION` |
| 速度模式 | `0x03` | `ZLAC_MODE_VELOCITY` |
| 转矩模式 | `0x04` | `ZLAC_MODE_TORQUE`   |

## 故障排查

- **无法连接 / SDO 超时**:检查 CAN 接口是否 up、波特率是否一致(默认 250000)、`node_id` 是否与驱动器实际配置相符。
- **电机不转**:确认驱动器已使能(看 `zlac8015d/status` 话题);检查 `/e_stop` 是否处于急停状态。
- **里程计漂移**:标定 `wheelbase` / `wheel_radius`,或加载激光-里程计标定文件 `odom_laser_calibration.yaml`;可关闭 `use_imu_for_yaw` 对比排查。
- **遥控无响应**:确认 `cmd_vel_remote_ctrl_safe` 持续发布且间隔小于 `remote_cmd_timeout`。

## License

Apache-2.0
