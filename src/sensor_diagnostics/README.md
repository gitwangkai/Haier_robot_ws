# sensor_diagnostics 接口文档

节点名：`sensor_diagnostics_node`

---

## 一、服务接口（WebSocket 调用格式）

所有服务均通过 `rosbridge_server` 以 WebSocket 形式调用，基础格式如下：

```json
{
  "op": "call_service",
  "service": "<service_name>",
  "args": {}
}
```

---

### 1. 传感器自检 `sensor_diagnostics`

| 项目 | 内容 |
|------|------|
| 服务名 | `/sensor_diagnostics` |
| 类型 | `aid_robot_msgs/srv/SensorDiagnostics` |
| 请求 | 空 |

**请求：**
```json
{
  "op": "call_service",
  "service": "/sensor_diagnostics",
  "args": {}
}
```

**响应：**
```json
{
  "op": "service_response",
  "service": "/sensor_diagnostics",
  "values": {
    "ultrasonic": true,
    "lidar": true,
    "gyroscope": true,
    "rear_camera": true,
    "rgbd_aurora1_pointcloud": true,
    "rgbd_aurora2_pointcloud": true,
    "cliff_front_left": true,
    "cliff_front_right": true,
    "cliff_rear_left": true,
    "cliff_rear_right": true
  },
  "result": true
}
```

| 字段 | 类型 | 说明 |
|------|------|------|
| `ultrasonic` | bool | 超声波传感器是否正常（频率 ≥ 阈值） |
| `lidar` | bool | 激光雷达是否正常 |
| `gyroscope` | bool | IMU 陀螺仪是否正常 |
| `rear_camera` | bool | 后置摄像头是否正常 |
| `rgbd_aurora1_pointcloud` | bool | 上方 RGBD 点云是否正常 |
| `rgbd_aurora2_pointcloud` | bool | 下方 RGBD 点云是否正常 |
| `cliff_front_left` | bool | 左前悬崖检测是否正常 |
| `cliff_front_right` | bool | 右前悬崖检测是否正常 |
| `cliff_rear_left` | bool | 左后悬崖检测是否正常 |
| `cliff_rear_right` | bool | 右后悬崖检测是否正常 |

---

### 2. 升头 `header_up`

| 项目 | 内容 |
|------|------|
| 服务名 | `/header_up` |
| 类型 | `std_srvs/srv/Trigger` |

**请求：**
```json
{
  "op": "call_service",
  "service": "/header_up",
  "args": {}
}
```

**响应：**
```json
{
  "op": "service_response",
  "service": "/header_up",
  "values": {
    "success": true,
    "message": "set success"
  },
  "result": true
}
```

---

### 3. 降头 `header_down`

| 项目 | 内容 |
|------|------|
| 服务名 | `/header_down` |
| 类型 | `std_srvs/srv/Trigger` |

**请求：**
```json
{
  "op": "call_service",
  "service": "/header_down",
  "args": {}
}
```

**响应：**
```json
{
  "op": "service_response",
  "service": "/header_down",
  "values": {
    "success": true,
    "message": "set success"
  },
  "result": true
}
```

---

### 4. 电机运动检测 `motor_detect_control`

| 项目 | 内容 |
|------|------|
| 服务名 | `/motor_detect_control` |
| 类型 | `aid_robot_msgs/srv/SetString` |
| 持续时间 | 触发后持续运动 **5 秒**，50Hz 发布速度指令 |

**请求：**
```json
{
  "op": "call_service",
  "service": "/motor_detect_control",
  "args": {
    "data": "turn_left"
  }
}
```

| `data` 取值 | 说明 |
|-------------|------|
| `"turn_left"` | 原地左转（angular.z = +0.2 rad/s） |
| `"turn_right"` | 原地右转（angular.z = -0.2 rad/s） |
| `"go_ahead"` | 前进（linear.x = +0.15 m/s） |
| `"go_back"` | 后退（linear.x = -0.15 m/s） |

**响应（成功）：**
```json
{
  "op": "service_response",
  "service": "/motor_detect_control",
  "values": {
    "success": true,
    "message": "set success"
  },
  "result": true
}
```

**响应（未知指令）：**
```json
{
  "op": "service_response",
  "service": "/motor_detect_control",
  "values": {
    "success": false,
    "message": "unknown command: xxx"
  },
  "result": true
}
```

---

### 5. 查询 ROM 版本 `get_rom_version`

| 项目 | 内容 |
|------|------|
| 服务名 | `/get_rom_version` |
| 类型 | `std_srvs/srv/Trigger` |
| 执行指令 | `and -s "getprop ro.build.version.incremental"` |

**请求：**
```json
{
  "op": "call_service",
  "service": "/get_rom_version",
  "args": {}
}
```

**响应：**
```json
{
  "op": "service_response",
  "service": "/get_rom_version",
  "values": {
    "success": true,
    "message": "A8550BM1-HE_EQ000_2774.E88618D9F.4EE7F0B8B.95C9A9E8D_260402_100_V01_U50"
  },
  "result": true
}
```

### 6. 查询自检 APK 版本 `get_selfcheck_apk_version`

| 项目 | 内容 |
|------|------|
| 服务名 | `/get_selfcheck_apk_version` |
| 类型 | `std_srvs/srv/Trigger` |
| 包名 | `com.aplux.hardwarediagnostic` |
| 执行指令 | `adb shell dumpsys package com.aplux.hardwarediagnostic \| grep versionName` |

**请求：**
```json
{
  "op": "call_service",
  "service": "/get_selfcheck_apk_version",
  "args": {}
}
```

**响应：**
```json
{
  "op": "service_response",
  "service": "/get_selfcheck_apk_version",
  "values": {
    "success": true,
    "message": "    versionName=1.0"
  },
  "result": true
}
```
### 7. 查询 MCU 版本 `get_mcu_version`

| 项目 | 内容 |
|------|------|
| 服务名 | `/get_mcu_version` |
| 类型 | `std_srvs/srv/Trigger` |
| 通信方式 | SocketCAN（can3），扩展帧，250kbps |
| 发送帧 | exid=`0x0013FFF0`，RTR 帧 |
| 响应帧 | exid=`0x0013F001`，8 字节数据 |

**数据帧格式：**

| 字节 | 含义 |
|------|------|
| data[0..2] | 硬件版本（大端，v[0].[1].[2]） |
| data[3..5] | 软件版本（大端，v[3].[4].[5]） |
| data[6..7] | 固件类型（小端，`0xAAAA`=APP，`0x5555`=BOOT） |

**请求：**
```json
{
  "op": "call_service",
  "service": "/get_mcu_version",
  "args": {}
}
```

**响应（成功）：**
```json
{
  "op": "service_response",
  "service": "/get_mcu_version",
  "values": {
    "success": true,
    "message": "hw_ver: v0.1.1, sw_ver: v1.0.2, type: APP"
  },
  "result": true
}
```

**响应（失败/超时）：**
```json
{
  "op": "service_response",
  "service": "/get_mcu_version",
  "values": {
    "success": false,
    "message": "Timeout: no response from MCU (node 0x13)"
  },
  "result": true
}
```

---

### 8.急停

**Topic**: `/e_stop` 
**Message Type**: `std_msgs::msg::Int32`

`````
{
  "op": "subscribe",
  "topic": "/e_stop",
  "type": "std_msgs/msg/Int32",
  "id": "<optional_string>"
}
`````
### 9.ROS OTA 版本查询 `get_ros_ota_version`

| 项目 | 内容 |
|------|------|
| 服务名 | `/get_ros_ota_version` |
| 类型 | `std_srvs/srv/Trigger` |

**请求：**
```json
{
  "op": "call_service",
  "service": "/get_ros_ota_version",
  "args": {}
}
```

**响应：**
```json
{
  "op": "service_response",
  "service": "/get_ros_ota_version",
  "values": {
    "success": true,
    "message": "v1.2.3"
  },
  "result": true
}
```

---

### 10.HUB 硬件版本查询 `get_hub_version`

| 项目 | 内容 |
|------|------|
| 服务名 | `/get_hub_version` |
| 类型 | `std_srvs/srv/Trigger` |

**请求：**
```json
{
  "op": "call_service",
  "service": "/get_hub_version",
  "args": {}
}
```

**响应：**
```json
{
  "op": "service_response",
  "service": "/get_hub_version",
  "values": {
    "success": true,
    "message": "hw_ver: v1.0.0, sw_ver: v1.0.1"
  },
  "result": true
}
```

---

## 二、悬崖传感器话题



### triggered 枚举

| 值 | 常量 | 含义 |
|----|------|------|
| `-1` | `UNKNOWN` | 未知（传感器数据无效） |
| `0` | `NOT_TRIGGERED` | 未触发（正常，无悬崖） |
| `1` | `TRIGGERED` | 触发（检测到悬崖） |

### 订阅请求

```json
{
  "op": "subscribe",
  "topic": "/cliff_front_left",
  "type": "aid_robot_msgs/msg/BoolSensor",
  "id": "cliff_fl"
}
```


---

## 三、查询嵌入式版本 `get_embedded_version`

| 项目 | 内容 |
|------|------|
| 服务名 | `/get_embedded_version` |
| 类型 | `aid_robot_msgs/srv/SetString` |

### 请求参数

| `data` 取值 | 说明 |
|-------------|------|
| `"mcu_board"` | 查询 MCU 主板版本 |
| `"electrical_board"` | 查询电控板版本 |

### 请求

```json
{
  "op": "call_service",
  "service": "/get_embedded_version",
  "args": {
    "data": "mcu_board"
  }
}
```


---

## 四、老化功能

老化功能用于对机器人进行长时间运行测试，需要同时开启机械臂系统和导航。

> **失败判定规则：**
> - 所有接口自身调用失败（网络/ROS 层错误）视为失败
> - 前置接口调用五次失败不用继续调用
> - `/arm_test` 的两个接口返回 `success: false` 也视为失败
> - `/resume_aging` 和 `/stop_aging` 的 `success` 字段始终返回 `true`
> - 调用失败重复五次

### 开启老化

#### 1. 开启机械臂系统

| 项目 | 内容 |
|------|------|
| 服务名 | `/arm_test/start_system` |
| 类型 | `aid_robot_msgs/srv/AICmd` |

**请求：**
```json
{
  "op": "call_service",
  "service": "/arm_test/start_system",
  "args": {
    "cmd": ""
  }
}
```

**响应（成功）：**
```json
{
  "op": "service_response",
  "service": "/arm_test/start_system",
  "values": {
    "success": true,
    "message": ""
  },
  "result": true
}
```

**响应（失败）：**
```json
{
  "op": "service_response",
  "service": "/arm_test/start_system",
  "values": {
    "success": false,
    "message": "<error description>"
  },
  "result": true
}
```

#### 2. 开启导航（老化）

| 项目 | 内容 |
|------|------|
| 服务名 | `/resume_aging` |
| 类型 | `std_srvs/srv/Trigger` |

**请求：**
```json
{
  "op": "call_service",
  "service": "/resume_aging",
  "args": {}
}
```

**响应：**
```json
{
  "op": "service_response",
  "service": "/resume_aging",
  "values": {
    "success": true,
    "message": ""
  },
  "result": true
}
```

---

### 关闭老化

#### 1. 关闭导航（老化）

| 项目 | 内容 |
|------|------|
| 服务名 | `/stop_aging` |
| 类型 | `std_srvs/srv/Trigger` |

**请求：**
```json
{
  "op": "call_service",
  "service": "/stop_aging",
  "args": {}
}
```

**响应：**
```json
{
  "op": "service_response",
  "service": "/stop_aging",
  "values": {
    "success": true,
    "message": ""
  },
  "result": true
}
```

#### 2. 关闭机械臂系统

| 项目 | 内容 |
|------|------|
| 服务名 | `/arm_test/stop_system` |
| 类型 | `aid_robot_msgs/srv/AICmd` |

**请求：**
```json
{
  "op": "call_service",
  "service": "/arm_test/stop_system",
  "args": {
    "cmd": ""
  }
}
```

**响应（成功）：**
```json
{
  "op": "service_response",
  "service": "/arm_test/stop_system",
  "values": {
    "success": true,
    "message": ""
  },
  "result": true
}
```

**响应（失败）：**
```json
{
  "op": "service_response",
  "service": "/arm_test/stop_system",
  "values": {
    "success": false,
    "message": "<error description>"
  },
  "result": true
}
```


