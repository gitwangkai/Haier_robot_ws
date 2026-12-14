# 快速参考 - UART超声波驱动

## 最新更新 (2026-01-12)

### ✨ 新增功能：多传感器型号支持

添加了对UETCH101DSB0900、SR04T-A1和DYP-ME007YS-TX超声波模组的支持，现在支持五种传感器型号：

1. **standard** - 原有标准型号（波特率19200）
2. **uetch101_hex** - UETCH101十六进制协议（波特率115200，推荐）
3. **uetch101_str** - UETCH101字符串协议（波特率115200，调试用）
4. **sr04t_a1** - SR04T-A1防水型超声波（波特率9600）
5. **dyp_me007ys_tx** - DYP-ME007YS-TX超声波测距传感器（波特率9600）

### 🚀 快速启动命令

```bash
# DYP-ME007YS-TX超声波传感器（新增）
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=dyp_me007ys_tx

# SR04T-A1防水型传感器
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=sr04t_a1

# UETCH101十六进制协议（推荐用于产品）
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=uetch101_hex

# UETCH101字符串协议（便于调试）
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=uetch101_str

# 标准型号
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=standard \
  sensor_address:=1 \
  trigger_mode:=auto
```

## 核心代码结构

### 类设计
```
UARTUltrasonicsNode (继承自 rclcpp::Node)
├── 传感器型号枚举 (SensorModel)
│   ├── STANDARD
│   ├── UETCH101_HEX
│   ├── UETCH101_STR
│   ├── SR04T_A1
│   └── DYP_ME007YS_TX
├── 串口管理
│   ├── io_context_ (IoContext)
│   ├── serial_driver_ (SerialDriver)
│   └── serial_mutex_ (互斥锁)
├── 线程管理
│   ├── rec_thread_ (接收线程)
│   └── stop_thread_ (原子标志)
└── ROS接口
    ├── range_pub_ (Range消息发布者)
    ├── change_address_service_ (地址修改服务，仅Standard)
    ├── change_mode_service_ (模式修改服务，仅Standard)
    └── timer_ (查询定时器，仅Standard single模式)
```

### 关键函数

#### 初始化
- `initSerial()` - 初始化串口驱动
- `changeTriggerMode()` - 设置传感器工作模式（仅Standard）
- `async_receive_message()` - 启动异步接收线程

#### 数据接收（多型号支持）
- `get_data_thread()` - 接收线程主循环
- `data_receive_prepare()` - 路由到对应型号的解析函数
  - `data_receive_standard()` - Standard型号状态机
  - `data_receive_uetch101_hex()` - UETCH101十六进制解析
  - `data_receive_sr04t_a1()` - SR04T-A1协议解析
- `processDistanceDataStandard()` - 处理Standard数据包
- `processDistanceDataUETCH101Hex()` - 处理UETCH101十六进制数据
- `processDistanceDataUETCH101Str()` - 处理UETCH101字符串数据
- `processDistanceDataSR04T_A1()` - 处理SR04T-A1制数据
- `processDistanceDataUETCH101Str()` - 处理UETCH101字符串数据

#### 发送命令（仅Standard）
- `sendCommand()` - 线程安全发送数据
- `sendDistanceQuery()` - 发送距离查询（single模式）
- `changeAddress()` - 发送地址修改命令
- `changeTriggerMode()` - 发送工作模式修改命令

## 数据流程

### Standard自动触发模式 (auto)
```
传感器 → 串口 → 接收线程 → 状态机 → 校验 → 发布
```

### Standard单次触发模式 (single)
```
定时器 → 查询命令 → 传感器 → 串口 → 接收线程 → 状态机 → 校验 → 发布
```

### UETCH101自动模式
```

### SR04T-A1自动模式
```
传感器(10Hz) → 串口 → 接收线程 → 协议解析 → 校验 → 发布
```
传感器(50Hz) → 串口 → 接收线程 → 协议解析 → 校验 → 发布
```

## 状态机状态

```
State 0: 等待H8 (高字节)
State 1: 等待L8 (低字节)
State 2: 等待ID (传感器地址，验证1-4)
State 3: 等待Checksum (校验和) → 处理完整包
```

## 协议格式

### 距离查询 (仅single模式需要)
```
发送: 00 55 1X 01 00
      │  │  │  │  │
      │  │  │  │  └─ 固定值
      │  │  │  └──── 功能码
      │  │  └─────── 地址 (X=1~4)
      │  └────────── 帧头2
      └───────────── 帧头1
```

### 距离数据返回
```
接收: H8 L8 ID CS
      │  │  │  │
      │  │  │  └─── 校验和 = ~(H8+L8+ID)
      │  │  └────── 传感器ID
      │  └───────── TOF低8位
      └──────────── TOF高8位

距离计算:
TOF_us = (H8 << 8) | L8
distance_m = TOF_us × 0.00017

注意：第一个字节是H8（高字节），第二个字节是L8（低字节）
```

### 模式设置命令 (在初始化时自动发送)
```
自动触发模式: 00 55 3X 01 00 00
单次触发模式: 00 55 3X 01 01 00
      │  │  │  │  │  │
      │  │  │  │  │  └─ 固定值
      │  │  │  │  └──── 模式值 (00=auto, 01=single)
      │  │  │  └─────── 功能码
      │  │  └────────── 地址 (X=1~4)
      │  └───────────── 帧头2
      └──────────────── 帧头1

返回: 00 或 01 (确认设置的模式)
```

## 初始化流程

节点启动时自动执行：
1. 初始化串口
2. **发送工作模式设置命令** (根据配置的trigger_mode)
3. 等待100ms确保命令完成
4. 创建发布者和服务
5. 启动接收线程
6. (single模式) 启动查询定时器

**注意：** 模式设置需要传感器重新上电后生效！

## 配置示例

### 默认配置 (config/uart_ultrasonics.yaml)
```yaml
serial_port: "/dev/ttyUSB0"
baud_rate: 115200
sensor_address: 1
trigger_mode: "single"  # auto或single
publish_rate: 10.0
```

### 启动命令
```bash
# 使用配置文件
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py

# 覆盖参数
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  serial_port:=/dev/ttyUSB1 \
  sensor_address:=2 \
  trigger_mode:=auto
```

## 调试技巧

### 查看原始数据
修改代码添加日志：
```cpp
RCLCPP_INFO(this->get_logger(), "Received byte: 0x%02X", data);
```

### 检查线程状态
```cpp
RCLCPP_INFO(this->get_logger(), "Thread running: %d", !stop_thread_.load());
```

### 监控话题
```bash
# 查看消息频率
ros2 topic hz /ultrasonic/range

# 查看消息内容
ros2 topic echo /ultrasonic/range

# 查看话题信息
ros2 topic info /ultrasonic/range
```

## 常见问题

1. **无数据输出** - 检查trigger_mode和传感器配置是否匹配
2. **校验和错误** - 检查波特率设置、线缆质量
3. **ID不匹配** - 确认sensor_address参数与传感器实际地址一致
4. **频率不稳定** - 对于single模式，调整publish_rate参数
