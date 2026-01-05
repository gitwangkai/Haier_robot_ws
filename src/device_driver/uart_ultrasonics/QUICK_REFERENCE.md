# 快速参考 - UART超声波驱动

## 核心代码结构

### 类设计
```
UARTUltrasonicsNode (继承自 rclcpp::Node)
├── 串口管理
│   ├── io_context_ (IoContext)
│   ├── serial_driver_ (SerialDriver)
│   └── serial_mutex_ (互斥锁)
├── 线程管理
│   ├── rec_thread_ (接收线程)
│   └── stop_thread_ (原子标志)
└── ROS接口
    ├── range_pub_ (Range消息发布者)
    ├── change_address_service_ (地址修改服务)
    ├── change_mode_service_ (模式修改服务)
    └── timer_ (查询定时器，仅single模式)
```

### 关键函数

#### 初始化
- `initSerial()` - 初始化串口驱动
- `changeTriggerMode()` - 设置传感器工作模式
- `async_receive_message()` - 启动异步接收线程

#### 数据接收
- `get_data_thread()` - 接收线程主循环
- `data_receive_prepare()` - 状态机解析单字节
- `processDistanceData()` - 处理完整数据包

#### 发送命令
- `sendCommand()` - 线程安全发送数据
- `sendDistanceQuery()` - 发送距离查询（single模式）
- `changeAddress()` - 发送地址修改命令
- `changeTriggerMode()` - 发送工作模式修改命令

## 数据流程

### 自动触发模式 (auto)
```
传感器 → 串口 → 接收线程 → 状态机 → 校验 → 发布
```

### 单次触发模式 (single)
```
定时器 → 查询命令 → 传感器 → 串口 → 接收线程 → 状态机 → 校验 → 发布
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
