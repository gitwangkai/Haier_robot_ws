# UART Ultrasonics ROS2 Driver

基于UART串口通信的超声波传感器ROS2驱动包。采用异步数据接收方式，参考dm_imu工程实现。

## 功能特性

- ✅ 支持UART串口通信(可配置波特率，8N1配置)
- ✅ 使用serial_driver库进行串口通信
- ✅ 异步线程接收数据，提高实时性
- ✅ 支持传感器地址配置(1-4)
- ✅ 支持自动触发和单次触发两种模式
- ✅ 校验和验证确保数据完整性
- ✅ 发布标准ROS2 `sensor_msgs/Range` 消息
- ✅ 提供地址修改服务
- ✅ 可配置的发布频率

## 架构设计

本驱动采用了与dm_imu相同的设计模式：

1. **异步串口读取**：独立线程持续读取串口数据
2. **状态机解析**：使用状态机逐字节解析协议数据
3. **互斥锁保护**：串口写操作使用互斥锁保护
4. **线程安全**：使用atomic变量控制线程生命周期

## 硬件通信协议

### 串口配置
- **接口类型**: UART (3.3V)
- **波特率**: 19200
- **数据位**: 8
- **校验位**: 0 (无校验)
- **停止位**: 1
- **默认地址**: 1

### 通信命令

#### 1. 获取距离
**发送**: `00 55 1X 01 00`
- X为传感器地址(1/2/3/4)

**接收**: `XX XX ID sum`
- `XX XX`: H8 L8共16位TOF时间(微秒)
- `ID`: 传感器地址
- `sum`: 校验和 = ~(H8 + L8 + ID) & 0xFF

**说明**:
- 自动触发模式: 立即返回数据
- 单次触发模式: 30ms内返回数据

#### 2. 修改地址
**发送**: `00 55 3X 00 0Y 00`
- X: 当前地址
- Y: 新地址(1-4)

**接收**: `0Y`
- 返回新地址确认

**注意**: 重新上电后生效

#### 3. 修改模式
**发送**: 
- 自动触发: `00 55 3X 01 00 00`
- 单次触发: `00 55 3X 01 01 00`

**接收**: `00` 或 `01`
- 返回修改后的工作模式

**注意**: 重新上电后生效

## 安装

### 依赖项
- ROS2 (Humble/Foxy或更高版本)
- rclcpp
- sensor_msgs
- std_srvs
- serial_driver

### 编译
```bash
cd ~/haier-robot-ws
colcon build --packages-select uart_ultrasonics
source install/setup.bash
```

## 使用方法

### 1. 基础启动

```bash
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py
```

### 2. 自定义参数启动

```bash
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  serial_port:=/dev/ttyUSB0 \
  sensor_address:=1 \
  trigger_mode:=auto \
  frame_id:=ultrasonic_front_link
```

### 3. 直接运行节点

```bash
ros2 run uart_ultrasonics uart_ultrasonics_node \
  --ros-args \
  -p serial_port:=/dev/ttyUSB0 \
  -p sensor_address:=1 \
  -p trigger_mode:=auto
```

## 配置参数

所有参数都在 `config/uart_ultrasonics.yaml` 中定义：

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `serial_port` | string | `/dev/ttyUSB0` | 串口设备路径 |
| `baud_rate` | int | `115200` | 波特率 |
| `flow_control` | string | `none` | 流控制(`none`/`hardware`/`software`) |
| `parity` | string | `none` | 校验位(`none`/`odd`/`even`) |
| `stop_bits` | string | `1` | 停止位(`1`/`1.5`/`2`) |
| `sensor_address` | int | `1` | 传感器地址(1-4) |
| `trigger_mode` | string | `single` | 触发模式(`auto`/`single`) |
| `publish_rate` | double | `10.0` | 发布频率(Hz，仅single模式) |
| `frame_id` | string | `ultrasonic_link` | TF坐标系ID |
| `range_topic` | string | `ultrasonic/range` | 距离数据话题 |
| `min_range` | double | `0.02` | 最小测距范围(米) |
| `max_range` | double | `5.0` | 最大测距范围(米) |
| `field_of_view` | double | `0.5` | 视场角(弧度) |

## ROS接口

### 发布的话题

- **`ultrasonic/range`** (`sensor_msgs/Range`)
  - 超声波距离测量数据
  - 包含距离、测量范围、视场角等信息

### 提供的服务

- **`change_address`** (`std_srvs/Trigger`)
  - 修改传感器地址
  - 需要重启传感器生效

- **`change_mode`** (`std_srvs/Trigger`)
  - 切换触发模式(自动/单次)
  - 需要重启传感器生效

### 调用服务示例

```bash
# 修改地址
ros2 service call /change_address std_srvs/srv/Trigger

# 修改模式 (在auto和single之间切换)
ros2 service call /change_mode std_srvs/srv/Trigger
```

**注意：** 所有配置修改命令都会发送给传感器，但需要重新上电后才会生效。

## 初始化流程

节点启动时会自动执行以下步骤：

1. 初始化串口通信
2. **向传感器发送工作模式设置命令**（根据配置文件中的trigger_mode参数）
3. 等待100ms确保命令发送完成
4. 创建ROS发布者和服务
5. 如果是single模式，创建定时器用于定期查询
6. 启动异步接收线程

**重要提示：** 如果这是首次使用或更改了工作模式，请在节点启动后重新给传感器上电，使新的工作模式生效。

## 工作模式

### 自动触发模式 (auto)
传感器自动连续发送测距数据，驱动接收并发布。无需定时器。

### 单次触发模式 (single)
驱动定期发送查询命令，传感器响应后发送数据。使用定时器控制查询频率。

## 数据转换

距离计算公式：
```
TOF_us = (H8 << 8) | L8
distance_m = TOF_us × 0.00017
```

其中：
- `TOF_us`: 飞行时间(微秒)
- 声速假设为340 m/s
- 距离 = (TOF × 声速) / 2

## 故障排查

### 1. 无法打开串口
```bash
# 检查串口设备是否存在
ls -l /dev/ttyUSB*

# 添加用户到dialout组
sudo usermod -a -G dialout $USER
# 重新登录或重启系统
```

### 2. 权限不足
```bash
# 临时授予权限
sudo chmod 666 /dev/ttyUSB0

# 或创建udev规则(永久)
echo 'KERNEL=="ttyUSB*", MODE="0666"' | sudo tee /etc/udev/rules.d/99-serial.rules
sudo udevadm control --reload-rules
```

### 3. 校验和错误
- 检查线缆连接
- 确认波特率设置正确
- 检查是否有电磁干扰
- 确认传感器通信协议版本

### 4. 数据接收异常
- 检查触发模式设置(auto/single)
- 对于single模式，确认查询命令发送正常
- 查看日志中的错误信息

## 多传感器配置

可以启动多个节点实例来支持多个传感器：

```bash
# 传感器1
ros2 run uart_ultrasonics uart_ultrasonics_node \
  --ros-args -r __ns:=/sensor1 \
  -p serial_port:=/dev/ttyUSB0 \
  -p sensor_address:=1 \
  -p frame_id:=ultrasonic_front_link

# 传感器2
ros2 run uart_ultrasonics uart_ultrasonics_node \
  --ros-args -r __ns:=/sensor2 \
  -p serial_port:=/dev/ttyUSB0 \
  -p sensor_address:=2 \
  -p frame_id:=ultrasonic_back_link
```

## 示例输出

```
[INFO] [uart_ultrasonics_node]: UART Ultrasonics Node initialized
[INFO] [uart_ultrasonics_node]: Serial Port: /dev/ttyUSB0, Baud Rate: 19200
[INFO] [uart_ultrasonics_node]: Sensor Address: 1, Trigger Mode: auto
```

查看距离数据：
```bash
ros2 topic echo /ultrasonic/range
```

## 测试

```bash
# 查看话题列表
ros2 topic list

# 查看话题信息
ros2 topic info /ultrasonic/range

# 实时显示距离数据
ros2 topic echo /ultrasonic/range

# 检查节点状态
ros2 node info /uart_ultrasonics_node
```

## 维护者

- dongfang <dongfang@example.com>

## 许可证

Apache License 2.0
