# UART Ultrasonics ROS2 Driver

基于UART串口通信的超声波传感器ROS2驱动包。采用异步数据接收方式，参考dm_imu工程实现。

## 功能特性

- ✅ 支持多种超声波传感器型号
  - **Standard**: 原有标准型号
  - **UETCH101DSB0900**: 深圳优易特超声波模组（十六进制和字符串协议）
  - **SR04T-A1**: 防水型超声波传感器（UART模式）
  - **DYP-ME007YS-TX**: 东莞鼎悦超声波测距传感器（UART模式）
- ✅ 支持UART串口通信(可配置波特率，8N1配置)
- ✅ 使用serial_driver库进行串口通信
- ✅ 异步线程接收数据，提高实时性
- ✅ 支持传感器地址配置(1-4，适用于标准型号)
- ✅ 支持自动触发和单次触发两种模式(适用于标准型号)
- ✅ 校验和验证确保数据完整性
- ✅ 发布标准ROS2 `sensor_msgs/Range` 消息
- ✅ 提供地址修改服务(适用于标准型号)
- ✅ 可配置的发布频率

## 架构设计

本驱动采用了与dm_imu相同的设计模式：

1. **异步串口读取**：独立线程持续读取串口数据
2. **状态机解析**：使用状态机逐字节解析协议数据
3. **互斥锁保护**：串口写操作使用互斥锁保护
4. **线程安全**：使用atomic变量控制线程生命周期
5. **多型号支持**：通过策略模式支持不同传感器协议

## 支持的传感器型号

### 1. Standard (标准型号)

原有的标准超声波传感器。

**硬件参数**：
- 波特率：19200
- 测距范围：0.1-1.55m
- 接口：UART (3.3V)

### 2. UETCH101DSB0900 (优易特超声波模组)

深圳市优易特科技开发有限公司的CH-101超声波传感器模组。

**硬件参数**：
- 供电电压：2.5-5V
- 波特率：115200
- FOV：45度（硬件45度，软件可调）
- 测距频率：50Hz（可通过上位机软件调整）
- 工作温度：-10～70°C
- 盲区范围：约8cm

**支持的数据类型**：
| 数据类型 | 最远测距距离 | 盲区标志功能 | 说明 |
|---------|------------|------------|------|
| 00 | 25cm | 无 | 无盲区标志功能，盲区标志位为00 |
| 01 | 75cm | 有 | 盲区内有目标，标志位为01；无目标为00 |
| 02 | 43cm | 无 | 无盲区标志功能，盲区标志位为00 |
| 03 | 120cm | 有 | 盲区内有目标，标志位为01；无目标为00 |

**支持的协议版本**：
- **十六进制版本** (`uetch101_hex`)：推荐用于产品中，数据稳定
- **字符串版本** (`uetch101_str`)：便于调试，可直接用串口工具查看

### 3. SR04T-A1 (防水型超声波传感器)

防水型超声波测距传感器，适用于户外和恶劣环境。

**硬件参数**：
- 供电电压：3-5.5V
- 波特率：9600
- 测距范围：0.02-4.5m
- 测距频率：10Hz（每100ms测量一次）
- 工作温度：-10～70°C
- 防水等级：IP67

**工作模式**：
- **模式1（自动输出）**：每100ms自动测量，无需触发信号
- **模式2（受控输出）**：需要发送0x00触发指令或10us脉冲
- **模式3（开关量输出）**：输出高低电平，当前驱动不支持

当前驱动实现支持**模式1（自动输出）**，模式2需要额外的触发信号控制。

### 4. DYP-ME007YS-TX (东莞鼎悦超声波测距传感器)

东莞市鼎悦电子有限公司的超声波测距传感器。

**硬件参数**：
- 供电电压：3-5.5V
- 波特率：9600
- 测距范围：0.02-5m（保守估计）
- 响应时间：100-300ms（处理值）或100ms（实时值）
- 工作温度：-10～70°C

**工作模式**：
- **RX引脚悬空或高电平**：按处理值输出，数据更稳定，响应时间100-300ms
- **RX引脚低电平**：按实时值输出，响应时间100ms

当前驱动实现支持默认的**自动输出模式**，RX引脚悬空。

## 硬件通信协议

### Standard 型号协议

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

### UETCH101DSB0900 型号协议

#### 十六进制版本协议

**数据格式**: `A5 5A 00 03 A0 00 24 18 00 DF`

| 字段 | 长度 | 说明 | 示例 |
|------|------|------|------|
| 帧头 | 2 bytes | 固定为 A5 5A | A5 5A |
| 错误值 | 1 byte | 00:无错误, 01:运行错误 | 00 |
| 数据类型 | 1 byte | 00/01/02/03 (见上表) | 03 |
| 距离 | 2 bytes | 低位在前，高位在后，单位mm | A0 00 (160mm) |
| 振幅 | 2 bytes | 低位在前，高位在后 | 24 18 (6180) |
| # SR04T-A1 型号协议

**数据格式**: `FF H_DATA L_DATA SUM`

| 字段 | 长度 | 说明 | 示例 |
|------|------|------|------|
| 帧头 | 1 byte | 固定为 0xFF | FF |
| H_DATA | 1 byte | 距离高8位 | 07 |
| L_DATA | 1 byte | 距离低8位 | A1 |
| SUM | 1 byte | 校验和 = (0xFF + H_DATA + L_DATA) & 0xFF | A7 |

**示例**：`FF 07 A1 A7`
- 距离 = (0x07 << 8) | 0xA1 = 1953mm = 1.953m
- 校验和 = (0xFF + 0x07 + 0xA1) & 0xFF = 0xA7 ✓

**模式说明**：
- **模式1（自动输出）**：传感器每100ms自动测量并输出数据
- **模式2（受控输出）**：需要在RX脚发送0x00触发信号

### DYP-ME007YS-TX 型号协议

**串口配置**：
- **接口类型**: UART (TTL电平)
- **波特率**: 9600
- **数据位**: 8
- **停止位**: 1
- **奇偶校验**: 无

**数据格式**: `0xFF Data_H Data_L SUM`

| 字段 | 长度 | 说明 | 示例 |
|------|------|------|------|
| 帧头 | 1 byte | 固定为 0xFF | FF |
| Data_H | 1 byte | 距离数据高8位 | 07 |
| Data_L | 1 byte | 距离数据低8位 | A1 |
| SUM | 1 byte | 校验和 = (帧头 + Data_H + Data_L) & 0x00FF | A7 |

**示例**：`FF 07 A1 A7`
- 距离值 = Data_H × 256 + Data_L = 0x07A1 = 1953mm = 1.953m
- 校验和 = (0xFF + 0x07 + 0xA1) & 0x00FF = 0xA7 ✓

**模式说明**：
- **RX引脚悬空或高电平**：模块按处理值输出，数据更稳定，响应时间100-300ms
- **RX引脚低电平**：模块按实时值输出，响应时间100ms
- 当前驱动默认RX悬空，工作在处理值输出模式


当前驱动默认支持**模式1**，传感器自动发送数据。

##盲区标志 | 1 byte | 00:盲区内无物体, 01:有物体 | 00 |
| 校验位 | 1 byte | 从错误值到盲区标志的累加和(低字节) | DF |

**特殊值**:
- 距离为 `FF FF` 表示最远探测距离内无目标

#### 字符串版本协议

**数据格式**: `Range: 120 mm Amplitude: 2000\r\n`

每帧数据以换行符 `\r\n` 结束。

**示例**:
```
Range: 120 mm Amplitude: 2000\r\n
Range: 40 mm Amplitude: 1500\r\n
0\r\n  (表示无目标或错误)
```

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

### 1. 使用UETCH101十六进制协议（推荐）

```bash
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=uetch101_hex \
  serial_port:=/dev/ttyUSB0
```

### 2. 使用UETCH101字符串协议（调试用）

```bash
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=uetch101_str \
  serial_port:=/dev/ttyUSB0
```

### 3. 使用SR04T-A1传感器

```bash
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=sr04t_a1 \
  serial_port:=/dev/ttyUSB0
```

### 4. 使用DYP-ME007YS-TX传感器

```bash
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=dyp_me007ys_tx \
  serial_port:=/dev/ttyUSB0
```

### 5. 使用标准型号

```bash
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=standard \
  serial_port:=/dev/ttyUSB0 \
  sensor_address:=1 \
  trigger_mode:=auto
```

### 6. 直接运行节点

```bash
ros2 run uart_ultrasonics uart_ultrasonics_node \
  --ros-args \
  -p serial_port:=/dev/ttyUSB0 \
  -p sensor_model:=uetch101_hex \
  -p uetch101_data_type:=3
```

## 配置参数

所有参数都在 `config/uart_ultrasonics.yaml` 中定义：

### 通用参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `serial_port` | string | `/dev/ttyUSB0` | 串口设备路径 |
| `baud_rate` | int | `115200` | 波特率 |
| `flow_control` | string | `none` | 流控制(`none`/`hardware`/`software`) |
| `parity` | string | `none` | 校验位(`none`/`odd`/`even`) |
| `stop_bits` | string | `1` | 停止位(`1`/`1.5`/`2`) |
| `publish_rate` | double | `10.0` | 发布频率(Hz) |
| `frame_id` | string | `ultrasonic_link` | TF坐标系ID |
| `range_topic` | string | `ultrasonic/range` | 距离数据话题 |
| `min_range` | double | `0.08` | 最小测距范围(米) |/`sr04t_a1`
| `max_range` | double | `1.2` | 最大测距范围(米) |
| `field_of_view` | double | `0.785` | 视场角(弧度) |

### 传感器型号参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `sensor_model` | string | `uetch101_hex` | 传感器型号 (`standard`/`uetch101_hex`/`uetch101_str`/`sr04t_a1`/`dyp_me007ys_tx`) |

### UETCH101特定参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `uetch101_data_type` | int | `3` | 数据类型 (0:25cm, 1:75cm, 2:43cm, 3:120cm) |

### Standard型号特定参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `sensor_address` | int | `1` | 传感器地址(1-4) |
| `trigger_mode` | string | `single` | 触发模式(`auto`/`single`) |

### 配置文件示例

包中提供了五个配置文件示例：

1. **config/uetch101_hex.yaml**: UETCH101十六进制协议配置
2. **config/uetch101_str.yaml**: UETCH101字符串协议配置
3. **config/sr04t_a1.yaml**: SR04T-A1传感器配置
4. **config/dyp_me007ys_tx.yaml**: DYP-ME007YS-TX传感器配置
5. **config/standard.yaml**: 标准型号配置

## ROS接口

### 发布的话题

- **`ultrasonic/range`** (`sensor_msgs/Range`)
  - 超声波距离测量数据
  - 包含距离、测量范围、视场角等信息

### 提供的服务（仅Standard型号）

- **`change_address`** (`std_srvs/Trigger`)
  - 修改传感器地址
  - 需要重启传感器生效

- **`change_mode`** (`std_srvs/Trigger`)
  - 切换触发模式(自动/单次)
  - 需要重启传感器生效

### 调用服务示例

```bash
# 修改地址 (仅Standard型号)
ros2 service call /change_address std_srvs/srv/Trigger

# 修改模式 (仅Standard型号，在auto和single之间切换)
ros2 service call /change_mode std_srvs/srv/Trigger
```

**注意：** 所有配置修改命令都会发送给传感器，但需要重新上电后才会生效。

## 初始化流程

### Standard型号

节点启动时会自动执行以下步骤：

1. 初始化串口通信
2. **向传感器发送工作模式设置命令**（根据配置文件中的trigger_mode参数）
3. 等待100ms确保命令发送完成
4. 清空串口缓冲区
5. 创建ROS发布者和服务
6. 如果是single模式，创建定时器用于定期查询
7. 启动异步接收线程

**重要提示：** 如果这是首次使用或更改了工作模式，请在节点启动后重新给传感器上电，使新的工作模式生效。

### UETCH101型号

节点启动时会自动执行以下步骤：

1. 初始化串口通信
2. 创建ROS发布者
3. 启动异步接收线程

UETCH101模组上电后会自动以50Hz频率发送数据，无需发送命令触发。

## 工作模式

### Standard型号工作模式

#### 自动触发模式 (auto)
传感器自动连续发送测距数据，驱动接收并发布。无需定时器。

#### 单次触发模式 (single)
驱动定期发送查询命令，传感器响应后发送数据。使用定时器控制查询频率。

### UETCH101型号工作模式

UETCH101模组固定以50Hz频率自动发送数据，无需外部触发。
# SR04T-A1型号工作模式

SR04T-A1传感器固定以10Hz频率自动发送数据（模式1），无需外部触发。如需使用模式2（受控输出），需要额外的触发信号控制（当前驱动未实现）。

##
## 数据转换

### Standard型号

距离计算公式：
```
TOF_us = (H8 << 8) | L8
distance_m = TOF_us × 0.00017
```

### UETCH101型号

距离计算公式：
```
### SR04T-A1型号

距离计算公式：
```
distance_mm = (H_DATA << 8) | L_DATA
distance_m = distance_mm / 1000.0
```

其中：
- `H_DATA`: 距离高8位
- `L_DATA`: 距离低8位
- 距离单位为毫米

---

其中（Standard型号）stance_m = distance_mm / 1000.0
```

其中distance_mm从协议中直接读取（低位在前，高位在后）。

其中：
- `TOF_us`: 飞行时间(微秒)
- 声速假设为340 m/s
- 距离 = (TOF × 声速) / 2

## 故障排查

### 1. 无法打开串口
```bash
# 检查串口设备是否存在R04T-A1为9600，S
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
- 确认波特率设置正确（UETCH101为115200，Standard为19200）
- 检查是否有电磁干扰
- 确认传感器型号和协议版本匹配

### 4. 数据接收异常
- 检查传感器型号配置是否正确
- 对于Standard型号，检查触发模式设置(auto/single)
- 对于UETCH101型号，确认传感器已上电并自动发送数据
- 查看日志中的错误信息

### 5. UETCH101数据解析失败
- 确认选择了正确的协议版本（十六进制或字符串）
- 检查数据类型配置是否与传感器固件匹配
- 使用串口工具直接查看原始数据，验证协议格式

## 多传感器配置

### 单串口多传感器（Standard型号）

Standard型号支持一个串口连接最多和SR04T-A1型号）

UETCH101和SR04T-A1型号每个传感器需要独立的串口：

```bash
# 前方UETCH101传感器
ros2 run uart_ultrasonics uart_ultrasonics_node \
  --ros-args -r __ns:=/front \
  -p serial_port:=/dev/ttyUSB0 \
  -p sensor_model:=uetch101_hex \
  -p frame_id:=ultrasonic_front_link

# 后方SR04T-A1传感器（使用不同串口）
ros2 run uart_ultrasonics uart_ultrasonics_node \
  --ros-args -r __ns:=/back \
  -p serial_port:=/dev/ttyUSB1 \
  -p sensor_model:=sr04t_a1
  -p frame_id:=ultrasonic_back_link
```

### 多串口多传感器（UETCH101型号）

UETCH101型号每个传感器需要独立的串口：

```bash
# 传感器1
ros2 run uart_ultrasonics uart_ultrasonics_node \
  --ros-args -r __ns:=/sensor1 \
  -p serial_port:=/dev/ttyUSB0 \
  -p sensor_model:=uetch101_hex \
  -p frame_id:=ultrasonic_front_link

# 传感器2（使用不同串口）
ros2 run uart_ultrasonics uart_ultrasonics_node \
  --ros-args -r __ns:=/sensor2 \
  -p serial_port:=/dev/ttyUSB1 \
  -

### SR04T-A1型号
```
[INFO] [uart_ultrasonics_node]: Using SR04T-A1 sensor model
[INFO] [uart_ultrasonics_node]: UART Ultrasonics Node initialized
[INFO] [uart_ultrasonics_node]: Serial Port: /dev/ttyUSB0, Baud Rate: 9600
```p sensor_model:=uetch101_hex \
  -p frame_id:=ultrasonic_back_link
```

## 示例输出

### Standard型号
```
[INFO] [uart_ultrasonics_node]: Using STANDARD sensor model
[INFO] [uart_ultrasonics_node]: UART Ultrasonics Node initialized
[INFO] [uart_ultrasonics_node]: Serial Port: /dev/ttyUSB0, Baud Rate: 19200
[INFO] [uart_ultrasonics_node]: Sensor Address: 1, Trigger Mode: auto
```

### UETCH101型号
```
[INFO] [uart_ultrasonics_node]: Using UETCH101 HEX sensor model, data type: 3
[INFO] [uart_ultrasonics_node]: UART Ultrasonics Node initialized
[INFO] [uart_ultrasonics_node]: Serial Port: /dev/ttyUSB0, Baud Rate: 115200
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
