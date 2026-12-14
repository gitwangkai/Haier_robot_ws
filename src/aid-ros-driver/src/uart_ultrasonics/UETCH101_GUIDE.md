# UETCH101 使用示例

本文档介绍如何使用新增的UETCH101DSB0900超声波模组支持。

## 硬件连接

### UETCH101DSB0900模组
- VCC: 2.5-5V
- GND: GND
- TX: 连接到电脑的RX
- RX: 连接到电脑的TX（通常不使用）

## 基础使用

### 1. 使用十六进制协议（推荐）

编辑配置文件 `config/uetch101_hex.yaml`:

```yaml
/**:
  ros__parameters:
    serial_port: "/dev/ttyUSB0"
    baud_rate: 115200
    sensor_model: "uetch101_hex"
    uetch101_data_type: 3  # 120cm最远测距
    min_range: 0.08
    max_range: 1.2
    field_of_view: 0.785  # 45度
```

启动节点：

```bash
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py
```

### 2. 使用字符串协议（调试）

如果你想在开发阶段能够用普通串口工具查看数据：

```bash
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=uetch101_str \
  serial_port:=/dev/ttyUSB0
```

可以同时打开串口工具（如minicom）查看原始数据：

```bash
minicom -D /dev/ttyUSB0 -b 115200
```

应该能看到：
```
Range: 120 mm Amplitude: 2000
Range: 125 mm Amplitude: 1980
...
```

## 切换数据类型

UETCH101支持4种数据类型，对应不同的测距范围：

```bash
# 25cm测距（数据类型0）
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=uetch101_hex \
  uetch101_data_type:=0

# 75cm测距（数据类型1，带盲区标志）
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=uetch101_hex \
  uetch101_data_type:=1

# 43cm测距（数据类型2）
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=uetch101_hex \
  uetch101_data_type:=2

# 120cm测距（数据类型3，带盲区标志，默认）
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=uetch101_hex \
  uetch101_data_type:=3
```

**注意**：数据类型需要通过上位机软件预先配置到传感器中，此参数仅用于驱动了解传感器的测距范围。

## 查看数据

### 查看Range消息

```bash
ros2 topic echo /ultrasonic/range
```

输出示例：
```
header:
  stamp:
    sec: 1673500000
    nanosec: 123456789
  frame_id: ultrasonic_link
radiation_type: 0
field_of_view: 0.785
min_range: 0.08
max_range: 1.2
range: 0.345
---
```

### 查看数据频率

```bash
ros2 topic hz /ultrasonic/range
```

应该显示约50Hz的频率。

### 使用RViz可视化

```bash
rviz2
```

添加Range显示：
1. Add -> By topic -> /ultrasonic/range -> Range
2. 设置Fixed Frame为对应的坐标系

## 多传感器配置

UETCH101每个传感器需要独立的串口：

创建launch文件 `multi_uetch101.launch.py`:

```python
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='uart_ultrasonics',
            executable='uart_ultrasonics_node',
            name='ultrasonic_front',
            namespace='front',
            parameters=[{
                'serial_port': '/dev/ttyUSB0',
                'sensor_model': 'uetch101_hex',
                'uetch101_data_type': 3,
                'frame_id': 'ultrasonic_front_link',
            }]
        ),
        Node(
            package='uart_ultrasonics',
            executable='uart_ultrasonics_node',
            name='ultrasonic_back',
            namespace='back',
            parameters=[{
                'serial_port': '/dev/ttyUSB1',
                'sensor_model': 'uetch101_hex',
                'uetch101_data_type': 3,
                'frame_id': 'ultrasonic_back_link',
            }]
        ),
    ])
```

## 单步工作模式（高级）

根据规格书，如果要多个模组共享一个串口（不推荐），需要使用单步模式：

1. 发送停止自动测距命令：`AT+STOP\r\n`
2. 单步执行测距：`AT+ONSTEP\r\n`

**注意**：当前驱动不支持此模式，因为UETCH101默认自动发送数据已能满足大多数需求。

## 故障排查

### 问题：没有数据输出

检查清单：
1. 传感器是否上电？LED是否闪烁？
2. 串口连接是否正确？TX接RX
3. 波特率是否为115200？
4. 串口权限是否正确？`ls -l /dev/ttyUSB0`
5. sensor_model参数是否正确？

### 问题：数据解析错误

```bash
[WARN] [uart_ultrasonics_node]: UETCH101 Checksum mismatch!
```

可能原因：
1. 线路干扰
2. 协议版本不匹配
3. 传感器固件版本不同

解决方法：
1. 使用字符串协议进行测试
2. 用串口工具直接查看原始数据
3. 联系传感器厂商确认协议版本

### 问题：测距范围不对

检查 `uetch101_data_type` 参数是否与传感器固件配置一致。

## 性能提示

1. **十六进制 vs 字符串**：十六进制协议数据量更小，解析更快，推荐用于产品
2. **发布频率**：UETCH101固定50Hz，无需配置publish_rate参数
3. **CPU占用**：异步接收，CPU占用很低（<1%）

## 与Standard型号对比

| 特性 | Standard | UETCH101 |
|------|----------|----------|
| 波特率 | 19200 | 115200 |
| 测距频率 | 可配置 | 固定50Hz |
| 触发模式 | auto/single | 自动 |
| 多传感器 | 单串口4个 | 每个独立串口 |
| 盲区检测 | 无 | 有（数据类型1,3） |
| FOV | 可配置 | 固定45° |
| 协议复杂度 | 简单 | 中等 |

## 参考资料

- 传感器规格书：UETCH101DSB0900模组规格书 V1.00
- 官网：http://www.u-easytech.cn
- 协议解析软件：可从官网下载
