# SR04T-A1 使用指南

本文档介绍如何使用SR04T-A1防水型超声波传感器。

## 硬件特性

### 基本参数
- 供电电压：3-5.5V
- 波特率：9600 bps
- 测距范围：20mm - 4500mm (0.02m - 4.5m)
- 测距频率：10Hz（每100ms测量一次）
- 工作温度：-10～70°C
- 防水等级：IP67
- 视场角：约15度

### 工作模式

SR04T-A1支持三种工作模式：

1. **模式1 - UART自动输出**（当前驱动支持）
   - 传感器每100ms自动测量一次
   - 无需外部触发信号
   - 自动在TX引脚输出数据

2. **模式2 - UART受控输出**（需要额外实现）
   - 需要在RX脚发送0x00触发指令
   - 或发送10us以上的下降沿脉冲
   - 触发周期需大于70ms
   - 适合低功耗应用

3. **模式3 - 开关量输出**（当前驱动不支持）
   - 输出高低电平信号
   - 默认门限值1.5米
   - 需要用于继电器控制等应用

## 硬件连接

### 引脚定义
| 序号 | 标号 | 功能 | 说明 |
|------|------|------|------|
| 1 | VCC | 电源 | 3-5.5V |
| 2 | GND | 地 | 接地 |
| 3 | RX | 接收 | 模式2需要，模式1不用 |
| 4 | TX | 发送 | UART数据输出 |

### 连接示例
```
SR04T-A1        USB转串口
  VCC    ----   5V
  GND    ----   GND
  RX     ----   (不连接，模式1不需要)
  TX     ----   RX
```

## 协议格式

### 数据帧格式
```
+--------+--------+--------+-----+
|  0xFF  | H_DATA | L_DATA | SUM |
+--------+--------+--------+-----+
  1字节    1字节    1字节   1字节
```

### 字段说明
- **0xFF**: 帧头，固定为0xFF
- **H_DATA**: 距离数据的高8位
- **L_DATA**: 距离数据的低8位
- **SUM**: 校验和 = (0xFF + H_DATA + L_DATA) & 0xFF

### 计算示例
**接收数据**: `FF 07 A1 A7`

1. 校验和验证：
   ```
   SUM = (0xFF + 0x07 + 0xA1) & 0xFF
       = 0x1A7 & 0xFF
       = 0xA7 ✓ 正确
   ```

2. 距离计算：
   ```
   距离 = (H_DATA << 8) | L_DATA
       = (0x07 << 8) | 0xA1
       = 0x07A1
       = 1953 (十进制)
       单位: 毫米
       = 1.953 米
   ```

## 基础使用

### 1. 使用默认配置

编辑配置文件 `config/sr04t_a1.yaml`:

```yaml
/**:
  ros__parameters:
    serial_port: "/dev/ttyUSB0"
    baud_rate: 9600
    sensor_model: "sr04t_a1"
    
    min_range: 0.02   # 20mm
    max_range: 4.5    # 4500mm
    field_of_view: 0.26  # 约15度
```

启动节点：

```bash
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=sr04t_a1
```

### 2. 使用命令行参数

```bash
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=sr04t_a1 \
  serial_port:=/dev/ttyUSB0 \
  frame_id:=ultrasonic_front_link
```

### 3. 直接运行节点

```bash
ros2 run uart_ultrasonics uart_ultrasonics_node \
  --ros-args \
  -p serial_port:=/dev/ttyUSB0 \
  -p sensor_model:=sr04t_a1 \
  -p frame_id:=ultrasonic_front_link
```

## 数据查看

### 查看Range消息

```bash
ros2 topic echo /ultrasonic/range
```

输出示例：
```yaml
header:
  stamp:
    sec: 1673500000
    nanosec: 123456789
  frame_id: ultrasonic_link
radiation_type: 0  # ULTRASOUND
field_of_view: 0.26  # 15度
min_range: 0.02
max_range: 4.5
range: 1.953  # 当前距离（米）
---
```

### 检查数据频率

```bash
ros2 topic hz /ultrasonic/range
```

应该显示约10Hz的频率（每100ms一次）。

### 查看原始数据（调试）

使用串口工具查看原始十六进制数据：

```bash
# 使用minicom
minicom -D /dev/ttyUSB0 -b 9600 -H

# 或使用screen
screen /dev/ttyUSB0 9600
```

应该能看到类似的十六进制数据流：
```
FF 07 A1 A7
FF 07 9F A5
FF 07 A0 A6
...
```

## 多传感器配置

### 使用多个SR04T-A1传感器

每个传感器需要独立的串口：

```bash
# 前方传感器
ros2 run uart_ultrasonics uart_ultrasonics_node \
  --ros-args -r __ns:=/front \
  -p serial_port:=/dev/ttyUSB0 \
  -p sensor_model:=sr04t_a1 \
  -p frame_id:=ultrasonic_front_link

# 后方传感器
ros2 run uart_ultrasonics uart_ultrasonics_node \
  --ros-args -r __ns:=/back \
  -p serial_port:=/dev/ttyUSB1 \
  -p sensor_model:=sr04t_a1 \
  -p frame_id:=ultrasonic_back_link
```

### Launch文件示例

创建 `multi_sr04t_a1.launch.py`:

```python
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 前方传感器
        Node(
            package='uart_ultrasonics',
            executable='uart_ultrasonics_node',
            name='ultrasonic_front',
            namespace='front',
            parameters=[{
                'serial_port': '/dev/ttyUSB0',
                'sensor_model': 'sr04t_a1',
                'frame_id': 'ultrasonic_front_link',
                'min_range': 0.02,
                'max_range': 4.5,
            }]
        ),
        # 后方传感器
        Node(
            package='uart_ultrasonics',
            executable='uart_ultrasonics_node',
            name='ultrasonic_back',
            namespace='back',
            parameters=[{
                'serial_port': '/dev/ttyUSB1',
                'sensor_model': 'sr04t_a1',
                'frame_id': 'ultrasonic_back_link',
                'min_range': 0.02,
                'max_range': 4.5,
            }]
        ),
    ])
```

## RViz可视化

### 基础可视化

```bash
# 启动RViz
rviz2
```

在RViz中：
1. 设置 Fixed Frame 为 `ultrasonic_link`
2. Add -> By topic -> `/ultrasonic/range` -> Range
3. 调整Range显示的颜色和大小

### 显示多个传感器

如果有多个传感器：
1. 添加所有传感器的Range话题
2. 为每个传感器设置不同的颜色
3. 配置TF树以正确显示传感器位置

## 故障排查

### 问题1：没有数据输出

**检查清单**：
1. 传感器是否上电？检查LED
2. 串口连接是否正确？TX -> RX
3. 波特率是否为9600？
4. 串口权限是否正确？
   ```bash
   ls -l /dev/ttyUSB0
   sudo chmod 666 /dev/ttyUSB0
   ```
5. sensor_model参数是否为`sr04t_a1`？

### 问题2：校验和错误

```
[WARN] SR04T-A1 Checksum mismatch!
```

**可能原因**：
- 线路干扰
- 接触不良
- 传感器故障

**解决方法**：
1. 检查线缆连接
2. 更换线缆
3. 用串口工具查看原始数据
4. 检查供电电压是否稳定

### 问题3：数据不稳定

**可能原因**：
- 目标表面反射不好
- 测量角度过大
- 环境噪声

**解决方法**：
1. 确保目标在视场角内（±7.5度）
2. 避免测量斜面或吸音材料
3. 远离其他超声波设备

### 问题4：测距范围不准确

**检查**：
- min_range和max_range参数设置
- 传感器安装位置
- 目标是否在有效范围内（20mm-4500mm）

## 应用场景

### 1. 机器人避障

```yaml
# 配置较短的测距范围
min_range: 0.02
max_range: 1.0  # 只关心1米内的障碍物
```

### 2. 液位检测

```yaml
# 配置向下测量
frame_id: "liquid_sensor_link"
min_range: 0.02
max_range: 2.0
```

### 3. 停车辅助

```yaml
# 配置多个传感器
# 前、后、左、右各一个
```

## 性能优化

### 1. 降低CPU占用

SR04T-A1频率已经很低（10Hz），CPU占用极低，无需特别优化。

### 2. 数据滤波

可以在ROS层面添加滤波：

```bash
# 使用laser_filters包进行数据滤波
ros2 run laser_filters scan_to_scan_filter_chain \
  --ros-args -p scan_topic:=/ultrasonic/range
```

### 3. 多传感器融合

结合多个超声波传感器数据：

```python
# 使用sensor_fusion包
# 或自定义节点进行数据融合
```

## 与其他型号对比

| 特性 | SR04T-A1 | UETCH101 | Standard |
|------|----------|----------|----------|
| 波特率 | 9600 | 115200 | 19200 |
| 测距频率 | 10Hz | 50Hz | 可配置 |
| 测距范围 | 0.02-4.5m | 0.08-1.2m | 0.1-1.55m |
| 防水等级 | IP67 | - | - |
| 协议复杂度 | 简单 | 中等 | 简单 |
| 价格 | 中等 | 较高 | 较低 |
| 适用场景 | 户外/防水 | 室内精确 | 通用 |

## 常见问题

**Q: SR04T-A1和SR04有什么区别？**  
A: SR04T-A1是防水版本，使用UART接口，而SR04使用触发/回声引脚。

**Q: 可以使用模式2（受控输出）吗？**  
A: 当前驱动只支持模式1（自动输出）。模式2需要发送触发信号，需要额外实现。

**Q: 10Hz的频率够用吗？**  
A: 对于大多数应用（如避障、液位检测）足够。如需更高频率，建议使用UETCH101（50Hz）。

**Q: 可以串联多个传感器吗？**  
A: 不可以。每个传感器需要独立的串口。

**Q: 防水等级IP67是什么意思？**  
A: 可以防短时间浸水（1米深水下30分钟），适合户外和恶劣环境。

## 参考资料

- SR04T-A1数据手册
- ROS2 sensor_msgs/Range文档
- 超声波测距原理

---

**注意事项**：
1. 首次使用请确认传感器工作在模式1（UART自动输出）
2. 长时间不用建议断电保存
3. 避免直接对准强反射面（如镜面）
4. 户外使用注意防雨，虽然防水，但接口需要做好密封
