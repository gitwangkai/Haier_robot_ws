# DYP-ME007YS-TX 超声波传感器使用指南

## 传感器概述

DYP-ME007YS-TX是东莞市鼎悦电子有限公司生产的超声波测距传感器，支持UART串口通信。

## 硬件规格

- **供电电压**: 3-5.5V
- **接口类型**: UART (TTL电平)
- **波特率**: 9600 bps
- **数据位**: 8
- **停止位**: 1
- **奇偶校验**: 无
- **测距范围**: 0.02-5m
- **响应时间**: 
  - 处理值模式: 100-300ms
  - 实时值模式: 100ms
- **工作温度**: -10～70°C

## 工作模式

### 模式切换

通过RX引脚控制输出模式：

1. **处理值输出模式**（推荐）
   - RX引脚悬空或输入高电平
   - 数据更稳定
   - 响应时间: 100-300ms

2. **实时值输出模式**
   - RX引脚输入低电平
   - 响应速度快
   - 响应时间: 100ms

当前驱动默认工作在**处理值输出模式**（RX悬空）。

## 通信协议

### UART协议格式

**数据帧格式**: `0xFF Data_H Data_L SUM`

| 字段 | 字节数 | 说明 |
|------|--------|------|
| 帧头 | 1 | 固定为 0xFF |
| Data_H | 1 | 距离数据的高8位 |
| Data_L | 1 | 距离数据的低8位 |
| SUM | 1 | 校验和 |

### 校验和计算

```
SUM = (帧头 + Data_H + Data_L) & 0x00FF
```

只保留累加数值的低8位。

### 距离计算

```
距离值(mm) = Data_H × 256 + Data_L
距离值(m) = 距离值(mm) / 1000
```

### 协议示例

**示例数据**: `FF 07 A1 A7`

- 帧头: 0xFF ✓
- Data_H: 0x07
- Data_L: 0xA1
- SUM: 0xA7

**校验和验证**:
```
SUM = (0xFF + 0x07 + 0xA1) & 0x00FF
    = 0x01A7 & 0x00FF
    = 0xA7 ✓
```

**距离计算**:
```
距离值 = 0x07 × 256 + 0xA1
       = 7 × 256 + 161
       = 1792 + 161
       = 1953 mm
       = 1.953 m
```

## 硬件连接

### 引脚定义

| 引脚 | 功能 | 说明 |
|------|------|------|
| VCC | 电源正 | 3-5.5V |
| GND | 电源地 | - |
| TX | 串口发送 | 连接到主控的RX |
| RX | 串口接收/模式控制 | 悬空或高电平:处理值模式<br>低电平:实时值模式 |

### 接线示例

```
DYP-ME007YS-TX    →    主控板
    VCC           →    5V或3.3V
    GND           →    GND
    TX            →    UART RX
    RX            →    悬空（或接高电平）
```

## ROS2驱动使用

### 快速启动

```bash
# 使用launch文件启动
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=dyp_me007ys_tx \
  serial_port:=/dev/ttyUSB0
```

### 配置参数

查看并编辑配置文件 `config/dyp_me007ys_tx.yaml`:

```yaml
/**:
  ros__parameters:
    serial_port: "/dev/ttyUSB0"
    baud_rate: 9600
    sensor_model: "dyp_me007ys_tx"
    publish_rate: 10.0
    frame_id: "ultrasonic_link"
    min_range: 0.02   # 2cm
    max_range: 5.0    # 5m
    field_of_view: 0.26  # 15度
```

### 查看测量数据

```bash
# 查看Range消息
ros2 topic echo /ultrasonic/range

# 查看话题列表
ros2 topic list

# 查看话题信息
ros2 topic info /ultrasonic/range

# 查看消息频率
ros2 topic hz /ultrasonic/range
```

### 调试方法

1. **检查串口连接**
```bash
# 查看串口设备
ls -l /dev/ttyUSB*

# 设置串口权限
sudo chmod 666 /dev/ttyUSB0
```

2. **启用调试日志**
```bash
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=dyp_me007ys_tx \
  serial_port:=/dev/ttyUSB0 \
  log_level:=debug
```

3. **使用串口调试工具**
```bash
# 使用minicom查看原始数据
minicom -D /dev/ttyUSB0 -b 9600

# 或使用screen
screen /dev/ttyUSB0 9600
```

## 常见问题

### 1. 无数据输出

**可能原因**:
- 串口未连接或权限不足
- 波特率设置错误
- 供电不足

**解决方法**:
```bash
# 检查串口权限
ls -l /dev/ttyUSB0
sudo chmod 666 /dev/ttyUSB0

# 检查串口连接
dmesg | grep ttyUSB
```

### 2. 校验和错误

**可能原因**:
- 串口干扰
- 波特率不匹配
- 连线接触不良

**解决方法**:
- 检查波特率是否为9600
- 检查接线是否牢固
- 远离电磁干扰源

### 3. 测量值不稳定

**可能原因**:
- RX引脚接了低电平（实时值模式）
- 测量环境有干扰
- 目标物体太小或倾斜

**解决方法**:
- 确保RX引脚悬空（使用处理值模式）
- 改善测量环境
- 调整传感器角度

### 4. 测量范围不准

**检查事项**:
- 确认目标物体在0.02-5m范围内
- 检查传感器安装角度
- 确认目标物体表面平整

## 性能对比

| 型号 | 波特率 | 测距范围 | 响应时间 | 防水等级 |
|------|--------|----------|----------|----------|
| DYP-ME007YS-TX | 9600 | 0.02-5m | 100-300ms | - |
| SR04T-A1 | 9600 | 0.02-4.5m | 100ms | IP67 |
| UETCH101 | 115200 | 0.08-1.2m | 20ms | - |
| Standard | 19200 | 0.1-1.55m | 30ms | - |

## 技术支持

### 参考资料

- 产品手册: 参见原厂技术文档
- ROS2驱动仓库: `src/device_driver/uart_ultrasonics`

### 相关文档

- [主README文档](../README.md)
- [协议对比文档](PROTOCOL_COMPARISON.md)
- [快速参考](../QUICK_REFERENCE.md)

### 驱动更新日志

- 2026-01-12: 添加DYP-ME007YS-TX支持
  - 实现UART协议解析
  - 添加校验和验证
  - 创建配置文件和文档
