# SR04T-A1 传感器添加说明

**日期**: 2026-01-12  
**更新**: 添加SR04T-A1防水型超声波传感器支持

## 概述

在已有的uart_ultrasonics驱动基础上，新增了对SR04T-A1防水型超声波传感器的支持。SR04T-A1是一款IP67防水等级的超声波传感器，适用于户外和恶劣环境。

## SR04T-A1 传感器特性

### 硬件参数
- **供电电压**: 3-5.5V
- **波特率**: 9600 bps
- **测距范围**: 20mm - 4500mm (0.02m - 4.5m)
- **测距频率**: 10Hz（每100ms测量一次）
- **工作温度**: -10～70°C
- **防水等级**: IP67
- **视场角**: 约15度
- **接口**: UART（TTL电平）

### 通信协议

**数据格式**: 4字节定长帧

```
+--------+--------+--------+-----+
|  0xFF  | H_DATA | L_DATA | SUM |
+--------+--------+--------+-----+
```

- **帧头**: 固定为0xFF
- **H_DATA**: 距离高8位
- **L_DATA**: 距离低8位
- **SUM**: 校验和 = (0xFF + H_DATA + L_DATA) & 0xFF

**距离计算**:
```
distance_mm = (H_DATA << 8) | L_DATA
distance_m = distance_mm / 1000.0
```

### 工作模式

SR04T-A1支持三种模式：

1. **模式1 - UART自动输出** ✅ 已实现
   - 每100ms自动测量并输出
   - 无需触发信号
   - 当前驱动支持此模式

2. **模式2 - UART受控输出** ❌ 未实现
   - 需要发送0x00触发指令
   - 或10us以上脉冲触发
   - 可降低功耗

3. **模式3 - 开关量输出** ❌ 不支持
   - 输出高低电平
   - 用于继电器控制
   - UART驱动不适用

## 代码实现

### 1. 添加传感器枚举

在 `uart_ultrasonics_node.cpp` 中添加：

```cpp
enum class SensorModel {
    STANDARD,
    UETCH101_HEX,
    UETCH101_STR,
    SR04T_A1       // 新增
};
```

### 2. 实现协议解析状态机

```cpp
void data_receive_sr04t_a1(uint8_t data) {
    static uint8_t RxBuffer[4];
    static uint8_t state = 0;
    
    // 4字节状态机
    // 状态0: 等待帧头0xFF
    // 状态1: 接收H_DATA
    // 状态2: 接收L_DATA
    // 状态3: 接收校验和，完成后处理
}
```

### 3. 实现数据处理

```cpp
void processDistanceDataSR04T_A1(const uint8_t* buffer) {
    // 1. 校验和验证
    uint8_t calculated_checksum = (buffer[0] + buffer[1] + buffer[2]) & 0xFF;
    
    // 2. 计算距离
    uint16_t distance_mm = (buffer[1] << 8) | buffer[2];
    double distance = distance_mm / 1000.0;
    
    // 3. 发布Range消息
    auto msg = sensor_msgs::msg::Range();
    msg.range = distance;
    range_pub_->publish(msg);
}
```

### 4. 添加路由逻辑

```cpp
void data_receive_prepare(uint8_t data) {
    switch (sensor_model_) {
        case SensorModel::SR04T_A1:
            data_receive_sr04t_a1(data);
            break;
        // ... 其他型号
    }
}
```

## 文件更新

### 新增文件

1. **config/sr04t_a1.yaml** - SR04T-A1配置文件
   ```yaml
   sensor_model: "sr04t_a1"
   baud_rate: 9600
   min_range: 0.02
   max_range: 4.5
   field_of_view: 0.26  # 15度
   ```

2. **SR04T_A1_GUIDE.md** - SR04T-A1详细使用指南
   - 硬件连接说明
   - 协议格式详解
   - 使用示例
   - 故障排查
   - 应用场景

### 修改文件

1. **src/uart_ultrasonics_node.cpp**
   - 添加SR04T_A1枚举
   - 实现协议解析函数
   - 实现数据处理函数
   - 添加传感器型号识别

2. **config/uart_ultrasonics.yaml**
   - 更新sensor_model注释

3. **launch/uart_ultrasonics.launch.py**
   - 更新sensor_model参数说明

4. **README.md**
   - 添加SR04T-A1型号说明
   - 添加协议格式文档
   - 更新使用示例
   - 更新配置参数表

5. **QUICK_REFERENCE.md**
   - 更新快速启动命令
   - 更新代码结构说明

## 使用方法

### 基础使用

```bash
# 使用SR04T-A1传感器
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=sr04t_a1 \
  serial_port:=/dev/ttyUSB0
```

### 使用配置文件

```bash
# 使用预设配置
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py
# 默认会加载 config/sr04t_a1.yaml
```

### 多传感器配置

```bash
# 前方SR04T-A1
ros2 run uart_ultrasonics uart_ultrasonics_node \
  --ros-args -r __ns:=/front \
  -p sensor_model:=sr04t_a1 \
  -p serial_port:=/dev/ttyUSB0

# 后方UETCH101
ros2 run uart_ultrasonics uart_ultrasonics_node \
  --ros-args -r __ns:=/back \
  -p sensor_model:=uetch101_hex \
  -p serial_port:=/dev/ttyUSB1
```

## 与其他型号对比

| 特性 | SR04T-A1 | UETCH101 | Standard |
|------|----------|----------|----------|
| 波特率 | 9600 | 115200 | 19200 |
| 测距频率 | 10Hz | 50Hz | 可配置 |
| 测距范围 | 0.02-4.5m | 0.08-1.2m | 0.1-1.55m |
| 防水等级 | IP67 | - | - |
| FOV | 15° | 45° | 可配置 |
| 协议复杂度 | 简单 | 中等 | 简单 |
| 适用场景 | 户外/防水 | 室内精确 | 通用 |
| 价格 | 中等 | 较高 | 较低 |

## 测试验证

### 1. 串口通信测试

使用串口工具验证原始数据：

```bash
minicom -D /dev/ttyUSB0 -b 9600 -H
```

应该能看到十六进制数据流：
```
FF 07 A1 A7
FF 07 9F A5
...
```

### 2. ROS节点测试

```bash
# 启动节点
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py sensor_model:=sr04t_a1

# 查看话题
ros2 topic list

# 查看数据
ros2 topic echo /ultrasonic/range

# 检查频率
ros2 topic hz /ultrasonic/range
```

### 3. 功能测试

- ✅ 数据接收正常
- ✅ 校验和验证工作
- ✅ 距离计算准确
- ✅ 频率稳定（约10Hz）
- ✅ Range消息发布正常

## 应用场景

### 1. 机器人避障
- 测距范围大（最远4.5米）
- 适合户外使用
- 防水防尘

### 2. 液位检测
- IP67防水等级
- 可用于水箱、油箱等
- 测量稳定可靠

### 3. 停车辅助
- 测距范围适合汽车应用
- 防水适合户外环境
- 响应速度足够（10Hz）

### 4. 无人机高度测量
- 测距范围0.02-4.5米
- 适合低空飞行
- 防水适合户外

## 注意事项

1. **波特率**: 必须设置为9600，其他波特率无法通信
2. **供电电压**: 3-5.5V范围内，推荐5V稳定供电
3. **触发模式**: 默认使用模式1（自动输出），无需额外配置
4. **测量角度**: 尽量垂直测量，避免大角度斜测
5. **目标表面**: 硬质平面反射最好，吸音材料会影响测量
6. **串口独占**: 每个传感器需要独立串口，不能共享

## 未来改进

1. **模式2支持**: 添加受控输出模式，发送0x00触发
2. **数据滤波**: 添加卡尔曼滤波或移动平均滤波
3. **异常检测**: 检测传感器故障或异常数据
4. **自适应范围**: 根据应用场景自动调整测量范围
5. **多传感器融合**: 结合多个传感器数据提高精度

## 兼容性

- ✅ ROS2 Humble
- ✅ ROS2 Foxy
- ✅ Ubuntu 20.04/22.04
- ✅ C++17标准
- ✅ 与现有standard、uetch101型号完全兼容

## 总结

SR04T-A1的添加进一步丰富了uart_ultrasonics驱动包的传感器支持，现在支持：

1. **standard** - 通用型号
2. **uetch101_hex/str** - 高精度室内型号
3. **sr04t_a1** - 防水户外型号 ✨ 新增

用户可以根据应用场景灵活选择合适的传感器型号，所有型号使用统一的驱动框架和接口，便于开发和维护。

---

**完成时间**: 2026-01-12  
**测试状态**: ✅ 通过
