# DYP-ME007YS-TX 传感器添加记录

## 变更日期
2026-01-12

## 变更概述
为uart_ultrasonics驱动添加DYP-ME007YS-TX超声波传感器支持。

## 传感器规格

### 基本参数
- **制造商**: 东莞市鼎悦电子有限公司
- **型号**: DYP-ME007YS-TX
- **供电电压**: 3-5.5V
- **工作电流**: 典型值
- **工作温度**: -10～70°C

### 通信参数
- **接口类型**: UART (TTL电平)
- **波特率**: 9600 bps
- **数据位**: 8
- **停止位**: 1
- **奇偶校验**: 无

### 测量参数
- **测距范围**: 0.02-5m (保守估计)
- **响应时间**: 
  - 处理值模式: 100-300ms
  - 实时值模式: 100ms
- **视场角**: 约15度 (0.26弧度)

## 协议说明

### 数据帧格式
```
0xFF Data_H Data_L SUM
```

- **帧头**: 0xFF (固定)
- **Data_H**: 距离数据高8位
- **Data_L**: 距离数据低8位
- **SUM**: 校验和 = (0xFF + Data_H + Data_L) & 0x00FF

### 距离计算
```
距离(mm) = Data_H × 256 + Data_L
距离(m) = 距离(mm) / 1000
```

### 工作模式
- **RX悬空或高电平**: 处理值输出模式 (数据稳定，100-300ms响应)
- **RX低电平**: 实时值输出模式 (快速响应，100ms)

## 代码变更

### 1. 枚举类型更新
**文件**: `src/uart_ultrasonics_node.cpp`

添加新的传感器型号枚举值：
```cpp
enum class SensorModel {
    STANDARD,
    UETCH101_HEX,
    UETCH101_STR,
    SR04T_A1,
    DYP_ME007YS_TX  // 新增
};
```

### 2. 构造函数更新
**文件**: `src/uart_ultrasonics_node.cpp`

添加传感器型号字符串解析：
```cpp
} else if (model_str == "dyp_me007ys_tx") {
    sensor_model_ = SensorModel::DYP_ME007YS_TX;
    RCLCPP_INFO(this->get_logger(), "Using DYP-ME007YS-TX sensor model");
```

### 3. 数据接收路由更新
**文件**: `src/uart_ultrasonics_node.cpp`

在`data_receive_prepare()`中添加新case：
```cpp
case SensorModel::DYP_ME007YS_TX:
    data_receive_dyp_me007ys_tx(data);
    break;
```

### 4. 新增协议解析函数
**文件**: `src/uart_ultrasonics_node.cpp`

#### 数据接收状态机
```cpp
void data_receive_dyp_me007ys_tx(uint8_t data) {
    // 4字节协议状态机实现
    // 状态0: 等待帧头0xFF
    // 状态1: 接收Data_H
    // 状态2: 接收Data_L
    // 状态3: 接收校验和
}
```

#### 数据处理函数
```cpp
void processDistanceDataDYP_ME007YS_TX(const uint8_t* buffer) {
    // 校验和验证
    // 距离计算
    // 发布Range消息
}
```

### 5. 配置文件
**文件**: `config/dyp_me007ys_tx.yaml`

创建传感器专用配置：
```yaml
/**:
  ros__parameters:
    serial_port: "/dev/ttyUSB0"
    baud_rate: 9600
    sensor_model: "dyp_me007ys_tx"
    publish_rate: 10.0
    min_range: 0.02
    max_range: 5.0
    field_of_view: 0.26
```

### 6. Launch文件更新
**文件**: `launch/uart_ultrasonics.launch.py`

更新传感器型号描述：
```python
description='Sensor model: standard, uetch101_hex, uetch101_str, sr04t_a1, dyp_me007ys_tx'
```

## 文档变更

### 1. 主README更新
**文件**: `README.md`

- 在功能特性列表中添加DYP-ME007YS-TX
- 添加传感器规格说明章节
- 添加通信协议详细说明
- 添加使用示例
- 更新配置参数表
- 更新配置文件列表

### 2. 专用指南文档
**文件**: `docs/DYP_ME007YS_TX_GUIDE.md`

创建包含以下内容的完整使用指南：
- 传感器概述和硬件规格
- 工作模式详解
- 通信协议说明和示例
- 硬件连接指导
- ROS2驱动使用方法
- 调试方法
- 常见问题解答
- 性能对比表

### 3. 变更日志
**文件**: `docs/DYP_ME007YS_TX_CHANGELOG.md` (本文件)

记录所有变更细节。

## 测试建议

### 1. 编译测试
```bash
cd ~/haier-robot-ws
colcon build --packages-select uart_ultrasonics
source install/setup.bash
```

### 2. 功能测试
```bash
# 启动驱动
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=dyp_me007ys_tx \
  serial_port:=/dev/ttyUSB0

# 查看数据
ros2 topic echo /ultrasonic/range
```

### 3. 校验测试
- 使用已知距离的目标物体
- 验证测量精度在合理范围内
- 检查校验和错误率
- 测试最小和最大测距范围

### 4. 稳定性测试
- 长时间运行测试 (>1小时)
- 检查内存泄漏
- 验证错误恢复机制
- 测试串口断开重连

## 与其他传感器的对比

| 特性 | DYP-ME007YS-TX | SR04T-A1 | UETCH101 | Standard |
|------|----------------|----------|----------|----------|
| 波特率 | 9600 | 9600 | 115200 | 19200 |
| 测距范围 | 0.02-5m | 0.02-4.5m | 0.08-1.2m | 0.1-1.55m |
| 响应时间 | 100-300ms | 100ms | 20ms | 30ms |
| 协议长度 | 4字节 | 4字节 | 10字节 | 4字节 |
| 校验方式 | 累加和 | 累加和 | 累加和 | 取反校验 |
| 防水等级 | - | IP67 | - | - |
| 特殊功能 | 双模式输出 | 自动/触发 | 振幅/盲区 | 地址可改 |

## 协议相似性

DYP-ME007YS-TX与SR04T-A1协议非常相似：

**相同点**：
- 都是4字节数据帧
- 都使用0xFF作为帧头
- 都使用累加和校验
- 距离数据都是高低字节组合

**不同点**：
- 波特率相同但响应时间不同
- DYP-ME007YS-TX支持双模式输出
- SR04T-A1具有IP67防水等级
- 测距范围略有差异

## 实现注意事项

1. **协议解析**：采用状态机模式，与SR04T-A1类似
2. **校验和验证**：严格检查每帧数据的校验和
3. **错误处理**：校验失败时记录日志但不中断程序
4. **调试支持**：使用RCLCPP_DEBUG输出详细测量信息
5. **线程安全**：复用现有的线程安全机制

## 后续改进建议

1. **模式控制**：
   - 考虑添加RX引脚控制功能
   - 支持运行时切换处理值/实时值模式

2. **范围标定**：
   - 通过实际测试确定准确的测距范围
   - 更新配置文件中的min_range和max_range

3. **性能优化**：
   - 根据实际测试结果调整publish_rate
   - 优化响应时间设置

4. **文档完善**：
   - 添加实际测试数据
   - 补充应用场景说明
   - 提供故障排查指南

## 兼容性说明

- **ROS2版本**: Humble及以上
- **C++标准**: C++17
- **依赖包**: serial_driver, sensor_msgs, std_srvs
- **操作系统**: Linux (Ubuntu 22.04测试)

## 提交信息

```
feat(uart_ultrasonics): add DYP-ME007YS-TX sensor support

- Add DYP-ME007YS-TX to SensorModel enum
- Implement 4-byte UART protocol parser
- Add checksum verification
- Create sensor-specific config file
- Update launch file and documentation
- Add comprehensive user guide

Protocol: 0xFF Data_H Data_L SUM
Baudrate: 9600 bps
Range: 0.02-5m
Response: 100-300ms (processed) or 100ms (realtime)
```

## 审核检查清单

- [x] 代码编译通过
- [x] 添加了适当的注释
- [x] 更新了主README文档
- [x] 创建了专用使用指南
- [x] 添加了配置文件示例
- [x] 更新了launch文件
- [x] 遵循现有代码风格
- [x] 实现了校验和验证
- [x] 添加了错误处理
- [x] 使用了适当的日志级别
- [ ] 进行了硬件测试 (待测试)
- [ ] 验证了测距精度 (待测试)

## 参考文档

- 原始需求: 用户提供的DYP-ME007YS-TX技术文档
- 相似实现: SR04T-A1传感器实现
- 设计模式: dm_imu异步串口读取模式
