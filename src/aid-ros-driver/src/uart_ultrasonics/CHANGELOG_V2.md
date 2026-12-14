# 更新日志 - 多传感器型号支持

**日期**: 2026-01-12  
**版本**: v2.0.0  
**作者**: GitHub Copilot

## 概述

为uart_ultrasonics驱动包添加了对UETCH101DSB0900超声波模组的支持，现在可以通过启动参数选择不同型号的传感器。

## 主要更新

### 1. 新增传感器型号支持

添加了三种传感器型号：
- **standard**: 原有的标准型号（保持向后兼容）
- **uetch101_hex**: UETCH101十六进制协议版本（推荐用于产品）
- **uetch101_str**: UETCH101字符串协议版本（便于调试）

### 2. 代码重构

#### 文件修改
- `src/uart_ultrasonics_node.cpp` - 主要更改
  - 添加 `SensorModel` 枚举类型
  - 添加 `sensor_model_` 成员变量
  - 添加 `uetch101_data_type_` 成员变量
  - 重构数据接收逻辑，使用策略模式
  - 新增三个协议解析函数：
    - `data_receive_standard()`
    - `data_receive_uetch101_hex()`
    - `data_receive_uetch101_str()`
  - 新增三个数据处理函数：
    - `processDistanceDataStandard()`
    - `processDistanceDataUETCH101Hex()`
    - `processDistanceDataUETCH101Str()`

#### 新增文件
- `config/uetch101_hex.yaml` - UETCH101十六进制协议配置
- `config/uetch101_str.yaml` - UETCH101字符串协议配置
- `config/standard.yaml` - 标准型号配置
- `UETCH101_GUIDE.md` - UETCH101使用指南

#### 修改文件
- `config/uart_ultrasonics.yaml` - 添加sensor_model和uetch101_data_type参数
- `launch/uart_ultrasonics.launch.py` - 添加sensor_model启动参数
- `README.md` - 全面更新文档
- `QUICK_REFERENCE.md` - 更新快速参考

### 3. 协议实现

#### UETCH101十六进制协议
- 帧格式：A5 5A [错误] [类型] [距离L] [距离H] [振幅L] [振幅H] [盲区] [校验]
- 支持4种数据类型（25cm/75cm/43cm/120cm）
- 支持盲区检测标志（数据类型1和3）
- 校验和验证

#### UETCH101字符串协议
- 帧格式：`Range: 120 mm Amplitude: 2000\r\n`
- 便于调试，可用普通串口工具查看
- 支持浮点数解析

### 4. 参数配置

#### 新增通用参数
- `sensor_model` (string): 传感器型号选择
  - "standard" - 标准型号
  - "uetch101_hex" - UETCH101十六进制
  - "uetch101_str" - UETCH101字符串

#### 新增UETCH101特定参数
- `uetch101_data_type` (int): 数据类型 (0/1/2/3)
  - 0: 25cm最远测距，无盲区标志
  - 1: 75cm最远测距，有盲区标志
  - 2: 43cm最远测距，无盲区标志
  - 3: 120cm最远测距，有盲区标志（默认）

#### 参数调整
- `baud_rate`: 默认改为115200（UETCH101）
- `min_range`: 默认改为0.08m（UETCH101盲区）
- `max_range`: 默认改为1.2m（UETCH101数据类型3）
- `field_of_view`: 默认改为0.785（45度，UETCH101 FOV）

### 5. 向后兼容性

所有更改保持向后兼容：
- Standard型号的所有功能保持不变
- 原有的服务接口保持不变（仅对Standard型号可用）
- 原有的配置参数继续有效

通过设置 `sensor_model: "standard"` 可以完全恢复旧版本行为。

## 使用示例

### 快速切换传感器型号

```bash
# UETCH101十六进制（新型号，推荐）
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=uetch101_hex

# UETCH101字符串（调试用）
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=uetch101_str

# 标准型号（原有型号）
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=standard \
  sensor_address:=1 \
  trigger_mode:=auto
```

### 或使用配置文件

```bash
# 编辑对应的配置文件
nano config/uetch101_hex.yaml

# 启动
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py
```

## 测试建议

### 1. 标准型号测试（回归测试）
```bash
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=standard \
  serial_port:=/dev/ttyUSB0
```
验证原有功能是否正常。

### 2. UETCH101十六进制测试
```bash
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=uetch101_hex \
  serial_port:=/dev/ttyUSB0
```
检查数据接收、解析、发布是否正常。

### 3. UETCH101字符串测试
```bash
ros2 launch uart_ultrasonics uart_ultrasonics.launch.py \
  sensor_model:=uetch101_str \
  serial_port:=/dev/ttyUSB0
```
同时用串口工具查看原始数据验证解析正确性。

### 4. 数据验证
```bash
# 查看发布的数据
ros2 topic echo /ultrasonic/range

# 检查发布频率
ros2 topic hz /ultrasonic/range

# 检查数据范围
ros2 topic echo /ultrasonic/range --field range
```

## 文档更新

1. **README.md** - 完整更新
   - 添加支持的传感器型号说明
   - 添加UETCH101协议详细说明
   - 更新使用方法和配置参数
   - 更新故障排查指南

2. **QUICK_REFERENCE.md** - 更新
   - 添加新功能说明
   - 更新代码结构
   - 添加新的数据流程图

3. **UETCH101_GUIDE.md** - 新增
   - UETCH101专用使用指南
   - 详细的配置示例
   - 故障排查指南
   - 性能提示

## 技术细节

### 状态机设计

#### UETCH101十六进制状态机
1. 等待帧头第一字节 (0xA5)
2. 等待帧头第二字节 (0x5A)
3. 接收剩余8字节数据
4. 校验和验证
5. 数据处理和发布

#### UETCH101字符串状态机
- 逐字符累积直到遇到换行符 `\n`
- 解析 "Range: xxx mm Amplitude: xxx" 格式
- 支持 "0\r\n" 特殊格式

### 校验和算法

#### Standard型号
```cpp
checksum = ~(H8 + L8 + ID) & 0xFF
```

#### UETCH101十六进制
```cpp
checksum = (sum of bytes[2:8]) & 0xFF
```

## 已知限制

1. UETCH101单步工作模式（AT命令）当前未实现
2. UETCH101每个传感器需要独立串口（无法像Standard那样共享）
3. UETCH101数据类型需要通过上位机软件预先配置到传感器

## 未来改进建议

1. 添加UETCH101 AT命令支持，实现单步工作模式
2. 添加传感器参数动态配置功能
3. 添加数据质量评估和异常检测
4. 添加传感器健康监控
5. 支持更多型号的超声波传感器

## 兼容性

- ROS2版本: Humble/Foxy及以上
- 编译器: GCC 9.0+, Clang 10.0+
- C++标准: C++17

## 迁移指南

### 从旧版本迁移

如果你使用的是旧版本（只支持Standard型号），迁移非常简单：

**选项1：不做任何更改**  
代码默认行为保持不变，只是添加了新的选项。

**选项2：显式指定Standard型号**  
在配置文件中添加：
```yaml
sensor_model: "standard"
```

**选项3：切换到UETCH101**  
1. 更换传感器硬件
2. 修改配置文件：
```yaml
sensor_model: "uetch101_hex"
baud_rate: 115200
uetch101_data_type: 3
```
3. 重新启动节点

## 致谢

感谢深圳市优易特科技开发有限公司提供的UETCH101DSB0900模组规格书和技术支持。

## 联系方式

如有问题或建议，请通过以下方式联系：
- Issue: 在GitHub仓库创建Issue
- Email: [项目维护者邮箱]

---

**完成时间**: 2026-01-12  
**版本**: v2.0.0
