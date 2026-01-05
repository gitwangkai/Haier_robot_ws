# Changelog


## [2.0.1] - 2026-01-05

### 修复

- **改进状态机数据验证**：在状态2添加ID有效性检查（1-4），避免错误数据导致字节对齐问题
- **增强错误日志**：校验和错误时输出完整数据包内容，便于调试
- **添加串口缓冲区清空功能**：初始化时清空串口接收缓冲区，避免配置命令响应字节干扰数据流

### 改进
- 状态机在接收到无效ID时自动重置，提高容错性
- 添加详细的数据包调试信息，方便排查问题

## [2.0.0] - 2026-01-05

### 重大变更
- 完全重构代码，采用异步串口读取方式
- 参考dm_imu工程的设计模式

### 新增
- 使用serial_driver库替代原生termios
- 异步接收线程持续读取串口数据
- 状态机解析协议数据包
- 线程安全的串口写操作（使用互斥锁）
- 支持flow_control、parity、stop_bits配置

### 改进
- 提高数据接收实时性
- 更好的错误处理和日志输出
- 使用RCLCPP_*_THROTTLE避免日志刷屏
- 更清晰的代码结构

### 移除
- 移除change_mode服务（简化接口）
- 移除read_timeout_ms和write_timeout_ms参数

### 技术细节

#### 异步接收实现
```cpp
void get_data_thread() {
    auto port = serial_driver_->port();
    std::vector<uint8_t> data;
    data.resize(1024);
    
    while (rclcpp::ok() && !stop_thread_) {
        auto size_data = port->receive(data);
        for (size_t i = 0; i < size_data; i++) {
            data_receive_prepare(data[i]);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}
```

#### 状态机解析
- State 0: 接收H8（高8位）
- State 1: 接收L8（低8位）
- State 2: 接收ID
- State 3: 接收Checksum并处理数据

#### 线程安全
- 使用std::atomic<bool>控制线程生命周期
- 使用std::mutex保护串口写操作
- 在析构函数中正确关闭线程和串口

## [1.0.0] - 初始版本
- 基础串口通信实现
- 同步读写方式
- 支持基本的距离测量
