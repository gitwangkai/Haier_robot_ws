#pragma once

#include "common.h"
#include "spdlogger_init.h"
#include "utils.h"
#include <algorithm>
#include <array>
#include <boost/asio.hpp>
#include <functional>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace tanway {
class Communicator : public std::enable_shared_from_this<Communicator> {

public:
  static const size_t PACKAGE_DATA_SIZE = 128;
  static const size_t PARAM_DATA_SIZE = 192;
  static const size_t TOTAL_PACKAGES = 6; //组合帧总包数
  static const size_t DATA_OFFSET = 32;  //组合帧数据偏移量
  static const size_t DATA_LENGTH = 160;  //组合帧数据长度
  size_t packageId_ = 0;  //组合帧当前收到包数
  static const size_t MAX_RETRIES_PACKAGE = 10;  //数据包的最大重试次数
  static const size_t MAX_RETRIES_REQUEST = 20;  //请求帧的最大重试次数
  static const size_t RETRY_INTERVAL_MS_PACKAGE = 1000; //数据包的超时时间，默认1s
  static const size_t RETRY_INTERVAL_MS_REQUEST = 5000; //请求帧的超时时间，默认5s
  


  // 固件升级状态码
  enum FirmwareUpdateStatus {
    UPDATE_SUCCESS = 0,
    UPDATE_IN_PROGRESS = 1,
    ERROR_FILE_NO_FOUND = -1,
    ERROR_VALIDATION_FAILED = -2,
    ERROR_OTA_MODE_FAILED = -3,
    ERROR_START_TRANSMISSION = -4,
    ERROR_SENDING_DATA = -5,
    ERROR_LIDAR_RESPONSE = -6,
    ERROR_SENDING_DATA_MAINBOARD = -7,
    ERROR_SENDING_DATA_DATABOARD = -8
  };
  enum ACKStatus {
    ACK_SUCCESS = 1,
    ERROR_ACK_WRONG_LENGTH = -1,
    ERROR_ACK_WRONG_HEADRE = -2,
    ERROR_ACK_WRONG_DATATYPE = -3,
    ERROR_ACK_WRONG_MAINCMD = -4,
    ERROR_ACK_WRONG_SUBCMD = -5,
    ERROR_ACK_WRONG_STATUS = -6,

    // 警告状态
    ACK_DEVICE_BUSY = 0xB1,        // 设备忙
    ACK_FW_VERSION_MISMATCH = 0xB2, // 固件版本不匹配
    
    // 错误状态
    ERROR_ACK_UNSUPPORTED_MODE = 0xE1,    // 当前模式不支持此协议
    ERROR_ACK_WRONG_DATA_LENGTH = 0xE2,        // 数据长度错误
    ERROR_ACK_WRONG_DATA = 0xE3,          // 数据内容错误
    ERROR_ACK_WRONG_KEY = 0xE4,           // 秘钥错误
    ERROR_ACK_DIAG_CONFIG = 0xE5,         // 诊断配置异常
    
    // 升级相关错误
    ERROR_ACK_UPGRADE_CHECK = 0xFA,        // 升级校验异常
    ERROR_ACK_UPGRADE_WRITE = 0xFB,       // 升级写入数据异常
    ERROR_ACK_UPGRADE_ERASE = 0xFC,       // 升级擦除异常
    ERROR_ACK_UPGRADE_BACKUP = 0xFD,      // 升级备份异常

  };
  struct {
    uint32_t total_packets = 0;
    uint32_t sent_packets = 0;
    bool is_ps_phase = true; // true表示正在发送PS，false表示PL
  } progress_;

  // 状态枚举
  enum class UpgradeStatus {
    IDLE,
    IN_PROGRESS,
    COMPLETED
  } upgrade_status_ = UpgradeStatus::IDLE;
  // 区分是单一帧还是组合帧
  enum class AckMode {
    NORMAL,     // 只需要等待ACK确认
    DATA_STREAM // 需要等待ACK确认后继续接收数据
  };
  struct SendContext {
    size_t current_packet = 1; // 从1开始计数
    size_t total_packets;
    std::vector<uint8_t> data;
    uint8_t subCmd;
    uint8_t cmdParam;
    const size_t packet_size = PACKAGE_DATA_SIZE;
    bool is_ps;
    std::shared_ptr<boost::asio::steady_timer> timer;
    bool is_start_frame_sent = false;
  };

private:
  boost::asio::io_context io_context_;
  boost::asio::executor_work_guard<boost::asio::io_context::executor_type>
      work_guard_;
  boost::asio::ip::udp::socket socket_;
  boost::asio::ip::udp::endpoint lidar_endpoint_;
  boost::asio::ip::udp::endpoint sender_endpoint_;
  std::array<char, 1024> receive_buffer_;
  std::thread io_thread_;
  std::mutex mutex_;
  std::mutex progress_mutex_;
  struct RequestContext {
    std::array<char, 1024> buffer;
    boost::asio::ip::udp::endpoint sender_endpoint;
  };
  std::function<void(FirmwareUpdateStatus)> update_callback_; // 升级进度回调
  std::atomic<bool> upgrading_{false}; // 升级状态标志
  struct AsyncContextData : public std::enable_shared_from_this<AsyncContextData> {
    std::weak_ptr<Communicator> weak_com;
    boost::asio::steady_timer timer;
    std::array<char, 1024> buffer;
    boost::asio::ip::udp::endpoint sender_endpoint;
    std::function<void(bool, const std::vector<uint8_t> &)> callback;
    std::vector<uint8_t> received_data;
    bool ack_received = false;
    AckMode mode;
    bool is_first_response = true; // 标记是否是第一次响应（雷达的ACK）

    AsyncContextData(Communicator *com, boost::asio::io_context &io,
                 std::function<void(bool, const std::vector<uint8_t> &)> cb,
                 AckMode m)
        : weak_com(com->shared_from_this()), timer(io), callback(cb), mode(m) {}
  };
  struct AsyncContext : public std::enable_shared_from_this<AsyncContext> {
    std::weak_ptr<Communicator> weak_com;
    boost::asio::steady_timer timer;
    std::array<char, 1024> buffer;
    boost::asio::ip::udp::endpoint sender_endpoint;
    std::function<void(bool)> callback;
    int max_retries = 1;
    int retry_count = 0;
    int retry_interval_ms = 0;
    std::vector<uint8_t> frame; // 保存要发送的帧
    std::atomic<bool> is_cancelled{false};
    AsyncContext(Communicator *com, boost::asio::io_context &io,
                 std::function<void(bool)> cb)
        : weak_com(com->shared_from_this()), timer(io), callback(cb) {}
  };

public:
  static std::shared_ptr<Communicator>
  Create(const std::string &local_ip, int local_send_port,
         int local_receive_port, const std::string &lidar_ip,
         int max_retries = 5, int retry_interval_ms = 2000);

  void SetLidarMode(LidarMode mode, std::function<void(bool)> callback);
  template <typename T>
  void SetLidarParam(const T &config,
                     std::function<std::vector<uint8_t>(const T &)> processFunc,
                     std::function<void(bool)> callback,
                     const std::string &description = "SetLidarParam") {
    auto ctx = std::make_shared<RequestContext>();

    std::lock_guard<std::mutex> lock(mutex_);

    // 默认参数值
    uint8_t mainCmd = 0xA1;
    uint8_t subCmd = 0x22; // 表示参数配置帧
    uint8_t cmdParam = 0x00;

    std::vector<uint8_t> paramFrame = processFunc(config);
    // for (size_t i = 0; i < paramFrame.size(); ++i) {
    //       if (i % 4 == 0) std::cout << "\n"; // 每个参数占四行
    //       printf("%02X ", paramFrame[i]);
    //   }
    //   std::cout << std::endl;
    // 构造请求帧
    std::vector<uint8_t> requestFrame =
        ConstructParamFrame(paramFrame, mainCmd, subCmd, cmdParam);

    // 发送数据到雷达
    SendAndWaitForAckAsync(requestFrame, callback, "description", 2000);
  }

  void SetLidarExtrinsic(ExtrinsicParams params,
                         std::function<void(bool)> callback) {
    SetLidarParam<ExtrinsicParams>(
        params,
        [this](const ExtrinsicParams &p) { return ProcessExtrinsicParams(p); },
        callback, "SetLidarExtrinsic");
  }
  void SetLidarNetworkConfig(NetworkConfig params,
                             std::function<void(bool)> callback) {
    SetLidarParam<NetworkConfig>(
        params,
        [this](const NetworkConfig &p) { return ProcessNetworkConfig(p); },
        callback, "SetLidarNetworkConfig");
  }
  void SetLidarRegister(RegisterParam params,
                    std::function<void(bool)> callback);

  // 固件升级接口
  int StartUpdateLidar(const std::string &path,uint32_t ps_hardware_version = 0x00,
                            uint32_t pl_hardware_version = 0x00);
  int GetUpdateProgress() const;
  std::string GetUpdateStatus() const;
  void SetUpdateCallback(std::function<void(FirmwareUpdateStatus)> callback) {
    update_callback_ = callback;
  }
  // 查询雷达工作状态768B
  void QueryLidarInfo(
      std::function<void(bool, const std::vector<uint8_t> &)> callback);
  // 重启雷达
  ~Communicator() {
    try {
      upgrading_ = false;
      // 1. 停止 io_context_
      io_context_.stop();
      boost::system::error_code ec;
      socket_.cancel(ec); // 取消 UDP 接收

      // 2. 关闭 socket
      if (socket_.is_open()) {
        socket_.shutdown(boost::asio::ip::udp::socket::shutdown_both, ec);
        socket_.close(ec);
      }

      // 3. 等待线程结束
      if (io_thread_.joinable()) {
        // 安全检测避免死锁
        if (io_thread_.get_id() == std::this_thread::get_id()) {
          std::cerr << "FATAL: Attempt to join self! Aborting." << std::endl;
          io_thread_.detach();
        } else {
          // 等待最多 3 秒
          for (int i = 0; i < 30 && !io_context_.stopped(); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
          }

          if (io_thread_.joinable()) {
            io_thread_.join();
            std::cout << "io_thread_ joined." << std::endl;
          }
        }
      }
    } catch (const std::exception &e) {
      std::cerr << "Exception in ~Communicator: " << e.what() << std::endl;
    }
  }


private:
  Communicator();
  bool Initialize(const std::string &local_ip, int local_send_port,
                  int local_receive_port, const std::string &lidar_ip,
                  int max_retries, int retry_interval_ms);
  uint16_t crc16(const std::vector<uint8_t> &data);
  // 帧构造函数
  std::vector<uint8_t> ConstructRequestFrame(uint8_t mainCmd, uint8_t subCmd,
                                             uint8_t cmdParam = 0x00,
                                             uint8_t cmdContent = 0x00);
  std::vector<uint8_t> ConstructParamFrame(const std::vector<uint8_t> &data,
                                           uint8_t mainCmd, uint8_t subCmd,
                                           uint8_t cmdParam = 0x00);
  std::vector<uint8_t> ConstructDataFrame(const std::vector<uint8_t> &data,
                                          uint8_t subCmd, uint8_t cmdParam,
                                          size_t current_pkg,
                                          size_t total_packages);
  std::vector<uint8_t> ConstructAckFrame(uint8_t subCmd);
  void SendFirmwareWithProgress(const std::vector<uint8_t> &data, uint8_t cmd,
                                uint8_t cmdParam, bool is_ps,
                                std::function<void(bool)> callback);

  // 计算数据包数量
  uint32_t CalculateTotalPackets(const std::vector<uint8_t> &data) {
    const uint32_t packet_size = 128; // 每个包128字节
    return (data.size() + packet_size - 1) / packet_size;
  }
  int CheckAckResponse(const std::vector<uint8_t> &frame,
                       const std::string &response); // 检查是否有正确的ACK包
  void SendAndWaitForAckAsync(const std::vector<uint8_t> &frame,
                              std::function<void(bool)> callback,
                              const std::string &description = "Request",
                              int timeout_ms = RETRY_INTERVAL_MS_PACKAGE,  //等待ack的超时时间为1000ms
                              int max_retries = MAX_RETRIES_PACKAGE);   // 默认重试3次

  void SendAndWaitForAckAsync(
      const std::vector<uint8_t> &frame,
      std::function<void(bool, const std::vector<uint8_t> &)> callback,
      const std::string &description = "Request", int timeout_ms = 1000,
      AckMode mode = AckMode::NORMAL);
  void SendAckResponse(const boost::asio::ip::udp::endpoint &endpoint);

  void StartReceiveResponse(std::shared_ptr<AsyncContextData> ctx,
                            std::weak_ptr<Communicator> weak_self,
                            const std::vector<uint8_t> &frame);
  void SendFirstDataPacket(
      std::shared_ptr<SendContext> ctx, std::function<void(bool)> callback,
      const std::function<void(FirmwareUpdateStatus)> &handle_error);

  void PrepareAndSendPacket(
      std::shared_ptr<SendContext> ctx, std::function<void(bool)> callback,
      const std::function<void(FirmwareUpdateStatus)> &handle_error);
  // 将一个字节数组按规则写入结果 vector<uint8_t>
  void WriteBytesToResult(const uint8_t *data, size_t length, uint16_t &address,
                          std::vector<uint8_t> &output) {

    for (size_t i = 0; i < length; ++i) {
      uint8_t addrHigh = static_cast<uint8_t>((address >> 8) & 0xFF);
      uint8_t addrLow = static_cast<uint8_t>(address & 0xFF);

      output.push_back(addrHigh);
      output.push_back(addrLow);
      output.push_back(0x00);    // 固定为 0x00
      output.push_back(data[i]); // 数据字节

      ++address;
    }
  }
  std::vector<uint8_t> ProcessExtrinsicParams(const ExtrinsicParams &params) {
    std::vector<uint8_t> byteResults;
    // 计算初始地址（158 = 0x9E）
    uint16_t address = 158;
    int16_t x_int = static_cast<int16_t>(params.x * 100);
    int16_t y_int = static_cast<int16_t>(params.y * 100);
    int16_t z_int = static_cast<int16_t>(params.z * 100);
    int16_t roll_int = static_cast<int16_t>(NormalizeAngle(params.roll) * 10);
    int16_t pitch_int = static_cast<int16_t>(NormalizeAngle(params.pitch) * 10);
    int16_t yaw_int = static_cast<int16_t>(NormalizeAngle(params.yaw) * 10);

    auto writeParams = [&](int16_t param) {
      uint8_t dataBytes[2]; // 参数
      Int16ToBytes(param, dataBytes);
      WriteBytesToResult(dataBytes, 2, address, byteResults);
    };
    writeParams(x_int);     // x
    writeParams(y_int);     // y
    writeParams(z_int);     // z
    writeParams(roll_int);  // roll
    writeParams(pitch_int); // pitch
    writeParams(yaw_int);   // yaw

    return byteResults;
  }
  std::vector<uint8_t> ProcessNetworkConfig(const NetworkConfig &params) {
    std::vector<uint8_t> byteResults;
    // 计算初始地址（196 = 0xC4）
    uint16_t address = 196;
    // 写入IP地址
    auto local_ip_bytes = ParseIpToBytes(params.local_ip);
    auto gateway_bytes = ParseIpToBytes(params.gateway);
    auto subnet_bytes = ParseIpToBytes(params.subnet_mask);
    auto send_ip_bytes = ParseIpToBytes(params.send_ip);

    WriteBytesToResult(send_ip_bytes.data(), 4, address, byteResults);
    WriteBytesToResult(gateway_bytes.data(), 4, address, byteResults);
    WriteBytesToResult(subnet_bytes.data(), 4, address, byteResults);
    WriteBytesToResult(local_ip_bytes.data(), 4, address, byteResults);

    // 写入端口
    auto writePort = [&](uint16_t port) {
      uint8_t bytes[2]; // 参数
      Int16ToBytes(port, bytes);
      WriteBytesToResult(bytes, 2, address, byteResults);
    };

    writePort(params.pcf_port);
    writePort(params.dif_port);
    writePort(params.imu_port);

    // 写入协议类型（uint8_t）
    WriteBytesToResult(&params.protocol_type, 1, address, byteResults);

    return byteResults;
  }
  std::vector<uint8_t> ProcessRegisterParam(const RegisterParam &params) {
    std::vector<uint8_t> byteResults;
    uint16_t address = params.address;  
    // 根据value_size转换字节序
    switch(params.value_size) {
        case 1: {
            uint8_t byte = static_cast<uint8_t>(params.value);
            WriteBytesToResult(&byte, 1, address, byteResults);
            break;
        }
        case 2: {
            uint8_t bytes[2];
            Int16ToBytes(static_cast<uint16_t>(params.value), bytes);
            WriteBytesToResult(bytes, 2, address, byteResults);
            break;
        }
        case 4: {
            uint8_t bytes[4];
            Int32ToBytes(params.value, bytes);
            WriteBytesToResult(bytes, 4, address, byteResults);
            break;
        }
        default:
            throw std::invalid_argument("Invalid value size");
    }

    return byteResults;
  }
  double NormalizeAngle(double angle_deg) {
    double result = std::fmod(angle_deg, 360.0);
    if (result < 0.0) {
      result += 360.0;
    }
    return result;
  }
  template<typename T>
  std::string FormatStatusHex(T status, const std::string& prefix = "") {
      std::ostringstream oss;
      oss << prefix << "0x" << std::uppercase << std::setw(2) << std::setfill('0') 
          << std::hex << static_cast<unsigned int>(status);
      return oss.str();
  }
  void ResendFrame(std::shared_ptr<AsyncContext> ctx);
  std::string GetStatusDescription(uint8_t status) {
    switch(status) {
        case ACK_DEVICE_BUSY: return "Device busy";
        case ACK_FW_VERSION_MISMATCH: return "Firmware version mismatch";
        case ERROR_ACK_UNSUPPORTED_MODE:    return "Unsupported mode";
        case ERROR_ACK_WRONG_LENGTH:        return "Data length error";
        case ERROR_ACK_WRONG_DATA:          return "Data content error";
        case ERROR_ACK_WRONG_KEY:           return "Key error";
        case ERROR_ACK_DIAG_CONFIG:         return "Diagnostic config error";
        case ERROR_ACK_UPGRADE_CHECK:       return "Upgrade verification failed";
        case ERROR_ACK_UPGRADE_WRITE:       return "Upgrade write failed";
        case ERROR_ACK_UPGRADE_ERASE:       return "Upgrade erase failed";
        case ERROR_ACK_UPGRADE_BACKUP:      return "Upgrade backup failed";
        default:                             return "Unknown status";
    }
}
void PurgeKernelBuffer() {
    int fd = socket_.native_handle();
    int rc = ::recv(fd, nullptr, 0, MSG_TRUNC | MSG_DONTWAIT);
    if (rc < 0 && errno != EAGAIN) {
        UnifiedLog("ERROR", "Purge failed: " + std::string(strerror(errno)));
    }
    //UnifiedLog("ERROR", "Purged " + std::to_string(rc) + " bytes from kernel buffer");
}
};

} // namespace tanway
