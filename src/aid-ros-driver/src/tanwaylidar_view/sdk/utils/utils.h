#pragma once
#include <array>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <regex>
#include <sstream>

#ifdef __linux__
#include <spdlog/spdlog.h>
#endif
// #include <zlib.h> // 用于 CRC32 计算

namespace tanway {
#define POLYCRC32 0XEDB88320L     // CRC32标准
static uint32_t crc_table32[256]; // CRC32查询表

#define ANSI_COLOR_RED "\x1b[31m"
#define ANSI_COLOR_YELLOW "\x1b[33m"
#define ANSI_COLOR_RESET "\x1b[0m"
#define TW_LINEEND "\x1b[0m" << std::endl

#define TW_INFO std::cout << ANSI_COLOR_YELLOW << "[INFO] " << ANSI_COLOR_RESET
#define TW_ERROR std::cerr << ANSI_COLOR_RED << "[ERROR] " << ANSI_COLOR_RESET
// 带时间戳的日志宏
#define TW_INFO_TIME                                                           \
  std::cout << ANSI_COLOR_YELLOW << "[" << get_current_timestamp()             \
            << " INFO] " << ANSI_COLOR_RESET
#define TW_ERROR_TIME                                                          \
  std::cerr << ANSI_COLOR_RED << "[" << get_current_timestamp() << " ERROR] "  \
            << ANSI_COLOR_RESET

void UnifiedLog(const std::string &level,
                const std::string &message); // 前向声明

inline bool isValidIp(const std::string &ip) {
  std::regex pattern("^(?:25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)"
                     "\\."
                     "(?:25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)"
                     "\\."
                     "(?:25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)"
                     "\\."
                     "(?:25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)$");

  return regex_match(ip, pattern);
}

inline uint64_t SixHexToInt(unsigned char byte5, unsigned char byte4,
                            unsigned char byte3, unsigned char byte2,
                            unsigned char byte1, unsigned char byte0) {
  uint64_t addr = byte0 & 0xFF;
  addr |= ((uint64_t)(byte1 << 8) & 0xFF00);
  addr |= ((uint64_t)(byte2 << 16) & 0xFF0000);
  addr |= ((uint64_t)(byte3 << 24) & 0xFF000000);
  addr |= ((uint64_t)(byte4 << 32) & 0xFF00000000);
  addr |= ((uint64_t)(byte5 << 40) & 0xFF0000000000);
  return addr;
}

inline float FourHexToFloat(unsigned char high, unsigned char highmiddle,
                            unsigned char middle, unsigned char low) {
  unsigned char sz_float[4] = {low, middle, highmiddle, high};
  float addr = 0;
  memcpy(&addr, sz_float, 4);
  return addr;
}
inline float FourHexToFloatBigEndian(unsigned char high,
                                     unsigned char highmiddle,
                                     unsigned char middle, unsigned char low) {
  unsigned char sz_float[4] = {high, highmiddle, middle, low}; // 大端序
  float addr = 0;
  memcpy(&addr, sz_float, 4);
  return addr;
}

inline int TwoHextoInt(unsigned char high, unsigned char low) {
  int addr = low & 0xFF;
  addr |= ((high << 8) & 0XFF00);
  return addr;
}

// 处理有符号两字节数据的函数
inline int SignedTwoHextoInt(unsigned char high, unsigned char low) {
  // 先组合成16位无符号整数
  int addr = low & 0xFF;
  addr |= ((high << 8) & 0xFF00);

  // 检查最高位(第15位)是否为1，如果是则进行符号扩展
  if (addr & 0x8000) {
    // 符号位为1，说明是负数，需要符号扩展到32位int
    addr |= 0xFFFF0000;
  }

  return addr;
}

inline unsigned int FourHexToInt(unsigned char high, unsigned char highmiddle,
                                 unsigned char middle, unsigned char low) {
  unsigned int addr = low & 0xFF;
  addr |= ((middle << 8) & 0xFF00);
  addr |= ((highmiddle << 16) & 0xFF0000);
  addr |= ((high << 24) & 0xFF000000);
  return addr;
}

inline unsigned short OneHexHalfHextoInt(unsigned char high,
                                         unsigned char halflow) {
  unsigned short addr = halflow & 0xF0;
  addr = addr >> 4;
  addr |= ((high << 4) & 0x0FF0);
  return addr;
}

/*crc32*/
inline void init_crc32_tab() {
  int32_t i, j;
  uint32_t crc;
  for (i = 0; i < 256; i++) {
    crc = (uint32_t)i;
    for (j = 0; j < 8; j++) {
      if (crc & 0X00000001L) {
        crc = (crc >> 1) ^ POLYCRC32;
      } else {
        crc = crc >> 1;
      }
    }
    crc_table32[i] = crc;
  }
}
/**
 * @brief Get the crc object
 *
 * @param crcinit crc初始值
 * @param bs 校验数据
 * @param bssize 数据长度
 * @return uint32_t
 */
inline uint32_t calc_crc(uint32_t crcinit, const uint8_t *bs, uint32_t bssize) {
  uint32_t crc = crcinit ^ 0XFFFFFFFF;
  while (bssize--) {
    crc = (crc >> 8) ^ crc_table32[(crc & 0XFF) ^ *bs++];
  }
  // printf("%#x\n", crc^0xFFFFFFFF);
  return crc ^ 0XFFFFFFFF;
}
inline uint32_t CalculateCrc32(const std::vector<uint8_t> &data) {
  return calc_crc(0, data.data(), data.size());
}
inline uint32_t ReadLittleEndianUint32(std::ifstream &file) {
  uint8_t buffer[4];
  file.read(reinterpret_cast<char *>(buffer), 4);
  return static_cast<uint32_t>(buffer[0]) |
         (static_cast<uint32_t>(buffer[1]) << 8) |
         (static_cast<uint32_t>(buffer[2]) << 16) |
         (static_cast<uint32_t>(buffer[3]) << 24);
}
struct BinFileData {
  std::vector<uint8_t> pl_data;
  std::vector<uint8_t> ps_data;
  // uint32_t pl_version_control_code;
  // uint32_t ps_version_control_code;
  // bool validation_passed;
};
inline bool ValidateBinFile(const std::string &bin_file_path,
                            BinFileData &output_data,
                            uint32_t ps_version = 0x00,
                            uint32_t pl_version = 0x00) {
  init_crc32_tab();
  // 1. 打开文件
  std::ifstream file(bin_file_path, std::ios::binary);
  if (!file) {
    UnifiedLog("ERROR", std::string("Failed to open file: ") +
                            std::string(bin_file_path));
    return false;
  }

  // 2. 检查文件类型
  file.seekg(7, std::ios::beg);
  uint8_t bin_type;
  file.read(reinterpret_cast<char *>(&bin_type), sizeof(bin_type));
  bool has_pl = bin_type & 0x01;
  bool has_ps = bin_type & 0x02;

  if (!has_pl || !has_ps) {
    UnifiedLog("ERROR", std::string("Missing PL or PS section in BIN file"));

    return false;
  }

  // 3. 读取版本管控码
  file.seekg(16, std::ios::beg);
  uint32_t pl_version_control_code = ReadLittleEndianUint32(file);
  file.seekg(20, std::ios::beg);
  uint32_t ps_version_control_code = ReadLittleEndianUint32(file);
  // 版本管控码校验
  if (has_pl) {
    bool version_control_ok = (pl_version_control_code == 0) ||
                              (pl_version_control_code & pl_version);
    if (!version_control_ok) {
      UnifiedLog("ERROR", std::string("PL version control code check failed"));
      return false;
    }
  }
  if (has_ps) {
    bool version_control_ok = (ps_version_control_code == 0) ||
                              (ps_version_control_code & ps_version);
    if (!version_control_ok) {
      UnifiedLog("ERROR", std::string("PS version control code check failed"));
      return false;
    }
  }

  // 4. 读取文件偏移和大小
  file.seekg(24, std::ios::beg);
  uint32_t pl_offset = ReadLittleEndianUint32(file);
  file.seekg(28, std::ios::beg);
  uint32_t ps_offset = ReadLittleEndianUint32(file);
  file.seekg(32, std::ios::beg);
  uint32_t pl_size = ReadLittleEndianUint32(file);
  file.seekg(36, std::ios::beg);
  uint32_t ps_size = ReadLittleEndianUint32(file);

  // 5. 读取并校验PL数据
  file.seekg(40, std::ios::beg);
  uint32_t pl_crc32_stored = ReadLittleEndianUint32(file);
  file.seekg(pl_offset, std::ios::beg);
  output_data.pl_data.resize(pl_size);
  // std::vector<uint8_t> pl_data(pl_size);
  file.read(reinterpret_cast<char *>(output_data.pl_data.data()), pl_size);
  uint32_t pl_crc32_calculated = CalculateCrc32(output_data.pl_data);
  if (pl_crc32_stored != pl_crc32_calculated) {
    std::ostringstream oss;
    oss << "PL CRC32 check failed\n"
        << "Stored PL CRC32: 0x" << std::hex << pl_crc32_stored << "\n"
        << "Calculated PL CRC32: 0x" << pl_crc32_calculated << std::dec;
    UnifiedLog("ERROR", oss.str());
    return false;
  }

  // 6. 读取并校验PS数据
  file.seekg(44, std::ios::beg);
  uint32_t ps_crc32_stored = ReadLittleEndianUint32(file);

  file.seekg(ps_offset, std::ios::beg);
  output_data.ps_data.resize(ps_size);
  // std::vector<uint8_t> ps_data(ps_size);
  file.read(reinterpret_cast<char *>(output_data.ps_data.data()), ps_size);
  uint32_t ps_crc32_calculated = CalculateCrc32(output_data.ps_data);
  if (ps_crc32_stored != ps_crc32_calculated) {
    std::ostringstream oss;
    oss << "PS CRC32 check failed\n"
        << "Stored: 0x" << std::hex << ps_crc32_stored << "\n"
        << "Calculated: 0x" << ps_crc32_calculated << std::dec;
    UnifiedLog("ERROR", oss.str());
    return false;
  }

  // 7. 校验文件头CRC
  file.seekg(48, std::ios::beg);
  uint32_t header_crc_stored = ReadLittleEndianUint32(file);
  file.seekg(0, std::ios::beg);
  std::vector<uint8_t> header_data(48);
  file.read(reinterpret_cast<char *>(header_data.data()), 48);
  // uint32_t header_crc_calculated = calc_crc(0, header_data.data(), 40);
  uint32_t header_crc_calculated = CalculateCrc32(header_data);
  if (header_crc_stored != header_crc_calculated) {
    std::ostringstream oss;
    oss << "Header CRC32 check failed\n"
        << "Stored: 0x" << std::hex << header_crc_stored << "\n"
        << "Calculated: 0x" << header_crc_calculated << std::dec;
    UnifiedLog("ERROR", oss.str());
    return false;
  }

  return true;
}
// 将 int16_t 转换为两个字节
inline void Int16ToBytes(int16_t value, uint8_t *bytes) {
  bytes[0] = (value >> 8) & 0xFF; // 高字节
  bytes[1] = value & 0xFF;        // 低字节
}

// 将 32位整数转字节数组
inline void Int32ToBytes(uint32_t value, uint8_t bytes[4]) {
    bytes[0] = static_cast<uint8_t>(value >> 24);
    bytes[1] = static_cast<uint8_t>((value >> 16) & 0xFF);
    bytes[2] = static_cast<uint8_t>((value >> 8) & 0xFF);
    bytes[3] = static_cast<uint8_t>(value & 0xFF);
}

// 将IP地址拆分读取
inline std::vector<uint8_t> ParseIpToBytes(const std::string &ip_str) {
  std::vector<uint8_t> bytes;
  std::stringstream ss(ip_str);
  std::string item;

  while (std::getline(ss, item, '.')) {
    if (bytes.size() >= 4)
      break; // 超过4段不处理
    try {
      int val = std::stoi(item);
      if (val >= 0 && val <= 255)
        bytes.push_back(static_cast<uint8_t>(val));
      else
        throw std::invalid_argument("Invalid IP byte: " + item);
    } catch (...) {
      throw std::invalid_argument("Invalid IP format: " + ip_str);
    }
  }

  if (bytes.size() != 4)
    throw std::invalid_argument("IP must have exactly four parts: " + ip_str);

  return bytes;
}

inline void DecodeDiagnosticValues(const char *udpData,
                                   std::array<float, 64> &diagValues) {
  diagValues[63] = TwoHextoInt(udpData[890], udpData[891]) * 0.1;
  diagValues[62] = TwoHextoInt(udpData[892], udpData[893]);
  diagValues[61] = TwoHextoInt(udpData[894], udpData[895]);
  diagValues[60] = TwoHextoInt(udpData[896], udpData[897]) * 0.01 - 273.15;
  diagValues[59] = TwoHextoInt(udpData[898], udpData[899]) * 0.01;
  diagValues[58] = TwoHextoInt(udpData[900], udpData[901]);
  diagValues[57] = TwoHextoInt(udpData[902], udpData[903]) * 0.1;
  diagValues[56] = TwoHextoInt(udpData[904], udpData[905]) * 0.1;
  diagValues[55] = TwoHextoInt(udpData[906], udpData[907]) * 0.01;
  diagValues[54] = TwoHextoInt(udpData[908], udpData[909]);
  diagValues[53] = TwoHextoInt(udpData[910], udpData[911]);
  diagValues[52] = TwoHextoInt(udpData[912], udpData[913]);
  diagValues[51] = TwoHextoInt(udpData[914], udpData[915]) * 0.01;
  diagValues[50] = TwoHextoInt(udpData[916], udpData[917]) * 0.01;
  diagValues[49] = TwoHextoInt(udpData[918], udpData[919]) * 0.01;
  diagValues[48] = TwoHextoInt(udpData[920], udpData[921]) * 0.01;
  diagValues[47] = TwoHextoInt(udpData[922], udpData[923]) * 0.01 - 273.15;
  diagValues[46] = TwoHextoInt(udpData[924], udpData[925]) * 0.01 - 273.15;
  diagValues[45] = TwoHextoInt(udpData[926], udpData[927]) * 0.01 - 273.15;
  diagValues[44] = TwoHextoInt(udpData[928], udpData[929]) * 0.01 - 273.15;
  diagValues[43] = TwoHextoInt(udpData[930], udpData[931]) * 0.01 - 273.15;
  diagValues[42] = TwoHextoInt(udpData[932], udpData[933]) * 0.01 - 273.15;
  diagValues[41] = TwoHextoInt(udpData[934], udpData[935]) * 0.01 - 273.15;
  diagValues[40] = TwoHextoInt(udpData[936], udpData[937]) * 0.01 - 273.15;
  diagValues[39] = TwoHextoInt(udpData[938], udpData[939]);
  diagValues[38] = TwoHextoInt(udpData[940], udpData[941]);
  diagValues[37] = TwoHextoInt(udpData[942], udpData[943]);
  diagValues[36] = TwoHextoInt(udpData[944], udpData[945]);
  diagValues[35] = TwoHextoInt(udpData[946], udpData[947]);
  diagValues[34] = TwoHextoInt(udpData[948], udpData[949]);
  diagValues[33] = TwoHextoInt(udpData[950], udpData[951]);
  diagValues[32] = TwoHextoInt(udpData[952], udpData[953]);
  diagValues[31] = TwoHextoInt(udpData[954], udpData[955]);
  diagValues[30] = TwoHextoInt(udpData[956], udpData[957]);
  diagValues[29] = TwoHextoInt(udpData[958], udpData[959]);
  diagValues[28] = TwoHextoInt(udpData[960], udpData[961]);
  diagValues[27] = TwoHextoInt(udpData[962], udpData[963]);
  diagValues[26] = TwoHextoInt(udpData[964], udpData[965]);
  diagValues[25] = TwoHextoInt(udpData[966], udpData[967]);
  diagValues[24] = TwoHextoInt(udpData[968], udpData[969]);
  diagValues[23] = TwoHextoInt(udpData[970], udpData[971]);
  diagValues[22] = TwoHextoInt(udpData[972], udpData[973]);
  diagValues[21] = TwoHextoInt(udpData[974], udpData[975]);
  diagValues[20] = TwoHextoInt(udpData[976], udpData[977]);
  diagValues[19] = TwoHextoInt(udpData[978], udpData[979]);
  diagValues[18] = TwoHextoInt(udpData[980], udpData[981]);
  diagValues[17] = TwoHextoInt(udpData[982], udpData[983]);
  diagValues[16] = TwoHextoInt(udpData[984], udpData[985]) * 0.01;
  diagValues[15] = TwoHextoInt(udpData[986], udpData[987]);
  diagValues[14] = TwoHextoInt(udpData[988], udpData[989]);
  diagValues[13] = TwoHextoInt(udpData[990], udpData[991]);
  diagValues[12] = TwoHextoInt(udpData[992], udpData[993]) * 0.01;
  diagValues[11] = TwoHextoInt(udpData[994], udpData[995]) * 0.01;
  diagValues[10] = TwoHextoInt(udpData[996], udpData[997]) * 0.01;
  diagValues[9] = TwoHextoInt(udpData[998], udpData[999]) * 0.01;
  diagValues[8] = TwoHextoInt(udpData[1000], udpData[1001]) * 0.01;
  diagValues[7] = TwoHextoInt(udpData[1002], udpData[1003]) * 0.01;
  diagValues[6] = TwoHextoInt(udpData[1004], udpData[1005]) * 0.01;
  diagValues[5] = TwoHextoInt(udpData[1006], udpData[1007]);
  diagValues[4] = TwoHextoInt(udpData[1008], udpData[1009]);
  diagValues[3] = TwoHextoInt(udpData[1010], udpData[1011]) * 0.01;
  diagValues[2] = TwoHextoInt(udpData[1012], udpData[1013]);
  diagValues[1] = TwoHextoInt(udpData[1014], udpData[1015]);
  diagValues[0] = TwoHextoInt(udpData[1016], udpData[1017]);
}

inline std::string ToHexString(const std::vector<uint8_t> &data,
                               size_t max_bytes = 1024) {
  std::ostringstream oss;
  oss << std::hex << std::uppercase;
  for (size_t i = 0; i < data.size() && i < max_bytes; ++i) {
    oss << std::setw(2) << std::setfill('0') << static_cast<int>(data[i])
        << " ";
  }
  return oss.str();
}
inline std::string ToHexString(const std::string &data,
                               size_t max_bytes = 1024) {
  std::ostringstream oss;
  oss << std::hex << std::uppercase;
  for (size_t i = 0; i < data.size() && i < max_bytes; ++i) {
    oss << std::setw(2) << std::setfill('0')
        << (0xFF & static_cast<int>(static_cast<unsigned char>(data[i])))
        << " ";
  }
  return oss.str();
}
// 获取当前系统时间戳（毫秒精度）
inline std::string get_current_timestamp() {
  auto now = std::chrono::system_clock::now();
  auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                now.time_since_epoch()) %
            1000;
  auto timer = std::chrono::system_clock::to_time_t(now);

  std::ostringstream oss;
  oss << std::put_time(std::localtime(&timer), "%Y-%m-%d %H:%M:%S") << '.'
      << std::setfill('0') << std::setw(3) << ms.count();
  return oss.str();
}

inline void UnifiedLog(const std::string &level, const std::string &message) {
  // 终端彩色输出（保持原行为，只对 INFO / ERROR 处理）
  if (level == "INFO") {
    TW_INFO_TIME << message << TW_LINEEND;
  } else if (level == "ERROR") {
    TW_ERROR_TIME << message << TW_LINEEND;
  }
#ifdef __linux__
  if (level == "INFO") {
    SPDLOG_INFO("{}", message);
  } else if (level == "WARNING") {
    SPDLOG_WARN("{}", message);
  } else if (level == "ERROR") {
    SPDLOG_ERROR("{}", message);
  } else if (level == "DEBUG") {
    SPDLOG_DEBUG("{}", message);
  } else {
    SPDLOG_INFO("[UNKNOWN LEVEL] {}", message);
  }
#endif
}
} // namespace tanway
