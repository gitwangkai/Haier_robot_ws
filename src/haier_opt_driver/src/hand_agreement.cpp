#include "haier_opt_driver/hand_agreement.hpp"

#include <sstream>
#include <iomanip>
#include <algorithm>

namespace haier_opt_driver {

HandAgreement::HandAgreement() = default;

// ============================================================================
// 参数设置
// ============================================================================
void HandAgreement::setOpenParams(const std::vector<uint16_t>& pose,
                                   const std::vector<uint8_t>& speed) {
    if (pose.size() >= 6) open_pose_ = pose;
    if (speed.size() >= 6) open_speed_ = speed;
}

void HandAgreement::setCloseParams(const std::vector<uint16_t>& pose,
                                    const std::vector<uint8_t>& speed) {
    if (pose.size() >= 6) close_pose_ = pose;
    if (speed.size() >= 6) close_speed_ = speed;
}

// ============================================================================
// LRC 校验
// ============================================================================
uint8_t HandAgreement::calcLrc(const std::vector<uint8_t>& frame_bytes) const {
    uint8_t lrc = 0;
    // 从第3字节开始（跳过 0x55 0xAA）
    for (size_t i = 2; i < frame_bytes.size(); ++i) {
        lrc ^= frame_bytes[i];
    }
    return lrc;
}

// ============================================================================
// 构造数据帧
// ============================================================================
std::vector<uint8_t> HandAgreement::buildFrame(
        uint8_t command, const std::vector<uint8_t>& data) const {
    std::vector<uint8_t> frame;
    frame.reserve(7 + data.size());
    frame.push_back(0x55);
    frame.push_back(0xAA);
    frame.push_back(kHandId);
    frame.push_back(kMasterId);
    frame.push_back(command);
    frame.push_back(static_cast<uint8_t>(data.size()));
    frame.insert(frame.end(), data.begin(), data.end());

    uint8_t lrc = calcLrc(frame);
    frame.push_back(lrc);
    return frame;
}

// ============================================================================
// 打开夹爪
// ============================================================================
std::vector<uint8_t> HandAgreement::openHand() const {
    std::vector<uint8_t> data;
    for (size_t i = 0; i < open_pose_.size(); ++i) {
        uint16_t pos = open_pose_[i];
        uint8_t speed = open_speed_[i];
        data.push_back(pos & 0xFF);
        data.push_back((pos >> 8) & 0xFF);
        data.push_back(speed);
    }
    return buildFrame(kCmdSetFingerPosAll, data);
}

// ============================================================================
// 关闭夹爪
// ============================================================================
std::vector<uint8_t> HandAgreement::closeHand() const {
    std::vector<uint8_t> data;
    for (size_t i = 0; i < close_pose_.size(); ++i) {
        uint16_t pos = close_pose_[i];
        uint8_t speed = close_speed_[i];
        data.push_back(pos & 0xFF);
        data.push_back((pos >> 8) & 0xFF);
        data.push_back(speed);
    }
    return buildFrame(kCmdSetFingerPosAll, data);
}

// ============================================================================
// 握手帧
// ============================================================================
std::vector<uint8_t> HandAgreement::handShake() const {
    return closeHand();  // 复用相同协议
}

// ============================================================================
// 控制单个手指 (cmd=0x4C)
// ============================================================================
std::vector<uint8_t> HandAgreement::setFingerPos(
        uint8_t finger_id, uint16_t pos, uint8_t speed) const {
    std::vector<uint8_t> data;
    data.push_back(finger_id);
    data.push_back(pos & 0xFF);
    data.push_back((pos >> 8) & 0xFF);
    data.push_back(speed);
    return buildFrame(kCmdSetFingerPos, data);
}

// ============================================================================
// 查询单个手指 (cmd=0x0B)
// ============================================================================
std::vector<uint8_t> HandAgreement::getFingerPos(uint8_t finger_id) const {
    std::vector<uint8_t> data;
    data.push_back(finger_id);
    return buildFrame(kCmdGetFingerPos, data);
}

// ============================================================================
// 查询所有手指 (cmd=0x0F)
// ============================================================================
std::vector<uint8_t> HandAgreement::getAllFingerPos() const {
    std::vector<uint8_t> data;
    return buildFrame(kCmdGetFingerPosAll, data);
}

// ============================================================================
// 解析返回帧
// ============================================================================
std::vector<uint8_t> HandAgreement::parseResponse(
        const std::vector<uint8_t>& frame) const {
    if (frame.size() < 7) return {};
    if (frame[0] != 0x55 || frame[1] != 0xAA) return {};

    uint8_t data_len = frame[5];
    if (frame.size() < static_cast<size_t>(6) + data_len + 1) return {};

    std::vector<uint8_t> data(frame.begin() + 6,
                              frame.begin() + 6 + data_len);

    // LRC 校验
    std::vector<uint8_t> check(frame.begin(), frame.end() - 1);
    if (calcLrc(check) != frame.back()) return {};

    return data;
}

// ============================================================================
// 解析所有手指位置返回数据
// ============================================================================
std::vector<HandAgreement::FingerInfo> HandAgreement::parseAllFingerPos(
        const std::vector<uint8_t>& data, int finger_count) const {
    std::vector<FingerInfo> result(finger_count);

    size_t index = 0;
    // 前半段: target
    for (int i = 0; i < finger_count; ++i) {
        uint16_t pos = static_cast<uint16_t>(data[index]) |
                       (static_cast<uint16_t>(data[index + 1]) << 8);
        result[i].target = pos;
        index += 2;
    }
    // 后半段: current
    for (int i = 0; i < finger_count; ++i) {
        uint16_t pos = static_cast<uint16_t>(data[index]) |
                       (static_cast<uint16_t>(data[index + 1]) << 8);
        result[i].current = pos;
        index += 2;
    }
    return result;
}

// ============================================================================
// 转十六进制字符串
// ============================================================================
std::string HandAgreement::toHex(const std::vector<uint8_t>& frame) {
    std::ostringstream oss;
    oss << std::hex << std::uppercase << std::setfill('0');
    for (size_t i = 0; i < frame.size(); ++i) {
        oss << std::setw(2) << static_cast<int>(frame[i]);
    }
    return oss.str();
}

std::vector<uint8_t> HandAgreement::fromHex(const std::string& hex) {
    std::vector<uint8_t> bytes;
    bytes.reserve(hex.size() / 2);
    for (size_t i = 0; i + 1 < hex.size(); i += 2) {
        unsigned int byte;
        std::stringstream ss;
        ss << std::hex << hex.substr(i, 2);
        ss >> byte;
        bytes.push_back(static_cast<uint8_t>(byte));
    }
    return bytes;
}

}  // namespace haier_opt_driver
