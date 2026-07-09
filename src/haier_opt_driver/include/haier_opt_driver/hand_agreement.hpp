#pragma once

#include <vector>
#include <cstdint>
#include <string>

namespace haier_opt_driver {

/// @brief 夹爪串口协议封装 — 对应 Python hand_agreement.HandAgreement
class HandAgreement {
public:
    HandAgreement();

    /// 设置开爪参数
    void setOpenParams(const std::vector<uint16_t>& pose,
                       const std::vector<uint8_t>& speed);
    /// 设置闭爪参数
    void setCloseParams(const std::vector<uint16_t>& pose,
                        const std::vector<uint8_t>& speed);

    /// 打开夹爪
    std::vector<uint8_t> openHand() const;
    /// 关闭夹爪
    std::vector<uint8_t> closeHand() const;
    /// 握手帧
    std::vector<uint8_t> handShake() const;

    /// 控制单个手指逻辑位置 (cmd=0x4C)
    std::vector<uint8_t> setFingerPos(uint8_t finger_id, uint16_t pos,
                                      uint8_t speed = 50) const;

    /// 查询单个手指逻辑位置 (cmd=0x0B)
    std::vector<uint8_t> getFingerPos(uint8_t finger_id) const;

    /// 查询所有手指逻辑位置 (cmd=0x0F)
    std::vector<uint8_t> getAllFingerPos() const;

    /// 解析返回帧
    /// @return 数据区 (不含帧头/帧尾/LRC)，失败返回空
    std::vector<uint8_t> parseResponse(const std::vector<uint8_t>& frame) const;

    /// 解析所有手指位置返回数据
    struct FingerInfo {
        uint16_t target = 0;
        uint16_t current = 0;
    };
    std::vector<FingerInfo> parseAllFingerPos(
        const std::vector<uint8_t>& data, int finger_count = 6) const;

    /// 将帧转为十六进制字符串（用于串口发送）
    static std::string toHex(const std::vector<uint8_t>& frame);
    /// 将十六进制字符串转回字节数组（用于解析串口返回）
    static std::vector<uint8_t> fromHex(const std::string& hex);

    /// 获取开爪目标姿态
    const std::vector<uint16_t>& getOpenPose() const { return open_pose_; }
    /// 获取闭爪目标姿态
    const std::vector<uint16_t>& getClosePose() const { return close_pose_; }

private:
    uint8_t calcLrc(const std::vector<uint8_t>& frame_bytes) const;
    std::vector<uint8_t> buildFrame(uint8_t command,
                                    const std::vector<uint8_t>& data) const;

    static constexpr uint8_t kCmdSetFingerPosAll = 0x50;
    static constexpr uint8_t kCmdGetFingerPosAll = 0x0F;
    static constexpr uint8_t kCmdSetFingerPos    = 0x4C;
    static constexpr uint8_t kCmdGetFingerPos    = 0x0B;

    static constexpr uint8_t kHandId   = 0x02;
    static constexpr uint8_t kMasterId = 0x01;

    std::vector<uint16_t> open_pose_  = {0, 0, 0, 0, 0, 49500};
    std::vector<uint8_t>  open_speed_ = {240, 240, 120, 120, 120, 120};
    std::vector<uint16_t> close_pose_  = {24000, 20000, 26000, 26000, 22000, 49500};
    std::vector<uint8_t>  close_speed_ = {240, 240, 120, 120, 120, 120};
};

}  // namespace haier_opt_driver
