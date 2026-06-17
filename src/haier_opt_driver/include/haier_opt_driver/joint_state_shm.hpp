#pragma once

#include <string>
#include <vector>
#include <cstdint>
#include <atomic>

namespace haier_opt_driver {

/// @brief RCU (三缓冲区 + 64位原子) 单臂关节数据共享内存
///
/// 布局:
///   [0:8]    uint64 rcu_control  (低32: active_slot, 高32: generation)
///   [8:72]   Slot 0 (8 × float64)
///   [72:136] Slot 1 (8 × float64)
///   [136:200] Slot 2 (8 × float64)
///
/// 完美解决高频写入下的数据撕裂与指令丢失问题。
class JointStateSharedMemory {
public:
    static constexpr size_t kShmSize         = 200;
    static constexpr size_t kRcuControlOff   = 0;
    static constexpr size_t kSlotsBaseOff    = 8;
    static constexpr size_t kSlotStride      = 64;   // 8 × 8 bytes
    static constexpr size_t kDataCount       = 8;    // 7 joints + 1 gripper

    /// @param side    "left" or "right"
    /// @param create  是否创建（写入端）; false = 只读（读取端）
    /// @param prefix  共享内存名前缀，默认 "arm_joint_target"
    JointStateSharedMemory(const std::string& side, bool create = false,
                           const std::string& prefix = "arm_joint_target");

    ~JointStateSharedMemory();

    /// 打开共享内存
    bool open();

    /// 关闭共享内存（不 unlink）
    void close();

    /// 删除共享内存（unlink）
    void unlink();

    bool isOpen() const { return attached_; }

    // ── 写入端 (RCU 模式) ──
    /// 安全写入关节状态 [j0..j6, gripper]（8个 double）
    void write(const std::vector<double>& joints);

    // ── 读取端 (RCU 模式) ──
    /// 高频轮询读取。返回 (is_new, data) — data 为 8 个 double，失败返回空。
    struct ReadResult {
        bool is_new = false;
        std::vector<double> data;
    };
    ReadResult read();

private:
    std::string shm_name_{};
    bool create_ = false;
    bool attached_ = false;
    int shm_fd_ = -1;
    void* shm_ptr_ = nullptr;

    // 读取端缓存，用于去重
    uint32_t last_generation_ = 0;
};

}  // namespace haier_opt_driver
