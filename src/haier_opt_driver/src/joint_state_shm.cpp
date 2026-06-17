#include "haier_opt_driver/joint_state_shm.hpp"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <cstring>
#include <stdexcept>

namespace haier_opt_driver {

JointStateSharedMemory::JointStateSharedMemory(
        const std::string& side, bool create, const std::string& prefix)
    : shm_name_("/" + prefix + "_" + side), create_(create) {}

JointStateSharedMemory::~JointStateSharedMemory() {
    close();
}

bool JointStateSharedMemory::open() {
    if (attached_) return true;

    int flags = O_RDWR;
    if (create_) {
        flags |= O_CREAT;
    }

    shm_fd_ = ::shm_open(shm_name_.c_str(), flags, 0666);
    if (shm_fd_ < 0) {
        return false;
    }

    // 如果是创建模式，设置大小
    if (create_) {
        if (::ftruncate(shm_fd_, kShmSize) < 0) {
            ::close(shm_fd_);
            shm_fd_ = -1;
            return false;
        }
    }

    // mmap
    shm_ptr_ = ::mmap(nullptr, kShmSize, PROT_READ | PROT_WRITE,
                      MAP_SHARED, shm_fd_, 0);
    if (shm_ptr_ == MAP_FAILED) {
        ::close(shm_fd_);
        shm_fd_ = -1;
        shm_ptr_ = nullptr;
        return false;
    }

    // 创建时初始化 control word
    if (create_) {
        // generation=1 (高32位), active_slot=0 (低32位)
        uint64_t init_ctrl = (static_cast<uint64_t>(1) << 32) | 0;
        std::memcpy(static_cast<char*>(shm_ptr_) + kRcuControlOff,
                    &init_ctrl, sizeof(init_ctrl));
        // 清零数据区
        std::memset(static_cast<char*>(shm_ptr_) + kSlotsBaseOff,
                    0, kSlotsBaseOff + 3 * kSlotStride - kSlotsBaseOff + kSlotStride);
    }

    attached_ = true;
    return true;
}

void JointStateSharedMemory::close() {
    if (shm_ptr_) {
        ::munmap(shm_ptr_, kShmSize);
        shm_ptr_ = nullptr;
    }
    if (shm_fd_ >= 0) {
        ::close(shm_fd_);
        shm_fd_ = -1;
    }
    attached_ = false;
}

void JointStateSharedMemory::unlink() {
    if (!shm_name_.empty()) {
        ::shm_unlink(shm_name_.c_str());
    }
}

// ============================================================================
// RCU 写入
// ============================================================================
void JointStateSharedMemory::write(const std::vector<double>& joints) {
    if (!attached_ && !open()) return;

    auto* buf = static_cast<volatile char*>(shm_ptr_);

    // 1. 原子读取 control word
    uint64_t control_val;
    std::memcpy(&control_val,
                const_cast<const char*>(buf) + kRcuControlOff,
                sizeof(control_val));

    uint32_t current_active = static_cast<uint32_t>(control_val & 0xFFFFFFFF);
    uint32_t gen = static_cast<uint32_t>((control_val >> 32) & 0xFFFFFFFF);

    // 2. 选择空闲 slot
    uint32_t next_slot = (current_active + 1) % 3;

    // 3. 规整输入数据
    double data[kDataCount] = {};
    size_t n = joints.size() < kDataCount ? joints.size() : kDataCount;
    for (size_t i = 0; i < n; ++i) data[i] = joints[i];

    // 4. 写入离线 slot
    size_t target_off = kSlotsBaseOff + next_slot * kSlotStride;
    std::memcpy(const_cast<char*>(buf) + target_off, data, sizeof(data));

    // 5. 原子切换
    uint32_t next_gen = (gen + 1) & 0xFFFFFFFF;
    uint64_t new_ctrl = (static_cast<uint64_t>(next_gen) << 32) | next_slot;
    std::memcpy(const_cast<char*>(buf) + kRcuControlOff,
                &new_ctrl, sizeof(new_ctrl));
}

// ============================================================================
// RCU 读取
// ============================================================================
JointStateSharedMemory::ReadResult JointStateSharedMemory::read() {
    ReadResult result;
    if (!attached_ && !open()) return result;

    auto* buf = static_cast<const volatile char*>(shm_ptr_);

    // 1. 原子读取 control
    uint64_t control_val;
    std::memcpy(&control_val,
                const_cast<const char*>(buf) + kRcuControlOff,
                sizeof(control_val));

    uint32_t slot = static_cast<uint32_t>(control_val & 0xFFFFFFFF);
    uint32_t gen  = static_cast<uint32_t>((control_val >> 32) & 0xFFFFFFFF);

    // 2. 去重判断
    result.is_new = (gen != last_generation_);
    last_generation_ = gen;

    // 3. 读取 slot
    if (slot >= 3) return result;

    size_t target_off = kSlotsBaseOff + slot * kSlotStride;
    double raw[kDataCount];
    std::memcpy(raw, const_cast<const char*>(buf) + target_off, sizeof(raw));

    result.data.assign(raw, raw + kDataCount);
    return result;
}

}  // namespace haier_opt_driver
