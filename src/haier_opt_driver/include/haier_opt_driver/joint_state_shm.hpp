#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace haier_opt_driver {

/// Single-buffer, process-shared, robust-mutex joint data shared memory.
///
/// This class is intentionally not lock-free. The protected payload is only
/// eight doubles, so the critical section is short and correctness is easier to
/// audit across C++ and Python processes.
class JointStateSharedMemory {
public:
  static constexpr size_t kDataCount = 8;  // 7 joints + 1 gripper

  JointStateSharedMemory(const std::string& side, bool create = false,
                         const std::string& prefix = "arm_joint_target");
  ~JointStateSharedMemory();

  bool open();
  void close();
  void unlink();

  bool isOpen() const { return attached_; }

  void write(const std::vector<double>& joints);
  bool writeRaw(const double* joints, size_t count);

  struct ReadResult {
    bool is_new = false;
    std::vector<double> data;
  };
  ReadResult read();

  uint64_t lastGeneration() const { return last_generation_; }

private:
  bool lockBlock(bool wait);
  void unlockBlock();
  bool blockIsValid() const;

  std::string shm_name_{};
  bool create_ = false;
  bool attached_ = false;
  int shm_fd_ = -1;
  void* shm_ptr_ = nullptr;

  uint64_t last_generation_ = 0;
  std::vector<double> last_data_;
};

}  // namespace haier_opt_driver
