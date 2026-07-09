#include "haier_opt_driver/joint_state_shm.hpp"

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <cstring>
#include <new>

namespace haier_opt_driver {
namespace {

constexpr uint32_t kMagic = 0x484A534Du;  // "HJSM"
constexpr uint32_t kVersion = 1;
constexpr uint32_t kFlagDirty = 1u << 0;
constexpr long kWriteLockTimeoutMs = 100;

struct SharedBlock {
  uint32_t magic;
  uint32_t version;
  uint32_t data_count;
  uint32_t flags;
  pthread_mutex_t mutex;
  uint64_t generation;
  double data[JointStateSharedMemory::kDataCount];
};

constexpr size_t kShmSize = sizeof(SharedBlock);

SharedBlock* blockFrom(void* ptr) {
  return static_cast<SharedBlock*>(ptr);
}

timespec timeoutFromNow(long timeout_ms) {
  timespec ts {};
  clock_gettime(CLOCK_REALTIME, &ts);
  ts.tv_sec += timeout_ms / 1000;
  ts.tv_nsec += (timeout_ms % 1000) * 1000000L;
  if (ts.tv_nsec >= 1000000000L) {
    ++ts.tv_sec;
    ts.tv_nsec -= 1000000000L;
  }
  return ts;
}

bool initializeBlock(void* ptr) {
  std::memset(ptr, 0, kShmSize);

  auto* block = blockFrom(ptr);
  pthread_mutexattr_t attr;
  if (pthread_mutexattr_init(&attr) != 0) {
    return false;
  }

  bool ok = pthread_mutexattr_setpshared(&attr, PTHREAD_PROCESS_SHARED) == 0 &&
            pthread_mutexattr_setrobust(&attr, PTHREAD_MUTEX_ROBUST) == 0 &&
            pthread_mutex_init(&block->mutex, &attr) == 0;
  pthread_mutexattr_destroy(&attr);
  if (!ok) {
    return false;
  }

  block->version = kVersion;
  block->data_count = JointStateSharedMemory::kDataCount;
  block->flags = 0;
  block->generation = 1;
  block->magic = kMagic;
  return true;
}

std::string makeShmName(const char* side, const char* prefix) {
  const std::string safe_side = side ? side : "";
  const std::string safe_prefix =
      (prefix && prefix[0] != '\0') ? prefix : "arm_joint_target";
  return "/" + safe_prefix + "_" + safe_side;
}

}  // namespace

JointStateSharedMemory::JointStateSharedMemory(
    const std::string& side, bool create, const std::string& prefix)
    : shm_name_("/" + prefix + "_" + side), create_(create) {}

JointStateSharedMemory::~JointStateSharedMemory() {
  close();
}

bool JointStateSharedMemory::open() {
  if (attached_) return true;

  for (int attempt = 0; attempt < 2; ++attempt) {
    bool created = false;
    int fd = -1;

    if (create_) {
      fd = ::shm_open(shm_name_.c_str(), O_RDWR | O_CREAT | O_EXCL, 0666);
      if (fd >= 0) {
        created = true;
        if (::ftruncate(fd, static_cast<off_t>(kShmSize)) < 0) {
          ::close(fd);
          ::shm_unlink(shm_name_.c_str());
          return false;
        }
      } else if (errno == EEXIST) {
        fd = ::shm_open(shm_name_.c_str(), O_RDWR, 0666);
      }
    } else {
      fd = ::shm_open(shm_name_.c_str(), O_RDWR, 0666);
    }

    if (fd < 0) {
      return false;
    }

    struct stat st {};
    if (::fstat(fd, &st) < 0 || st.st_size < static_cast<off_t>(kShmSize)) {
      ::close(fd);
      if (create_ && attempt == 0) {
        ::shm_unlink(shm_name_.c_str());
        continue;
      }
      return false;
    }

    void* ptr =
        ::mmap(nullptr, kShmSize, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (ptr == MAP_FAILED) {
      ::close(fd);
      return false;
    }

    bool valid = false;
    if (created) {
      valid = initializeBlock(ptr);
    } else {
      shm_ptr_ = ptr;
      valid = blockIsValid();
      shm_ptr_ = nullptr;
    }

    if (valid) {
      shm_fd_ = fd;
      shm_ptr_ = ptr;
      attached_ = true;
      return true;
    }

    ::munmap(ptr, kShmSize);
    ::close(fd);
    if (create_ && attempt == 0) {
      ::shm_unlink(shm_name_.c_str());
      continue;
    }
    return false;
  }

  return false;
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

bool JointStateSharedMemory::blockIsValid() const {
  if (!shm_ptr_) return false;
  const auto* block = blockFrom(shm_ptr_);
  return block->magic == kMagic && block->version == kVersion &&
         block->data_count == kDataCount;
}

bool JointStateSharedMemory::lockBlock(bool wait) {
  if (!shm_ptr_) return false;
  auto* block = blockFrom(shm_ptr_);

  int rc = 0;
  if (wait) {
    timespec ts = timeoutFromNow(kWriteLockTimeoutMs);
    rc = pthread_mutex_timedlock(&block->mutex, &ts);
  } else {
    rc = pthread_mutex_trylock(&block->mutex);
  }

  if (rc == 0) {
    return true;
  }
  if (rc == EOWNERDEAD) {
    pthread_mutex_consistent(&block->mutex);
    return true;
  }
  return false;
}

void JointStateSharedMemory::unlockBlock() {
  if (shm_ptr_) {
    pthread_mutex_unlock(&blockFrom(shm_ptr_)->mutex);
  }
}

void JointStateSharedMemory::write(const std::vector<double>& joints) {
  writeRaw(joints.data(), joints.size());
}

bool JointStateSharedMemory::writeRaw(const double* joints, size_t count) {
  if (!joints && count > 0) return false;
  if (!attached_ && !open()) return false;
  if (!blockIsValid()) return false;
  if (!lockBlock(true)) return false;

  auto* block = blockFrom(shm_ptr_);
  block->flags |= kFlagDirty;

  double next_data[kDataCount] = {};
  const size_t n = std::min(count, kDataCount);
  for (size_t i = 0; i < n; ++i) {
    next_data[i] = joints[i];
  }

  std::memcpy(block->data, next_data, sizeof(next_data));
  ++block->generation;
  block->flags &= ~kFlagDirty;

  unlockBlock();
  return true;
}

JointStateSharedMemory::ReadResult JointStateSharedMemory::read() {
  ReadResult result;
  result.data = last_data_;

  if (!attached_ && !open()) return result;
  if (!blockIsValid()) return result;
  if (!lockBlock(false)) return result;

  const auto* block = blockFrom(shm_ptr_);
  if (block->flags & kFlagDirty) {
    unlockBlock();
    return result;
  }

  const uint64_t generation = block->generation;
  double raw[kDataCount];
  std::memcpy(raw, block->data, sizeof(raw));
  unlockBlock();

  result.is_new = (generation != last_generation_);
  result.data.assign(raw, raw + kDataCount);
  last_data_ = result.data;
  last_generation_ = generation;
  return result;
}

}  // namespace haier_opt_driver

extern "C" {

void* haier_joint_state_shm_open(const char* side, int create,
                                 const char* prefix) {
  auto* shm = new (std::nothrow) haier_opt_driver::JointStateSharedMemory(
      side ? side : "", create != 0,
      (prefix && prefix[0] != '\0') ? prefix : "arm_joint_target");
  if (!shm) {
    return nullptr;
  }
  if (!shm->open()) {
    delete shm;
    return nullptr;
  }
  return shm;
}

void haier_joint_state_shm_close(void* handle) {
  delete static_cast<haier_opt_driver::JointStateSharedMemory*>(handle);
}

int haier_joint_state_shm_write(void* handle, const double* data,
                                size_t count) {
  if (!handle || (!data && count > 0)) {
    return -EINVAL;
  }
  auto* shm = static_cast<haier_opt_driver::JointStateSharedMemory*>(handle);
  return shm->writeRaw(data, count) ? 0 : -EIO;
}

int haier_joint_state_shm_read(void* handle, double* out, size_t count,
                               uint64_t* generation, int* is_new) {
  if (!handle || !out || count < haier_opt_driver::JointStateSharedMemory::kDataCount) {
    return -EINVAL;
  }

  auto* shm = static_cast<haier_opt_driver::JointStateSharedMemory*>(handle);
  auto result = shm->read();
  if (result.data.size() < haier_opt_driver::JointStateSharedMemory::kDataCount) {
    if (is_new) *is_new = 0;
    if (generation) *generation = shm->lastGeneration();
    return 0;
  }

  std::memcpy(out, result.data.data(),
              haier_opt_driver::JointStateSharedMemory::kDataCount *
                  sizeof(double));
  if (is_new) *is_new = result.is_new ? 1 : 0;
  if (generation) *generation = shm->lastGeneration();
  return static_cast<int>(haier_opt_driver::JointStateSharedMemory::kDataCount);
}

int haier_joint_state_shm_unlink(const char* side, const char* prefix) {
  const std::string name = haier_opt_driver::makeShmName(side, prefix);
  if (::shm_unlink(name.c_str()) == 0) {
    return 0;
  }
  return -errno;
}

}  // extern "C"
