#pragma once

#include <array>
#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

namespace robot_bringup {

inline std::string MapSaveBasename(const std::string &request) {
  const std::string prefix = "/maps/";
  if (request.compare(0, prefix.size(), prefix) != 0) {
    throw std::invalid_argument("map save requires /maps/<basename>");
  }
  const auto name = request.substr(prefix.size());
  auto alnum = [](char c) {
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
           (c >= '0' && c <= '9');
  };
  if (name.empty() || name.size() > 96 || !alnum(name.front())) {
    throw std::invalid_argument("invalid map basename");
  }
  for (char c : name) {
    if (!alnum(c) && c != '_' && c != '-') {
      throw std::invalid_argument("map basename cannot contain paths or extensions");
    }
  }
  return name;
}

struct MapFileStat {
  bool exists = false;
  bool regular = false;
  uint64_t bytes = 0;
};

inline MapFileStat InspectMapFile(const std::string &path) {
  struct stat value {};
  if (::lstat(path.c_str(), &value) == 0) {
    return {true, S_ISREG(value.st_mode),
            value.st_size > 0 ? static_cast<uint64_t>(value.st_size) : 0};
  }
  if (errno == ENOENT) return {};
  throw std::runtime_error("cannot inspect map file: " + path + ": " + std::strerror(errno));
}

inline std::string MapDirectory(const std::string &home) {
  if (home.empty() || !std::filesystem::path(home).is_absolute()) {
    throw std::invalid_argument("HOME must be an absolute directory");
  }
  const auto dir = std::filesystem::canonical(home) / "maps";
  // Do not follow a maps directory symlink into another filesystem/location.
  if (!std::filesystem::is_directory(std::filesystem::symlink_status(dir))) {
    throw std::runtime_error("maps must be an existing non-symlink directory");
  }
  return dir.string();
}

class MapSaveTransaction {
 public:
  MapSaveTransaction(const std::string &home, const std::string &request)
      : directory_(MapDirectory(home)), basename_(MapSaveBasename(request)) {
    lock_.fd = ::open((directory_ + "/.map_save.lock").c_str(),
                      O_CREAT | O_RDWR | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (lock_.fd < 0 || ::flock(lock_.fd, LOCK_EX | LOCK_NB) != 0) {
      throw std::runtime_error("map save directory is busy or lock unavailable");
    }
    struct stat lock_stat {};
    if (::fstat(lock_.fd, &lock_stat) != 0 || !S_ISREG(lock_stat.st_mode)) {
      throw std::runtime_error("map save lock must be a regular file");
    }
    RejectExistingOutputs();
    std::string pattern = directory_ + "/.map-save-" + basename_ + "-XXXXXX";
    std::vector<char> buffer(pattern.begin(), pattern.end());
    buffer.push_back('\0');
    auto created = ::mkdtemp(buffer.data());
    if (created == nullptr) throw std::runtime_error("cannot create map staging directory");
    staging_directory_ = created;
  }

  MapSaveTransaction(const MapSaveTransaction &) = delete;
  MapSaveTransaction &operator=(const MapSaveTransaction &) = delete;

  ~MapSaveTransaction() {
    // Failed/ambiguous saves retain artifacts, including asynchronous WriteState
    // outputs. Never delete an existing final map or a failed pbstream.
    if (!committed_) return;
    for (const auto *extension : extensions_) {
      ::unlink((staged_stem() + extension).c_str());
    }
    ::rmdir(staging_directory_.c_str());
  }

  std::string staged_stem() const { return staging_directory_ + "/" + basename_; }
  std::string final_stem() const { return directory_ + "/" + basename_; }
  std::string staged_request() const {
    return "/maps/" + std::filesystem::path(staging_directory_).filename().string() + "/" + basename_;
  }
  const std::string &basename() const { return basename_; }

  void Commit() {
    for (const auto *extension : extensions_) {
      const auto file = InspectMapFile(staged_stem() + extension);
      if (!file.exists || !file.regular || file.bytes == 0) {
        throw std::runtime_error("staged map is missing, empty or not a regular file");
      }
    }
    RejectExistingOutputs();
    // link() creates a new directory entry atomically and returns EEXIST for
    // files, directories and dangling symlinks. Never use overwrite-capable
    // rename/copy. YAML is published last, after the two data files.
    std::vector<std::string> linked_paths;
    linked_paths.reserve(extensions_.size());
    for (const auto *extension : extensions_) {
      const std::string dst = final_stem() + extension;
      if (::link((staged_stem() + extension).c_str(), dst.c_str()) != 0) {
        const int saved_errno = errno;
        for (const auto &linked : linked_paths) {
          ::unlink(linked.c_str());
        }
        throw std::runtime_error("map publication incomplete; rolled back partial links: " +
                                 staged_stem() + ": " + std::strerror(saved_errno));
      }
      linked_paths.push_back(dst);
    }
    const int dir_fd = ::open(directory_.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (dir_fd >= 0) {
      ::fsync(dir_fd);
      ::close(dir_fd);
    }
    committed_ = true;
  }

 private:
  struct Lock {
    int fd = -1;
    ~Lock() { if (fd >= 0) ::close(fd); }
  } lock_;
  void RejectExistingOutputs() const {
    for (const auto *extension : extensions_) {
      if (InspectMapFile(final_stem() + extension).exists) {
        throw std::runtime_error("refusing to overwrite existing map: " + final_stem() + extension);
      }
    }
  }
  const std::array<const char *, 3> extensions_{{".pbstream", ".pgm", ".yaml"}};
  std::string directory_;
  std::string basename_;
  std::string staging_directory_;
  bool committed_ = false;
};

}  // namespace robot_bringup
