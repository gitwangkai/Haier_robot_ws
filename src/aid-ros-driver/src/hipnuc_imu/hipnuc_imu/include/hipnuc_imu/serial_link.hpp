// Copyright 2026 Sflare. All rights reserved.
//
// Serial descriptor lifetime for the IMU driver.
//
// The pre-fix driver opened the device at most ten times with a fixed one
// second gap and then kept running with fd == -1: the ioctl that followed hit
// EBADF (masking the real ENOENT), the read loop spun on poll(-1) forever and
// there was no reconnect path at all. On this robot udev publishes
// /dev/tty_imu about 1.6 s after the last retry, so the node started "healthy"
// and never produced a sample until the next reboot.
//
// This class makes the descriptor state explicit and recoverable:
//   * fd() is -1 whenever the device is unusable, so no caller can ioctl/read
//     an invalid descriptor
//   * open failures retry forever with bounded exponential backoff, and the
//     wait is interruptible so shutdown never hangs
//   * any fatal poll/read error closes the descriptor and re-enters the retry
//     loop, which is what makes a re-enumerated device recover in place

#ifndef HIPNUC_IMU__SERIAL_LINK_HPP_
#define HIPNUC_IMU__SERIAL_LINK_HPP_

#include <atomic>
#include <string>

namespace hipnuc_driver
{

struct SerialLinkConfig
{
  std::string device{"/dev/ttyUSB0"};
  int baud{115200};
  int retry_initial_ms{500};
  int retry_max_ms{5000};
  int poll_timeout_ms{100};
  int backoff_slice_ms{50};
};

class SerialLink
{
public:
  explicit SerialLink(const SerialLinkConfig &config);
  ~SerialLink();

  SerialLink(const SerialLink &) = delete;
  SerialLink &operator=(const SerialLink &) = delete;

  /// -1 when the device is not open.
  int fd() const {return fd_.load();}
  bool connected() const {return fd_.load() >= 0;}

  const std::string &last_error() const {return last_error_;}
  int open_attempts() const {return open_attempts_.load();}
  int current_backoff_ms() const {return backoff_ms_;}

  /// One open attempt, never sleeps. Returns true when the descriptor is now
  /// usable. On failure fd() stays -1 and the backoff is advanced.
  bool try_open();

  /// Sleeps for the current backoff in slices. Returns false when a stop was
  /// requested while waiting, true otherwise.
  bool wait_backoff();

  /// Closes the descriptor after a fatal I/O error and re-arms the retry loop.
  void mark_broken(const char *reason);

  /// Wakes up any in-flight wait. Idempotent.
  void request_stop();
  bool stop_requested() const {return stop_.load();}

private:
  bool configure(int fd, std::string *error);
  int next_backoff_ms_locked() const;

  SerialLinkConfig config_;
  std::atomic<int> fd_{-1};
  std::atomic<bool> stop_{false};
  std::atomic<int> open_attempts_{0};
  std::string last_error_;
  int backoff_ms_{0};
};

}  // namespace hipnuc_driver

#endif  // HIPNUC_IMU__SERIAL_LINK_HPP_
