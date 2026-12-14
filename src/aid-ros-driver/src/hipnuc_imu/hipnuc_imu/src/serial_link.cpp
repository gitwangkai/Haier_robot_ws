// Copyright 2026 Sflare. All rights reserved.

#include "hipnuc_imu/serial_link.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <thread>
#include <unistd.h>

#include <asm/termbits.h>
#include <sys/ioctl.h>

namespace hipnuc_driver
{

SerialLink::SerialLink(const SerialLinkConfig &config)
: config_(config)
{
}

SerialLink::~SerialLink()
{
  const int fd = fd_.exchange(-1);
  if (fd >= 0) {
    ::close(fd);
  }
}

void SerialLink::request_stop()
{
  stop_.store(true);
}

void SerialLink::mark_broken(const char *reason)
{
  const int fd = fd_.exchange(-1);
  if (fd >= 0) {
    ::close(fd);
  }
  last_error_ = (reason != nullptr && reason[0] != '\0') ? reason : "link broken";
  backoff_ms_ = config_.retry_initial_ms;
}

int SerialLink::next_backoff_ms_locked() const
{
  if (backoff_ms_ <= 0) {
    return config_.retry_initial_ms;
  }
  const int doubled = backoff_ms_ * 2;
  return doubled > config_.retry_max_ms ? config_.retry_max_ms : doubled;
}

bool SerialLink::configure(int fd, std::string *error)
{
  struct termios2 tty;
  if (ioctl(fd, TCGETS2, &tty) != 0) {
    *error = std::string("TCGETS2: ") + std::strerror(errno);
    return false;
  }

  tty.c_cflag &= ~CBAUD;
  tty.c_cflag |= BOTHER;

  tty.c_ispeed = static_cast<speed_t>(config_.baud);
  tty.c_ospeed = static_cast<speed_t>(config_.baud);

  tty.c_cflag |= CS8;
  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;

  tty.c_lflag &= ~ICANON;
  tty.c_lflag &= ~ECHO;
  tty.c_lflag &= ~ECHOE;
  tty.c_lflag &= ~ECHONL;
  tty.c_lflag &= ~ISIG;

  tty.c_iflag &= ~(IXON | IXOFF | IXANY);
  tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);

  tty.c_cc[VTIME] = 10;
  tty.c_cc[VMIN] = 0;

  if (ioctl(fd, TCSETS2, &tty) != 0) {
    *error = std::string("TCSETS2: ") + std::strerror(errno);
    return false;
  }
  return true;
}

bool SerialLink::try_open()
{
  open_attempts_.fetch_add(1);

  const int fd = ::open(config_.device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    last_error_ = std::strerror(errno);
    backoff_ms_ = next_backoff_ms_locked();
    return false;
  }

  std::string error;
  if (!configure(fd, &error)) {
    ::close(fd);
    last_error_ = error;
    backoff_ms_ = next_backoff_ms_locked();
    return false;
  }

  fd_.store(fd);
  last_error_.clear();
  backoff_ms_ = config_.retry_initial_ms;
  return true;
}

bool SerialLink::wait_backoff()
{
  int remaining = backoff_ms_ > 0 ? backoff_ms_ : config_.retry_initial_ms;
  const int slice = config_.backoff_slice_ms > 0 ? config_.backoff_slice_ms : 50;
  while (remaining > 0) {
    if (stop_.load()) {
      return false;
    }
    const int step = remaining < slice ? remaining : slice;
    std::this_thread::sleep_for(std::chrono::milliseconds(step));
    remaining -= step;
  }
  return !stop_.load();
}

}  // namespace hipnuc_driver
