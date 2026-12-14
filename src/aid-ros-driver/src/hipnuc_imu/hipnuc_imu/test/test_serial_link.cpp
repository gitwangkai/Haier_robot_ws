// Copyright 2026 Sflare. All rights reserved.
//
// Offline contract test for SerialLink: no hardware, no ROS runtime. Uses a
// pseudo terminal to reproduce the field failure modes (device absent, device
// appearing late, device disappearing) in a few hundred milliseconds.

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <pty.h>
#include <string>
#include <unistd.h>

#include "hipnuc_imu/serial_link.hpp"

namespace
{

int g_failures = 0;

void check(bool cond, const std::string &what)
{
  if (!cond) {
    std::printf("FAIL: %s\n", what.c_str());
    ++g_failures;
  } else {
    std::printf("ok  : %s\n", what.c_str());
  }
}

void check_eq_int(int actual, int expected, const std::string &what)
{
  if (actual != expected) {
    std::printf("FAIL: %s (expected %d, got %d)\n", what.c_str(), expected, actual);
    ++g_failures;
  } else {
    std::printf("ok  : %s == %d\n", what.c_str(), expected);
  }
}

bool fd_is_closed(int fd)
{
  return fcntl(fd, F_GETFD) == -1 && errno == EBADF;
}

std::string unique_name(const char *tag)
{
  char buf[128];
  std::snprintf(buf, sizeof(buf), "/tmp/serial_link_%s_%d", tag, static_cast<int>(getpid()));
  return std::string(buf);
}

// 1. A missing device must never yield a usable descriptor.
void test_absent_device()
{
  hipnuc_driver::SerialLinkConfig cfg;
  cfg.device = unique_name("absent");
  cfg.retry_initial_ms = 10;
  cfg.retry_max_ms = 40;

  hipnuc_driver::SerialLink link(cfg);
  check(!link.try_open(), "try_open on a missing device returns false");
  check_eq_int(link.fd(), -1, "missing device leaves fd() at -1");
  check(!link.connected(), "missing device is not connected");
  check(!link.last_error().empty(), "missing device records errno text");
  std::printf("      errno text: %s\n", link.last_error().c_str());
}

// 2. The device appearing after start-up must be picked up by the retry loop
//    (this is the /dev/tty_imu udev race in miniature).
void test_late_device()
{
  const std::string path = unique_name("late");
  ::unlink(path.c_str());

  hipnuc_driver::SerialLinkConfig cfg;
  cfg.device = path;
  cfg.retry_initial_ms = 10;
  cfg.retry_max_ms = 40;

  hipnuc_driver::SerialLink link(cfg);
  check(!link.try_open(), "device absent on the first attempt");

  int master = -1;
  int slave = -1;
  char slave_name[256] = {0};
  check(::openpty(&master, &slave, slave_name, nullptr, nullptr) == 0, "openpty");
  check(::symlink(slave_name, path.c_str()) == 0, "symlink pty into the device path");

  check(link.try_open(), "device that appeared later opens on retry");
  check(link.connected(), "link reports connected");
  check(link.fd() >= 0, "fd is valid");
  check(link.last_error().empty(), "error text cleared after success");

  ::unlink(path.c_str());
  ::close(slave);
  ::close(master);
}

// 3. A hangup must close the descriptor so the retry loop cannot reuse it.
void test_unplug_marks_broken()
{
  int master = -1;
  int slave = -1;
  char slave_name[256] = {0};
  check(::openpty(&master, &slave, slave_name, nullptr, nullptr) == 0, "openpty");

  hipnuc_driver::SerialLinkConfig cfg;
  cfg.device = slave_name;
  cfg.retry_initial_ms = 10;
  cfg.retry_max_ms = 40;
  hipnuc_driver::SerialLink link(cfg);
  check(link.try_open(), "open a pty");

  const int held = link.fd();
  check(held >= 0, "descriptor captured");
  check(!fd_is_closed(held), "descriptor is open before unplug");

  ::close(master);           // simulate the device disappearing
  link.mark_broken("pty hangup");

  check_eq_int(link.fd(), -1, "mark_broken resets fd() to -1");
  check(fd_is_closed(held), "mark_broken closed the underlying descriptor");
  check(!link.last_error().empty(), "mark_broken records the reason");

  // A second mark_broken must be harmless.
  link.mark_broken("again");
  check_eq_int(link.fd(), -1, "double mark_broken is safe");
  ::close(slave);
}

// 4. Backoff grows but stays bounded.
void test_backoff_is_bounded()
{
  hipnuc_driver::SerialLinkConfig cfg;
  cfg.device = unique_name("backoff");
  cfg.retry_initial_ms = 10;
  cfg.retry_max_ms = 40;

  hipnuc_driver::SerialLink link(cfg);
  int previous = 0;
  for (int i = 0; i < 8; ++i) {
    check(!link.try_open(), "attempt " + std::to_string(i) + " fails");
    const int current = link.current_backoff_ms();
    check(current <= cfg.retry_max_ms, "backoff within max");
    check(current >= previous, "backoff never decreases while failing");
    previous = current;
  }
  check_eq_int(previous, cfg.retry_max_ms, "backoff saturates at the cap");
  check_eq_int(link.open_attempts(), 8, "every attempt is counted");
}

// 5. An in-flight backoff wait must abort promptly when shutdown is requested.
void test_wait_is_interruptible()
{
  hipnuc_driver::SerialLinkConfig cfg;
  cfg.device = unique_name("stop");
  cfg.retry_initial_ms = 2000;
  cfg.retry_max_ms = 2000;
  cfg.backoff_slice_ms = 20;

  hipnuc_driver::SerialLink link(cfg);
  check(!link.try_open(), "open fails so a long backoff is armed");
  link.request_stop();

  const auto begin = std::chrono::steady_clock::now();
  check(!link.wait_backoff(), "wait_backoff reports the stop");
  const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - begin).count();
  check(elapsed_ms < 500, "wait_backoff returns promptly after request_stop");
  std::printf("      returned in %lld ms\n", static_cast<long long>(elapsed_ms));
}

// 6. Destructor releases the descriptor (no leak, no double close).
void test_destructor_closes()
{
  int master = -1;
  int slave = -1;
  char slave_name[256] = {0};
  check(::openpty(&master, &slave, slave_name, nullptr, nullptr) == 0, "openpty");

  int held = -1;
  {
    hipnuc_driver::SerialLinkConfig cfg;
    cfg.device = slave_name;
    cfg.retry_initial_ms = 10;
    cfg.retry_max_ms = 40;
    hipnuc_driver::SerialLink link(cfg);
    check(link.try_open(), "open a pty");
    held = link.fd();
  }
  check(fd_is_closed(held), "destructor closed the descriptor");
  ::close(slave);
  ::close(master);
}

// 7. A successful open after a failure resets the backoff, so a flapping device
//    does not inherit a long delay.
void test_success_resets_backoff()
{
  const std::string path = unique_name("reset");
  ::unlink(path.c_str());

  hipnuc_driver::SerialLinkConfig cfg;
  cfg.device = path;
  cfg.retry_initial_ms = 10;
  cfg.retry_max_ms = 40;
  hipnuc_driver::SerialLink link(cfg);

  for (int i = 0; i < 5; ++i) {
    link.try_open();
  }
  check_eq_int(link.current_backoff_ms(), cfg.retry_max_ms, "backoff reached the cap");

  int master = -1;
  int slave = -1;
  char slave_name[256] = {0};
  check(::openpty(&master, &slave, slave_name, nullptr, nullptr) == 0, "openpty");
  check(::symlink(slave_name, path.c_str()) == 0, "symlink pty");
  check(link.try_open(), "open succeeds once the device exists");
  check_eq_int(link.current_backoff_ms(), cfg.retry_initial_ms,
    "success resets the backoff to the initial value");

  ::unlink(path.c_str());
  ::close(slave);
  ::close(master);
}

}  // namespace

int main()
{
  test_absent_device();
  test_late_device();
  test_unplug_marks_broken();
  test_backoff_is_bounded();
  test_wait_is_interruptible();
  test_destructor_closes();
  test_success_resets_backoff();

  if (g_failures != 0) {
    std::printf("\n%d assertion(s) FAILED\n", g_failures);
    return 1;
  }
  std::printf("\nall serial_link assertions passed\n");
  return 0;
}
