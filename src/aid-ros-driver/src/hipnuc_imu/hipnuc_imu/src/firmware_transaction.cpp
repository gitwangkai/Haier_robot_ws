// Copyright 2026 Sflare. All rights reserved.

#include "hipnuc_imu/firmware_transaction.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <thread>
#include <unistd.h>

namespace hipnuc_driver
{
namespace
{

double steady_now_s()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool sleep_interruptible(const std::atomic<bool> & stop, int total_ms, int slice_ms)
{
  int remaining = total_ms;
  const int slice = slice_ms > 0 ? slice_ms : 10;
  while (remaining > 0) {
    if (stop.load()) {
      return false;
    }
    const int step = remaining < slice ? remaining : slice;
    std::this_thread::sleep_for(std::chrono::milliseconds(step));
    remaining -= step;
  }
  return !stop.load();
}

bool write_all(int stream, const char * data, size_t length,
  const std::atomic<bool> & stop, double deadline)
{
  size_t offset = 0;
  while (offset < length) {
    if (stop.load() || steady_now_s() >= deadline) {
      return false;
    }
    const ssize_t written = ::write(stream, data + offset, length - offset);
    if (written < 0) {
      if (errno == EINTR) {
        continue;
      }
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        continue;
      }
      return false;
    }
    if (written == 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      continue;
    }
    offset += static_cast<size_t>(written);
  }
  return true;
}

}  // namespace

bool resume_streaming(SerialLink & link, const std::atomic<bool> & stop)
{
  if (!link.connected()) {return false;}
  const char * command = "AT+EOUT=1\r\n";
  if (!write_all(link.fd(), command, std::strlen(command), stop, steady_now_s() + 0.1)) {
    link.mark_broken("failed to resume IMU streaming");
    return false;
  }
  return true;
}

FirmwareResult run_firmware_transaction(
  SerialLink & link,
  AtQuery & query,
  const std::atomic<bool> & stop,
  const std::function<bool()> & read_once,
  int timeout_ms,
  int poll_slice_ms)
{
  if (!link.connected()) {
    return FirmwareResult{false, "serial link down"};
  }

  const int stream = link.fd();
  const double deadline = steady_now_s() + static_cast<double>(timeout_ms) / 1000.0;
  if (timeout_ms <= 0 || stop.load()) {
    return FirmwareResult{false, "IMU: query cancelled or invalid timeout"};
  }
  const char * cmd_stop = "AT+EOUT=0\r\n";
  const char * cmd_info = "AT+INFO\r\n";

  if (!write_all(stream, cmd_stop, std::strlen(cmd_stop), stop, deadline)) {
    if (link.connected()) {
      link.mark_broken("AT+EOUT=0 write failed");
    }
    return FirmwareResult{false, "IMU: failed to stop the data stream"};
  }

  if (!sleep_interruptible(stop, 50, poll_slice_ms)) {
    link.mark_broken("query cancelled after stopping output");
    return FirmwareResult{false, "IMU: query cancelled"};
  }

  uint8_t drain[512];
  while (link.connected()) {
    if (stop.load() || steady_now_s() >= deadline) {
      link.mark_broken("IMU drain timed out or was cancelled");
      return FirmwareResult{false, "IMU: drain timed out or was cancelled"};
    }
    const ssize_t got = ::read(stream, drain, sizeof(drain));
    if (got <= 0) {
      break;
    }
  }

  query.begin();
  if (!write_all(stream, cmd_info, std::strlen(cmd_info), stop, deadline)) {
    query.end();
    if (link.connected()) {
      link.mark_broken("AT+INFO write failed");
    }
    return FirmwareResult{false, "IMU: failed to send AT+INFO"};
  }

  while (!stop.load() && link.connected() && !query.done() && steady_now_s() < deadline) {
    if (!read_once()) {
      break;
    }
  }

  const bool got_response = query.done();
  query.end();

  // Resume streaming only on the descriptor that is still live. If the device
  // was unplugged mid-query the link is already -1 and this is skipped, so the
  // command cannot reach an unrelated, recycled fd.
  if (!resume_streaming(link, stop)) {
    return FirmwareResult{false, "IMU: failed to restore streaming"};
  }

  if (!got_response) {
    return FirmwareResult{false, "IMU: no AT+INFO response within timeout"};
  }
  return FirmwareResult{true, query.text()};
}

}  // namespace hipnuc_driver
