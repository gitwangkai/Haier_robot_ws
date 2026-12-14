// Copyright 2026 Sflare. All rights reserved.
//
// One complete AT+INFO transaction, executed by whoever owns the descriptor.
//
// The point of extracting this is testability: the transaction can be driven
// against a pty with an injected `read_once`, so the failure paths that used to
// be unreachable (device disappearing mid-query, shutdown mid-query) are
// covered instead of argued about.

#ifndef HIPNUC_IMU__FIRMWARE_TRANSACTION_HPP_
#define HIPNUC_IMU__FIRMWARE_TRANSACTION_HPP_

#include <atomic>
#include <functional>
#include <string>

#include "hipnuc_imu/at_query.hpp"
#include "hipnuc_imu/serial_link.hpp"

namespace hipnuc_driver
{

struct FirmwareResult
{
  bool ok{false};
  std::string text;
};

// Read-thread only. Bounded recovery after opening/reopening a link.
bool resume_streaming(SerialLink & link, const std::atomic<bool> & stop);

/// Runs AT+EOUT=0 -> drain -> AT+INFO -> wait -> AT+EOUT=1.
///
/// Contract:
///   * the descriptor is used only through `link`, and every write is skipped
///     once the link is no longer connected -- the "resume streaming" command
///     can never land on a descriptor that was closed and recycled
///   * `read_once` pumps the link; returning false means the link died
///   * read_once must return within a bounded poll period; the transaction
///     deadline covers writes and drain, plus at most 100ms for output recovery.
FirmwareResult run_firmware_transaction(
  SerialLink & link,
  AtQuery & query,
  const std::atomic<bool> & stop,
  const std::function<bool()> & read_once,
  int timeout_ms = 3000,
  int poll_slice_ms = 10);

}  // namespace hipnuc_driver

#endif  // HIPNUC_IMU__FIRMWARE_TRANSACTION_HPP_
