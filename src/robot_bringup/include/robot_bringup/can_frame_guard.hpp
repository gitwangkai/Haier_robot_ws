// Copyright 2026 Sflare. All rights reserved.
//
// Frame admission for the safety-relevant CAN ids.
//
// /chassis_stop is a blocking signal: a malformed frame must never be able to
// move the aggregated state from unknown/pressed to released. The socketcan
// bridge can deliver remote-request frames, error frames and 29-bit ids, and a
// truncated payload leaves the unused bytes at zero -- reading data[3] of such
// a frame looks exactly like a healthy release. So the frame is validated
// first and only validated frames are allowed to touch the state machine.

#ifndef ROBOT_BRINGUP__CAN_FRAME_GUARD_HPP_
#define ROBOT_BRINGUP__CAN_FRAME_GUARD_HPP_

#include <cstdint>

namespace robot_bringup
{

enum class FrameReject : uint8_t
{
  kAccepted = 0,
  kIdMismatch,
  kErrorFrame,
  kRemoteRequest,
  kExtendedId,
  kDlcTooShort,
  kDlcTooLong,
};

inline const char * to_string(FrameReject reason)
{
  switch (reason) {
    case FrameReject::kAccepted:
      return "accepted";
    case FrameReject::kIdMismatch:
      return "id mismatch";
    case FrameReject::kErrorFrame:
      return "error frame";
    case FrameReject::kRemoteRequest:
      return "remote request frame";
    case FrameReject::kExtendedId:
      return "extended id";
    case FrameReject::kDlcTooShort:
      return "dlc too short";
    case FrameReject::kDlcTooLong:
      return "dlc too long";
  }
  return "unknown";
}

struct FrameVerdict
{
  bool accepted;
  FrameReject reason;
};

/// CAN 2.0B allows 0..8 payload bytes; anything else is a bridge bug.
constexpr uint8_t kCanMaxDlc = 8;

/// A frame may only be interpreted when it is a standard-id data frame for the
/// expected id, is neither a remote request nor an error frame, and carries at
/// least `min_dlc` payload bytes.
inline FrameVerdict accept_data_frame(
  uint32_t actual_id,
  uint32_t expected_id,
  bool is_rtr,
  bool is_error,
  bool is_extended,
  uint8_t dlc,
  uint8_t min_dlc)
{
  if (actual_id != expected_id) {
    return FrameVerdict{false, FrameReject::kIdMismatch};
  }
  if (is_error) {
    return FrameVerdict{false, FrameReject::kErrorFrame};
  }
  if (is_rtr) {
    return FrameVerdict{false, FrameReject::kRemoteRequest};
  }
  if (is_extended) {
    return FrameVerdict{false, FrameReject::kExtendedId};
  }
  if (dlc < min_dlc) {
    return FrameVerdict{false, FrameReject::kDlcTooShort};
  }
  if (dlc > kCanMaxDlc) {
    return FrameVerdict{false, FrameReject::kDlcTooLong};
  }
  return FrameVerdict{true, FrameReject::kAccepted};
}

}  // namespace robot_bringup

#endif  // ROBOT_BRINGUP__CAN_FRAME_GUARD_HPP_
