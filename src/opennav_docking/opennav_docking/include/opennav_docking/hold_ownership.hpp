#ifndef OPENNAV_DOCKING__HOLD_OWNERSHIP_HPP_
#define OPENNAV_DOCKING__HOLD_OWNERSHIP_HPP_
#include <array>
#include <chrono>
#include <cstddef>

namespace opennav_docking
{
// Serialized by holding_mutex_. Navigation state persists until a terminal
// status; manual input reserves a quiet interval matching the 2 s chassis lease.
class HoldOwnership
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;
  void navigationEvent(std::size_t source, bool active) {navigation_.at(source) = active;}
  void remoteEvent(TimePoint now = Clock::now()) {remote_until_ = now + std::chrono::seconds(2);}
  bool blocked(TimePoint now = Clock::now()) const
  {
    return navigation_[0] || navigation_[1] || now < remote_until_;
  }

private:
  std::array<bool, 2> navigation_{{false, false}};
  TimePoint remote_until_{};
};
}  // namespace opennav_docking
#endif  // OPENNAV_DOCKING__HOLD_OWNERSHIP_HPP_
