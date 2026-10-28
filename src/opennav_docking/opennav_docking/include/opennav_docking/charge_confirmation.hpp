#ifndef OPENNAV_DOCKING__CHARGE_CONFIRMATION_HPP_
#define OPENNAV_DOCKING__CHARGE_CONFIRMATION_HPP_

#include <chrono>
#include <optional>
#include <cstdint>

namespace opennav_docking
{
// The caller must supply fresh, validated charging evidence on every observation.
// Do not confuse 12 iterations at 50 Hz (0.24 s) with 1.2 seconds.
class ChargeConfirmation
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;
  bool observe(bool charging, std::uint64_t generation, TimePoint now = Clock::now())
  {
    if (!charging) {
      start_.reset();
      last_generation_ = generation;
      return false;
    }
    if (generation == 0 || generation == last_generation_) {return false;}
    last_generation_ = generation;
    if (!start_ || now < *start_) {
      start_ = now;
    }
    return now - *start_ >= std::chrono::milliseconds(1200);
  }

private:
  std::optional<TimePoint> start_;
  std::uint64_t last_generation_{0};
};
}  // namespace opennav_docking
#endif  // OPENNAV_DOCKING__CHARGE_CONFIRMATION_HPP_
