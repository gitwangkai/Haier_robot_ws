#ifndef OPENNAV_DOCKING__BATTERY_STATE_POLICY_HPP_
#define OPENNAV_DOCKING__BATTERY_STATE_POLICY_HPP_

#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <stdexcept>

namespace opennav_docking
{
// Unknown telemetry is neither charging nor verified stopped. Source age and
// steady-clock residence both count against the freshness budget.
class BatteryStatePolicy
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;
  struct Snapshot
  {
    bool charging;
    bool stopped;
    std::uint64_t generation;
  };

  static double sourceAge(std::int32_t sec, std::uint32_t nanosec, std::int64_t now_ns)
  {
    if (sec < 0 || nanosec >= 1000000000u || (sec == 0 && nanosec == 0)) {
      return -1.0;
    }
    return static_cast<double>(now_ns) * 1e-9 -
           (static_cast<double>(sec) + static_cast<double>(nanosec) * 1e-9);
  }

  BatteryStatePolicy(double timeout_s = 3.0, double threshold = 0.5)
  {
    configure(timeout_s, threshold);
  }

  void configure(double timeout_s, double threshold)
  {
    if (!std::isfinite(timeout_s) || timeout_s <= 0.0 ||
      !std::isfinite(threshold) || threshold < 0.0)
    {
      throw std::invalid_argument("battery timeout must be positive; threshold nonnegative");
    }
    std::lock_guard<std::mutex> lock(mutex_);
    timeout_s_ = timeout_s;
    threshold_ = threshold;
    valid_ = false;
    last_source_id_ = -1;
  }

  void reset()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    valid_ = false;
    last_source_id_ = -1;
  }

  void update(double charge_signal, bool present, double source_age_s,
    TimePoint received = Clock::now(), std::int64_t source_id = -1)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    valid_ = present && std::isfinite(charge_signal) && charge_signal >= 0.0 &&
      std::isfinite(source_age_s) && source_age_s >= 0.0 && source_age_s <= timeout_s_ &&
      (source_id < 0 || source_id > last_source_id_);
    if (valid_) {
      ++generation_;
      if (source_id >= 0) {last_source_id_ = source_id;}
    }
    charging_ = charge_signal > threshold_;
    source_age_s_ = source_age_s;
    received_ = received;
  }

  bool isCharging(TimePoint now = Clock::now()) const
  {
    return snapshot(now).charging;
  }

  bool hasStoppedCharging(TimePoint now = Clock::now()) const
  {
    return snapshot(now).stopped;
  }

  Snapshot snapshot(TimePoint now = Clock::now()) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool valid = fresh(now);
    return Snapshot{valid && charging_, valid && !charging_, generation_};
  }

private:
  bool fresh(TimePoint now) const
  {
    const double elapsed = std::chrono::duration<double>(now - received_).count();
    return valid_ && elapsed >= 0.0 && source_age_s_ + elapsed <= timeout_s_;
  }

  mutable std::mutex mutex_;
  double timeout_s_{3.0};
  double threshold_{0.5};
  double source_age_s_{0.0};
  TimePoint received_{};
  bool valid_{false};
  bool charging_{false};
  std::int64_t last_source_id_{-1};
  std::uint64_t generation_{0};
};
}  // namespace opennav_docking
#endif  // OPENNAV_DOCKING__BATTERY_STATE_POLICY_HPP_
