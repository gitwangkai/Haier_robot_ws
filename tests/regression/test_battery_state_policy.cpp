#include <cassert>
#include <chrono>
#include <limits>
#include "opennav_docking/battery_state_policy.hpp"

int main()
{
  using opennav_docking::BatteryStatePolicy;
  using namespace std::chrono_literals;
  const BatteryStatePolicy::TimePoint t{};
  BatteryStatePolicy battery(3.0, 0.5);
  assert(!battery.isCharging(t));
  assert(!battery.hasStoppedCharging(t));  // no sample is NOT proof of disconnection
  battery.update(0.8, true, 0.0, t);
  assert(battery.isCharging(t));
  assert(!battery.hasStoppedCharging(t));
  assert(!battery.isCharging(t + 3001ms));
  assert(!battery.hasStoppedCharging(t + 3001ms));
  battery.update(0.0, true, 0.0, t);
  assert(battery.hasStoppedCharging(t));
  assert(!battery.hasStoppedCharging(t + 3001ms));
  battery.update(0.8, true, 2.9, t);
  assert(!battery.isCharging(t + 101ms));  // source age plus local residence
  for (double invalid : {std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(), -0.1}) {
    battery.update(invalid, true, 0.0, t);
    assert(!battery.isCharging(t));
    assert(!battery.hasStoppedCharging(t));
  }
  battery.update(0.0, false, 0.0, t);
  assert(!battery.hasStoppedCharging(t));
  for (double age : {-0.1, 3.1, std::numeric_limits<double>::quiet_NaN()}) {
    battery.update(0.0, true, age, t);
    assert(!battery.hasStoppedCharging(t));
  }
  battery.update(0.0, true, 0.0, t);
  assert(!battery.hasStoppedCharging(t - 1ms));
  battery.reset();
  assert(!battery.hasStoppedCharging(t));
  assert(BatteryStatePolicy::sourceAge(-1, 0, 1000000000LL) < 0);
  assert(BatteryStatePolicy::sourceAge(1, 1000000000u, 2000000000LL) < 0);
  assert(BatteryStatePolicy::sourceAge(0, 0, 1000000000LL) < 0);
  battery.update(0.8, true, 0.0, t, 100);
  const auto first = battery.snapshot(t).generation;
  battery.update(0.8, true, 0.0, t, 100);
  assert(!battery.isCharging(t));  // repeated source stamp is not new evidence
  assert(battery.snapshot(t).generation == first);
  battery.update(0.8, true, 0.0, t, 101);
  assert(battery.isCharging(t) && battery.snapshot(t).generation > first);
}
