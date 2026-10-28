#include <cassert>
#include <chrono>
#include "opennav_docking/hold_ownership.hpp"
int main()
{
  using namespace std::chrono_literals;
  opennav_docking::HoldOwnership ownership;
  const opennav_docking::HoldOwnership::TimePoint t{};
  assert(!ownership.blocked(t));
  ownership.navigationEvent(0, true);
  assert(ownership.blocked(t));  // even when no hold was running yet
  ownership.navigationEvent(1, true);
  ownership.navigationEvent(0, false);
  assert(ownership.blocked(t));
  ownership.navigationEvent(1, false);
  assert(!ownership.blocked(t));
  ownership.remoteEvent(t);
  assert(ownership.blocked(t + 1999ms));
  ownership.remoteEvent(t + 1500ms);
  assert(ownership.blocked(t + 3000ms));
  assert(!ownership.blocked(t + 3500ms));
}
