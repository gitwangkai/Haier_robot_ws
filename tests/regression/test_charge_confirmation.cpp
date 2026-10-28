#include <cassert>
#include <chrono>
#include "opennav_docking/charge_confirmation.hpp"
int main()
{
  using namespace std::chrono_literals;
  using opennav_docking::ChargeConfirmation;
  const ChargeConfirmation::TimePoint t{};
  ChargeConfirmation confirmation;
  assert(!confirmation.observe(true, 1, t));
  assert(!confirmation.observe(true, 1, t + 1200ms));  // one cached sample cannot confirm
  for (int i=1; i<=12; ++i) {
    assert(!confirmation.observe(true, i+1, t + std::chrono::milliseconds(20*i)));
  }
  assert(confirmation.observe(true, 14, t + 1200ms));
  assert(!confirmation.observe(false, 15, t + 1201ms));
  assert(!confirmation.observe(true, 16, t + 1300ms));
  assert(!confirmation.observe(true, 17, t + 2499ms));
  assert(confirmation.observe(true, 18, t + 2500ms));
}
