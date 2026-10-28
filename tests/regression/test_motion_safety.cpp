#include <cassert>
#include "opennav_docking/motion_safety.hpp"

int main()
{
  opennav_docking::MotionSafety safety;
  auto action = safety.generation();
  assert(!safety.allows(action));  // initially unknown
  safety.event(0);
  action = safety.generation();
  assert(safety.allows(action));
  safety.event(1);
  assert(!safety.allows(action));
  safety.event(0);
  assert(!safety.allows(action));  // releasing must NOT resume the interrupted action
  action = safety.generation();
  assert(safety.allows(action));
  safety.event(-1);
  safety.event(0);
  assert(!safety.allows(action));
  action = safety.generation();
  safety.event(5);
  assert(!safety.allows(action));  // unsupported state fails closed
}
