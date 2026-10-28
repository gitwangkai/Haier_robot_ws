#ifndef OPENNAV_DOCKING__MOTION_SAFETY_HPP_
#define OPENNAV_DOCKING__MOTION_SAFETY_HPP_

#include <cstdint>

namespace opennav_docking
{
// Access is serialized with the command publication mutex by the ROS adapter.
// A stop invalidates the current action even if a release arrives before the
// next control iteration. Only a newly requested action may move afterwards.
class MotionSafety
{
public:
  void event(int state)
  {
    if (state != 0) {
      ++generation_;
    }
    state_ = state;
  }
  std::uint64_t generation() const {return generation_;}
  void revoke() {++generation_;}
  bool allows(std::uint64_t action_generation) const
  {
    return state_ == 0 && generation_ == action_generation;
  }

private:
  int state_{-1};
  std::uint64_t generation_{0};
};
}  // namespace opennav_docking
#endif  // OPENNAV_DOCKING__MOTION_SAFETY_HPP_
