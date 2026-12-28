#include "aid_pure_pursuit_shim_controller/command_policy.hpp"
#include <stdexcept>
#define CHECK(condition) do {if (!(condition)) {throw std::runtime_error(#condition);}} while (false)
#include <iostream>
using aid_pure_pursuit_shim_controller::CommandPolicy;
int main() {
  CommandPolicy p;
  CHECK(!p.blocked(true)); CHECK(!p.blocked(false));
  p.event(0); CHECK(!p.blocked(true));
  for(int i=0;i<1000;++i) {CHECK(!p.blocked(true));}
  p.event(1); CHECK(p.blocked(true)); p.reset();
  p.event(0); CHECK(!p.blocked(true));
  CHECK(p.pursuit(.59,.6,.1)); CHECK(p.pursuit(.65,.6,.1));
  CHECK(!p.pursuit(.71,.6,.1)); CHECK(!p.pursuit(.61,.6,.1));
  p.reset();
  for(int i=0;i<1000;++i) {CHECK(p.linear(9,.1,.08,.5,.1)<=.1);}
  CHECK(p.linear(9,.03,.02,.5,.1)<=.03);
  for(int i=0;i<1000;++i) {CHECK(p.linear(-9,.1,.08,.5,.1)>=-.08);}
  // A suddenly reduced braking envelope takes precedence over gradual deceleration.
  CHECK(p.linear(.05,.005,.005,.5,.1) <= .005);
  CHECK(p.linear(.05,0,0,.5,.1) == 0);
  p.reset(); CHECK(p.linear(1,.1,.08,.5,.1)<=.05);
  CHECK(p.angular(10,1,1,.1)<=.1);
  p.forget(); CHECK(!p.blocked(true));
  std::cout << "command policy: event latch, hysteresis, reverse/forward caps, reset PASS\n";
}
