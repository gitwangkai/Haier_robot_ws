#!/usr/bin/env python3
"""Exercise the production e-stop callback against a controllable motor boundary.

Does not compile the full ROS node, or validate SDK/firmware braking behavior.
"""
from pathlib import Path
import os
import re
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
source = (root / 'src/aid-ros-driver/src/zlac_diff_drive_controller/src/differential_drive_node.cpp').read_text()
method = source[source.index('  void eStopCallback('):source.index('  void setSpeed(')]
defaults = '\n'.join(re.findall(r'  bool (?:estop_active_|estop_braking_|motor_released_) = [^;]+;', source))
fixture = r'''
#include <cassert>
#include <memory>
#include <mutex>
#define RCLCPP_WARN(...) ((void)0)
#define RCLCPP_INFO(...) ((void)0)
#define RCLCPP_ERROR(...) ((void)0)
constexpr int ZLAC_MODE_VELOCITY=3;
namespace std_msgs {namespace msg {struct Int32 {using SharedPtr=std::shared_ptr<Int32>; int data;};}}
struct Time {double seconds() const {return 0;}};
struct Clock {Time now() {return {};}};
struct Timer {void cancel() {} void reset() {}};
struct Motor {
  bool enable_ok=true; int enables=0,disables=0,zeros=0;
  bool enable() {++enables; return enable_ok;}
  bool disable() {++disables; return true;}
  bool set_velocity(int l,int r) {assert(l==0 && r==0); ++zeros; return true;}
};
struct Chassis {
  std::mutex cmd_mutex_;
  int current_motor_mode_=ZLAC_MODE_VELOCITY,motor_mode_before_estop_=ZLAC_MODE_VELOCITY;
  bool mode_ok=true;
  Time estop_brake_start_time_;
  double last_set_speed_time_=0;
  std::unique_ptr<Timer> control_timer_=std::make_unique<Timer>();
  std::unique_ptr<Motor> motor_controller_=std::make_unique<Motor>();
  Clock clock;
  Clock *get_clock() {return &clock;} Time now() {return {};}
  int get_logger() {return 0;}
  void resetCommandState() {}
  bool setMotorMode(int) {return mode_ok;}
''' + defaults + method + r'''
  void event(int state) {auto msg=std::make_shared<std_msgs::msg::Int32>(); msg->data=state; eStopCallback(msg);}
};
int main() {
  {Chassis c; assert(c.estop_active_); c.event(0); assert(!c.estop_active_); assert(c.motor_controller_->enables==1);}
  {Chassis c; c.event(0); c.event(5); assert(c.estop_active_); assert(c.motor_controller_->zeros==1);}
  {Chassis c; c.mode_ok=false; c.event(0); assert(c.estop_active_);}
  {Chassis c; c.motor_controller_->enable_ok=false; c.event(0); assert(c.estop_active_);}
  {Chassis c; c.motor_released_=true; c.event(0); assert(!c.estop_active_); assert(c.motor_released_); assert(c.motor_controller_->enables==0);}
}
'''
with tempfile.TemporaryDirectory(prefix='haier-chassis-estop-') as tmp:
    cpp, binary = Path(tmp) / 'method.cpp', Path(tmp) / 'method'
    cpp.write_text(fixture)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-Wall', '-Wextra', '-pthread',
                    str(cpp), '-o', str(binary)], check=True, timeout=60)
    subprocess.run([str(binary)], check=True, timeout=5)
print('chassis e-stop callback: 5 scenarios PASS (ROS/SDK/firmware UNTESTED)')
