#!/usr/bin/env python3
"""Exercise the real hold/stop methods against a controlled publisher boundary."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
source = (root / 'src/opennav_docking/opennav_docking/src/docking_server.cpp').read_text()
start = source.index('void DockingServer::publishZeroVelocity()')
end = source.index('void DockingServer::publishDockingFeedback', start)
methods = source[start:end]
fixture = r'''
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>
#include <cassert>
#include "opennav_docking/charging_hold_policy.hpp"
#include "opennav_docking/motion_safety.hpp"
#include "opennav_docking/hold_ownership.hpp"
#include <memory>
#include <stdexcept>
#include <cmath>
#include <limits>
#define RCLCPP_INFO(...) ((void)0)
namespace std_msgs { namespace msg {struct Int32 {using SharedPtr=std::shared_ptr<Int32>; int data=0;};} }
namespace opennav_docking_core {struct FailedToControl : std::runtime_error {using runtime_error::runtime_error;};}
namespace geometry_msgs { namespace msg {
struct Twist { struct { double x = 0; } linear; struct { double z = 0; } angular; };
} }
struct ClockValue { double seconds() const { return 0.0; } };
ClockValue operator-(ClockValue, ClockValue) { return {}; }
struct Publisher {
  std::mutex m; std::condition_variable cv; bool entered = false; bool resume = false;
  std::vector<double> sent;
  bool is_activated() const { return true; }
  void publish(const geometry_msgs::msg::Twist &v) {
    std::unique_lock<std::mutex> lk(m);
    if (v.linear.x != 0.0) { entered = true; cv.notify_all(); cv.wait(lk, [&]{return resume;}); }
    sent.push_back(v.linear.x);
  }
};
class DockingServer {
 public:
  std::mutex holding_mutex_; bool charging_holding_active_ = true;
  opennav_docking::MotionSafety motion_safety_; std::uint64_t action_safety_generation_=0;
  opennav_docking::HoldOwnership hold_ownership_;
  bool dock_charging_holding_enable_ = true, dock_backwards_ = false;
  double dock_charging_holding_timeout_ = 180, dock_charging_holding_velocity_ = 0.015;
  std::chrono::steady_clock::time_point charging_holding_start_time_; Publisher *vel_publisher_;
  ClockValue now() { return {}; } int get_logger() { return 0; }
  void publishZeroVelocity(); void startChargingHolding(); void stopChargingHolding();
  void yieldChargingHolding();
  void chargingHoldingLoop();
  void eStopCallback(const std_msgs::msg::Int32::SharedPtr);
  void requireMotionAllowed();
  void publishMotionCommand(const geometry_msgs::msg::Twist &);
};
''' + methods + r'''
int main() {
  Publisher publisher; DockingServer server; server.vel_publisher_ = &publisher;
  server.motion_safety_.event(0);
  server.startChargingHolding();
  std::thread tick([&]{ server.chargingHoldingLoop(); });
  { std::unique_lock<std::mutex> lk(publisher.m); publisher.cv.wait(lk, [&]{return publisher.entered;}); }
  // No timing assumption: while publish is in flight, stop's serialization
  // mutex must still be owned by the timer, never released before publication.
  const bool unprotected = server.holding_mutex_.try_lock();
  if (unprotected) server.holding_mutex_.unlock();
  assert(!unprotected);
  std::thread stop([&]{ server.stopChargingHolding(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  { std::lock_guard<std::mutex> lk(publisher.m); publisher.resume = true; }
  publisher.cv.notify_all(); tick.join(); stop.join();
  assert(publisher.sent.size() == 2);
  assert(publisher.sent[0] != 0.0 && publisher.sent[1] == 0.0);
  server.charging_holding_active_ = true;
  auto stop_msg = std::make_shared<std_msgs::msg::Int32>(); stop_msg->data = 1;
  server.eStopCallback(stop_msg);
  assert(!server.charging_holding_active_ && publisher.sent.back() == 0.0);
  stop_msg->data = 0;
  server.eStopCallback(stop_msg);
  geometry_msgs::msg::Twist command; command.linear.x = 0.02;
  bool blocked = false;
  try {server.publishMotionCommand(command);} catch (const opennav_docking_core::FailedToControl &) {blocked = true;}
  assert(blocked && publisher.sent.back() == 0.0);
  server.action_safety_generation_ = server.motion_safety_.generation();
  server.publishMotionCommand(command);  // an explicitly new action may move
  assert(publisher.sent.back() == 0.02);
  // An unknown sample also revokes movement, including subsequent hold starts.
  stop_msg->data = -1;
  server.eStopCallback(stop_msg);
  blocked = false;
  try {server.startChargingHolding();} catch (const opennav_docking_core::FailedToControl &) {blocked = true;}
  assert(blocked && publisher.sent.back() == 0.0);
  server.motion_safety_.event(0);
  server.action_safety_generation_ = server.motion_safety_.generation();
  server.startChargingHolding();
  assert(server.charging_holding_active_);
  server.yieldChargingHolding();
  assert(!server.charging_holding_active_ && publisher.sent.back() == 0.0);
  blocked = false;
  try {server.startChargingHolding();} catch (const opennav_docking_core::FailedToControl &) {blocked = true;}
  assert(blocked);  // a navigation/remote handoff cannot be undone by the old action
  server.action_safety_generation_ = server.motion_safety_.generation();
  server.hold_ownership_.navigationEvent(0, true);
  blocked = false;
  try {server.startChargingHolding();} catch (const opennav_docking_core::FailedToControl &) {blocked = true;}
  assert(blocked);  // activity received BEFORE holding started is remembered
  server.hold_ownership_.navigationEvent(0, false);
  server.hold_ownership_.remoteEvent();
  blocked = false;
  try {server.startChargingHolding();} catch (const opennav_docking_core::FailedToControl &) {blocked = true;}
  assert(blocked);
  command.linear.x = std::numeric_limits<double>::quiet_NaN();
  blocked = false;
  try {server.publishMotionCommand(command);} catch (const opennav_docking_core::FailedToControl &) {blocked = true;}
  assert(blocked && publisher.sent.back() == 0.0);
  server.hold_ownership_ = opennav_docking::HoldOwnership{};
  server.action_safety_generation_ = server.motion_safety_.generation();
  server.startChargingHolding();
  server.hold_ownership_.navigationEvent(0, true);
  server.chargingHoldingLoop();  // timer interleaves before the event's yield call
  server.yieldChargingHolding();
  server.hold_ownership_.navigationEvent(0, false);
  blocked = false;
  try {server.startChargingHolding();} catch (const opennav_docking_core::FailedToControl &) {blocked = true;}
  assert(blocked);  // the old action must remain revoked after the owner leaves
  server.action_safety_generation_ = server.motion_safety_.generation();
  server.startChargingHolding();
  server.charging_holding_start_time_ = std::chrono::steady_clock::now() - std::chrono::seconds(181);
  server.chargingHoldingLoop();
  assert(!server.charging_holding_active_ && publisher.sent.back() == 0.0);
  blocked = false;
  try {server.startChargingHolding();} catch (const opennav_docking_core::FailedToControl &) {blocked = true;}
  assert(blocked);  // expiry cannot silently restart the old hold
}
'''
with tempfile.TemporaryDirectory(prefix='haier-hold-race-') as tmp:
    cpp = Path(tmp) / 'race.cpp'
    binary = Path(tmp) / 'race'
    cpp.write_text(fixture)
    subprocess.run(['c++', '-std=c++17', '-pthread', '-I', str(root / 'src/opennav_docking/opennav_docking/include'), str(cpp), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True, timeout=5)
print('hold stop publishes zero after any in-flight holding command: PASS')
