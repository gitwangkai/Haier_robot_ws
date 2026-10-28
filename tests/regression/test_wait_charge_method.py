#!/usr/bin/env python3
"""Exercise the real charge-wait method; ROS delivery is replaced at its boundary."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
source = (root / 'src/opennav_docking/opennav_docking/src/docking_server.cpp').read_text()
start = source.index('bool DockingServer::waitForCharge(Dock * dock)')
end = source.index('\nbool DockingServer::', start + 1)
method = source[start:end]
fixture = r'''
#include <cassert>
#include <chrono>
#include <functional>
#include <memory>
#include <stdexcept>
#include <thread>
#include "opennav_docking/battery_state_policy.hpp"
#include "opennav_docking/charge_confirmation.hpp"
#define RCLCPP_INFO(...) ((void)0)
#define RCLCPP_WARN(...) ((void)0)
namespace rclcpp {std::function<void()> on_tick; bool ok() {return true;}
struct WallRate {explicit WallRate(double) {} void sleep() {if(on_tick) on_tick(); std::this_thread::sleep_for(std::chrono::milliseconds(1));}};}
namespace opennav_docking_core {struct FailedToCharge:std::runtime_error {using runtime_error::runtime_error;};}
struct DockRobot {struct Feedback {enum {WAIT_FOR_CHARGE};};};
struct Plugin {bool isCharging() {return true;}};
struct Dock {std::shared_ptr<Plugin> plugin=std::make_shared<Plugin>();};
struct DockingServer {
  bool dock_charging_holding_enable_=true,holding=false,cancel=false;
  double controller_frequency_=50,wait_charge_timeout_=1.3;
  int docking_action_server_=0,hold_starts=0;
  opennav_docking::BatteryStatePolicy battery_evidence_{3.0,0.0};
  void startChargingHolding() {holding=true; ++hold_starts;}
  void stopChargingHolding() {holding=false;}
  void publishZeroVelocity() {} void requireMotionAllowed() {}
  void publishDockingFeedback(int) {} int get_logger() {return 0;}
  bool checkAndWarnIfCancelled(int,const char *) {return cancel;}
  bool checkAndWarnIfPreempted(int,const char *) {return false;}
  bool waitForCharge(Dock *);
};
''' + method + r'''
int main() {
  Dock dock;
  {DockingServer server; server.cancel=true;
    assert(!server.waitForCharge(&dock)); assert(server.hold_starts==0);}
  {DockingServer server; server.battery_evidence_.update(0.8,true,0.0);
    bool failed=false; try {server.waitForCharge(&dock);} catch(const opennav_docking_core::FailedToCharge &) {failed=true;}
    assert(failed && !server.holding);}
  {DockingServer server;
    rclcpp::on_tick=[&] {server.battery_evidence_.update(0.8,true,0.0);};
    assert(server.waitForCharge(&dock)); rclcpp::on_tick={};}
}
'''
with tempfile.TemporaryDirectory(prefix='haier-wait-charge-') as tmp:
    cpp, binary = Path(tmp) / 'method.cpp', Path(tmp) / 'method'
    cpp.write_text(fixture)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-Wall', '-Wextra', '-pthread',
                    '-I', str(root / 'src/opennav_docking/opennav_docking/include'),
                    str(cpp), '-o', str(binary)], check=True, timeout=60)
    subprocess.run([str(binary)], check=True, timeout=10)
print('charge-wait method: cached sample rejected, fresh stream accepted, entry cancel stopped: PASS')
