#!/usr/bin/env python3
"""Check production parameter callback rejection without starving safety callbacks."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
source = (root / 'src/opennav_docking/opennav_docking/src/docking_server.cpp').read_text()
start = source.index('rcl_interfaces::msg::SetParametersResult\nDockingServer::dynamicParametersCallback')
method = source[start:source.rindex('\n}  // namespace opennav_docking')]
fixture = r'''
#include <cassert>
#include <cmath>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
enum class ParameterType {PARAMETER_DOUBLE,PARAMETER_BOOL,PARAMETER_STRING,PARAMETER_INTEGER};
namespace rcl_interfaces {namespace msg {struct SetParametersResult {bool successful=false; std::string reason;};}}
namespace rclcpp {struct Parameter {
  std::string name; double value;
  auto get_type() const {return ParameterType::PARAMETER_DOUBLE;}
  auto get_name() const {return name;}
  double as_double() const {return value;} bool as_bool() const {return false;}
  std::string as_string() const {return "";} int as_int() const {return 0;}
};}
struct DockingServer {
  std::shared_ptr<std::mutex> mutex_=std::make_shared<std::mutex>(); std::mutex holding_mutex_;
  double controller_frequency_=50,initial_perception_timeout_=30,wait_charge_timeout_=5;
  double undock_linear_tolerance_=0.05,undock_angular_tolerance_=0.05,undock_distance_=0.2;
  double total_docking_timeout_=180,max_contact_travel_=0.55,rotation_angular_tolerance_=0.05;
  double dock_reverse_speed_fast_=0.08,dock_reverse_speed_slow_=0.04,dock_reverse_slowdown_dist_=0.2;
  double dock_charging_holding_velocity_=0.015,dock_charging_holding_timeout_=180;
  bool dock_charging_holding_enable_=true,charging_holding_active_=false;
  std::string base_frame_,fixed_frame_; int max_retries_=2;
  void publishZeroVelocity() {}
  rcl_interfaces::msg::SetParametersResult dynamicParametersCallback(std::vector<rclcpp::Parameter>);
};
''' + method + r'''
int main() {
  DockingServer server;
  std::promise<void> acquired,release; auto release_future=release.get_future();
  std::thread action([&] {std::lock_guard<std::mutex> lock(*server.mutex_); acquired.set_value(); release_future.wait();});
  acquired.get_future().wait();
  const auto result=server.dynamicParametersCallback({});
  assert(!result.successful && !result.reason.empty());
  release.set_value(); action.join();
  assert(server.dynamicParametersCallback({}).successful);
  const double old=server.dock_charging_holding_velocity_;
  assert(!server.dynamicParametersCallback({{"dock_charging_holding_velocity",std::numeric_limits<double>::quiet_NaN()}}).successful);
  assert(server.dock_charging_holding_velocity_==old);
  assert(!server.dynamicParametersCallback({{"dock_charging_holding_timeout",0.0}}).successful);
}
'''
with tempfile.TemporaryDirectory(prefix='haier-parameter-callback-') as tmp:
    cpp, binary = Path(tmp) / 'method.cpp', Path(tmp) / 'method'
    cpp.write_text(fixture)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-Wall', '-Wextra', '-pthread',
                    str(cpp), '-o', str(binary)], check=True, timeout=60)
    subprocess.run([str(binary)], check=True, timeout=5)
print('parameter callback: busy rejection and invalid hold values PASS')
