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
#include <algorithm>
#include <cassert>
#include <cmath>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "opennav_docking/near_dock_policy.hpp"
using namespace opennav_docking;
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
  double align_max_intercept_deg_=42.0,align_speed_fast_=0.14,align_speed_slow_=0.04,undock_speed_=0.10;
  double align_lateral_tolerance_=0.08,align_angular_tolerance_=0.08,skip_staging_on_live_detection_dist_=2.40;
  near_dock::Config near_dock_cfg_;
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

  // Near-dock hot-update conflict guards (atomic batch rejection & valid update)
  assert(!server.dynamicParametersCallback({{"near_dock_escape_target_dist", 0.30}}).successful);
  assert(std::fabs(server.near_dock_cfg_.escape_target_dist - 0.50) < 1e-9);
  assert(!server.dynamicParametersCallback({{"near_dock_pullback_target_dist", 0.55}}).successful);
  assert(std::fabs(server.near_dock_cfg_.pullback_target_dist - 0.80) < 1e-9);
  assert(server.dynamicParametersCallback({
    {"near_dock_escape_trigger_dist", 0.40},
    {"near_dock_escape_target_dist", 0.55},
    {"near_dock_max_lateral_offset", 0.25}
  }).successful);
  assert(std::fabs(server.near_dock_cfg_.escape_trigger_dist - 0.40) < 1e-9);
  assert(std::fabs(server.near_dock_cfg_.escape_target_dist - 0.55) < 1e-9);
  assert(std::fabs(server.near_dock_cfg_.max_lateral_offset - 0.25) < 1e-9);
}
'''
with tempfile.TemporaryDirectory(prefix='haier-parameter-callback-') as tmp:
    cpp, binary = Path(tmp) / 'method.cpp', Path(tmp) / 'method'
    cpp.write_text(fixture)
    include_dir = root / 'src/opennav_docking/opennav_docking/include'
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-Wall', '-Wextra', '-pthread',
                    '-I', str(include_dir), str(cpp), '-o', str(binary)], check=True, timeout=60)
    subprocess.run([str(binary)], check=True, timeout=5)
print('parameter callback: busy rejection, invalid hold values, and near_dock guards PASS')
