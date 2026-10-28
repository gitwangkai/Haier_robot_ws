#!/usr/bin/env python3
"""Compile the production undock method with controlled ROS/driver boundaries.

This tests method control flow, not ROS discovery, lifecycle or wire semantics.
"""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
source = (root / 'src/opennav_docking/opennav_docking/src/docking_server.cpp').read_text()
method = source[source.index('void DockingServer::undockRobot()'):
                source.index('geometry_msgs::msg::PoseStamped DockingServer::getRobotPoseInFrame')]
fixture = r'''
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include "opennav_docking/motion_safety.hpp"
#define RCLCPP_INFO(...) ((void)0)
#define RCLCPP_DEBUG(...) ((void)0)
#define RCLCPP_ERROR(...) ((void)0)
namespace geometry_msgs { namespace msg {
struct Twist { struct {double x=0;} linear; struct {double z=0;} angular; };
struct PoseStamped {struct {struct {double x=0,y=0;} position;} pose;};
} }
namespace rclcpp {
bool running = true;
bool ok() {return running;}
struct WallRate {explicit WallRate(double) {} void sleep() {std::this_thread::sleep_for(std::chrono::milliseconds(1));}};
}
namespace tf2 {struct TransformException : std::runtime_error {using runtime_error::runtime_error;};}
namespace opennav_docking_core {
struct DockingException : std::runtime_error {using runtime_error::runtime_error;};
struct DockNotValid : DockingException {using DockingException::DockingException;};
struct FailedToControl : DockingException {using DockingException::DockingException;};
}
struct UndockRobot {
  struct Goal {std::string dock_type; double max_undocking_time=30.0;};
  struct Result {bool success=false; int error_code=0; enum {UNKNOWN=999,DOCK_NOT_VALID=902,FAILED_TO_CONTROL=905};};
};
using DockRobot = UndockRobot;
struct ActionServer {
  std::shared_ptr<UndockRobot::Goal> goal=std::make_shared<UndockRobot::Goal>();
  std::shared_ptr<UndockRobot::Result> result;
  bool active=true,cancel=false,preempt=false; int succeeded=0,terminated=0;
  bool is_server_active() {return active;}
  auto get_current_goal() {return goal;}
  void terminate_all(std::shared_ptr<UndockRobot::Result> r) {result=r; ++terminated;}
  void terminate_current(std::shared_ptr<UndockRobot::Result> r) {result=r; ++terminated;}
  void succeeded_current(std::shared_ptr<UndockRobot::Result> r) {result=r; ++succeeded;}
};
struct ChargingDock {
  using Ptr=std::shared_ptr<ChargingDock>;
  bool disable=true,stopped=true,cancel_disable=false,cancel_bms=false;
  ActionServer *action=nullptr;
  std::string getName() {return "test";}
  bool disableCharging() {if(cancel_disable) action->cancel=true; return disable;}
  bool hasStoppedCharging() {if(cancel_bms) action->cancel=true; return stopped;}
};
struct Database {ChargingDock::Ptr dock=std::make_shared<ChargingDock>(); auto findDockPlugin(const std::string &) {return dock;}};
class DockingServer {
 public:
  std::shared_ptr<std::mutex> mutex_=std::make_shared<std::mutex>();
  std::mutex holding_mutex_;
  opennav_docking::MotionSafety motion_safety_;
  std::uint64_t action_safety_generation_=0;
  std::unique_ptr<ActionServer> undocking_action_server_=std::make_unique<ActionServer>();
  std::unique_ptr<Database> dock_db_=std::make_unique<Database>();
  bool enable_pile_control_=false,pile_ok=true,stay_still=false,cancel_motion=false;
  double controller_frequency_=50,undock_distance_=0.2,action_start_time_=0;
  int poses=0; std::string curr_dock_type_="test",fixed_frame_="odom";
  std::vector<double> commands;
  DockingServer() {motion_safety_.event(0); dock_db_->dock->action=undocking_action_server_.get();}
  double now() {return 0;} int get_logger() {return 0;}
  void stopChargingHolding() {} bool closePile() {return pile_ok;}
  void publishZeroVelocity() {commands.push_back(0);}
  void requireMotionAllowed() {
    std::lock_guard<std::mutex> lk(holding_mutex_);
    if(!motion_safety_.allows(action_safety_generation_)) throw opennav_docking_core::FailedToControl("stop");
  }
  void publishMotionCommand(const geometry_msgs::msg::Twist &cmd) {requireMotionAllowed(); commands.push_back(cmd.linear.x);}
  bool checkAndWarnIfCancelled(const std::unique_ptr<ActionServer> &a,const char *) {return a->cancel;}
  bool checkAndWarnIfPreempted(const std::unique_ptr<ActionServer> &a,const char *) {return a->preempt;}
  template<class T> void getPreemptedGoalIfRequested(T &,const std::unique_ptr<ActionServer> &) {}
  geometry_msgs::msg::PoseStamped getRobotPoseInFrame(const std::string &) {
    geometry_msgs::msg::PoseStamped p;
    p.pose.position.x=stay_still ? 0.0 : (poses==0 ? 0.0 : 0.3);
    ++poses;
    if(cancel_motion && poses==1) undocking_action_server_->cancel=true;
    return p;
  }
  void undockRobot();
};
''' + method + r'''
void failed(DockingServer &s) {
  auto &a=*s.undocking_action_server_;
  assert(a.succeeded==0 && a.terminated==1 && a.result && !a.result->success);
  assert(!s.commands.empty() && s.commands.back()==0.0);
}
int main() {
  {DockingServer s; s.undockRobot(); assert(s.undocking_action_server_->succeeded==1); assert(s.commands.back()==0.0);}
  {DockingServer s; s.enable_pile_control_=true; s.pile_ok=false; s.undockRobot(); failed(s); assert(s.poses==0);}
  {DockingServer s; s.dock_db_->dock->disable=false; s.dock_db_->dock->cancel_disable=true;
    s.undockRobot(); failed(s); assert(s.poses==0);}
  {DockingServer s; s.cancel_motion=true; s.undockRobot(); failed(s);}
  {DockingServer s; s.dock_db_->dock->stopped=false; s.dock_db_->dock->cancel_bms=true; s.undockRobot(); failed(s);}
  {DockingServer s; s.dock_db_->dock->stopped=false; s.undockRobot(); failed(s);}
  {DockingServer s; s.dock_db_->dock->disable=false; s.undockRobot(); failed(s); assert(s.poses==0);}
  {DockingServer s; s.stay_still=true; s.undocking_action_server_->goal->max_undocking_time=0.005;
    s.undockRobot(); failed(s);}
  {DockingServer s; s.motion_safety_.event(-1); s.undockRobot(); failed(s); assert(s.poses==0);}
  {DockingServer s; s.undocking_action_server_->goal->max_undocking_time=0;
    s.undockRobot(); failed(s);}
  {DockingServer s; s.undocking_action_server_->goal.reset(); s.undockRobot(); failed(s);}
  {DockingServer s; s.undocking_action_server_.reset(); s.undockRobot();}
}
'''
with tempfile.TemporaryDirectory(prefix='haier-undock-method-') as tmp:
    cpp, binary = Path(tmp) / 'method.cpp', Path(tmp) / 'method'
    cpp.write_text(fixture)
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-Wall', '-Wextra', '-pthread',
                    '-I', str(root / 'src/opennav_docking/opennav_docking/include'),
                    str(cpp), '-o', str(binary)], check=True, timeout=60)
    subprocess.run([str(binary)], check=True, timeout=20)
print('undock method: 12 boundary scenarios PASS (ROS wire behavior UNTESTED)')
