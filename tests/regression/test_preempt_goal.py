#!/usr/bin/env python3
"""Ensure the production preemption helper updates the caller's goal."""
from pathlib import Path
import os
import subprocess
import tempfile
root = Path(__file__).resolve().parents[2]
source = (root / 'src/opennav_docking/opennav_docking/src/docking_server.cpp').read_text()
start = source.index('template<typename ActionT>\nvoid DockingServer::getPreemptedGoalIfRequested')
end = source.index('\ntemplate<typename ActionT>', start + 1)
method = source[start:end]
header = (root / 'src/opennav_docking/opennav_docking/include/opennav_docking/docking_server.hpp').read_text()
decl_start = header.index('  template<typename ActionT>\n  void getPreemptedGoalIfRequested')
decl = header[decl_start:header.index(';', decl_start) + 1]
fixture = r'''
#include <cassert>
#include <memory>
#define RCLCPP_INFO(...) ((void)0)
namespace nav2_util {template<class Action> struct SimpleActionServer {
  std::shared_ptr<const typename Action::Goal> replacement;
  bool is_preempt_requested() {return true;}
  auto accept_pending_goal() {return replacement;}
};}
struct Action {struct Goal {int id;};};
struct DockingServer {
  int get_logger() {return 0;}
''' + decl + '\n};\n' + method + r'''
int main() {
  DockingServer server;
  auto action=std::make_unique<nav2_util::SimpleActionServer<Action>>();
  std::shared_ptr<const Action::Goal> goal=std::make_shared<Action::Goal>(Action::Goal{1});
  action->replacement=std::make_shared<Action::Goal>(Action::Goal{2});
  server.getPreemptedGoalIfRequested(goal,action);
  assert(goal->id==2);
}
'''
with tempfile.TemporaryDirectory(prefix='haier-preempt-goal-') as tmp:
    cpp,binary=Path(tmp)/'method.cpp',Path(tmp)/'method'
    cpp.write_text(fixture)
    subprocess.run([os.environ.get('CXX','c++'),'-std=c++17',str(cpp),'-o',str(binary)],check=True,timeout=60)
    subprocess.run([str(binary)],check=True,timeout=5)
print('preemption updates the actual goal used by the action: PASS')
