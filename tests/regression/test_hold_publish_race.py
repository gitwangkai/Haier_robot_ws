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
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <future>
#include <mutex>
#include <string>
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
#define RCLCPP_WARN(...) ((void)0)
#define RCLCPP_ERROR(...) ((void)0)
namespace std_msgs { namespace msg {
struct Int32 {using SharedPtr=std::shared_ptr<Int32>; int data=0;};
struct Bool {using SharedPtr=std::shared_ptr<Bool>; bool data=false;};
struct String {using SharedPtr=std::shared_ptr<String>; std::string data;};
} }
namespace aid_robot_msgs { namespace srv {
struct SetString {
  struct Request { using SharedPtr = std::shared_ptr<Request>; std::string data; };
  struct Response { using SharedPtr = std::shared_ptr<Response>; bool success = false; std::string message; };
};
} }
namespace lifecycle_msgs { namespace msg {
struct State { static constexpr uint8_t PRIMARY_STATE_ACTIVE = 3; };
} }
namespace rclcpp {
struct TimerBase {
  using SharedPtr = std::shared_ptr<TimerBase>;
  bool cancelled = false;
  void cancel() { cancelled = true; }
};
template <typename SvcT>
struct Client {
  using SharedPtr = std::shared_ptr<Client<SvcT>>;
  using SharedFuture = std::shared_future<std::shared_ptr<typename SvcT::Response>>;
  bool ready = false;
  bool respond_success = true;
  int requests = 0;
  std::string last_data;
  std::vector<std::function<void()>> pending_responses;
  bool service_is_ready() const { return ready; }
  template <typename Cb>
  void async_send_request(const std::shared_ptr<typename SvcT::Request> &req, Cb &&cb) {
    ++requests;
    last_data = req->data;
    auto resp = std::make_shared<typename SvcT::Response>();
    resp->success = respond_success;
    resp->message = respond_success ? "ok" : "rejected";
    std::promise<std::shared_ptr<typename SvcT::Response>> p;
    p.set_value(resp);
    auto fut = p.get_future().share();
    pending_responses.push_back([cb = std::forward<Cb>(cb), fut]() mutable { cb(fut); });
  }
  void drain() {
    auto list = std::move(pending_responses);
    pending_responses.clear();
    for (auto &fn : list) { fn(); }
  }
};
}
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
struct BoolPublisher {
  bool activated = true;
  std::vector<bool> sent;
  bool is_activated() const { return activated; }
  void publish(const std_msgs::msg::Bool &v) { sent.push_back(v.data); }
};
struct LifecycleStateStub { uint8_t id() const { return lifecycle_state; } uint8_t lifecycle_state = lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE; };
class DockingServer {
 public:
  std::mutex holding_mutex_; bool charging_holding_active_ = true;
  opennav_docking::MotionSafety motion_safety_; std::uint64_t action_safety_generation_=0;
  opennav_docking::HoldOwnership hold_ownership_;
  bool dock_charging_holding_enable_ = true, dock_backwards_ = false, dock_park_hold_enable_ = true;
  double dock_charging_holding_timeout_ = 180, dock_charging_holding_velocity_ = 0.015;
  std::chrono::steady_clock::time_point charging_holding_start_time_; Publisher *vel_publisher_;
  BoolPublisher terminal_pub_;
  BoolPublisher *terminal_mode_pub_ = &terminal_pub_;
  std::atomic<int64_t> last_terminal_true_ns_{0};
  std::atomic<uint64_t> park_hold_epoch_{0};
  rclcpp::TimerBase::SharedPtr park_hold_retry_timer_;
  rclcpp::Client<aid_robot_msgs::srv::SetString>::SharedPtr motor_mode_client_;
  std::string motor_mode_service_ = "set_motor_mode";
  std::vector<std::string> phase_events;
  std::vector<std::function<void()>> scheduled_retries;
  uint8_t current_lifecycle_state_ = lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
  ClockValue now() { return {}; } int get_logger() { return 0; }
  LifecycleStateStub get_current_state() const { return LifecycleStateStub{current_lifecycle_state_}; }
  template <typename Dur, typename Cb>
  rclcpp::TimerBase::SharedPtr create_wall_timer(Dur, Cb cb) {
    scheduled_retries.push_back(cb);
    return std::make_shared<rclcpp::TimerBase>();
  }
  void publishDockingPhaseEvent(const std::string &ev) { phase_events.push_back(ev); }
  void publishZeroVelocity(); void startChargingHolding(); void stopChargingHolding();
  void yieldChargingHolding();
  void chargingHoldingLoop();
  void eStopCallback(const std_msgs::msg::Int32::SharedPtr);
  void requireMotionAllowed();
  void publishMotionCommand(const geometry_msgs::msg::Twist &);
  void scheduleParkHoldRetryLocked(int attempt, uint64_t expected_epoch);
  void requestParkHoldLocked(int attempt, uint64_t expected_epoch);
  void requestParkHold(int attempt = 0);
  void publishTerminalMode(bool active);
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
  auto mode_client = std::make_shared<rclcpp::Client<aid_robot_msgs::srv::SetString>>();
  mode_client->ready = true;
  mode_client->respond_success = true;
  server.motor_mode_client_ = mode_client;
  server.action_safety_generation_ = server.motion_safety_.generation();
  server.startChargingHolding();
  server.charging_holding_start_time_ = std::chrono::steady_clock::now() - std::chrono::seconds(181);
  server.chargingHoldingLoop();
  mode_client->drain();
  assert(!server.charging_holding_active_ && publisher.sent.back() == 0.0);
  assert(server.terminal_pub_.sent.back() == false);
  assert(mode_client->requests == 1 && mode_client->last_data == "park_hold");
  assert(!server.phase_events.empty() && server.phase_events.back() == "park_hold_engaged");
  blocked = false;
  try {server.startChargingHolding();} catch (const opennav_docking_core::FailedToControl &) {blocked = true;}
  assert(blocked);  // expiry cannot silently restart the old hold

  // Stale retry epoch must not send park_hold after stopChargingHolding() cancels it.
  server.phase_events.clear();
  mode_client->ready = false;
  server.scheduled_retries.clear();
  server.action_safety_generation_ = server.motion_safety_.generation();
  server.startChargingHolding();
  server.charging_holding_start_time_ = std::chrono::steady_clock::now() - std::chrono::seconds(181);
  server.chargingHoldingLoop();
  assert(server.scheduled_retries.size() == 1);
  server.stopChargingHolding();  // increments park_hold_epoch_ & cancels timer
  mode_client->ready = true;
  server.scheduled_retries.front()();  // stale timer callback fires
  assert(mode_client->requests == 1);  // no new park_hold request sent!
}
'''
with tempfile.TemporaryDirectory(prefix='haier-hold-race-') as tmp:
    cpp = Path(tmp) / 'race.cpp'
    binary = Path(tmp) / 'race'
    cpp.write_text(fixture)
    subprocess.run(['c++', '-std=c++17', '-pthread', '-I', str(root / 'src/opennav_docking/opennav_docking/include'), str(cpp), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True, timeout=5)
print('hold stop publishes zero after any in-flight holding command: PASS')
