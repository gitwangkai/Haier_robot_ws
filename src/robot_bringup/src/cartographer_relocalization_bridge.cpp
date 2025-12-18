#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "cartographer_ros_msgs/srv/finish_trajectory.hpp"
#include "cartographer_ros_msgs/srv/get_trajectory_states.hpp"
#include "cartographer_ros_msgs/srv/start_trajectory.hpp"
#include "cartographer_ros_msgs/msg/trajectory_states.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class CartographerRelocalizationBridge final : public rclcpp::Node {
 public:
  CartographerRelocalizationBridge() : rclcpp::Node("cartographer_relocalization_bridge") {
    configuration_directory_ = declare_parameter<std::string>("configuration_directory", "");
    configuration_basename_ = declare_parameter<std::string>("configuration_basename", "");

    initialpose_topic_ = declare_parameter<std::string>("initialpose_topic", "/initialpose");

    finish_trajectory_service_ = declare_parameter<std::string>("finish_trajectory_service", "finish_trajectory");
    start_trajectory_service_ = declare_parameter<std::string>("start_trajectory_service", "start_trajectory");
    get_trajectory_states_service_ =
        declare_parameter<std::string>("get_trajectory_states_service", "get_trajectory_states");

    // If set >= 0, always use it as relative_to_trajectory_id for start_trajectory.
    // If -1, auto-select a stable non-DELETED trajectory (prefer FROZEN/FINISHED).
    relative_to_override_ = declare_parameter<int32_t>("relative_to_trajectory_id", -1);

    finish_timeout_sec_ = declare_parameter<double>("finish_timeout_sec", 2.0);
    start_timeout_sec_ = declare_parameter<double>("start_timeout_sec", 2.0);
    states_timeout_sec_ = declare_parameter<double>("states_timeout_sec", 1.0);

    if (configuration_directory_.empty() || configuration_basename_.empty()) {
      RCLCPP_WARN(get_logger(),
                  "configuration_directory/configuration_basename is empty; relocalization will fail until set.");
    }

    // Use a dedicated node for service calls. Calling rclcpp::spin_until_future_complete()
    // on a node that is already being spun by an executor throws:
    // "Node '...' has already been added to an executor."
    service_node_ = rclcpp::Node::make_shared("cartographer_relocalization_bridge_client");

    finish_client_ = service_node_->create_client<cartographer_ros_msgs::srv::FinishTrajectory>(finish_trajectory_service_);
    start_client_ = service_node_->create_client<cartographer_ros_msgs::srv::StartTrajectory>(start_trajectory_service_);
    states_client_ = service_node_->create_client<cartographer_ros_msgs::srv::GetTrajectoryStates>(
      get_trajectory_states_service_);

    initialpose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        initialpose_topic_, rclcpp::QoS(1).reliable(),
        std::bind(&CartographerRelocalizationBridge::onInitialPose, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Listening on %s; will call %s/%s for relocalization.",
                initialpose_topic_.c_str(), finish_trajectory_service_.c_str(), start_trajectory_service_.c_str());
  }

 private:
  void onInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
    const auto now = this->now();
    if (last_relocalize_time_ && (now - *last_relocalize_time_) < rclcpp::Duration(500ms)) {
      return;
    }
    last_relocalize_time_ = now;

    const auto states = getTrajectoryStates();
    const int32_t reference_id = selectReferenceTrajectoryId(states);

    const auto active_ids = getActiveTrajectoryIdsFromStates(states);
    for (const auto trajectory_id : active_ids) {
      if (trajectory_id == reference_id) {
        continue;
      }
      (void)finishTrajectory(trajectory_id);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    if (!startTrajectory(msg->pose.pose, reference_id)) {
      RCLCPP_ERROR(get_logger(), "Relocalization failed (start_trajectory). Check Cartographer is running and config params.");
    }
  }

  std::optional<cartographer_ros_msgs::msg::TrajectoryStates> getTrajectoryStates() {
    if (!states_client_->wait_for_service(std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(states_timeout_sec_)))) {
      return std::nullopt;
    }

    auto req = std::make_shared<cartographer_ros_msgs::srv::GetTrajectoryStates::Request>();
    auto fut = states_client_->async_send_request(req);

    if (rclcpp::spin_until_future_complete(service_node_, fut,
                                           std::chrono::duration_cast<std::chrono::nanoseconds>(
                                               std::chrono::duration<double>(states_timeout_sec_))) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      return std::nullopt;
    }

    const auto resp = fut.get();
    return resp->trajectory_states;
  }

  static std::vector<int32_t> getActiveTrajectoryIdsFromStates(
      const std::optional<cartographer_ros_msgs::msg::TrajectoryStates> &states_opt) {
    std::vector<int32_t> ids;
    if (!states_opt) {
      return ids;
    }
    const auto &states = *states_opt;
    const size_t n = std::min(states.trajectory_id.size(), states.trajectory_state.size());
    for (size_t i = 0; i < n; ++i) {
      if (states.trajectory_state[i] == cartographer_ros_msgs::msg::TrajectoryStates::ACTIVE) {
        ids.push_back(states.trajectory_id[i]);
      }
    }
    return ids;
  }

  int32_t selectReferenceTrajectoryId(
      const std::optional<cartographer_ros_msgs::msg::TrajectoryStates> &states_opt) {
    if (relative_to_override_ >= 0) {
      return relative_to_override_;
    }

    // Auto-select: prefer a stable non-DELETED trajectory that likely represents the loaded map.
    if (!states_opt) {
      return current_trajectory_id_.value_or(0);
    }

    const auto &states = *states_opt;
    const size_t n = std::min(states.trajectory_id.size(), states.trajectory_state.size());

    auto pick_first = [&](uint8_t desired_state) -> std::optional<int32_t> {
      for (size_t i = 0; i < n; ++i) {
        if (states.trajectory_state[i] == desired_state) {
          return states.trajectory_id[i];
        }
      }
      return std::nullopt;
    };

    if (auto id = pick_first(cartographer_ros_msgs::msg::TrajectoryStates::FROZEN)) {
      return *id;
    }
    if (auto id = pick_first(cartographer_ros_msgs::msg::TrajectoryStates::FINISHED)) {
      return *id;
    }
    if (auto id = pick_first(cartographer_ros_msgs::msg::TrajectoryStates::ACTIVE)) {
      return *id;
    }

    // Last resort: pick any non-DELETED trajectory.
    for (size_t i = 0; i < n; ++i) {
      if (states.trajectory_state[i] != cartographer_ros_msgs::msg::TrajectoryStates::DELETED) {
        return states.trajectory_id[i];
      }
    }
    return 0;
  }

  bool finishTrajectory(int32_t trajectory_id) {
    if (!finish_client_->wait_for_service(std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(finish_timeout_sec_)))) {
      RCLCPP_WARN(get_logger(), "finish_trajectory service not available.");
      return false;
    }

    auto req = std::make_shared<cartographer_ros_msgs::srv::FinishTrajectory::Request>();
    req->trajectory_id = trajectory_id;

    auto fut = finish_client_->async_send_request(req);
    if (rclcpp::spin_until_future_complete(service_node_, fut,
                                           std::chrono::duration_cast<std::chrono::nanoseconds>(
                                               std::chrono::duration<double>(finish_timeout_sec_))) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_WARN(get_logger(), "finish_trajectory call timed out.");
      return false;
    }

    const auto resp = fut.get();
    if (resp->status.code != 0) {
      RCLCPP_WARN(get_logger(), "finish_trajectory(%d) failed: %s", trajectory_id, resp->status.message.c_str());
      return false;
    }

    RCLCPP_INFO(get_logger(), "Finished trajectory %d", trajectory_id);
    return true;
  }

  bool startTrajectory(const geometry_msgs::msg::Pose &initial_pose, int32_t relative_to_trajectory_id) {
    if (configuration_directory_.empty() || configuration_basename_.empty()) {
      RCLCPP_ERROR(get_logger(), "Missing configuration_directory/configuration_basename parameters.");
      return false;
    }

    if (!start_client_->wait_for_service(std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(start_timeout_sec_)))) {
      RCLCPP_ERROR(get_logger(), "start_trajectory service not available.");
      return false;
    }

    auto req = std::make_shared<cartographer_ros_msgs::srv::StartTrajectory::Request>();
    req->configuration_directory = configuration_directory_;
    req->configuration_basename = configuration_basename_;
    req->use_initial_pose = true;
    req->initial_pose = initial_pose;
    req->relative_to_trajectory_id = relative_to_trajectory_id;

    auto fut = start_client_->async_send_request(req);
    if (rclcpp::spin_until_future_complete(service_node_, fut,
                                           std::chrono::duration_cast<std::chrono::nanoseconds>(
                                               std::chrono::duration<double>(start_timeout_sec_))) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "start_trajectory call timed out.");
      return false;
    }

    const auto resp = fut.get();
    if (resp->status.code != 0) {
      RCLCPP_ERROR(get_logger(), "start_trajectory failed: %s", resp->status.message.c_str());
      return false;
    }

    current_trajectory_id_ = resp->trajectory_id;
    RCLCPP_INFO(get_logger(), "Started trajectory %d from RViz initial pose", resp->trajectory_id);
    return true;
  }

  std::string configuration_directory_;
  std::string configuration_basename_;
  std::string initialpose_topic_;

  std::string finish_trajectory_service_;
  std::string start_trajectory_service_;
  std::string get_trajectory_states_service_;

  double finish_timeout_sec_;
  double start_timeout_sec_;
  double states_timeout_sec_;

  int32_t relative_to_override_;

  rclcpp::Client<cartographer_ros_msgs::srv::FinishTrajectory>::SharedPtr finish_client_;
  rclcpp::Client<cartographer_ros_msgs::srv::StartTrajectory>::SharedPtr start_client_;
  rclcpp::Client<cartographer_ros_msgs::srv::GetTrajectoryStates>::SharedPtr states_client_;

  rclcpp::Node::SharedPtr service_node_;

  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialpose_sub_;

  std::optional<int32_t> current_trajectory_id_;
  std::optional<rclcpp::Time> last_relocalize_time_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CartographerRelocalizationBridge>());
  rclcpp::shutdown();
  return 0;
}
