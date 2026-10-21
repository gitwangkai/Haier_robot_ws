#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <unordered_map>
#include <vector>
#include <string>
#include <mutex>
#include <chrono>

using namespace std::chrono_literals;

class JointStateAggregator : public rclcpp::Node {
public:
  JointStateAggregator() : Node("joint_state_aggregator") {
    // 17 target joints expected by robot URDF / MoveIt
    joint_names_ = {
      "bozi_joint",
      "left_arm_J1_joint", "left_arm_J2_joint", "left_arm_J3_joint",
      "left_arm_J4_joint", "left_arm_J5_joint", "left_arm_J6_wrist_1_joint", "left_arm_J6_wrist_2_joint",
      "right_arm_J1_joint", "right_arm_J2_joint", "right_arm_J3_joint",
      "right_arm_J4_joint", "right_arm_J5_joint", "right_arm_J6_wrist_1_joint", "right_arm_J6_wrist_2_joint",
      "left_wheel_joint", "right_wheel_joint"
    };

    positions_.assign(joint_names_.size(), 0.0);
    for (size_t i = 0; i < joint_names_.size(); ++i) {
      name_to_idx_[joint_names_[i]] = i;
    }

    // Name aliases
    alias_map_["joint_head_joint"] = "bozi_joint";
    alias_map_["wheel_left_joint"] = "left_wheel_joint";
    alias_map_["wheel_right_joint"] = "right_wheel_joint";

    // Publisher for /moveit_joint_states
    pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/moveit_joint_states", 10);

    // Fast path: subscribe to /joint_states (standard reliable)
    sub_main_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_main_time_).count() < 28) {
          return;
        }
        last_main_time_ = now;

        std::lock_guard<std::mutex> lock(mutex_);
        if (main_indices_.empty() || main_indices_.size() != msg->name.size()) {
          main_indices_.clear();
          for (size_t i = 0; i < msg->name.size(); ++i) {
            const auto &raw = msg->name[i];
            auto alias_it = alias_map_.find(raw);
            const std::string &target = (alias_it != alias_map_.end()) ? alias_it->second : raw;
            auto idx_it = name_to_idx_.find(target);
            if (idx_it != name_to_idx_.end()) {
              main_indices_.push_back({i, idx_it->second});
            }
          }
        }

        for (const auto &pair : main_indices_) {
          if (pair.first < msg->position.size()) {
            positions_[pair.second] = msg->position[pair.first];
          }
        }
      });

    // Fast path: subscribe to /arm_joint_states (high frequency BEST_EFFORT)
    rclcpp::QoS arm_qos(1);
    arm_qos.best_effort();
    sub_arm_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/arm_joint_states", arm_qos,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_arm_time_).count() < 28) {
          return;
        }
        last_arm_time_ = now;

        std::lock_guard<std::mutex> lock(mutex_);
        if (arm_indices_.empty() || arm_indices_.size() != msg->name.size()) {
          arm_indices_.clear();
          for (size_t i = 0; i < msg->name.size(); ++i) {
            auto idx_it = name_to_idx_.find(msg->name[i]);
            if (idx_it != name_to_idx_.end()) {
              arm_indices_.push_back({i, idx_it->second});
            }
          }
        }

        for (const auto &pair : arm_indices_) {
          if (pair.first < msg->position.size()) {
            positions_[pair.second] = msg->position[pair.first];
          }
        }
      });

    // 30 Hz aggregation timer (33ms)
    timer_ = this->create_wall_timer(
      33ms, [this]() {
        sensor_msgs::msg::JointState out_msg;
        out_msg.header.stamp = this->now();
        {
          std::lock_guard<std::mutex> lock(mutex_);
          out_msg.name = joint_names_;
          out_msg.position = positions_;
        }
        pub_->publish(out_msg);
      });

    RCLCPP_INFO(this->get_logger(),
      "C++ JointStateAggregator active: bridging /joint_states and /arm_joint_states -> /moveit_joint_states at 30Hz");
  }

private:
  std::vector<std::string> joint_names_;
  std::vector<double> positions_;
  std::unordered_map<std::string, size_t> name_to_idx_;
  std::unordered_map<std::string, std::string> alias_map_;
  std::vector<std::pair<size_t, size_t>> main_indices_;
  std::vector<std::pair<size_t, size_t>> arm_indices_;
  std::chrono::steady_clock::time_point last_main_time_{std::chrono::steady_clock::now()};
  std::chrono::steady_clock::time_point last_arm_time_{std::chrono::steady_clock::now()};
  std::mutex mutex_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_main_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_arm_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<JointStateAggregator>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
