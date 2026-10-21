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

    // /joint_states is standard reliable (chassis, head)
    sub_main_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (size_t i = 0; i < msg->name.size(); ++i) {
          const auto &raw_name = msg->name[i];
          double pos = (i < msg->position.size()) ? msg->position[i] : 0.0;
          
          auto alias_it = alias_map_.find(raw_name);
          const std::string &target_name = (alias_it != alias_map_.end()) ? alias_it->second : raw_name;
          
          auto idx_it = name_to_idx_.find(target_name);
          if (idx_it != name_to_idx_.end()) {
            positions_[idx_it->second] = pos;
          }
        }
      });

    // /arm_joint_states is high frequency BEST_EFFORT (dual 7-DoF arms)
    rclcpp::QoS arm_qos(10);
    arm_qos.best_effort();
    sub_arm_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/arm_joint_states", arm_qos,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (size_t i = 0; i < msg->name.size(); ++i) {
          const auto &raw_name = msg->name[i];
          double pos = (i < msg->position.size()) ? msg->position[i] : 0.0;
          auto idx_it = name_to_idx_.find(raw_name);
          if (idx_it != name_to_idx_.end()) {
            positions_[idx_it->second] = pos;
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
