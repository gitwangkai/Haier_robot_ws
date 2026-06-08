#include <rclcpp/rclcpp.hpp>
#include "localization_confidence/localization_confidence_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<localization_confidence::LocalizationConfidenceNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
