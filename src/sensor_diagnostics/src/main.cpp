#include <rclcpp/rclcpp.hpp>
#include "sensor_diagnostics/sensor_diagnostics_node.hpp"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<sensor_diagnostics::SensorDiagnosticsNode>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
