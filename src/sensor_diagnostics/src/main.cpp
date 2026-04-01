#include <rclcpp/rclcpp.hpp>
#include "sensor_diagnostics/sensor_diagnostics_node.hpp"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<sensor_diagnostics::SensorDiagnosticsNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
