#include "rclcpp/rclcpp.hpp"
#include <dm_imu/imu_driver.h>
#include <iostream>
#include <thread>
#include <condition_variable>
#include <memory>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    
    // Create node options
    rclcpp::NodeOptions options;
    options.allow_undeclared_parameters(true);
    options.automatically_declare_parameters_from_overrides(true);
    
    // Create and spin the node
    auto imu_node = std::make_shared<dmbot_serial::DmImu>(options);
    
    // Use multi-threaded executor for better performance
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(imu_node);
    
    
    executor.spin();
    
    rclcpp::shutdown();
    return 0;
}