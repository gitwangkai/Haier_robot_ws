
#include <rclcpp/rclcpp.hpp>

#include "log/common_log.h"
#include "manage/manage.h"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    InitSpdLog("/var/log/aidlux_log","aid_sensor_monitor.txt");
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    // options.allow_undeclared_parameters(true);
    auto node = std::make_shared<Manage>("aid_sensor_monitor",options);
    node->InitManage();

    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);;
    executor.spin();
    node->ExitManage();

    rclcpp::shutdown();
    return 0;
}