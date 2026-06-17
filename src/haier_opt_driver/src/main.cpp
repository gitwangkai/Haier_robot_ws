#include <rclcpp/rclcpp.hpp>
#include "haier_opt_driver/fish_driver_node.hpp"

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<haier_opt_driver::FishDriverNode>();

    // 2 线程：
    //   Thread-1 = service_cb_group（处理阻塞服务调用）
    //   Thread-2 = general_cb_group（处理 timer/订阅 及 /arm_driver_notify 响应）
    // Thread-2 保证 notify 的 future 能被正常触发，不会死锁
    rclcpp::executors::MultiThreadedExecutor executor(
        rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);

    try {
        executor.spin();
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("main"), "Exception: %s", e.what());
    }
    node->stopAllDrivers();
    rclcpp::shutdown();
    return 0;
}
