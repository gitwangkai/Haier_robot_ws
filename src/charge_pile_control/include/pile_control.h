#ifndef PILE_CONTROL_H_
#define PILE_CONTROL_H_

#include <condition_variable>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "can_msgs/msg/frame.hpp"
#include "std_srvs/srv/trigger.hpp"

class PileControl : public rclcpp::Node {
public:
    PileControl();

protected:
    void canCallback(const can_msgs::msg::Frame::SharedPtr msg);

    bool sendAndWait(uint8_t data0);

    void onOpenPile(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response);

    void onClosePile(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response);

    rclcpp::CallbackGroup::SharedPtr sub_cbg_;
    rclcpp::CallbackGroup::SharedPtr srv_cbg_;

    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr    can_pub_;
    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_sub_;

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr open_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr close_srv_;

    std::mutex              mtx_;
    std::condition_variable cv_;
    bool                    reply_received_{false};
    uint8_t                 reply_data_{0};

    int max_retries_{20};
};

#endif  // PILE_CONTROL_H_
