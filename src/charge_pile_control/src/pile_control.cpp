#include "pile_control.h"

#include <algorithm>
#include <chrono>

static constexpr uint32_t kCmdSendId  = 0x312;
static constexpr uint32_t kCmdReplyId = 0x112;
static constexpr double   kTimeoutSec = 2.0;

PileControl::PileControl() : Node("pile_control_node") {
    sub_cbg_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    srv_cbg_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    can_pub_ = this->create_publisher<can_msgs::msg::Frame>(
        "CAN/can0/transmit", 10);

    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = sub_cbg_;
    can_sub_ = this->create_subscription<can_msgs::msg::Frame>(
        "CAN/can0/receive", 10,
        std::bind(&PileControl::canCallback, this, std::placeholders::_1),
        sub_opts);

    open_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "open_pile",
        std::bind(&PileControl::onOpenPile, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, srv_cbg_);

    close_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "close_pile",
        std::bind(&PileControl::onClosePile, this,
                  std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, srv_cbg_);

    this->declare_parameter("max_retries", 20);
    this->get_parameter("max_retries", max_retries_);
    RCLCPP_INFO(this->get_logger(), "pile_control_node start success, max_retries=%d", max_retries_);
}

void PileControl::canCallback(const can_msgs::msg::Frame::SharedPtr msg) {
    if (msg->id != kCmdReplyId) {
        return;
    }

    std::lock_guard<std::mutex> lock(mtx_);
    reply_received_ = true;
    reply_data_     = msg->data[0];
    cv_.notify_one();
}

bool PileControl::sendAndWait(uint8_t data0) {
    {
        std::lock_guard<std::mutex> lock(mtx_);
        reply_received_ = false;
    }

    can_msgs::msg::Frame frame;
    frame.id  = kCmdSendId;
    frame.dlc = 6;
    std::fill(frame.data.begin(), frame.data.end(), 0);
    frame.data[0] = data0;
    can_pub_->publish(frame);

    std::unique_lock<std::mutex> lock(mtx_);
    if (!cv_.wait_for(lock, std::chrono::duration<double>(kTimeoutSec),
                      [this]() { return reply_received_; })) {
        RCLCPP_WARN(this->get_logger(), "等待充电桩回复超时");
        return false;
    }

    if (reply_data_ == 1) {
        return true;
    } else if (reply_data_ == 2) {
        RCLCPP_WARN(this->get_logger(), "充电桩未响应");
    } else {
        RCLCPP_WARN(this->get_logger(), "充电桩操作失败, reply=%d", reply_data_);
    }
    return false;
}

void PileControl::onOpenPile(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    RCLCPP_INFO(this->get_logger(), "收到 open_pile 请求");

    for (int i = 0; i < max_retries_; ++i) {
        if (i > 0) {
            RCLCPP_WARN(this->get_logger(), "open_pile 重试 %d/%d",
                        i, max_retries_ - 1);
        }
        if (sendAndWait(1)) {
            response->success = true;
            response->message = "充电桩已开启";
            RCLCPP_INFO(this->get_logger(), "open_pile 成功");
            return;
        }
    }

    response->success = false;
    response->message = "开启充电桩失败: 超过最大重试次数";
    RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
}

void PileControl::onClosePile(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    RCLCPP_INFO(this->get_logger(), "收到 close_pile 请求");

    for (int i = 0; i < max_retries_; ++i) {
        if (i > 0) {
            RCLCPP_WARN(this->get_logger(), "close_pile 重试 %d/%d",
                        i, max_retries_ - 1);
        }
        if (sendAndWait(0)) {
            response->success = true;
            response->message = "充电桩已关闭";
            RCLCPP_INFO(this->get_logger(), "close_pile 成功");
            return;
        }
    }

    response->success = false;
    response->message = "关闭充电桩失败: 超过最大重试次数";
    RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
}
