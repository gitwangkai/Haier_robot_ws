#ifndef CHARGE_PILE_CONTROL_PILE_SET_HPP_
#define CHARGE_PILE_CONTROL_PILE_SET_HPP_

#include "pile_control.h"
#include "aid_robot_msgs/srv/set_string.hpp"

class SetPile : public PileControl {
public:
    SetPile();
    void setPileId(
        const std::shared_ptr<aid_robot_msgs::srv::SetString::Request> request,
        std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response);
    void getPileId(
        const std::shared_ptr<aid_robot_msgs::srv::SetString::Request> request,
        std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response);
    void setPileChannel(
        const std::shared_ptr<aid_robot_msgs::srv::SetString::Request> request,
        std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response);
    bool sendAndWaitConfig(uint32_t send_id, int can_data, uint32_t replay_id);
    void setCallback(const can_msgs::msg::Frame::SharedPtr msg);
private:
    rclcpp::Service<aid_robot_msgs::srv::SetString>::SharedPtr set_id_srv_;
    rclcpp::Service<aid_robot_msgs::srv::SetString>::SharedPtr get_id_srv_;
    rclcpp::Service<aid_robot_msgs::srv::SetString>::SharedPtr set_channel_srv_;
    
    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr set_can_sub_;
    std::mutex              set_mtx_;
    std::condition_variable set_cv_;
    bool                    set_reply_received_{false};
    int set_reply_data_ = 0;

    uint32_t kIdReplyId_ = 0x000; // 查询反馈
};


#endif