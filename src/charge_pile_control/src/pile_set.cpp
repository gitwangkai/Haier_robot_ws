#include "pile_set.hpp"

static constexpr uint32_t kSetIdSendId   = 0x314; // 设置ID
static constexpr uint32_t kGetIdSendId   = 0x315; // 查询id
static constexpr uint32_t kGetIdReplyId     = 0x115; // 查询id反馈

static constexpr uint32_t kEmptyData     = 00; // can帧空数据
static constexpr uint32_t kChannelSendId   = 0x310; // 设置信道
static constexpr uint32_t kChannelReplayId     = 0x110; // 设置信道反馈
static constexpr uint32_t kNullReplay   = 0x000; // 无反馈
static constexpr double kTimeout     = 2.0; 
// 缺少 1.设置id的反馈 2.缺少查询信道id及其反馈
SetPile::SetPile(){
    set_id_srv_ = this->create_service<aid_robot_msgs::srv::SetString>(
        "set_pile_id",
        std::bind(&SetPile::setPileId, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, srv_cbg_);
    get_id_srv_ = this->create_service<aid_robot_msgs::srv::SetString>(
        "get_pile_id",
        std::bind(&SetPile::getPileId, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, srv_cbg_);
    set_channel_srv_ = this->create_service<aid_robot_msgs::srv::SetString>(
        "set_pile_channel",
        std::bind(&SetPile::setPileChannel, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, srv_cbg_);

    set_can_sub_ = this->create_subscription<can_msgs::msg::Frame>(
        "CAN/can3/receive", 10, std::bind(&SetPile::setCallback, this, std::placeholders::_1));
}
// 设置充电桩ID
void SetPile::setPileId(
    const std::shared_ptr<aid_robot_msgs::srv::SetString::Request> request,
    std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response) {
    
    int pile_id = 0;
    try {
        pile_id = std::stoi(request->data);
        if (pile_id < 0 || pile_id > 255){
            response->success = false;  
            response->message = "Please enter a valid decimal integer.";
            return;
        }
    } catch (const std::exception &e) {
        RCLCPP_INFO(this->get_logger(), "catch execption error %s: ", e.what());
        response->success = false;
        response->message = "Please enter a valid decimal integer.";
        return;
    }
    bool replay = sendAndWaitConfig(kSetIdSendId,pile_id,kNullReplay);
    if (replay) {
        response->success = true;
        response->message = "set id success";
    } else {
        response->success = false;
        response->message = "Retrieval timed out";
    }
}

// 获取充电桩ID 
void SetPile::getPileId(
    const std::shared_ptr<aid_robot_msgs::srv::SetString::Request> request,
    std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response) {
        
    bool replay = sendAndWaitConfig(kGetIdSendId,kEmptyData,kGetIdReplyId);
    if (replay) {
        response->success = true;
        response->message = "charge pile ID: " + std::to_string(set_reply_data_);
    } else {
        response->success = false;
        response->message = "Retrieval timed out, please check if an ID is set.";
    }
}

// 设置充电桩信道
void SetPile::setPileChannel(
    const std::shared_ptr<aid_robot_msgs::srv::SetString::Request> request,
    std::shared_ptr<aid_robot_msgs::srv::SetString::Response> response){
    int pile_channel = 0;
    try {
        pile_channel = std::stoi(request->data);
        if (pile_channel < 0 || pile_channel > 80){
            response->success = false;  
            response->message = "Please enter a valid decimal integer between 0 and 80.";
            return;
        }
    } catch (const std::exception &e) {
        RCLCPP_INFO(this->get_logger(), "catch execption error %s: ", e.what());
        response->success = false;
        response->message = "Please enter a valid decimal integer between 0 and 80.";
        return;
    }
    bool replay = sendAndWaitConfig(kChannelSendId,pile_channel,kChannelReplayId);
    if (replay) {
        response->success = true;
        response->message = "Channel 433 successfully configured, channel number";
    } else {
        response->success = false;
        response->message = "Channel setup failed.";
    }
}



void SetPile::setCallback(const can_msgs::msg::Frame::SharedPtr msg) {
    {
        std::lock_guard<std::mutex>lock(set_mtx_);
        if (msg->id != kIdReplyId_) {
            // RCLCPP_INFO(this->get_logger(), "replay id: %X", kIdReplyId_);
            return;
        }
        set_reply_data_ = msg->data[0];
        set_reply_received_ = true;
    }
    set_cv_.notify_one();
}

bool SetPile::sendAndWaitConfig(uint32_t send_id, int can_data, uint32_t replay_id) {
    {
        std::lock_guard<std::mutex>lock(set_mtx_);
        set_reply_received_ = false;
        kIdReplyId_ =  replay_id;
        RCLCPP_INFO(this->get_logger(), "replay id: %X", kIdReplyId_);
    }

    auto can_msg = can_msgs::msg::Frame();
    can_msg.id   = send_id;
    can_msg.dlc  = 8;
    std::fill(can_msg.data.begin(), can_msg.data.end(), 0);
    can_msg.data[0] = static_cast<uint8_t>(can_data);
    can_pub_->publish(can_msg);
    if (replay_id == kNullReplay) {
        return true;
    }
    RCLCPP_INFO(this->get_logger(), "wait for replay_id %X replay", kIdReplyId_);
    std::unique_lock<std::mutex>lock(set_mtx_);
    if (!set_cv_.wait_for(lock,
        std::chrono::duration<double>(kTimeout),
        [this](){return set_reply_received_;})) {
        return false;
    }
    lock.unlock();
    RCLCPP_INFO(this->get_logger(), "id %x replay data :%d", send_id, set_reply_data_);
    if (replay_id == kGetIdReplyId) {
        return true;
    }
    return (set_reply_data_ == 1);
}
