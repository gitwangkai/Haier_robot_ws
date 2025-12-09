#include "base/common_base.h"

#include "log/common_log.h"

static const SpdLogger LOGGER = get_logger("common");

CommonBase::CommonBase(void){

}

CommonBase::~CommonBase(void){

}

void CommonBase::set_info(rclcpp::Node::SharedPtr node,const SensorConfig& config,rclcpp::CallbackGroup::SharedPtr group){
    config_ = config;
    node_weak_ = node;
    time_ = node->now();
    group_ = group;
    LOG_WARN(LOGGER,"sensor topic:{} desc:{}",config_.topic,config_.switch_status);
}

bool CommonBase::get_status(void) const{
    return status_.load();
}

void CommonBase::Init(void){
    BaseInit();
}

void CommonBase::UpdateSensorStatus(void){
    auto node = node_weak_.lock();
    if(node){
        if(config_.switch_status == false){
            status_.store(true);
            time_ = node->now();
            return;
        }
        auto duration = node->now() - time_;
        if(duration.seconds() > config_.timeout){
            if(status_.load() == true){
                LOG_WARN(LOGGER,"sensor topic:{} desc:{} timeout: {:.4f}",config_.topic.c_str(),config_.desc.c_str(),config_.timeout);
            }
            status_.store(false);
        }else{
            if(status_.load() == false){
                LOG_WARN(LOGGER,"sensor topic:{} desc:{} recovery",config_.topic.c_str(),config_.desc.c_str(),config_.timeout);
            }
            status_.store(true);
        }
    }
}

void CommonBase::SensorUpdateTime(void){
    if(config_.switch_status== false){
        return;
    }
    auto node = node_weak_.lock();
    if(node){
        time_ = node->now();
    }
}










