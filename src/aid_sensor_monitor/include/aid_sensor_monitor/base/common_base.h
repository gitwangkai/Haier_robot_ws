#ifndef _AID_SENSOR_MONITOR_BASE_COMMON_BASE_H
#define _AID_SENSOR_MONITOR_BASE_COMMON_BASE_H

#include <string>
#include <atomic>

#include <rclcpp/node.hpp>
#include <rclcpp/time.hpp>

#include "sensor/sensor_config.h"

class CommonBase{
public:
    CommonBase(void);
    virtual ~CommonBase(void);

    void set_info(rclcpp::Node::SharedPtr node,const SensorConfig& config,rclcpp::CallbackGroup::SharedPtr group);
    bool get_status(void) const;
    void Init(void);
    void UpdateSensorStatus(void);
protected:
    virtual void BaseInit(void) = 0;
    void SensorUpdateTime(void);
protected:
    std::weak_ptr<rclcpp::Node> node_weak_;
    rclcpp::CallbackGroup::WeakPtr group_;
    std::atomic_bool status_{true};
    SensorConfig config_;
    rclcpp::Time time_;
};
























#endif


