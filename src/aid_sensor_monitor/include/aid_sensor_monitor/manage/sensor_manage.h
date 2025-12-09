#ifndef _AID_SENSOR_MONITOR_MANAGE_SENSOR_MANAGE_H
#define _AID_SENSOR_MONITOR_MANAGE_SENSOR_MANAGE_H

#include <memory>
#include <unordered_map>

#include <jsoncpp/json/json.h>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "base/common_base.h"

typedef struct _SensorInfo{
    SensorConfig config;
    std::shared_ptr<CommonBase> sensor;
}SensorInfo;


class SensorManage{
public:
    explicit SensorManage(const rclcpp::Node::SharedPtr& node);
    ~SensorManage(void);
    void InitSensorManage(void);
    void DealSensorStatus(void);
    Json::Value get_sensor_json(void);
private:
    void LoadSensorParam(void);
    bool GeneratorSensor(const std::string& sensor_type,SensorInfo& info);
    void PublishSensorStatus(void);
private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr sensor_status_pub_;
    rclcpp::CallbackGroup::SharedPtr group_mutually_;
    rclcpp::CallbackGroup::SharedPtr group_reentrant_;
    std::unordered_map<std::string,SensorInfo> sensor_list_;
};








#endif


