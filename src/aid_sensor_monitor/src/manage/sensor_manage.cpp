#include "manage/sensor_manage.h"

#include "base/common_function.hpp"
#include "sensor/camera_sensor.h"
#include "sensor/cliff_sensor.h"
#include "sensor/imu_sensor.h"
#include "sensor/laser_sensor.h"
#include "sensor/odom_sensor.h"
#include "sensor/pointcloud_sensor.h"
#include "sensor/pointcloud2_sensor.h"
#include "sensor/ultrasonic_sensor.h"

#include "log/common_log.h"

static const SpdLogger LOGGER = get_logger("sensor_manage");

SensorManage::SensorManage(const rclcpp::Node::SharedPtr& node){
    node_ = node;
}

SensorManage::~SensorManage(void){

}

void SensorManage::InitSensorManage(void){
    LoadSensorParam();
    sensor_status_pub_ = node_->create_publisher<std_msgs::msg::String>("/real_sensor_status", 5);
    group_reentrant_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    group_mutually_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
}

void SensorManage::LoadSensorParam(void){
    auto [all_params, _] = node_->list_parameters({"sensor_list"}, 10);

    std::unordered_map<std::string, SensorInfo> temp_items;
    for (const auto& param_name : all_params) {
        // 解析参数名：sensor_list.camera.0.topic → 分割为 ["sensor_list", "camera", "0", "topic"]
        auto parts = SplitStr(param_name, '.');
        if (parts.size() != 4) {
            LOG_WARN(LOGGER,"参数名格式错误：{}(应为 sensor_list.类型.索引.字段）", param_name);
            continue;
        }

        std::string sensor_type = parts[1];  // "camera"
        std::string index_str = parts[2];    // "0"
        std::string field = parts[3];        // "topic" 或 "desc" 或 "timeout"

        rclcpp::Parameter param;
        if (!node_->get_parameter(param_name, param)) {
            LOG_WARN(LOGGER, "参数 {} 读取失败", param_name);
            continue;
        }

        std::string key = sensor_type + "_" + index_str;
        if (field == "topic") {
            // topic 是字符串类型
            if (param.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
                temp_items[key].config.topic = param.as_string();
            } else {
                LOG_WARN(LOGGER, "参数 {} 类型错误（应为字符串）", param_name);
            }
        } else if (field == "desc") {
            // desc 是字符串类型
            if (param.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
                temp_items[key].config.desc = param.as_string();
            } else {
                LOG_WARN(LOGGER, "参数 {} 类型错误（应为字符串）", param_name);
            }
        } else if (field == "timeout") {
            // timeout 是double类型（支持int/float自动转换）
            if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE || 
                param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
                temp_items[key].config.timeout = param.as_double();
            } else {
                LOG_WARN(LOGGER, "参数 {} 类型错误（应为数值）", param_name);
                temp_items[key].config.timeout = 0.5;
            }
        } else if (field == "switch") {
            if (param.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
                temp_items[key].config.switch_status = param.as_bool();
            } else {
                LOG_WARN(LOGGER, "参数 {} 类型错误（应为布尔值）", param_name);
                temp_items[key].config.switch_status = true;
            }
        } else {
            LOG_WARN(LOGGER, "未知字段：{}", field);
        }
    }

    for(auto& [key,item]:temp_items){
        auto key_parts = SplitStr(key, '_');
        if (key_parts.size() != 2) 
            continue;

        std::string sensor_type = key_parts[0];

        if (item.config.topic.empty()) {
            LOG_WARN(LOGGER, "传感器类型 {} 的某个项缺少 topic,跳过", sensor_type.c_str());
            continue;
        }
        if (item.config.desc.empty()) {
            item.config.desc = "无描述"; 
            LOG_WARN(LOGGER, "传感器类型 {} 的某个项缺少 desc,跳过", sensor_type.c_str());
            continue;
        }
        if (std::fabs(item.config.timeout) < 1e-3) {
            item.config.timeout = 0.5;  
        }

        if(sensor_list_.find(item.config.topic) == sensor_list_.end()){
            item.sensor = nullptr;
            LOG_INFO(LOGGER, "sensor type:{}  topic:{} desc:{} switch:{} ", sensor_type,item.config.topic,item.config.desc,item.config.switch_status);
            if(GeneratorSensor(sensor_type,item)){
                sensor_list_.emplace(std::make_pair(item.config.topic,item));
            }
        }else{
            LOG_WARN(LOGGER, "传感器类型 {} 的 topic:{} 重复", sensor_type.c_str(),item.config.topic.c_str());
        }
    }
    for(auto& [_,item]:sensor_list_){
        item.sensor->Init();
    }
    LOG_INFO(LOGGER, "init sensor success total:{}", sensor_list_.size());
}

bool SensorManage::GeneratorSensor(const std::string& sensor_type,SensorInfo& info){
    std::shared_ptr<CommonBase> sensor = nullptr;
    rclcpp::CallbackGroup::SharedPtr group = nullptr;
    if(sensor_type == "camera"){
        sensor = std::make_shared<CameraSensor>();
        group = group_mutually_;
    }else if(sensor_type == "imu"){
        sensor = std::make_shared<ImuSensor>();
        group = group_reentrant_;
    }else if(sensor_type == "odom"){
        sensor = std::make_shared<OdomSensor>();
        group = group_reentrant_;
    }else if(sensor_type == "cliff"){
        sensor = std::make_shared<CliffSensor>();
        group = group_reentrant_;
    }else if(sensor_type == "laser"){
        sensor = std::make_shared<LaserSensor>();
        group = group_reentrant_;
    }else if(sensor_type == "ultrasonic"){
        sensor = std::make_shared<UltrasonicSensor>();
        group = nullptr;
    }else if(sensor_type == "pointcloud2"){
        sensor = std::make_shared<PointCloud2Sensor>();
        group = group_mutually_;
    }else if(sensor_type == "pointcloud"){
        sensor = std::make_shared<PointCloudSensor>();
        group = group_mutually_;
    }else{
        LOG_WARN(LOGGER, "传感器类型 {} 不支持", sensor_type.c_str());
    }
    sensor->set_info(node_,info.config,group);
    info.sensor = std::move(sensor);
    return true;

}


void SensorManage::DealSensorStatus(void){
    for(auto& [_,item]:sensor_list_){
        item.sensor->UpdateSensorStatus();
    }
    PublishSensorStatus();
}

Json::Value SensorManage::get_sensor_json(void){

    bool all_status = true;
    Json::Value sensors;
    for(auto& [_,item]:sensor_list_){
        if(item.sensor->get_status() == false){
            std::string info = item.config.desc+"数据异常";
            sensors.append(info);
            all_status = false;
        }
    }

    Json::Value sensor_status;
    sensor_status["status"] = all_status;
    sensor_status["sensors"] = sensors;
    return sensor_status;

}

void SensorManage::PublishSensorStatus(void){

    bool all_status = true;
    Json::Value sensors;
    for(auto& [_,item]:sensor_list_){
        bool status = item.sensor->get_status();
        Json::Value info;
        info[item.config.desc] = status;
        sensors.append(info);
        if(status == false){
            all_status = false;
        }
    }
    Json::Value root;
    root["status"] = all_status;
    root["sensors"] = sensors;


    std_msgs::msg::String msg;
    Json::FastWriter writer;
    msg.data = std::move(writer.write(root));
    sensor_status_pub_->publish(msg);

}

