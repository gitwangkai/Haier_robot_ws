#ifndef _AID_SENSOR_MONITOR_MANAGE_MANAGE_H
#define _AID_SENSOR_MONITOR_MANAGE_MANAGE_H

#include <variant>

#include <jsoncpp/json/json.h>

#include <rclcpp/rclcpp.hpp>

#include "aid_robot_msgs/srv/general_interface.hpp"

#include "manage/node_manage.h"
#include "manage/sensor_manage.h"

typedef struct _RequestInfo{
    enum class Type{
        kSearchStatus,
        kSearchAndSet
    };
    _RequestInfo(void){
        type = Type::kSearchStatus;
    }
    Type type;
}RequestInfo;
using ResponseValue = std::variant<std::string,Json::Value>;

class Manage : public rclcpp::Node{
public:
    explicit Manage(const std::string &name,const rclcpp::NodeOptions & options);
    ~Manage(void);
    void InitManage(void);
    void ExitManage(void);
private:
    void TaskThreadInfo(void);
    void AidRobotSensorNodeService(
        const std::shared_ptr<aid_robot_msgs::srv::GeneralInterface::Request> request,
        std::shared_ptr<aid_robot_msgs::srv::GeneralInterface::Response> response);
    bool AnalyzeRequestJson(const std::string& body,RequestInfo& request);
    std::string ResponseToJson(bool success,const std::string& msg,const Json::Value& data);
private:
    rclcpp::Service<aid_robot_msgs::srv::GeneralInterface>::SharedPtr status_server_;
    rclcpp::CallbackGroup::SharedPtr group_;
    std::thread task_thread_;
    std::shared_ptr<NodeManage> node_manage_;
    std::shared_ptr<SensorManage> sensor_manage_;
    Json::CharReaderBuilder json_builder_;
    std::atomic_bool system_timeout_{false};
};








#endif


