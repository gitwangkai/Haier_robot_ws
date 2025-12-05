#include "manage/manage.h"

#include "log/common_log.h"

static const SpdLogger LOGGER = get_logger("manage");

Manage::Manage(const std::string &name,const rclcpp::NodeOptions & options):
Node(name,options){

}

Manage::~Manage(void){

}
void Manage::InitManage(void){
    node_manage_ = std::make_shared<NodeManage>(shared_from_this());
    node_manage_->InitNodeManage();

    sensor_manage_ = std::make_shared<SensorManage>(shared_from_this());
    sensor_manage_->InitSensorManage();

    task_thread_ = std::thread(&Manage::TaskThreadInfo, this);
    group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    using std::placeholders::_1;
    using std::placeholders::_2;
    status_server_ = this->create_service<aid_robot_msgs::srv::GeneralInterface>(
        "/aid_sensor_node_status", std::bind(&Manage::AidRobotSensorNodeService, this, _1, _2),rmw_qos_profile_default,group_);
    LOG_INFO(LOGGER, "manage init system success");
}
void Manage::ExitManage(void){
    if (task_thread_.joinable()) {
        task_thread_.join();
    }
    LOG_INFO(LOGGER, "manage exit system success");
}


void Manage::TaskThreadInfo(void){
    rclcpp::Time start_time = this->now();
    double wait_system_ready = 3.0;
    while (rclcpp::ok()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        if(system_timeout_.load() == false){
            auto duration = this->now() - start_time;
            if(duration.seconds() < wait_system_ready){
                continue;
            }
            if(duration.seconds() > 5.0){
                system_timeout_.store(true);
                LOG_INFO(LOGGER, "manage system timeout success");
            }
        }
        node_manage_->DealNodeStatus();
        sensor_manage_->DealSensorStatus();
}
}


bool Manage::AnalyzeRequestJson(const std::string& body,RequestInfo& request){
    std::unique_ptr<Json::CharReader> reader(json_builder_.newCharReader());
    std::string errors = "";
    Json::Value root;
    try
    {
        if(reader->parse(body.c_str(),body.c_str()+body.size(),&root,&errors) == false){
            LOG_WARN(LOGGER,"AnalyzeRequestJson json parse failed:{} {}",errors,body);
            return false;
        }

        if(root.isMember("type")){
            int type = root["type"].asInt();
            if(type >=0 && type <=1){
                request.type = static_cast<RequestInfo::Type>(type);
            }else{
                LOG_WARN(LOGGER,"AnalyzeRequestJson field type not match:{}",type);
                return false;
            }
        }else{
            LOG_WARN(LOGGER,"AnalyzeRequestJson field not match failed:{}",body);
            return false;
        }

    }catch(const Json::Exception& exception)
    {
        LOG_WARN(LOGGER,"AnalyzeRequestJson analyze failed {}",exception.what());
        return false;
    }

    return true;
}

std::string Manage::ResponseToJson(bool success,const std::string& msg,const Json::Value& data){
   Json::Value info;
   info["success"] = success;
   info["msg"] = msg;
   info["data"] = data;
   Json::FastWriter writer;
   return std::move(writer.write(info));
}


void Manage::AidRobotSensorNodeService(
    const std::shared_ptr<aid_robot_msgs::srv::GeneralInterface::Request> request,
    std::shared_ptr<aid_robot_msgs::srv::GeneralInterface::Response> response)
{
    if(system_timeout_.load() == false){
        response->result = std::move(ResponseToJson(false,"wait check system timeout",Json::Value::null));
        return;
    }
    LOG_INFO(LOGGER, "Received request");
    RequestInfo info;
    if(AnalyzeRequestJson(request->body,info) == false){
        response->result = std::move(ResponseToJson(false,"json analyze failed",Json::Value::null));
        return;
    }
    Json::Value root;
    root["node_status"] = node_manage_->get_node_name_json();
    root["sensor_status"] = sensor_manage_->get_sensor_json();
    response->result = std::move(ResponseToJson(true,"",root));
    if(info.type == RequestInfo::Type::kSearchAndSet){
        node_manage_->set_check_node_status(false);
    }
}

