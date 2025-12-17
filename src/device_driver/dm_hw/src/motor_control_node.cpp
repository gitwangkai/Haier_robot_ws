#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "hardware_interface/damiao.h"
#include <memory>
#include <string>
#include <unordered_map>

class DamiaoMotorNode : public rclcpp::Node
{
public:
    DamiaoMotorNode() : Node("damiao_motor_control"),
                        lower_limit_(0.0),
                        upper_limit_(0.0),
                        homing_complete_(false)
    {
        // 声明参数
        this->declare_parameter("can_bus_name", "can0");
        this->declare_parameter("control_mode", 2); // POS_VEL_MODE
        this->declare_parameter("can_id", 3);
        this->declare_parameter("master_id", 0x11);
        this->declare_parameter("joint_name", "joint_head_joint");
        this->declare_parameter("run_force", 1000);       // 运行电流阈值
        this->declare_parameter("run_velocity", 20);     // 运行速度
        this->declare_parameter("homing_force", 1600);    // 堵转检测的电流阈值
        this->declare_parameter("homing_velocity", 20);  // 归零速度
        this->declare_parameter("homing_timeout", 30.0); // 超时时间(秒)

        // 获取参数
        std::string can_bus_name = this->get_parameter("can_bus_name").as_string();
        int control_mode = this->get_parameter("control_mode").as_int();
        int can_id = this->get_parameter("can_id").as_int();
        int master_id = this->get_parameter("master_id").as_int();
        joint_name_ = this->get_parameter("joint_name").as_string();
        homing_force_ = this->get_parameter("homing_force").as_int();
        homing_velocity_ = this->get_parameter("homing_velocity").as_int();
        homing_timeout_ = this->get_parameter("homing_timeout").as_double();

        run_force_ = this->get_parameter("run_force").as_int();
        run_velocity_ = this->get_parameter("run_velocity").as_int();
        auto keep_last_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
        upper_limit_pub_ = this->create_publisher<std_msgs::msg::Float32>("head_upper_limit", keep_last_qos);
        lower_limit_pub_ = this->create_publisher<std_msgs::msg::Float32>("head_lower_limit", keep_last_qos);

        // 初始化电机
        try
        {
            // 创建电机配置
            damiao::DmActData motor_data{
                .motorType = damiao::DM4340,
                .mode = damiao::POS_FORCE_MODE,
                .can_id = (uint16_t)can_id,
                .mst_id = (uint16_t)master_id,
                .pos = 0,
                .vel = 0,
                .effort = 0,
                .cmd_pos = 0,
                .cmd_vel = 0,
                .cmd_effort = 0};

            // 添加到电机映射表
            motor_map_[can_id] = motor_data;

            // 创建电机控制器
            motor_control_ = std::make_unique<damiao::Motor_Control>(this, can_bus_name, &motor_map_);

            // 切换到位置控制模式
            std::shared_ptr<damiao::Motor> motor;
            if (motor_control_->GetMotorPtr(can_id, motor) == false)
            {
                RCLCPP_ERROR(this->get_logger(), "Motor with ID %d not found", can_id);
                LOG(ERROR) << "Motor with ID " << can_id << " not found";
                return;
            }
            motor_control_->switchControlMode(*motor, damiao::Control_Mode_Code::POS_FORCE);

            RCLCPP_INFO(this->get_logger(), "Motor initialized successfully on bus %s, ID: %d",
                        can_bus_name.c_str(), can_id);
            LOG(INFO) << "Motor initialized successfully on bus " << can_bus_name << ", ID: " << can_id;
            homing_status_ = 1;
        }
        catch (const std::exception &e)
        {
            RCLCPP_FATAL(this->get_logger(), "Failed to initialize motor: %s", e.what());
            LOG(ERROR) << "Failed to initialize motor: " << e.what();
            rclcpp::shutdown();
            return;
        }

        // 创建位置指令订阅器
        position_sub_ = this->create_subscription<std_msgs::msg::Float32>(
            "target_head_position", 10,
            std::bind(&DamiaoMotorNode::positionCallback, this, std::placeholders::_1));

        // 创建状态发布器
        joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);

        // 创建定时器用于状态发布
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&DamiaoMotorNode::timerCallback, this));

        RCLCPP_INFO(this->get_logger(), "Damiao motor control node started");
        LOG(INFO) << "Damiao motor control node started";
    }

    ~DamiaoMotorNode()
    {
        if (motor_control_)
        {
            motor_control_->disable_all();
        }
    }

private:
    void performHomingSequence(std::shared_ptr<damiao::Motor> motor)
    {
        static rclcpp::Time start_time;

        switch (homing_status_)
        {
        case 0:
            break; 
        case 1: // 初始化
        {
            start_time = this->now();
            homing_status_ = 6;
            break;
        }
        case 6:
        {
            motor_control_->control_pos_force(*motor, motor->Get_Position() - M_PI, homing_velocity_, homing_force_);
            if ((this->now() - start_time).seconds() > 2.0)
            {
                    start_time = this->now();
                    homing_status_ = 2;
            }
            break;
        }
        case 2: // 寻找下限位
        {
            // LOG(INFO) << "MOTOR POS: " << motor->Get_Position() << " TORQUE: " << motor->Get_tau();
            if (abs(motor->Get_tau()) >= 3.0)
            {
                lower_limit_ = motor->Get_Position() + 0.03;
                RCLCPP_INFO(this->get_logger(), "Lower limit found at position: %f", lower_limit_);
                LOG(INFO) << "Lower limit found at position: " << lower_limit_;
                homing_status_ = 3;
                start_time = this->now();
                break;
            }
            if ((this->now() - start_time).seconds() > homing_timeout_)
            {
                homing_status_ = 0;
                RCLCPP_ERROR(this->get_logger(), "Homing timeout while searching for lower limit");
                LOG(ERROR) << "Homing timeout while searching for lower limit";
            }
            break;
        }
        case 3:
        {
            motor_control_->control_pos_force(*motor, motor->Get_Position() + M_PI, homing_velocity_, homing_force_);
            if ((this->now() - start_time).seconds() > 2.0)
            {
                homing_status_ = 4;
            }
            break;
        }

        case 4: // 寻找上限位
        {
            if (abs(motor->Get_tau()) >= 3.0)
            {
                upper_limit_ = motor->Get_Position() - 0.03;
                RCLCPP_INFO(this->get_logger(), "Upper limit found at position: %f", upper_limit_);
                LOG(INFO) << "Upper limit found at position: " << upper_limit_;
                homing_status_ = 5;
                break;
            }
            if ((this->now() - start_time).seconds() > homing_timeout_)
            {
                homing_status_ = 0;
                RCLCPP_ERROR(this->get_logger(), "Homing timeout while searching for upper limit");
                LOG(ERROR) << "Homing timeout while searching for upper limit";
            }
            break;
        }
        case 5:
        {
            homing_complete_ = true;
            homing_status_ = 0;
            motor_control_->control_pos_force(*motor, (upper_limit_ + lower_limit_) / 2, homing_velocity_, run_force_);
            std_msgs::msg::Float32 upper_limit_msg;
            std_msgs::msg::Float32 lower_limit_msg;
            upper_limit_msg.data = upper_limit_;
            lower_limit_msg.data = lower_limit_;
            upper_limit_pub_->publish(upper_limit_msg);
            lower_limit_pub_->publish(lower_limit_msg);
            RCLCPP_INFO(this->get_logger(), "Homing sequence completed successfully");
            LOG(INFO) << "Homing sequence completed successfully";
            break;
        }
        default:
            RCLCPP_ERROR(this->get_logger(), "Invalid homing status");
            break;
        }
        }

        void positionCallback(const std_msgs::msg::Float32::SharedPtr msg)
        {
            if (!homing_complete_)
            {
                RCLCPP_WARN(this->get_logger(), "Ignoring position command - homing not complete");
                LOG(WARNING) << "Ignoring position command - homing not complete";
                return;
            }

            int can_id = this->get_parameter("can_id").as_int();

            std::shared_ptr<damiao::Motor> motor;
            if (motor_control_->GetMotorPtr(can_id, motor) == false)
            {
                RCLCPP_ERROR(this->get_logger(), "Motor with ID %d not found", can_id);
                LOG(ERROR) << "Motor with ID " << can_id << " not found";
                return;
            }

            // 检查位置是否在限位范围内
            if (msg->data < lower_limit_ || msg->data > upper_limit_)
            {
                RCLCPP_WARN(this->get_logger(), "Position command %f out of limits [%f, %f]",
                            msg->data, lower_limit_, upper_limit_);
                LOG(WARNING) << "Position command " << msg->data << " out of limits [" << lower_limit_ << ", " << upper_limit_ << "]";
                return;
            }

            // 设置目标位置，速度为0（位置模式）
            motor_control_->control_pos_force(*motor, msg->data, run_velocity_, run_force_);

            RCLCPP_DEBUG(this->get_logger(), "Set position to: %f", msg->data);
        }

        void timerCallback()
        {
            int can_id = this->get_parameter("can_id").as_int();

            std::shared_ptr<damiao::Motor> motor;
            if (motor_control_->GetMotorPtr(can_id, motor) == false)
            {
                RCLCPP_ERROR(this->get_logger(), "Motor with ID %d not found", can_id);
                LOG(ERROR) << "Motor with ID " << can_id << " not found";
                return;
            }

            performHomingSequence(motor);

            // 读取电机状态
            motor_control_->refresh_motor_status(*motor);

            // 发布关节状态
            auto joint_state = sensor_msgs::msg::JointState();
            joint_state.header.stamp = this->now();
            joint_state.name.push_back(joint_name_);
            joint_state.position.push_back(motor->Get_Position());
            joint_state.velocity.push_back(motor->Get_Velocity());
            joint_state.effort.push_back(motor->Get_tau());

            // 添加限位信息
            joint_state.effort.push_back(lower_limit_);
            joint_state.effort.push_back(upper_limit_);
            joint_state.effort.push_back(homing_complete_ ? 1.0 : 0.0);

            joint_state_pub_->publish(joint_state);
        }

        std::unique_ptr<damiao::Motor_Control> motor_control_;
        std::unordered_map<uint16_t, damiao::DmActData> motor_map_;
        rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr position_sub_;
        rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr upper_limit_pub_;
        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr lower_limit_pub_;
        rclcpp::TimerBase::SharedPtr timer_;
        std::string joint_name_;
        double lower_limit_;
        double upper_limit_;
        bool homing_complete_;
        uint16_t homing_force_;
        uint16_t homing_velocity_;
        double homing_timeout_;
        uint16_t run_force_;
        uint16_t run_velocity_;
        uint8_t homing_status_;
    };

    int main(int argc, char **argv)
    {
        //初始化glog步骤
        google::InitGoogleLogging(argv[0]);                     //初始化google logging
        FLAGS_logtostderr = false;                              //不直接输出到标准错误流
        FLAGS_colorlogtostderr = true;                          //带颜色的日志输出
        FLAGS_logbufsecs = 0;                                   //立即刷新日志
        FLAGS_max_log_size = 100;                               //设置单个日志大小
        FLAGS_stderrthreshold = 0;                              //0-3几个级别，0是info，1是warn 2是error
        FLAGS_stop_logging_if_full_disk = true;                 //磁盘满了停止记录
        std::string log_dir ="./glog/motor_control";            //设置日志路径
        std::filesystem::create_directories(log_dir);           //创建日志目录
        FLAGS_log_dir = log_dir;                                //设置日志文件路径
        google::InstallFailureSignalHandler();                  //安装崩溃信号处理器
        rclcpp::init(argc, argv);
        auto node = std::make_shared<DamiaoMotorNode>();
        rclcpp::spin(node);
        rclcpp::shutdown();
        return 0;
    }
