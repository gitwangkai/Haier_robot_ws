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
                        homing_complete_(false),
                        upward_torque_(0.0),
                        downward_torque_(0.0),
                        upward_force_(0),
                        downward_force_(0),
                        torque_margin_(200),
                        torque_calibrated_(false),
                        last_command_force_(0),
                        last_command_time_(this->now())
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
            mid_point_ = (upper_limit_ + lower_limit_) / 2.0;
            RCLCPP_INFO(this->get_logger(), "Homing complete. Moving to mid-point: %f", mid_point_);
            std_msgs::msg::Float32 upper_limit_msg;
            std_msgs::msg::Float32 lower_limit_msg;
            upper_limit_msg.data = upper_limit_;
            lower_limit_msg.data = lower_limit_;
            upper_limit_pub_->publish(upper_limit_msg);
            lower_limit_pub_->publish(lower_limit_msg);
            homing_status_ = 7;
            start_time = this->now();
            break;
        }
        case 7: // 移动到中点位置并校准力矩
        {
            motor_control_->control_pos_force(*motor, mid_point_, homing_velocity_, homing_force_);
            
            // 第一次进入case 7时初始化
            static bool first_time = true;
            if (first_time)
            {
                last_command_force_ = homing_force_;
                last_command_time_ = this->now();
                first_time = false;
            }
            
            // 测量运动力矩（排除静止状态）
            double current_vel = motor->Get_Velocity();  // 不取绝对值，保留方向
            double current_torque = abs(motor->Get_tau());
            
            // 电机运动时采样
            if (abs(current_vel) > 0.01 && current_torque > 0.1)
            {
                if (current_vel < 0)  // 向下运动（速度为负）
                {
                    downward_force_torque_map_.push_back({homing_force_, current_torque});
                    if (current_torque > downward_torque_)
                    {
                        downward_torque_ = current_torque;
                    }
                }
                else  // 向上运动（速度为正）
                {
                    upward_force_torque_map_.push_back({homing_force_, current_torque});
                    if (current_torque > upward_torque_)
                    {
                        upward_torque_ = current_torque;
                    }
                }
            }
            
            // 每秒打印一次调试信息
            static rclcpp::Time last_debug_time = this->now();
            if ((this->now() - last_debug_time).seconds() > 1.0)
            {
                RCLCPP_INFO(this->get_logger(), "Moving to mid-point: pos=%f, target=%f, vel=%f, torque=%f, samples: up=%zu, down=%zu", 
                           motor->Get_Position(), mid_point_, motor->Get_Velocity(), motor->Get_tau(),
                           upward_force_torque_map_.size(), downward_force_torque_map_.size());
                last_debug_time = this->now();
            }
            
            // 检查是否到达目标位置（误差小于0.01弧度）
            if (abs(motor->Get_Position() - mid_point_) < 0.01)
            {
                // 计算校准后的力矩（实际测量值 + 余量）
                upward_force_ = static_cast<uint16_t>(upward_torque_ * 1000) + torque_margin_;
                downward_force_ = static_cast<uint16_t>(downward_torque_ * 1000) + torque_margin_;
                
                // 确保力矩在合理范围内
                upward_force_ = std::max(static_cast<uint16_t>(800), std::min(upward_force_, static_cast<uint16_t>(2000)));
                downward_force_ = std::max(static_cast<uint16_t>(800), std::min(downward_force_, static_cast<uint16_t>(2000)));
                
                torque_calibrated_ = true;
                homing_complete_ = true;
                homing_status_ = 0;
                
                RCLCPP_INFO(this->get_logger(), "Torque calibration completed:");
                RCLCPP_INFO(this->get_logger(), "  Upward: measured=%.3f Nm, force=%d", upward_torque_, upward_force_);
                RCLCPP_INFO(this->get_logger(), "  Downward: measured=%.3f Nm, force=%d", downward_torque_, downward_force_);
                
                // 分析力矩映射关系
                analyzeForceTorqueMapping();
                
                RCLCPP_INFO(this->get_logger(), "Homing sequence completed at position: %f", motor->Get_Position());
                
                LOG(INFO) << "Torque calibration - Upward: " << upward_torque_ << " Nm (" << upward_force_ << ")";
                LOG(INFO) << "Torque calibration - Downward: " << downward_torque_ << " Nm (" << downward_force_ << ")";
                LOG(INFO) << "Homing sequence completed at position: " << motor->Get_Position();
                break;
            }
            
            // 超时检查
            if ((this->now() - start_time).seconds() > 10.0)
            {
                // 即使超时也使用测量到的力矩
                if (upward_torque_ > 0 || downward_torque_ > 0)
                {
                    upward_force_ = static_cast<uint16_t>(upward_torque_ * 1000) + torque_margin_;
                    downward_force_ = static_cast<uint16_t>(downward_torque_ * 1000) + torque_margin_;
                    upward_force_ = std::max(static_cast<uint16_t>(800), std::min(upward_force_, static_cast<uint16_t>(2000)));
                    downward_force_ = std::max(static_cast<uint16_t>(800), std::min(downward_force_, static_cast<uint16_t>(2000)));
                    torque_calibrated_ = true;
                }
                else
                {
                    // 未能测量到力矩，使用默认值
                    upward_force_ = homing_force_;
                    downward_force_ = homing_force_;
                }
                
                homing_complete_ = true;
                homing_status_ = 0;
                RCLCPP_WARN(this->get_logger(), "Moving to mid-point timeout. Using measured torque: up=%d, down=%d", 
                           upward_force_, downward_force_);
                LOG(WARNING) << "Moving to mid-point timeout. Using torque: up=" << upward_force_ << ", down=" << downward_force_;
            }
            break;
        }
        default:
            RCLCPP_ERROR(this->get_logger(), "Invalid homing status");
            break;
        }
        }

        void analyzeForceTorqueMapping()
        {
            // 分析向上运动的力矩映射
            if (!upward_force_torque_map_.empty())
            {
                double sum_torque = 0.0;
                for (const auto& pair : upward_force_torque_map_)
                {
                    sum_torque += pair.second;
                }
                double avg_torque = sum_torque / upward_force_torque_map_.size();
                double ratio = (upward_force_torque_map_[0].first > 0) ? 
                               (avg_torque / (upward_force_torque_map_[0].first / 1000.0)) : 0.0;
                
                RCLCPP_INFO(this->get_logger(), "Upward force-torque mapping:");
                RCLCPP_INFO(this->get_logger(), "  Samples: %zu", upward_force_torque_map_.size());
                RCLCPP_INFO(this->get_logger(), "  Command force: %d, Avg feedback torque: %.3f Nm", 
                           upward_force_torque_map_[0].first, avg_torque);
                RCLCPP_INFO(this->get_logger(), "  Force/Torque ratio: %.2f%%", ratio * 100);
                
                LOG(INFO) << "Upward mapping: force=" << upward_force_torque_map_[0].first 
                         << ", avg_torque=" << avg_torque << " Nm, ratio=" << ratio;
            }
            
            // 分析向下运动的力矩映射
            if (!downward_force_torque_map_.empty())
            {
                double sum_torque = 0.0;
                for (const auto& pair : downward_force_torque_map_)
                {
                    sum_torque += pair.second;
                }
                double avg_torque = sum_torque / downward_force_torque_map_.size();
                double ratio = (downward_force_torque_map_[0].first > 0) ? 
                               (avg_torque / (downward_force_torque_map_[0].first / 1000.0)) : 0.0;
                
                RCLCPP_INFO(this->get_logger(), "Downward force-torque mapping:");
                RCLCPP_INFO(this->get_logger(), "  Samples: %zu", downward_force_torque_map_.size());
                RCLCPP_INFO(this->get_logger(), "  Command force: %d, Avg feedback torque: %.3f Nm", 
                           downward_force_torque_map_[0].first, avg_torque);
                RCLCPP_INFO(this->get_logger(), "  Force/Torque ratio: %.2f%%", ratio * 100);
                
                LOG(INFO) << "Downward mapping: force=" << downward_force_torque_map_[0].first 
                         << ", avg_torque=" << avg_torque << " Nm, ratio=" << ratio;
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

            // 根据移动方向选择合适的力矩
            uint16_t required_force;
            double current_pos = motor->Get_Position();
            bool moving_up = msg->data > current_pos;
            
            if (torque_calibrated_)
            {
                // 如果某个方向的力矩未校准（为800），使用较大的力矩进行首次移动
                if (moving_up && upward_force_ == 800)
                {
                    required_force = homing_force_;  // 使用归零力矩进行首次向上移动
                    RCLCPP_INFO(this->get_logger(), "First upward movement, will calibrate upward force");
                }
                else if (!moving_up && downward_force_ == 800)
                {
                    required_force = homing_force_;  // 使用归零力矩进行首次向下移动
                    RCLCPP_INFO(this->get_logger(), "First downward movement, will calibrate downward force");
                }
                else
                {
                    required_force = moving_up ? upward_force_ : downward_force_;
                }
            }
            else
            {
                // 如果还未校准，使用默认的homing_force_
                required_force = homing_force_;
            }

            // 设置目标位置，使用对应方向的力矩
            motor_control_->control_pos_force(*motor, msg->data, homing_velocity_, required_force);
            last_command_force_ = required_force;
            last_command_time_ = this->now();

            RCLCPP_INFO(this->get_logger(), "Set position to: %f (current: %f, direction: %s, force: %d)", 
                       msg->data, current_pos, moving_up ? "up" : "down", required_force);
            LOG(INFO) << "Set position to: " << msg->data << " (current: " << current_pos 
                     << ", direction: " << (moving_up ? "up" : "down") << ", force: " << required_force << ")";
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
            
            // 在运行过程中持续优化力矩校准
            if (homing_complete_ && torque_calibrated_)
            {
                double current_vel = motor->Get_Velocity();
                double current_torque = abs(motor->Get_tau());
                
                // 只在电机运动时且力矩不太大时更新（避免堵转时的异常值）
                if (abs(current_vel) > 0.1 && current_torque < 5.0)
                {
                    // 记录力矩映射关系（命令发出20ms后才采样）
                    if ((this->now() - last_command_time_).seconds() > 0.02)
                    {
                        if (current_vel > 0)  // 向上运动
                        {
                            upward_force_torque_map_.push_back({last_command_force_, current_torque});
                        }
                        else if (current_vel < 0)  // 向下运动
                        {
                            downward_force_torque_map_.push_back({last_command_force_, current_torque});
                        }
                    }
                    if (current_vel > 0)  // 向上运动
                    {
                        if (upward_force_ == 800 || current_torque > upward_torque_)
                        {
                            upward_torque_ = current_torque;
                            uint16_t new_force = static_cast<uint16_t>(upward_torque_ * 1000) + torque_margin_;
                            new_force = std::max(static_cast<uint16_t>(800), std::min(new_force, static_cast<uint16_t>(2000)));
                            
                            if (new_force != upward_force_)
                            {
                                upward_force_ = new_force;
                                RCLCPP_INFO(this->get_logger(), "Updated upward force: %.3f Nm -> %d", upward_torque_, upward_force_);
                            }
                        }
                    }
                    else if (current_vel < 0)  // 向下运动
                    {
                        if (downward_force_ == 800 || current_torque > downward_torque_)
                        {
                            downward_torque_ = current_torque;
                            uint16_t new_force = static_cast<uint16_t>(downward_torque_ * 1000) + torque_margin_;
                            new_force = std::max(static_cast<uint16_t>(800), std::min(new_force, static_cast<uint16_t>(2000)));
                            
                            if (new_force != downward_force_)
                            {
                                downward_force_ = new_force;
                                RCLCPP_INFO(this->get_logger(), "Updated downward force: %.3f Nm -> %d", downward_torque_, downward_force_);
                            }
                        }
                    }
                }
            }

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
        double mid_point_;
        bool homing_complete_;
        uint16_t homing_force_;
        uint16_t homing_velocity_;
        double homing_timeout_;
        uint16_t run_force_;
        uint16_t run_velocity_;
        uint8_t homing_status_;
        
        // 自动力矩识别
        double upward_torque_;        // 向上运动实际力矩
        double downward_torque_;      // 向下运动实际力矩
        uint16_t upward_force_;       // 向上运动所需力矩
        uint16_t downward_force_;     // 向下运动所需力矩
        uint16_t torque_margin_;      // 力矩余量
        bool torque_calibrated_;      // 力矩是否已校准
        
        // 力矩映射关系识别
        uint16_t last_command_force_;     // 上次发送的控制力矩
        std::vector<std::pair<uint16_t, double>> upward_force_torque_map_;    // 向上：(force, torque)
        std::vector<std::pair<uint16_t, double>> downward_force_torque_map_;  // 向下：(force, torque)
        rclcpp::Time last_command_time_;  // 上次发送命令的时间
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
