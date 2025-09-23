#ifndef _IMU_DRIVER_H_
#define _IMU_DRIVER_H_
#include <iostream>

#include "rclcpp/rclcpp.hpp"
#include <thread>
#include <initializer_list>
#include <fstream>
#include <array>
#include <mutex>
#include <iomanip>
#include <atomic>
#include <chrono>
#include <serial_driver/serial_driver.hpp>

#include "std_msgs/msg/float64_multi_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <math.h>
#include "dm_imu/bsp_crc.h"
using namespace drivers::serial_driver;
using namespace std::chrono_literals;
namespace dmbot_serial
{
#pragma pack(1)
  typedef struct
  {
    uint8_t FrameHeader1;
    uint8_t flag1;
    uint8_t slave_id1;
    uint8_t reg;
    uint32_t x_u32;
    uint32_t y_u32;
    uint32_t z_u32;
    uint16_t crc1;
    uint8_t FrameEnd1;
  } IMU_Vector3_Frame;

    typedef struct
  {
    uint8_t FrameHeader1;
    uint8_t flag1;
    uint8_t slave_id1;
    uint8_t reg;
    uint32_t x_u32;
    uint32_t y_u32;
    uint32_t z_u32;
    uint32_t w_u32;
    uint16_t crc1;
    uint8_t FrameEnd1;
  } IMU_Vector4_Frame;
#pragma pack()



  typedef struct
  {
    float accx;
    float accy;
    float accz;
    float gyrox;
    float gyroy;
    float gyroz;
    float roll;
    float pitch;
    float yaw;
  } IMU_Data;

  class DmImu : public rclcpp::Node
  {
  public:
    DmImu(const rclcpp::NodeOptions &options);
    ~DmImu();
    void init_imu_serial();
    // 读取串口imu数据线程
    void get_imu_data_thread();

    void enter_setting_mode();
    void turn_on_accel();
    void turn_on_gyro();
    void turn_on_euler();
    void turn_off_quat();
    void set_output_1000HZ();
    void save_imu_para();
    void exit_setting_mode();
    void restart_imu();
    void send_command(const std::vector<uint8_t> &cmd);
    

  private:
    int imu_seial_baud;
    std::string imu_serial_port;
    std::shared_ptr<IoContext> io_context_;
    std::unique_ptr<SerialDriver> serial_driver_;
    std::thread rec_thread;

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr imu_pose_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_[2];
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr euler2_pub_;
    sensor_msgs::msg::Imu imu_msgs;
    std::shared_ptr<std::mutex> serial_mutex_;

    std::atomic<bool> stop_thread_{false};
    IMU_Vector3_Frame receive_data{}; // receive data frame
    IMU_Data imu_data[2];
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    void async_receive_message();
    void process_imu_data(const uint8_t* data, size_t size);
    void imu_data_receive_prepare(uint8_t data);
    void publish_imu_data(IMU_Data imu_data, int publish_index);
  };
}
#endif