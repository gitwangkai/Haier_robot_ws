#pragma once

#include "LidarDevice.h"
#include "Communicator.h"
#include <memory>

/**
 * @brief TW360 LiDAR communication demo program
 * @param lidar LiDAR device instance
 * @param communicator Communication controller instance
 */
namespace tanway {

enum OTAStatusLevel  //OTA测试状态等级
{
    ERROR_HANDLING_LEVEL_IGNORE = 0,  //不影响测试用例的最终结果。记录后，继续执行
    OTA_SUCCESS = 1,  //升级成功
    FAILURE_CONTINUE = -1,  //用例直接判定为失败，记录后可以直接继续进行此用例
    FAILURE_STOP_TEST_CASE  = -2,  //此用例无需再执行直接判定为失败
    FAILURE_STOP_ALL = -3  //在记录后停止所有操作
};

void RunTW360LidarCommunicationExample(
    std::shared_ptr<LidarDevice> lidar,
    std::shared_ptr<Communicator> communicator
);

OTAStatusLevel RunTW360LidarCommunicationExample(
    std::shared_ptr<LidarDevice> lidar,
    std::shared_ptr<Communicator> communicator,
    int OTArounds,
    bool RebootEnable
);

// 查询雷达内部工作参数
bool QueryLidarInformationDemo(std::shared_ptr<LidarDevice> lidar, 
                        std::shared_ptr<Communicator> communicator);

// 设置雷达工作模式
bool SetLidarWorkModeDemo(std::shared_ptr<LidarDevice> lidar, 
                        std::shared_ptr<Communicator> communicator, 
                        LidarMode targetMode);

// 设置OTA升级
bool SetOTAUpdateDemo(std::shared_ptr<LidarDevice> lidar,
                        std::shared_ptr<Communicator> communicator,
                        const std::string& firmwarePath);
// 设置外参
bool SetExtrinsicParametersDemo(std::shared_ptr<LidarDevice> lidar, 
                        std::shared_ptr<Communicator> communicator,
                        const ExtrinsicParams& params);
// 设置回波协议参数
bool SetProtocolTypeDemo(std::shared_ptr<LidarDevice> lidar, 
                        std::shared_ptr<Communicator> communicator,
                        const RegisterParam& params);
} // namespace tanway