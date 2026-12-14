#include "TW360CommunicatorDemo.h"
#include "spdlogger_init.h"
#include "Communicator.h"
#include <chrono>
#include <thread>
#include <future>
namespace tanway {
// ----------------------------- 1. 查询雷达信息 ----------------------------
bool QueryLidarInformationDemo(std::shared_ptr<LidarDevice> lidar, std::shared_ptr<Communicator> communicator) {
    // 确保当前可对雷达进行设置
    while(!lidar->QueryDIFInitStatus())
    {
	 	std::this_thread::sleep_for(std::chrono::milliseconds(100));

    }
    auto resultPromise = std::make_shared<std::promise<bool>>();
    auto resultFuture = resultPromise->get_future();

    communicator->QueryLidarInfo([resultPromise](bool success, const std::vector<uint8_t>& data) {
        if (success) {
            TW_INFO_TIME << "Query lidar info success. Lidar communication is normal." << std::endl;
			SPDLOG_INFO("Query lidar info success. Lidar Info: {}", ToHexString(data)); 
        } else {
            TW_ERROR_TIME << "Query lidar info failed. Failed to communicate with lidar." << std::endl;
			SPDLOG_ERROR("Query lidar info failed. Failed to communicate with lidar.");
            
        }
        resultPromise->set_value(success);
    });
    
    return resultFuture.get();  // 阻塞等待结果

}

// ----------------------------- 2. 设置工作模式 ----------------------------
bool SetLidarWorkModeDemo(std::shared_ptr<LidarDevice> lidar, 
                     std::shared_ptr<Communicator> communicator, 
                     LidarMode targetMode) {
    // 确保当前可对雷达进行设置
    while(!lidar->QueryDIFInitStatus())
    {
	 	std::this_thread::sleep_for(std::chrono::milliseconds(100));

    }
    auto resultPromise = std::make_shared<std::promise<bool>>();
    auto resultFuture = resultPromise->get_future();

    // 设置为targetMode，可设置的工作模式可在common.h文件中查询，WORK_MODE、 LOWENERGY_MODE 等 
    communicator->SetLidarMode(targetMode, [lidar, targetMode, resultPromise](bool success) {
        if (success) {
            SPDLOG_INFO("Lidar mode set to {} successfully!", static_cast<int>(targetMode));
            TW_INFO_TIME << "Lidar mode set to "<< targetMode << " successfully!" << std::endl;
            
            if(targetMode == LidarMode::WORK_MODE)
            {         
                SPDLOG_INFO("Checking PCF data...");
                TW_INFO_TIME <<"Checking PCF data..."<<std::endl;
                // 检查是否收到 PCF data
                if (lidar->WaitForPCFData(20000)) {
                    SPDLOG_INFO("PCF data received!");
                    TW_INFO_TIME << "PCF data received!" << std::endl;
                } else {
                    SPDLOG_ERROR("Timeout: No PCF data." );
                    TW_ERROR_TIME << "Timeout: No PCF data." << std::endl;
                }
            }
        } else {
            SPDLOG_ERROR("Failed to set work mode {}", static_cast<int>(targetMode));
            TW_ERROR_TIME << "Failed to set lidar mode "<< targetMode << std::endl;
    
        }
        resultPromise->set_value(success);
        
    });
    return resultFuture.get();
}


// ----------------------------- 3. OTA升级流程 ----------------------------
bool SetOTAUpdateDemo(std::shared_ptr<LidarDevice> lidar,
                          std::shared_ptr<Communicator> communicator,
                          const std::string& firmwarePath) {
    bool otaSetSuccess = false;
    // a.设置回调函数，接收OTA升级状态更新
    auto weak_com = std::weak_ptr<Communicator>(communicator); 
    communicator->SetUpdateCallback([weak_com,&otaSetSuccess](Communicator::FirmwareUpdateStatus status) {
        if (auto com = weak_com.lock()) {
            switch(status) {
                case Communicator::UPDATE_IN_PROGRESS:
                {
                    int progress = com->GetUpdateProgress();
                    std::string statusStr = com->GetUpdateStatus();
                    TW_INFO_TIME << "[STATUS] " << statusStr << ": " << progress << "%" << std::endl;
                    break;
                }
                case Communicator::UPDATE_SUCCESS:
                    SPDLOG_INFO("Firmware update completed successfully!"); 
                    TW_INFO_TIME << "Firmware update completed successfully!" << std::endl; 
                    otaSetSuccess = true;
                    break;
                default:
                    SPDLOG_ERROR("Firmware update failed with error code: {}", std::to_string(status)); 
                    TW_ERROR_TIME << "Firmware update failed with error code: " << status << std::endl; 
                    otaSetSuccess = false;         
            }
        }
        else{	
			TW_ERROR_TIME << "Communicator already released!" << std::endl;
            SPDLOG_ERROR("Communicator already released!");			
		}    
        
    });

    // b.查询升级前主板、数据板版本号
    while(!lidar->QueryDIFInitStatus())
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

    }
    lidar->QueryBoardVersion(); 
   
    // c. OTA升级
	uint32_t main_hardware_version;
	uint32_t data_hardware_version;
	lidar->QueryHardwareVersion(main_hardware_version,data_hardware_version);
	std::string OTA_path = firmwarePath;
	communicator->StartUpdateLidar(OTA_path,main_hardware_version,data_hardware_version);
	
    // d.等待升级结束后，再次查询主板、数据版版本号
	const int total_wait_seconds = 160; // 总等待时间（秒）
	for (int waited = 0; waited < total_wait_seconds; ++waited) {
    	std::this_thread::sleep_for(std::chrono::seconds(1)); // 每次等待1秒
		if(waited * 3 > total_wait_seconds * 2.0) 
    		TW_INFO_TIME << "Waiting... " << waited + 1 << "s/" << total_wait_seconds << "s" << std::endl;
	}
	lidar->QueryBoardVersion(); 
    
    return otaSetSuccess;;
}

// ----------------------------- 4. 设置外参 ----------------------------
//x,y,z的有效范围为−327.68~327.67m，角度的有效范围为0.0~360.0°
bool SetExtrinsicParametersDemo(std::shared_ptr<LidarDevice> lidar,std::shared_ptr<Communicator> communicator,
                           const ExtrinsicParams& params) {
    // 确保当前可对雷达进行设置
    while(!lidar->QueryDIFInitStatus())
    {
	 	std::this_thread::sleep_for(std::chrono::milliseconds(100));

    }
    auto resultPromise = std::make_shared<std::promise<bool>>();
    auto resultFuture = resultPromise->get_future();

    communicator->SetLidarExtrinsic(params, [params, resultPromise](bool success) {
        if (success) {
			TW_INFO_TIME << "LiDAR extrinsic parameters set successfully:" << std::endl;
			std::cout << "  x     : " << std::fixed << std::setprecision(2) << params.x << " [m]" << std::endl;
			std::cout << "  y     : " << std::fixed << std::setprecision(2) << params.y << " [m]" << std::endl;
			std::cout << "  z     : " << std::fixed << std::setprecision(2) << params.z << " [m]" << std::endl;
			std::cout << "  roll  : " << std::fixed << std::setprecision(1) << params.roll << " [deg]" << std::endl;
			std::cout << "  pitch : " << std::fixed << std::setprecision(1) << params.pitch << " [deg]" << std::endl;
			std::cout << "  yaw   : " << std::fixed << std::setprecision(1) << params.yaw << " [deg]" << std::endl;
			std::cout.unsetf(std::ios_base::fixed); // 取消 fixed 格式
			std::cout.precision(6);
            // 同时记录到日志
            SPDLOG_INFO("Extrinsic params set successfully: x={:.2f}m, y={:.2f}m, z={:.2f}m, roll={:.1f}°, pitch={:.1f}°, yaw={:.1f}°",
                params.x, params.y, params.z, params.roll, params.pitch, params.yaw);
        } else {
                TW_ERROR_TIME << "Failed to set LiDAR extrinsic parameters." << std::endl;
                SPDLOG_ERROR("Failed to set LiDAR extrinsic parameters.");
        }
        resultPromise->set_value(success);
    });
	lidar->QueryExtrinsic();
    
    return resultFuture.get();
   
}

// ----------------------------- 5. 设置单一参数，此处演示设置协议类型 ----------------------------
//协议类型的地址为寄存器第218位，值为1或者2（双回波/单回波），字节长度为1
bool SetProtocolTypeDemo(std::shared_ptr<LidarDevice> lidar,std::shared_ptr<Communicator> communicator,
                           const RegisterParam& params) {
    while(!lidar->QueryDIFInitStatus())
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    auto resultPromise = std::make_shared<std::promise<bool>>();
    auto resultFuture = resultPromise->get_future();

    communicator->SetLidarRegister(params, [lidar, params, resultPromise](bool success) {
        if (!success) {
            TW_ERROR_TIME << "Failed to set register" << std::endl;
            SPDLOG_ERROR("Failed to set register");
            resultPromise->set_value(false);
            return;  
        } 
        TW_INFO_TIME << "Register set successfully." << std::endl;
        std::cout << "Address: "<< params.address << " value: " << params.value << " value_size: " << params.value_size 
        << " Waiting for DIF update..."<< std::endl;
        SPDLOG_INFO("Register set successfully. Address:{:d}, value:{:d}, value_size:{:d}", params.address, params.value, params.value_size);
        bool apply_success = false;
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        if(lidar->QueryProtocolType() == params.value)
            apply_success = true; 
        resultPromise->set_value(apply_success);
    });
    
    return resultFuture.get();
   
}

void SetNetWorkParametersDemo(std::shared_ptr<LidarDevice> lidar,std::shared_ptr<Communicator> communicator,
                           const NetworkConfig& params) {
    // 确保当前可对雷达进行设置
    while(!lidar->QueryDIFInitStatus())
    {
	 	std::this_thread::sleep_for(std::chrono::milliseconds(100));

    }
    communicator->SetLidarNetworkConfig(params, [params](bool success) {
        if (success) {
			TW_INFO_TIME << "LiDAR Network parameters set successfully." << std::endl;
            // 同时记录到日志
            SPDLOG_INFO("Network parameters set successfully: lidar IP:{},  gateway:{}, subnet_mask:{}, local Ip:{}, pcf_port:{}, dif_port:{}, imu_port:{}, protocol_type:{}",
                params.send_ip, params.gateway, params.subnet_mask, params.local_ip, params.pcf_port, params.dif_port, params.imu_port, params.protocol_type);
        } else {
                TW_ERROR_TIME << "Failed to set LiDAR Network parameters." << std::endl;
                SPDLOG_ERROR("Failed to set LiDAR Network parameters.");
        }
    });

   std::this_thread::sleep_for(std::chrono::milliseconds(100));
}


// ----------------------------- 主函数 ----------------------------
void RunTW360LidarCommunicationExample(
    std::shared_ptr<LidarDevice> lidar,
    std::shared_ptr<Communicator> communicator) {
        TW_INFO_TIME << "Run TW360 Lidar Communication Example···" << std::endl;
        SPDLOG_INFO("Run TW360 Lidar Communication Example···");
        // 1. 查询雷达信息
        //QueryLidarInformationDemo(lidar, communicator);

        // 2. 设置工作模式 WORK_MODE\LOWENERGY_MODE\RESET
        LidarMode targetMode = WORK_MODE; 
        //SetLidarWorkModeDemo(lidar, communicator, targetMode);

        // 3. OTA升级流程
        std::string otaPath = "/yourpath/TW360_DB_V255.0.0.14_MB_V255.0.0.14.bin";
        //SetOTAUpdateDemo(lidar, communicator, otaPath);
        

        // 4. 设置外参
        ExtrinsicParams params= ExtrinsicParams(-10.00, 10.00, 10.00, 90.0, 0.0, 0.0);  
        //SetExtrinsicParametersDemo(lidar,communicator, params);

        // 5. 设置单一参数，如回波模式，依次传入写入地址，值（需自行转换为实际值），值的字节长度
        int singleEchoProtocol = 2;
        int doubleEchoProtocol = 1;
        if(lidar->QueryProtocolType() != singleEchoProtocol)
        {
            RegisterParam protocolType = RegisterParam(218, singleEchoProtocol, 1);
            // bool success = SetProtocolTypeDemo(lidar, communicator, protocolType);
            // if(success)
            // {
            //     TW_INFO_TIME << "Register apply successfully. Lidar protocol type changed to "<< protocolType.value << std::endl;
            //     SPDLOG_INFO("Register apply successfully. Lidar protocol type changed to {:d}", protocolType.value);

            // }
            // else{
            //     TW_ERROR_TIME << "Register apply failed." << std::endl;
            //     SPDLOG_INFO("Register apply failed.");
            // }
        }
        //后续可正常设置工作模式等
        //SetLidarWorkModeDemo(lidar, communicator, targetMode);

        // 6. 设置网络IP、网关、子网掩码、本机IP、PCF端口号、DIF端口号、IMU端口号、协议类型
        NetworkConfig netParams("192.168.111.51", "192.168.111.1", "255.255.255.0","192.168.111.204", 5600, 5700,5900,1);  
        //SetNetWorkParametersDemo(lidar,communicator, netParams);


        TW_INFO_TIME << "TW360 LiDAR communication demo completed successfully." << std::endl;
        SPDLOG_INFO("TW360 LiDAR communication demo completed successfully.");
    }
} // namespace tanway
