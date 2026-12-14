/************************************************
 *  Copyright (C) 2020 Tanway Technology Co., Ltd
 *  License:　BSD 3-Clause License
 *
 *  Created on: 16-01-2021
 *  Edited on: 15-03-2022
 *  Author: LN

 *  Node for Tanway 3D LIDARs
**************************************************/

#include "LidarObserver.h"
#include "PointCloudUtils.h"
#include <signal.h>
#include <functional>
#include <thread>
#include <string>
#include <iomanip> 
#include "utils.h" 
//#define DEMO_COMMUNICATOR  //TW360设置OTA模式的展示demo，需要定义此宏

#ifdef DEMO_COMMUNICATOR
#include "Communicator.h"
#include "LidarDevice.h"
#include "TW360CommunicatorDemo.h"
#endif

std::function<void()> shutdown_handler;
void sigint_handler(int) {
    if (shutdown_handler) {
        shutdown_handler();
    }
    exit(0);
}

int main(int argc, char **argv)
{
	LaunchConfig launchConfig;
	std::string rosSDKVervion = "Version 3.0.21-alpha9, 2025-11-27.";

#if USE_FOR_ROS
	ros::init(argc, argv, "tanwaylidarview");
	ros::NodeHandle nh;
	// ros::Rate r(20);

	ros::NodeHandle nh_private("~");
	launchConfig.ReadLaunchParams(nh_private);
	launchConfig.m_rosSDKVervion = rosSDKVervion;
	ROS_INFO("Tanway LiDAR viewer for ROS1");
	ROS_INFO_STREAM(rosSDKVervion);
	ROS_INFO("View in rviz");
	

	LidarObserver lidarObserver(&nh, launchConfig);
	// 启动日志
	if(launchConfig.m_startLog)
	{
		tanway::InitSpdlogAsync(launchConfig.m_logLevel, launchConfig.m_logFileName, launchConfig.m_logSize, launchConfig.m_logNumber); // spdlog 异步日志初始化
		SPDLOG_INFO("SPDlog init ...");
	}
	else{
		spdlog::set_level(spdlog::level::off);  // 关闭所有日志输出
		TW_INFO_TIME << "SPDlog off ..." << std::endl;
	}
#elif USE_FOR_ROS2
	rclcpp::init(argc, argv);
	auto node = rclcpp::Node::make_shared("tanwaylidarview2");
	// 读取Launch配置文件

	launchConfig.ReadLaunchParams(node);

	RCLCPP_INFO(node->get_logger(), "Tanway LiDAR viewer for ROS2.\n");
	RCLCPP_INFO_STREAM(node->get_logger(), rosSDKVervion);
	RCLCPP_INFO(node->get_logger(), "View in rviz2.\n");

	LidarObserver lidarObserver(&node, launchConfig); 
#endif

	
	std::unique_ptr<ILidarDevice> lidar;
	

    // 记录参数信息
    std::vector<std::string> param_names;
#if USE_FOR_ROS
    LogAllParameters(nh_private);
#elif USE_FOR_ROS2
	LogAllParameters(node);
#endif
	
	// 记录ros版本号
	SPDLOG_INFO(rosSDKVervion);

	// on-line
	if ("on-line" == launchConfig.m_connectType)
	{
		lidar = ILidarDevice::Create(launchConfig.m_lidarHost, launchConfig.m_localHost, launchConfig.m_localPointCloudPort, launchConfig.m_localDIFPort, &lidarObserver, (LidarType)(launchConfig.m_lidarType),false,0,launchConfig.m_localIMUPort);
	}
	// off-line
	else
	{
		lidar = ILidarDevice::Create(launchConfig.m_filePath, launchConfig.m_lidarHost, launchConfig.m_localPointCloudPort, launchConfig.m_localDIFPort, &lidarObserver, (LidarType)(launchConfig.m_lidarType), true,0,launchConfig.m_localIMUPort);
		
	}

	auto algo = ILidarAlgo::Create((LidarType)launchConfig.m_lidarType, launchConfig.m_AlgoTable);


	ConfigureLidar(lidar, launchConfig, algo);
	lidar->Start();

	// std::this_thread::sleep_for(std::chrono::seconds(2)); //查询前先等待一段时间，确保收到DIF

	// 查询当前生效的算法
	auto algorithms = algo->GetCurrentAlgorithms();
	for (const auto &algo : algorithms) {
		TW_INFO << "algorithms ID: " << algo.first << ", name: " << algo.second
				<< std::endl;
		SPDLOG_INFO("algorithms ID: {} , name: {}", algo.first, algo.second);
	}

	// bool isReceivedDIF = false;
	
	// while(!isReceivedDIF && lidarObserver.ShouldContinueQuery())
	// {
	// 	isReceivedDIF = lidar->QueryDIFInitStatus();  //查询是否收到DIF数据，可进行查询别的雷达参数
	// 	std::this_thread::sleep_for(std::chrono::milliseconds(100));
		
	// }

	// lidar->QueryDiagValue();  //查询诊断原始值

	// lidar->QueryTempValue();  //查询温度

	// lidar->QueryWorkMode();  //查询工作模式

	// lidar->QueryBoardVersion();  //查询主板、数据板版本号

	// lidar->QuerySNCode();  //查询SN码

	// lidar->QueryNetInfo();  //查询网络参数

	// lidar->QueryExtrinsic();  //查询外参

	// while(!lidar->QueryDIFInitStatus(0))
    // {
	//  	std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // }
	
// 以下演示如何使用 Communicator 类来设置雷达工作模式和 OTA 升级，仅对 TW360 型号有效：
#ifdef DEMO_COMMUNICATOR
	std::shared_ptr<ILidarDevice> IsharedLidar = std::move(lidar);
	std::shared_ptr<LidarDevice> sharedLidar = std::dynamic_pointer_cast<LidarDevice>(IsharedLidar);
	auto communicator = Communicator::Create(launchConfig.m_localHost, 6000, 5800, launchConfig.m_lidarHost);  // 本机 IP、发送端口号、接收雷达指令数据端口号（固定为 5800 暂时不可配置）、雷达 IP	
	// 注册信号处理
	
	std::weak_ptr<Communicator> weak_comm = communicator;
	shutdown_handler = [weak_comm]() {
		if(auto shared_comm = weak_comm.lock())
			shared_comm.reset(); 
	};
	signal(SIGINT, sigint_handler);
	if(!communicator)
	{
		TW_ERROR << "Failed to create Communicator" << std::endl;
		SPDLOG_ERROR("Failed to create Communicator");
	}
	else if(sharedLidar)
	{
		RunTW360LidarCommunicationExample(sharedLidar, communicator);  

	}
	
#endif
#if USE_FOR_ROS
	while (ros::ok())
#elif USE_FOR_ROS2
	while (rclcpp::ok())
#endif
	{
		std::this_thread::sleep_for(std::chrono::seconds(1));
	}

	return 0;
}
