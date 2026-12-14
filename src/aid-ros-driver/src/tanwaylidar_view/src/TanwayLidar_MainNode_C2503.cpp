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

 
#ifndef DISABLE_PCL_ROS
#include "PointCloudMerger.h"
#endif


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
	ROS_INFO("Tanway LiDAR viewer for ROS1");
	ROS_INFO_STREAM(rosSDKVervion);
	ROS_INFO("View in rviz");
	

	PointCloudMerger lidarObserver(&nh, launchConfig);
	// 启动日志
	if(launchConfig.m_startLog)
	{
		tanway::InitSpdlogAsync(launchConfig.m_logLevel, launchConfig.m_logFileName, launchConfig.m_logSize, launchConfig.m_logNumber); // spdlog 异步日志初始化
		SPDLOG_INFO("SPDlog init ...");
	}
#elif USE_FOR_ROS2
	rclcpp::init(argc, argv);
	auto node = rclcpp::Node::make_shared("tanwaylidarview2");
	// 读取Launch配置文件

	launchConfig.ReadLaunchParams(node);

	RCLCPP_INFO(node->get_logger(), "Tanway LiDAR viewer for ROS2.\n");
	RCLCPP_INFO_STREAM(node->get_logger(), rosSDKVervion);
	RCLCPP_INFO(node->get_logger(), "View in rviz2.\n");

	PointCloudMerger lidarObserver(&node, launchConfig); 
#endif

	
	//LidarObserver lidarObserver_2;
	std::unique_ptr<ILidarDevice> lidar;
	std::unique_ptr<ILidarDevice> lidar_2;
	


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
		lidar_2 = ILidarDevice::Create(launchConfig.m_lidarHost, launchConfig.m_localHost, launchConfig.m_localPointCloudPort_2, launchConfig.m_localDIFPort_2, &lidarObserver, (LidarType)(launchConfig.m_lidarType),false,1,launchConfig.m_localIMUPort);

	}
	// off-line
	else
	{
		lidar = ILidarDevice::Create(launchConfig.m_filePath, launchConfig.m_lidarHost, launchConfig.m_localPointCloudPort, launchConfig.m_localDIFPort, &lidarObserver, (LidarType)(launchConfig.m_lidarType), true,0,launchConfig.m_localIMUPort);
		lidar_2 = ILidarDevice::Create(launchConfig.m_filePath, launchConfig.m_lidarHost, launchConfig.m_localPointCloudPort_2,launchConfig.m_localDIFPort_2, &lidarObserver, (LidarType)(launchConfig.m_lidarType), true,1,launchConfig.m_localIMUPort);
	}

	auto algo = ILidarAlgo::Create((LidarType)launchConfig.m_lidarType, launchConfig.m_AlgoTable);
	auto algo_2 = ILidarAlgo::Create((LidarType)launchConfig.m_lidarType, launchConfig.m_AlgoTable);

	ConfigureLidar(lidar, launchConfig, algo);
	ConfigureLidar(lidar_2, launchConfig, algo_2);
	lidar->Start();
	lidar_2->Start();


	// 查询当前生效的算法
	auto algorithms = algo->GetCurrentAlgorithms();
	for (const auto &algo : algorithms) {
		TW_INFO << "algorithms ID: " << algo.first << ", name: " << algo.second
				<< std::endl;
		SPDLOG_INFO("algorithms ID: {} , name: {}", algo.first, algo.second);
	}


	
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
