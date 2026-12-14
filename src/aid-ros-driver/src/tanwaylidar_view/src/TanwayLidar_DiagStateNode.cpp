/************************************************
 *  Copyright (C) 2023 Tanway Technology Co., Ltd
 *  License:　BSD 3-Clause License
 *
 *  Created on: 16-09-2023
 *  Edited on: 16-09-2022
 *  Author: LHB

 *  Node for Tanway 3D LIDARs Diagnostic State
**************************************************/

#include <ros/ros.h>
#include <std_msgs/String.h>
#include <ros/console.h>
#include "LaunchConfig.h"
#include "tanwaylidar_view/DiagState.h"
#include "tanwaylidar_view/DIFString.h"
#include "spdlogger_init.h"
#include "utils.h"
#include "DiagnosticMap.h"
ros::Publisher diagPublisher;
std::string difTopic;
std::string diagTopic;
std::string log_level;
std::string log_file; 
bool log_start;
int log_size;
int log_number;

void difCallback(const tanwaylidar_view::DIFString::ConstPtr& msg)
{

	const char* dif = msg->dif_packet.c_str();
	
	int lidarType = (unsigned char)(dif[11]);
	int lidarBatchNumber = (unsigned char)(dif[10]);
	uint32_t lidarNumber = FourHexToInt(dif[12], dif[13], dif[14], dif[15]);
	uint32_t psVersion = (dif[17] << 16) | (dif[18] << 8) | dif[19];
	uint32_t plVersion = (dif[21] << 16) | (dif[22] << 8) | dif[23];
	uint32_t kernalVersion = (dif[25] << 16) | (dif[26] << 8) | dif[27];
	uint32_t protocolVersion = (dif[28] << 8) | dif[29];
	uint32_t workMode = dif[32];
	uint32_t workStatus = dif[33];
	uint32_t timeSync = dif[37];

	uint64_t errorCode = 0;
	unsigned long long classifier_LIDAR_ERROR = 0x7E0F0F00020F30F6;

	struct hwcode {
		unsigned int low = 0x00;
		unsigned int high = 0x00;
	};
	struct hwcode s;
	unsigned long long *code = (unsigned long long *)&s;

	// byte[0..7]: 40, 60, 00, 00, 00, 01, 00, 2a.
	s.low |= (dif[391] & 0x000000ff);
	s.low |= ((dif[390] << 8) & 0x0000ff00);
	s.low |= ((dif[389] << 16) & 0x00ff0000);
	s.low |= ((dif[388] << 24) & 0xff000000);
	s.high |= (dif[387] & 0x000000ff);
	s.high |= ((dif[386] << 8) & 0x0000ff00);
	s.high |= ((dif[385] << 16) & 0x00ff0000);
	s.high |= ((dif[384] << 24) & 0xff000000);

	if(lidarType == 10) {
	memcpy(&errorCode, dif + 882, 8);	
	}
	else {

		errorCode |= s.high;
		errorCode = errorCode << 32;
		errorCode |= s.low;
		
		//errorCode &= classifier_LIDAR_ERROR;
	}
	

	uint32_t occludedNumber = TwoHextoInt(dif[508 + 34], dif[508 + 35]);

	tanwaylidar_view::DiagState diag;
	diag.header.stamp = msg->header.stamp;
	diag.header.frame_id = msg->header.frame_id;
	diag.device_code = lidarNumber;
	diag.ps_version = psVersion;
	diag.pl_version = plVersion;
	diag.kernal_version = kernalVersion;
	diag.protocol_version = protocolVersion;
	diag.work_mode = workMode;
	diag.running_state = workStatus;
	diag.time_sync_state = (s.low & 0x20) >> 5;
	diag.error_code = errorCode;
	diag.reserved1 = lidarBatchNumber;
	diag.reserved2 = occludedNumber;

	bool data[64];
	std::vector<std::string> messages;
	std::map<int, std::string> indexedMessages;
	std::map<int, double> diagstateValues;
  	std::array<float, 64> diagValues{};
	DecodeDiagnosticValues(dif, diagValues);

	for(int i = 0; i < 8; i++) {
        uint8_t code = dif[882 + i];
        for(int j = 0; j < 8; j++) {
			int diag_idx = i * 8 + j;
        	int diag_out_idx = 63 - diag_idx;
            data[diag_idx]= (code >> (7 - j)) & 1;
            if(data[diag_idx] == 1) {
				auto it = DiagnosticMaps::LIDAR_TYPE_TW360_DIAG_MAP.find(diag_out_idx);
				if( it != DiagnosticMaps::LIDAR_TYPE_TW360_DIAG_MAP.end())
				{
                	std::string message = it->second;
					messages.push_back(message);
					auto diagstateValue = diagValues[diag_out_idx];
					diagstateValues[diag_out_idx] = diagstateValue;
					indexedMessages[diag_out_idx] = message;
				} 
            }
        }
    }
	diag.diag_messages = messages;


	// 构造日志内容
	std::ostringstream oss;
	oss << "Work Mode:";
	oss << workMode;
	oss << "\nDiagnostic bits: ";
	for (int k = 0; k < 64; ++k) {
		oss << (data[k] ? "1" : "0");
		if ((k + 1) % 8 == 0)
			oss << " "; // 每8位加个空格便于阅读
	}

	if (!indexedMessages.empty()) {
    	oss << "\nDiagnostic messages and values:\n";
			for (const auto& [index, msg] : indexedMessages) {
				oss << "  - " 
					<< msg << " [Value: " << std::fixed << std::setprecision(2) 
					<< diagstateValues[index] << "]\n";
			}
	} else {
		oss << "\nNo diagnostic messages.";
	}

	SPDLOG_INFO("{}", oss.str());
	
    diagPublisher.publish(diag);
}

int main(int argc, char** argv) 
{
	ros::Subscriber rosSubscriber;
    ros::init(argc, argv,"tanwaylidarview_dif");
    ros::NodeHandle nd("~");

	nd.param<std::string>("topic_diag", diagTopic, "/tanwaylidar_diagstate");
	nd.param<std::string>("topic_dif", difTopic, "/tanwaylidar_dif");

	
	nd.param<std::string>("LogLevel", log_level, "INFO");
	nd.param<std::string>("LogFileName", log_file, "/yourpath/diagstate.log");
	nd.param<int>("LogSize", log_size, 1024 * 1024 * 10);
	nd.param<int>("LogNumber", log_number, 5);
	nd.param<bool>("StartLog", log_start, false);


	if(log_start)
	{
		if (log_file.find('.') == std::string::npos) {
			// 确保路径以分隔符结尾
			if (log_file.back() != '/' && log_file.back() != '\\') {
				log_file += "/";
			}
			// 添加默认日志文件名
			log_file += "diagstate.log";
		}
		tanway::InitSpdlogAsync(log_level, log_file, log_size, log_number);
		SPDLOG_INFO("spdlog init ...");
	}
	else{
		spdlog::set_level(spdlog::level::off);  // 关闭所有日志输出
	}

    rosSubscriber = nd.subscribe<tanwaylidar_view::DIFString>(difTopic, 1, &difCallback);
	diagPublisher = nd.advertise<tanwaylidar_view::DiagState>(diagTopic, 1);
    ros::Rate loop_rate(10);
    while (ros::ok())
    {
        loop_rate.sleep();
        ros::spinOnce();
    }

    return 0;

}
