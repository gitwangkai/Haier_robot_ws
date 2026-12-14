#include "TW360CommunicatorDemo.h"
#include "spdlogger_init.h"
#include "Communicator.h"
#include <chrono>
#include <thread>
#include <future>

#include <signal.h>
#include <functional>
#include <string>
#include <iomanip>
#include "utils.h"
#include "common.h"

#include <boost/filesystem.hpp>
#include <vector>
#include <ros/ros.h>
#include <ros/package.h>
#include <regex>
namespace fs = boost::filesystem;
namespace tanway
{
    int caseID_ = 22; // 测试用例编号

    std::map<std::string, std::map<std::uint8_t, std::string>> relay_datas = // 继电器指令数据
        {
            {"SetOnOrder", {{0, "fe050000ff009835"}, {1, "fe050001ff00c9f5"}, {2, "fe050002ff0039f5"}, {3, "fe050003ff006835"}, {4, "fe050004ff00d9f4"}, {5, "fe050005ff008834"}, {6, "fe050006ff007834"}, {7, "fe050007ff0029f4"}, {8, "fe050008ff0019f7"}, {9, "fe050009ff004837"}, {10, "fe05000aff00b837"}, {11, "fe05000bff00e9f7"}, {12, "fe05000cff005836"}, {13, "fe05000dff0009f6"}, {14, "fe05000eff00f9f6"}, {15, "fe05000fff00a836"}}},
            {"SetOffOrder", {{0, "fe0500000000d9c5"}, {1, "fe05000100008805"}, {2, "fe05000200007805"}, {3, "fe050003000029c5"}, {4, "fe05000400009804"}, {5, "fe0500050000c9c4"}, {6, "fe050006000039c4"}, {7, "fe05000700006804"}, {8, "fe05000800005807"}, {9, "fe050009000009c7"}, {10, "fe05000a0000f9c7"}, {11, "fe05000b0000a807"}, {12, "fe05000c000019c6"}, {13, "fe05000d00004806"}, {14, "fe05000e0000b806"}, {15, "fe05000f0000e9c6"}}},
            {"readOrder", {{0, "FE010000000425C5"}}}};
    /*-------------------------------------------------------------------------------------------------*/
    // 将字符串 content 写入文件 filename 中
    void WriteStringToFile(const std::string &filename, const std::string &content)
    {
        std::ofstream ofs(filename, std::ios::out | std::ios::trunc);
        if (!ofs)
        {
            std::cerr << "Failed to open file: " << filename << std::endl;
            return;
        }
        ofs << content;
        ofs.close();
    }

    // 将16进制字符串转成字节数组
    void hexStrToBytes(const char *hexStr, unsigned char *bytes, size_t &len)
    {
        len = 0;
        while (*hexStr && *(hexStr + 1))
        {
            sscanf(hexStr, "%2hhx", &bytes[len++]);
            hexStr += 2;
        }
    }

    // 打开串口设备，返回文件描述符（失败返回-1）
    int openRelaySerial()
    {
        const char *device = "/dev/ttyUSB0";
        int fd = open(device, O_RDWR | O_NOCTTY | O_NDELAY);
        if (fd == -1)
        {
            perror("打开串口失败");
            return -1;
        }
        termios options;
        tcgetattr(fd, &options);
        cfsetispeed(&options, B9600);
        cfsetospeed(&options, B9600);
        options.c_cflag |= (CLOCAL | CREAD);
        options.c_cflag &= ~CSIZE;
        options.c_cflag |= CS8;
        options.c_cflag &= ~PARENB;
        options.c_cflag &= ~CSTOPB;
        tcsetattr(fd, TCSANOW, &options);
        return fd;
    }

    // 关闭串口设备
    void closeRelaySerial(int fd)
    {
        if (fd != -1)
        {
            close(fd);
        }
    }

    // 控制继电器上下电
    void ctrlswitch(bool enable, int fd)
    {
        if (fd == -1)
            return;
        const char *openCmdHex = relay_datas["SetOffOrder"][0].c_str();
        const char *closeCmdHex = relay_datas["SetOnOrder"][0].c_str();
        unsigned char buffer[32];
        size_t len;
        if (enable)
        {
            hexStrToBytes(openCmdHex, buffer, len);
            (void)write(fd, buffer, len);
            std::cout << "发送 打开 指令成功" << std::endl;
        }
        else
        {
            hexStrToBytes(closeCmdHex, buffer, len);
            (void)write(fd, buffer, len);
            std::cout << "发送 关闭 指令成功" << std::endl;
        }
    }

    // 查找当前文件夹下的所有bin文件
    std::vector<std::string> FindOTAFiles(const std::string &directory)
    {
        std::vector<std::string> binFiles;

        try
        {
            // 检查目录是否存在
            if (!fs::exists(directory) || !fs::is_directory(directory))
            {
                SAFE_SPDLOG_WARN("test_logger", "Directory {} does not exist or is not a directory", directory);
                return binFiles;
            }

            // 遍历目录查找.bin文件

            fs::directory_iterator end_iter;
            for (fs::directory_iterator iter(directory); iter != end_iter; ++iter)
            {
                if (fs::is_regular_file(iter->status()) &&
                    iter->path().extension() == ".bin")
                {
                    binFiles.push_back(iter->path().string());
                }
            }
            // 按文件名排序
            std::sort(binFiles.begin(), binFiles.end());
        }
        catch (const fs::filesystem_error &e)
        {
            SAFE_SPDLOG_ERROR("test_logger", "Filesystem error: {}", e.what());
        }
        catch (const std::exception &e)
        {
            SAFE_SPDLOG_ERROR("test_logger", "Error finding OTA files: {}", e.what());
        }

        return binFiles;
    }

    // 版本号补全函数
    std::string FormatVersionString(const std::string &version)
    {
        // 分割字符串
        std::vector<std::string> parts;
        std::istringstream iss(version);
        std::string part;

        while (std::getline(iss, part, '.'))
        {
            parts.push_back(part);
        }

        // 验证格式
        if (parts.size() != 4 || parts[0] != "ff")
        {
            std::cerr << "Invalid version format: " << version << std::endl;
            return version;
        }

        // 格式化各部分
        std::ostringstream oss;
        oss << "ff";

        for (int i = 1; i < 4; ++i)
        {
            try
            {
                int num = std::stoi(parts[i]);
                oss << "." << std::setw(2) << std::setfill('0') << num;
            }
            catch (...)
            {
                std::cerr << "Invalid version part: " << parts[i] << std::endl;
                oss << ".00";
            }
        }
        return oss.str();
    }

    // 从BIN文件中提取版本号信息，用于与升级后的版本进行对比
    std::pair<std::string, std::string> ExtractVersionsFromFilename(const std::string &filepath)
    {
        std::string filename = fs::path(filepath).filename().string();

        std::regex pattern(R"(TW360_DB_V(\d+)\.(\d+)\.(\d+)\.(\d+)_MB_V(\d+)\.(\d+)\.(\d+)\.(\d+)\.bin)");
        std::smatch matches;

        if (std::regex_match(filename, matches, pattern))
        {
            // DB版本: matches[1-4], MB版本: matches[5-8]
            std::string db_ver =
                FormatVersionString(
                    "ff." + matches[2].str() + "." + matches[3].str() + "." + matches[4].str());
            std::string mb_ver =
                FormatVersionString(
                    "ff." + matches[6].str() + "." + matches[7].str() + "." + matches[8].str());
            return {db_ver, mb_ver};
        }
        return {"", ""}; // 匹配失败
    }
    // ----------------------------- 2. 设置工作模式 ----------------------------
    bool SetLidarWorkModeDemo(std::shared_ptr<LidarDevice> lidar,
                              std::shared_ptr<Communicator> communicator,
                              LidarMode targetMode)
    {
        // 确保当前可对雷达进行设置
        while (!lidar->QueryDIFInitStatus())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        SAFE_SPDLOG_INFO("test_logger", "Lidar is ready after restart");
        auto resultPromise = std::make_shared<std::promise<bool>>();
        auto resultFuture = resultPromise->get_future();

        // 设置为targetMode，可设置的工作模式可在common.h文件中查询，WORK_MODE、 LOWENERGY_MODE 等
        communicator->SetLidarMode(targetMode, [lidar, targetMode, resultPromise](bool success)
                                   {
                                       if (success)
                                       {
                                           SAFE_SPDLOG_INFO("test_logger", "Lidar mode set to {} successfully!", static_cast<int>(targetMode));
                                           TW_INFO << "Lidar mode set to " << targetMode << " successfully!" << std::endl;

                                           if (targetMode == LidarMode::WORK_MODE)
                                           {
                                               SAFE_SPDLOG_INFO("test_logger", "Checking PCF data...");
                                               TW_INFO << "Checking PCF data..." << std::endl;
                                               // 检查是否收到 PCF data
                                               if (lidar->WaitForPCFData(20000))
                                               {
                                                   SAFE_SPDLOG_INFO("test_logger", "PCF data received!");
                                                   TW_INFO << "PCF data received!" << std::endl;
                                               }
                                               else
                                               {
                                                   SAFE_SPDLOG_ERROR("test_logger", "Timeout: No PCF data.");
                                                   TW_ERROR << "Timeout: No PCF data." << std::endl;
                                               }
                                           }
                                       }
                                       else
                                       {
                                           SAFE_SPDLOG_ERROR("test_logger", "Failed to set work mode {}", static_cast<int>(targetMode));
                                           TW_ERROR << "Failed to set lidar mode " << targetMode << std::endl;
                                       }
                                       resultPromise->set_value(success); });
        return resultFuture.get();
    }

    // ----------------------------- 3. OTA升级流程 ----------------------------
    bool SetOTAUpdateDemo(std::shared_ptr<LidarDevice> lidar,
                          std::shared_ptr<Communicator> communicator,
                          const std::string &firmwarePath)
    {
        bool otaSetSuccess = false;
        // a.设置回调函数，接收OTA升级状态更新
        auto weak_com = std::weak_ptr<Communicator>(communicator);
        communicator->SetUpdateCallback([weak_com, &otaSetSuccess](Communicator::FirmwareUpdateStatus status)
                                        {
                                        if (auto com = weak_com.lock())
                                        {
                                        switch (status)
                                        {
                                        case Communicator::UPDATE_IN_PROGRESS:
                                        {
                                            int progress = com->GetUpdateProgress();
                                            std::string statusStr = com->GetUpdateStatus();
                                            TW_INFO_TIME << "[STATUS] " << statusStr << ": " << progress << "%" << std::endl;
                                            break;
                                        }
                                        case Communicator::UPDATE_SUCCESS:
                                            SAFE_SPDLOG_INFO("test_logger", "Firmware update completed successfully!");
                                            TW_INFO_TIME << "Firmware update completed successfully!" << std::endl;
                                            otaSetSuccess = true;
                                            break;
                                        default:
                                            SAFE_SPDLOG_ERROR("test_logger", "Firmware update failed with error code: {}", std::to_string(status));
                                            TW_ERROR_TIME << "Firmware update failed with error code: " << status << std::endl;
                                            otaSetSuccess = false;
                                        }
                                        }
                                        else
                                        {
                                        TW_ERROR_TIME << "Communicator already released!" << std::endl;
                                        SAFE_SPDLOG_ERROR("test_logger", "Communicator already released!");
                                        } });

        // b.查询升级前主板、数据板版本号
        while (!lidar->QueryDIFInitStatus())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        lidar->QueryBoardVersion();

        // c. OTA升级
        uint32_t main_hardware_version;
        uint32_t data_hardware_version;
        lidar->QueryHardwareVersion(main_hardware_version, data_hardware_version);
        std::string OTA_path = firmwarePath;
        communicator->StartUpdateLidar(OTA_path, main_hardware_version, data_hardware_version);

        // d.等待升级结束后，再次查询主板、数据版版本号
        const int total_wait_seconds = 160; // 总等待时间（秒）
        for (int waited = 0; waited < total_wait_seconds; ++waited)
        {
            std::this_thread::sleep_for(std::chrono::seconds(1)); // 每次等待1秒
            if (waited * 3 > total_wait_seconds * 2.0)
                TW_INFO_TIME << "Waiting... " << waited + 1 << "s/" << total_wait_seconds << "s" << std::endl;
        }
        lidar->QueryBoardVersion();

        return otaSetSuccess;
    }

    // ----------------------------- 5. OTA压力测试 ----------------------------
    OTAStatusLevel OtaTester(std::shared_ptr<LidarDevice> lidar, std::shared_ptr<Communicator> communicator, std::string otaPath, int relayCount, bool rebootEnable)
    { // 进行单次OTA升级测试
        OTAStatusLevel score = OTAStatusLevel::ERROR_HANDLING_LEVEL_IGNORE;

        // 等待雷达发送信息
        auto start_time = std::chrono::steady_clock::now(); // 记录开始时间
        while (!lidar->QueryDIFInitStatus())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100)); // 每次等待0.1秒

            auto elapsed = std::chrono::steady_clock::now() - start_time;
            if (std::chrono::duration_cast<std::chrono::seconds>(elapsed).count() > 25)
            {
                SAFE_SPDLOG_ERROR("test_logger", "{}, 9.1, Wait for LiDAR to be available, timeout (25s exceeded)", caseID_);
                return OTAStatusLevel::FAILURE_STOP_ALL; // 超时返回
            }
        }
        SAFE_SPDLOG_INFO("test_logger", "{}, 9.1, Wait for LiDAR startup, success", caseID_);

        while (!lidar->QueryDIFInitStatus())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100)); // 等待0.1毫秒
        }

        lidar->QueryWorkMode(); // 查询工作模式
        DeviceInfoFrame diagInfo = lidar->GetDiagLastFrame();
        int workMode = static_cast<int>(diagInfo.workMode);

        if (workMode != 3)
        { // 假如不是低功耗
            TW_ERROR << "Lidar work mode is not low power mode, return." << std::endl;
            SAFE_SPDLOG_ERROR("test_logger", "{} 9.2, Lidar work mode is not low power mode return, error", caseID_);
            return OTAStatusLevel::FAILURE_STOP_TEST_CASE; // 直接返回
        }
        TW_INFO << "Lidar work mode: " << workMode << std::endl;
        SAFE_SPDLOG_INFO("test_logger", "{}, 9.2, lidar is ready workmode:{}, success", caseID_, workMode);

        SetOTAUpdateDemo(lidar, communicator, otaPath);
        TW_INFO << "OTA test completed. restart relay." << std::endl;
        SAFE_SPDLOG_INFO("test_logger", "{}, 9.3, OTA test completed restart relay, success", caseID_);

        if (!rebootEnable)
        {
            ctrlswitch(false, relayCount);                        // 关闭继电器
            std::this_thread::sleep_for(std::chrono::seconds(1)); // 暂停一秒
            ctrlswitch(true, relayCount);                         // 打开继电器
            TW_INFO << "Restart of the lidar after OTA" << std::endl;
            SAFE_SPDLOG_INFO("test_logger", "{}, 9.4, Restart of the lidar after OTA, success", caseID_);
        }

        std::this_thread::sleep_for(std::chrono::seconds(5)); // 暂停五秒
        SAFE_SPDLOG_INFO("test_logger", "{}, 9.5, Wait for LiDAR startup wait 5 seconds, success", caseID_);

        lidar->QueryWorkMode(); // 查询工作模式
        diagInfo = lidar->GetDiagLastFrame();
        workMode = static_cast<int>(diagInfo.workMode);
        if (workMode != 3)
        { // 假如不是低功耗
            TW_ERROR << "Lidar work mode is not low power mode, return." << std::endl;
            SAFE_SPDLOG_ERROR("test_logger", "{} 9.6, Lidar work mode is not low power mode return, error", caseID_);
            return OTAStatusLevel::FAILURE_CONTINUE; // 直接返回
        }
        SAFE_SPDLOG_INFO("test_logger", "{}, 9.6, Check work mode query the work mode again, success", caseID_);

        lidar->QueryBoardVersion(); // 查询主板、数据板版本号
        diagInfo = lidar->GetDiagLastFrame();
        TW_INFO << "Lidar lidar->mainversion: " << diagInfo.psVersion << std::endl;
        TW_INFO << "Lidar lidar->dataVersion: " << diagInfo.plVersion << std::endl;
        SAFE_SPDLOG_INFO("test_logger", "{}, 9.7, Lidar main version: {} data version: {}, success", caseID_, diagInfo.psVersion, diagInfo.plVersion);

        auto [expected_db_ver, expected_mb_ver] = ExtractVersionsFromFilename(otaPath);
        if (expected_db_ver.empty() || expected_mb_ver.empty())
        {
            SAFE_SPDLOG_ERROR("test_logger", "{}, 9.8, Invalid OTA filename format: {}, error", caseID_, otaPath);
            return OTAStatusLevel::FAILURE_CONTINUE;
        }
        score = (diagInfo.psVersion == expected_mb_ver && diagInfo.plVersion == expected_db_ver) ? OTAStatusLevel::OTA_SUCCESS : OTAStatusLevel::ERROR_HANDLING_LEVEL_IGNORE;
       
        SAFE_SPDLOG_INFO("test_logger", "{}, 9.9, Compare version numbers Expected mainBoard version: {}, Expected dataBoard version: {} score: {}, success", caseID_, expected_mb_ver, expected_db_ver,static_cast<bool>(score));
        std::this_thread::sleep_for(std::chrono::seconds(5)); // 暂停五秒
        SAFE_SPDLOG_INFO("test_logger", "{}, 9.10, Wait 5 seconds wait for a period before ending the test, success", caseID_);


        return score;
    }

    // ----------------------------- 主函数 ----------------------------
    OTAStatusLevel RunTW360LidarCommunicationExample(std::shared_ptr<LidarDevice> lidar, std::shared_ptr<Communicator> communicator, int OTArounds, bool rebootEnable)
    {
        // a.设置回调函数，接收OTA升级状态更新
        bool otaSetSuccess = false;
        OTAStatusLevel score_A = OTAStatusLevel::ERROR_HANDLING_LEVEL_IGNORE;
        OTAStatusLevel score_B = OTAStatusLevel::ERROR_HANDLING_LEVEL_IGNORE;
        std::string otaPath = "";
        size_t selectedIndex_0 = 0;
        size_t selectedIndex_1 = 1;
        int error_times_A = 0;
        int error_times_B = 0;
        int upgradeRound = 0;
        int failureTimes = 0;
        int maxFailureTimes = 2; //连续失败次数，超过该次数需退出
        SAFE_SPDLOG_INFO("test_logger", "{}, 1, Variable initialization successful", caseID_);

        int relayCount = -1;
        if (!rebootEnable)
        {
            relayCount = openRelaySerial(); // 打开继电器
            if (relayCount < 0)
            {
                TW_ERROR << "Failed to open relay serial." << std::endl;
                SAFE_SPDLOG_ERROR("test_logger", "{}, 2, Failed to open relay serial, error", caseID_);
                return OTAStatusLevel::FAILURE_STOP_TEST_CASE;
            }
            SAFE_SPDLOG_INFO("test_logger", "{}, 2,  open relay serial, success", caseID_);
        }

        std::string tcpdumpPath = ros::package::getPath("tanwaylidar_view") + "/tcpdumpswitch.txt"; // tcpdump 控制文件路径


        // 等待雷达发送信息
        auto start_time = std::chrono::steady_clock::now(); // 记录开始时间
        while (!lidar->QueryDIFInitStatus())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100)); // 每次等待0.1秒

            auto elapsed = std::chrono::steady_clock::now() - start_time;
            if (std::chrono::duration_cast<std::chrono::seconds>(elapsed).count() > 25)
            {
                SAFE_SPDLOG_ERROR("test_logger", "{}, 4, Wait for LiDAR to be available, timeout (25s exceeded)", caseID_);
                return OTAStatusLevel::FAILURE_STOP_ALL; // 超时返回
            }
        }
        SAFE_SPDLOG_INFO("test_logger", "{}, 4, Wait for LiDAR to be available, success", caseID_);

        WriteStringToFile(tcpdumpPath, "0,0");

        lidar->QueryBoardVersion(); // 查询主板、数据板版本号
        lidar->QueryWorkMode();     // 查询工作模式
        DeviceInfoFrame diagInfo = lidar->GetDiagLastFrame();

        SAFE_SPDLOG_INFO("test_logger", "{}, 5, Query initial LiDAR status obtain mainboard/databoard version numbers and work mode, success", caseID_);

        if (static_cast<int>(diagInfo.workMode) != 3)
        { // 假如不是低功耗
            TW_ERROR_TIME << "Not in LOWENERGY_MODE" << std::endl;
            SAFE_SPDLOG_ERROR("test_logger", "{}, 6, Not in LOWENERGY_MODE", caseID_);
            return OTAStatusLevel::FAILURE_STOP_TEST_CASE; // 直接返回
        }

        SAFE_SPDLOG_INFO("test_logger", "{}, 6, Check if LiDAR is in low-power mode, success", caseID_);

        // 查找文件夹下的BIN文件
        otaPath = ros::package::getPath("tanwaylidar_view") + "/src/utils/OTA_BIN";
        auto binFiles = FindOTAFiles(otaPath);

        if (binFiles.empty())
        {
            SAFE_SPDLOG_ERROR("test_logger", "{}, 7, No OTA bin files found in directory: {}, error", caseID_, otaPath);
            return OTAStatusLevel::FAILURE_STOP_TEST_CASE;
        }

        // 显示找到的文件列表
        SAFE_SPDLOG_INFO("test_logger", "Found {} OTA files:", binFiles.size());
        
        // 数量不够2个bin文件直接返回
        if(binFiles.size() < 2)
        {
            TW_ERROR << "OTA need at least two BIN files, but only find " << binFiles.size();
            SAFE_SPDLOG_ERROR("OTA need at least two BIN files, but only find {}", binFiles.size());
            return OTAStatusLevel::FAILURE_STOP_TEST_CASE;
        }

        for (size_t i = 0; i < binFiles.size(); ++i)
        {
            SAFE_SPDLOG_INFO("test_logger", "[{}] {}", i, fs::path(binFiles[i]).filename().string());
        }

        SAFE_SPDLOG_INFO("test_logger", "{}, 7, call FindOTAFiles to search for bin files in the specified directory, success", caseID_);

        
        std::string selectedFile_0 = binFiles[selectedIndex_0];
        SAFE_SPDLOG_INFO("test_logger", "Selected OTA file: {}", selectedFile_0);

       
        std::string selectedFile_1 = binFiles[selectedIndex_1];
        SAFE_SPDLOG_INFO("test_logger", "Selected OTA file: {}", selectedFile_1);

        SAFE_SPDLOG_INFO("test_logger", "{}, 8, Select two OTA files use them as two sets of test files, success", caseID_);

        while (upgradeRound < OTArounds)
        { //
            SAFE_SPDLOG_INFO("test_logger", "{}, 9, Loop for stress testing, upgradeRound:{}", caseID_, upgradeRound);
            upgradeRound++;

            WriteStringToFile(tcpdumpPath, "1," + std::to_string(upgradeRound)); // 开始tcpdump
            sleep(1);
            std::this_thread::sleep_for(std::chrono::seconds(3)); // 暂停三秒，等待tcpdump启动

            score_A = OtaTester(lidar, communicator, selectedFile_0, relayCount, rebootEnable);
            if (score_A == OTAStatusLevel::OTA_SUCCESS)
            {
                TW_INFO << "OTA " << selectedFile_0 << " successed. {}/{} errortimes/upgradeRound " << error_times_A << "/" << upgradeRound << std::endl;
                SAFE_SPDLOG_INFO("test_logger", "{}, 9.11, OTA {} successed {}/{} errortimes/upgradeRound, success", caseID_, selectedFile_0, error_times_A, upgradeRound);
            }
            else
            {
                error_times_A++;
                TW_ERROR << "OTA" << selectedFile_0 << " failed. {}/{} errortimes/upgradeRound " << error_times_A << "/" << upgradeRound << std::endl;
                SAFE_SPDLOG_ERROR("test_logger", "{}, 9.11, OTA {} failed {}/{} errortimes/upgradeRound, error ", caseID_, selectedFile_0, error_times_A, upgradeRound);
                lidar->QueryDiagValue(); // 查询诊断原始值
                lidar->QueryTempValue(); // 查询温度
                lidar->QueryWorkMode();  // 查询工作模式
                if (failureTimes == maxFailureTimes)  //连续失败第三次则退出
                {
                    score_A = OTAStatusLevel::FAILURE_STOP_ALL;
                    SAFE_SPDLOG_ERROR("test_logger", "Failed more than twice and the OTA test will exit.");
                }
                if(score_A != OTAStatusLevel::ERROR_HANDLING_LEVEL_IGNORE)
                {
                    WriteStringToFile(tcpdumpPath, "3," + std::to_string(upgradeRound)); // 失败
                    return score_A;
                }
            }

            score_B = OtaTester(lidar, communicator, selectedFile_1, relayCount, rebootEnable);
            SAFE_SPDLOG_INFO("test_logger", "{}, 9.12,  Second OTA update: repeat all steps from a-l to update the other bin file, success", caseID_);

            if (score_B == OTAStatusLevel::OTA_SUCCESS)
            {
                TW_INFO << "OTA " << selectedFile_1 << " successed. {}/{} errortimes/upgradeRound " << error_times_B << "/" << upgradeRound << std::endl;
                SAFE_SPDLOG_INFO("test_logger", "{}, 9.13, OTA {} successed. {}/{} errortimes/upgradeRound, success", caseID_, selectedFile_1, error_times_B, upgradeRound);
            }
            else
            {
                error_times_B++;
                TW_ERROR << "OTA " << selectedFile_1 << " failed. {}/{} errortimes/upgradeRound " << error_times_B << "/" << upgradeRound << std::endl;
                SAFE_SPDLOG_ERROR("test_logger", "{}, 9.13, OTA {} failed {}/{} errortimes/upgradeRound, error ", caseID_, selectedFile_1, error_times_B, upgradeRound);
                lidar->QueryDiagValue(); // 查询诊断原始值
                lidar->QueryTempValue(); // 查询温度
                lidar->QueryWorkMode();  // 查询工作模式
                if (failureTimes == maxFailureTimes)  //连续失败第三次则退出
                {
                    score_B = OTAStatusLevel::FAILURE_STOP_ALL;
                    SAFE_SPDLOG_ERROR("test_logger", "Failed more than twice and the OTA test will exit.");
                }
                if(score_B != OTAStatusLevel::ERROR_HANDLING_LEVEL_IGNORE)
                {
                    WriteStringToFile(tcpdumpPath, "3," + std::to_string(upgradeRound)); // 失败
                    return score_B;
                }
            }
        

            std::cout << "升级状态" << score_B << " " << score_A << std::endl;
            sleep(5);
            if (score_A == OTAStatusLevel::OTA_SUCCESS && score_B == OTAStatusLevel::OTA_SUCCESS)
            {
                WriteStringToFile(tcpdumpPath, "2," + std::to_string(upgradeRound)); // 成功
                failureTimes = 0;
                //sleep(20);
            }
            else
            {
                WriteStringToFile(tcpdumpPath, "3," + std::to_string(upgradeRound)); // 失败
                failureTimes++;
                //sleep(20);
            }
            // 休眠一段时间再进行下一次OTA
            SAFE_SPDLOG_INFO("test_logger", "{}, 9.14, Waiting for 10 seconds before the next OTA..., success", caseID_);
            std::this_thread::sleep_for(std::chrono::seconds(10));
        }
        if (!rebootEnable)
        {
            closeRelaySerial(relayCount); // 关闭继电器释放端口
            SAFE_SPDLOG_INFO("test_logger", "{}, 11, Close relay serial port, success", caseID_);
        }
        TW_INFO << "OTA test completed successfully!" << std::endl;
        SAFE_SPDLOG_INFO("test_logger", "{}, 11, OTA test completed successfully!", caseID_);
        return OTA_SUCCESS;
    }
} // namespace tanway