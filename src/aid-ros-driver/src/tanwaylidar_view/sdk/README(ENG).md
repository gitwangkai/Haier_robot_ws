# TanwayLidarSDK2[v2.0.8]

## 1 Introduction

TanwayLidarSDK2 is a software development kit (SDK) developed by Tanway Technology for its LiDAR products. It is primarily designed to parse and process raw LiDAR data transmitted via UDP, enabling the extraction of 3D point cloud coordinates, intensity information, and other attributes. The SDK supports customized feature development and integration, helping users quickly build LiDAR-based applications across various operating systems.

## 2 SDK Download

The Git download link is as follows:

```
git clone https://github.com/TanwayLab/TanwayLidarSDK.git
```

**Note:** The update frequency of the TanwayLab/TanwayLidarSDK repository is relatively low. To obtain the latest version, please contact our technical support team. The latest version is provided as a compressed package, which should be downloaded and extracted to the specified directory.

## 3 Build Support

- ##### Windows Platform

  MSVC (Tested with VS2019), copy the SDK folder directly into your project. If you are only using this SDK for testing, you can directly import the Demo_UseSDK.cpp file from the demo folder into your project and use it as the program entry point (the demo file contains a main() function), then compile and run it.

  To integrate the SDK into your own project, copy the source files from the TanwayLidarSDK folder (excluding the demo folder) into your development project, and include all .h files to use the SDK.

  If you are only using this SDK for testing, navigate to the demo folder and run the command `cmake .. -G "Visual Studio 16 2019"`. Open the generated run_demo.sln project with VS2019, set the configuration to Release ×64, right-click on the run_demo project and select "Set as Startup Project", then compile and run.
- ##### Ubuntu Platform

  g++ (Tested on Ubuntu 18.04 and Ubuntu 20.04), if you are only using this SDK for testing, navigate to the downloaded TanwayLidarSDK directory and run the command cmake . . && make inside the demo folder. After successful compilation, execute ./run_demo to run the sample program.

  To integrate the SDK into your own project, you can directly use the source code excluding the demo folder for development.

## 4 File Structure

![文件结构](./doc/pics/文件结构.png)

The SDK contains the following files:

1. about: defines constant strings to represent different LiDAR models; defines whether to use debug mode, version number; provides helper functions to convert integer-type LiDAR model IDs to corresponding string representations;
2. config: the algo_table.json file is used to configure point cloud processing algorithms; to modify algorithm parameters, please contact technical support; the lidar_config.json file is used to configure LiDAR parameters;
3. demo: sample code, supports both live and playback modes;
4. doc: contains a series of instruction documents:

   [Parameter Details](./doc/ParameterDescription.md): provides detailed descriptions of the parameters defined in the `common.h` and `user_define.h` files under the include directory;

   [Interface Description](./doc/InterfaceDescription.md): introduces the pure virtual interface class defined in `ILidarDevice.h`, explaining the functions and purposes of each interface;

   [Status Code Description](./doc/StatusCodeDescription.md): provides a list of error codes and notification codes;

   [Introductionto Point Cloud Calculation Process](./doc/IntroductiontoPointCloudCalculationProcess.md): takes the Tensor48 model LiDAR as an example to explain in detail how the SDK parses and publishes LiDAR scan data.
5. include: defines point cloud data structures, error code information, etc.;
6. lib: algorithm static/dynamic libraries;
7. lidar: the `LidarDevice` class inherits from the `ILidarDevice` interface class and implements the required methods defined by the interface. The `LidarDevice` class is mainly used to manage LiDAR device operations, such as starting, stopping, parameter setting, and point cloud data parsing;
8. pics: stores images used in the README;
9. utils: utility functions, such as data buffering, system time retrieval, base conversion, and other helper functions.

**For detailed parameter descriptions and more, please refer to the documentation files under the doc directory.**

## 5 Usage Examples

### 5.1 Introduction to the lidar_config.json File

Tanway LiDAR SDK supports flexible configuration of LiDAR operating modes, network parameters, offline data processing, and algorithm features via a JSON configuration file. The JSON configuration file is located in the SDK/config folder and is named lidar_config.json.

The configuration file mainly includes the following sections:

* LiDAR operating mode
* LiDAR type
* Online mode configuration
* Offline mode configuration
* Algorithm feature configuration

#### 5.1.1 Basic Configuration

```json
// LiDAR Operating Mode
"lidar_mode": "on-line"  // Optional Values: "on-line" or "off-line"

// LiDAR Type
"lidar_type": "LT_Duetto"  // Optional Values: "LT_Scope128", "LT_FocusB2", "LT_FocusT"etc. For details, please refer to the definitions in common.h
```

#### 5.1.2 Online Mode Configuration

```json
// When lidar_mode is set to "on-line", the SDK will use the following parameters to directly connect to the LiDAR device:
"on-line_config": {
    "lidar_ip": "192.168.111.51",    // LiDAR Device IP Address
    "host_ip": "192.168.111.204",    // Host (Receiver) IP Address
    "data_port": 5600,               // Point Cloud Data Receiving Port
    "dif_port": 5700,                // Device Information Receiving Port
    "imu_port": 5700,                // IMU Data Receiving Port
    "lidar_id": 0                    // LiDAR ID, used to distinguish between multiple LiDAR units
}
```

#### 5.1.3 Offline Mode Configuration

```json
// When lidar_mode is set to "off-line", the SDK will read data from PCAP files:
"off-line_config": {
    "pcap_file_path": "test.pcap",   // PCAP file path, supporting both relative paths (relative to the executable directory) and absolute paths
    "lidar_ip": "192.168.111.51",    // LiDAR IP Address
    "data_port": 5600,               // Point Cloud Data Receiving Port
    "dif_port": 5700,                // Device Information Receiving Port
    "imu_port": 5700,                // IMU Data Receiving Port
    "lidar_id": 0,                   // LiDAR ID, used to distinguish between multiple LiDAR units
    "need_replay": true              // Loop playback: set to true to enable continuous replay after the playback finishes.
}
```

#### 5.1.4 Algorithm Configuration

```json
// The SDK supports point cloud data processing algorithms, which can be controlled by the following settings:
"algo_config": {
    "enabled": true,                        // Whether to enable algorithm features
    "algo_table_path": "../config/algo_table.json"  // Path to the algorithm configuration table, supports relative or absolute paths
}
```

#### 5.1.5 Configuration File Usage

Demo_UseSDK.cpp loads the configuration file as follows:

* Specified Path:
  On Linux, after successfully building in the `demo` folder, run the following command to load the `lidar_config.json` file from a specified path:

  ```bah
  ./run_demo path/to/lidar_config.json
  ```

  On Windows, using MSVC, right-click on the run_demo project → Properties → Debugging → Command Arguments, enter the path to `lidar_config.json` (e.g., `../config/lidar_config.json`), then apply the changes. The configuration file will be loaded from the specified path when running.
* Default Path: If no configuration file path is specified, the SDK will attempt to load the configuration from the default location `../config/lidar_config.json`.

### 5.2 Connecting to a Real-Time LiDAR Device

Set `"lidar_mode"` to "on-line", and configure only the parameters under the "on-line_config" section. For detailed configuration, please refer to [5.1.2](#5.1.2 Online Mode Configuration):

```json
{
    "lidar_mode": "on-line",
    "lidar_type": "LT_Duetto",
    "on-line_config": {
        "lidar_ip": "192.168.111.51",
        "host_ip": "192.168.111.204",
        "data_port": 5600,
        "dif_port": 5700,
        "imu_port": 5700,
        "lidar_id": 0
    },
    "algo_config": {
        "enabled": true,
        "algo_table_path": "../config/algo_table.json"
    }
}

```

The output results can be referenced in Section [5.5](#5.5  **Callback Function Output and Logs** ).

### 5.3 Playback of .pcap Files

Set `"lidar_mode"` to "off-line", and configure only the parameters under the "off-line_config" section. For detailed configuration, please refer to [5.1.3](#5.1.3 Offline Mode Configuration):

```
{
    "lidar_mode": "off-line",
    "lidar_type": "LT_FocusT",
    "off-line_config": {
        "pcap_file_path": "C:/data/capture.pcap",
        "lidar_ip": "192.168.111.51",
        "data_port": 5600,
        "dif_port": 5700,
        "imu_port": 5700,
        "lidar_id": 0,
        "need_replay": true
    },
    "algo_config": {
        "enabled": true,
        "algo_table_path": "E:\\TanwaySDK\\config\\algo_table.json"
    }
}
```

Note: When using absolute paths in Windows, double backslashes must be used. For example, `C:\Users\Downloads` should be written as `C:\\Users\\Downloads` or use forward slashes like `C:/Users/Downloads`.

For output results, please refer to Section [5.5](#5.5  **Callback Function Output and Logs** ).

### 5.4 Using the Algorithm

Configure according to [5.1.4](#5.1.4 Algorithm Configuration).

If you do not need to use the algorithm and only want to parse point cloud data with the SDK, set `"enabled"` to `false` and remove the dependency on the algorithm library in the `CMakeLists.txt` according to your system and platform:

![取消算法依赖](./doc/pics/取消算法依赖.png)

### 5.5 Callback Function Output and Log Information

When the point cloud data callback is triggered, the current frame’s point cloud information will be printed. The `width` corresponds to the number of points, and the `height` is fixed at 1 within the callback function. Note: The first frame usually contains fewer points because the LiDAR cannot guarantee starting the scan from the 0° mirror position upon startup, so the first frame is incomplete.

```cpp
virtual void OnPointCloud(const LidarInfo &lidarInfo, const UserPointCloud &pointCloud){
	/*
	*The point cloud struct uses a const reference. 
	*Please copy the point cloud data to another thread for use.
	*Avoid directly operating the UI in the callback function.
	*/
	std::cout << "width:" << pointCloud.width 
			  << " height:" << pointCloud.height 
			  << " point cloud size: " << pointCloud.points.size() << std::endl;
  }
```

**Output Information During Normal Operation**

<img src="./doc/pics/正确运行demo的结果.jpg" alt="正确运行demo的结果" style="zoom:67%;" />

The 【algo】 log messages represent the currently active algorithms. These depend on the LiDAR model and the algorithm enablement settings in the algo_table.json file. If the LiDAR model used does not have any algorithms enabled in the JSON file, or if no algorithm instances are created, then no 【algo】 information will be printed.

### 5.6 Connecting Multiple LiDAR Devices

1. Copy the lidar_config.json file in the sdk/config folder and rename it to lidar_config_copy.json. Then change the `lidar_id` to 1 to distinguish between different LiDAR instances. Note that in online mode, the port numbers bound by multiple LiDAR devices must not be the same.

```
// lidar_config.json
{
    "lidar_mode": "on-line",
    "lidar_type": "LT_Duetto",
    "on-line_config": {
        "lidar_ip": "192.168.111.51",
        "host_ip": "192.168.111.204",
        "data_port": 5600,
        "dif_port": 5700,
        "imu_port": 5700,
        "lidar_id": 0
    },
    "off-line_config": {
        "pcap_file_path": "test.pcap",
        "lidar_ip": "192.168.111.51",
        "data_port": 5600,
        "dif_port": 5700,
        "imu_port": 5700,
        "lidar_id": 0,
        "need_replay": true
    },
    "algo_config": {
        "enabled": true,
        "algo_table_path": "../config/algo_table.json"
    }
}

// lidar_config_copy.json
{
    "lidar_mode": "off-line",
    "lidar_type": "LT_FocusB1",
    "on-line_config": {
        "lidar_ip": "192.168.111.51",
        "host_ip": "192.168.111.204",
        "data_port": 5601,
        "dif_port": 5701,
        "imu_port": 5701,
        "lidar_id": 1
    },
    "off-line_config": {
        "pcap_file_path": "test_B1.pcap",
        "lidar_ip": "192.168.111.51",
        "data_port": 5600,
        "dif_port": 5700,
        "imu_port": 5700,
        "lidar_id": 1,
        "need_replay": true
    },
    "algo_config": {
        "enabled": true,
        "algo_table_path": "../config/algo_table.json"
    }
}
```

2. If you need to distinguish which LiDAR each point belongs to, you should add a field in user_define.h. Based on your environment, add `int lidar_id = -1;` to the appropriate `UserPoint` structure. Then, in common.h, add the necessary logic to assign the LiDAR ID to each point during the callback.

```cpp
MemberCheck(lidar_id);

template <typename PointT>
inline typename std::enable_if<!PointT_HasMember(PointT, lidar_id)>::type
setLidar_id(PointT &point, const unsigned int &value) {}

template <typename PointT>
inline typename std::enable_if<PointT_HasMember(PointT, lidar_id)>::type
setLidar_id(PointT &point, const unsigned int &value) {
  point.lidar_id = value;
}
```

3. In the callback function within `lidar/LidarDevice.cpp`, add the following line to assign the LiDAR ID to each point:

```cpp
void LidarDevice::PointCloudCallback(TWPointCloud::Points &points,
                                     bool callback, uint64_t frameIndex) {
  if (_isLidarReady) {
    if (_lidarAlgo)
      _lidarAlgo->Process(points);

    int pointSize = points.size();

    for (int i = 0; i < pointSize; i++) {
      `````````````//省略此处代码
      setT_usec(basic_point, point.t_usec);
      setAPDTemp(basic_point, point.apd_temp);
      setPulseCodeInterval(basic_point, point.pulseCodeInterval);

      setLidar_id(basic_point, _lidarInfo.lidarID);
  
      _pointCloudPtr->push_back(std::move(basic_point));
    }

    if (callback) {
      ``````````````````````//省略此处代码
    }
  }
}
```

4. You can then determine which LiDAR each point belongs to by accessing `point.lidar_id`.
5. If you only need to obtain the LiDAR ID for an entire frame of point cloud data, you can print it in the `OnDeviceInfoFrame` function.
6. Multi-Process Startup for Multiple LiDAR Devices:
   * On Linux, open two terminal windows in the `demo` folder, and start two LiDAR instances by specifying different JSON configuration file paths. Refer to [5.1.5](#5.1.5 Configuration File Usage) for details;
   * On Windows, copy the compiled `run_demo.vcxproj` file in the demo folder and rename it to `run_demo2.vcxproj`. In the IDE, rename the existing `run_demo` project to `run_demo1`, then right-click on the solution → Add → Existing Project, select `run_demo2.vcxproj`, and rename the newly added project to `run_demo2`. For both projects, right-click → Properties → General → rename the Intermediate Directory to `run_demo1.dir\Release\` and `run_demo2.dir\Release\` respectively, and change the Target Name to `run_demo1` and `run_demo2`. Then, right-click on each project → Properties → Debugging → enter the path to the `lidar_config.json` and `lidar_config_copy.json` files as command arguments. Right-click on the solution → Properties → Startup Project → choose “Multiple Startup Projects”, and set both `run_demo1` and `run_demo2` to “Start”. Finally, build and run the solution to launch two processes.
7. Simultaneous playback of two PCAP files results:

<img src="./doc/pics/两台雷达pcap包运行结果.jpg" alt="两台雷达pcap包运行结果" style="zoom:67%;" />
