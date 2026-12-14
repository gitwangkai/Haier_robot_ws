# Parameter Description

The document provides a detailed explanation of the parameters defined in the `common.h` and `user_define.h` files under the *include* directory, helping users better understand them for secondary development.

## 1 common.h

### 1.1 Supported Lidar Models List

```cpp
enum LidarType {
  LT_Unknow = -1,
  LT_Tensor16,            // 0
  LT_Tensor32,            // 1
  LT_Scope192,            // 2
  LT_Duetto,              // 3
  LT_TempoA1,             // 4
  LT_TempoA2,             // 5
  LT_ScopeMini,           // 6
  LT_TempoA3,             // 7
  LT_TempoA4,             // 8
  LT_Tensor48,            // 9
  LT_Tensor48_Depth,      // 10
  LT_Scope256,            // 11
  LT_Scope256_Depth,      // 12
  LT_FocusB1,             // 13
  LT_Scope256_SmallBlind, // 14
  LT_FocusB2_B3_MP,       // 15
  LT_Scope128H,           // 16
  LT_Scope128,            // 17
  LT_Scope128F,           // 18
  LT_FocusB2_64,          // 19 
  LT_FocusT,              // 20
  LT_TW360,               // 21
  LT_Scope128S,          // 22
  LT_Total
};
```

The table above lists all Lidar models supported by the SDK. When creating a Lidar instance, users must provide the correct model information. Please refer to this table to ensure accurate input.

### 1.2 LidarInfo Structure

```cpp
struct LidarInfo {
  int lidarID = 0;
  std::string lidarIPOrPcapPath;
  std::string hostIPOrLidarIPForFilter;
  int pointcloudPort;
  int DIFPort;
  LidarType lidarType;
  bool online;
  uint64_t status = 0;
};
```

`LidarInfo` records the status information of the lidar, including:

* `lidarID`: The lidar ID. When connecting a single lidar, this does not need to be set and defaults to 0.
* `lidarIPOrPcapPath`: The lidar IP (online mode) or PCAP file path (offline mode). In online mode, this parameter stores the IP address of the lidar; in offline mode, it stores the path to the PCAP file.
* `hostIPOrLidarIPForFilter`: The host IP (online mode) or lidar IP (offline mode). In online mode, this parameter stores the host IP address; in offline mode, it stores the lidar IP address.
* `pointcloudPort`: The port number for point cloud data. The target device (host) listens on this port for point cloud data. The default is 5600 and can be confirmed via Wireshark.
* `DIFPort`: The port number for Device Information Frame (DIF) data. The target device (host) listens on this port for DIF data. The default is 5700 and can be confirmed via Wireshark.
* `lidarType`: The lidar model. The current lidar model in use. Please refer to [Section 1.1] (List of supported radar models # 1.1).
* `online`: The lidar operating mode. `true` indicates online mode; `false` indicates offline mode. This is determined by checking if `lidarIPOrPcapPath` is a valid IPv4 address; if so, `online` is `true`.
* `status`: The lidar status: `LD_STOPED = 0` means the lidar is stopped; `LD_STARTED` means the lidar is started; `LD_PARSING` means the lidar is preloading a PCAP file, a status only effective on the host side.

### 1.3 Header Structure

```cpp
struct Header {
  std::uint32_t seq = 0;
  std::uint64_t stamp = 0;
  std::string frame_id = "TanwayTP";
};
```

`Header` records information of each frame of point cloud data, including:

* `seq`: Frame sequence number. The sequence number is always 0 in online mode, and starts from 1 and increments in offline mode.
* `stamp`: Timestamp. The Unix timestamp of each frame. The Unix timestamp is measured in microseconds since 00:00:00 on January 1, 1970 (the UNIX epoch). For detailed definition, refer to [Section 3.1](#3. 1 帧时间戳).
* `frame_id`: Coordinate system identifier. Indicates the coordinate system used by the frame data. The default is the *TanwayTP* coordinate system, i.e., the radar coordinate system.

### 1.4 PointCloud Template Class

```cpp
template <typename PointT>
#ifdef _MSC_VER
struct __declspec(align(16)) PointCloud
#elif __GNUC__
struct __attribute__((aligned(16))) PointCloud
#endif
{
  typedef std::vector<PointT> Points;
  typedef std::shared_ptr<PointCloud<PointT>> Ptr;

  void push_back(PointT point) { points.push_back(point); }
  int size() { return points.size(); }
  void clear() { points.clear(); }
  void reserve(unsigned int count) { points.reserve(count); }

  uint32_t height = 0;
  uint32_t width = 0;
  Header header;
  Points points;
};
```

Template class `PointCloud` is used to store point cloud data, which includes:

**Template parameter `PointT`:**

* `PointT` is a template parameter representing the data type of each point in the point cloud. The template `PointCloud` can store different types of data points, such as `PointXYZ`, `PointXYZI`, etc.

**Alignment operations:**

* Preprocessor directives `#ifdef _MSC_VER` and `#elif __GNUC__` are used to select appropriate alignment attributes depending on the compiler.
* `__declspec(align(16))` is the alignment attribute for Microsoft Visual C++, applicable when compiling on Windows.
* `__attribute__((aligned(16)))` is the alignment attribute for GCC, applicable when compiling on Linux.
* These alignment attributes ensure that the `PointCloud` structure is aligned to 16 bytes in memory, which can improve data access performance, especially in SIMD (Single Instruction Multiple Data) operations.

**Type definitions:**

* `Points`: Defines a type alias `Points`, representing a `std::vector` that stores points.
* `Ptr`: Defines a type alias `Ptr`, representing a smart pointer type for `PointCloud`, using `std::shared_ptr` for memory management.

**Member functions:**

* `push_back`: Adds a point `point` to the point cloud.
* `size`: Returns the number of points in the point cloud.
* `clear`: Clears all points in the point cloud.
* `reserve`: Preallocates sufficient memory for points according to the given `count` to avoid multiple reallocations.

**Member variables:**

* `height`: Set to 1 in the `PointCloudCallback()` function.
* `width`: Represents the number of points in the point cloud.
* `header`: A `Header` struct that stores metadata related to each frame of the point cloud, such as sequence number, timestamp, and coordinate system identifier; see [Section 1.3](#1.3 Header结构体).
* `points`: A `std::vector<PointT>` used to store all points in the point cloud.

### 1.5 IMU Structure

```cpp
struct IMUData {
  IMUData() {
    memset(angular_velocity, 0, sizeof(float) * 3);
    memset(linear_acceleration, 0, sizeof(float) * 3);
  }
  uint64_t stamp = 0;
  std::string frame_id = "TanwayTP";

  bool calibrate = false;
  float temperature = 0;
  float angular_velocity[3];
  float linear_acceleration[3];
  float gyro_noise = 0;
  float gyro_bias = 0;
  float accel_noise = 0;
  float accel_bias = 0;
};
```

The `IMUData` struct is defined to store data from the Inertial Measurement Unit (IMU),  **supporting only Duetto and TW360 models** , and includes:

* Constructor `IMUData()`: Uses the `memset` function to set all elements of the `angular_velocity` and `linear_acceleration` arrays to zero.
* `stamp`: Unix timestamp for each frame. The Unix timestamp is measured in microseconds since 00:00:00 on January 1, 1970 (the UNIX epoch). For detailed definition, refer to [Section 1.3] (Header Structure # 1.3).
* `frame_id`: Indicates the coordinate system used by this frame data. The default is the *TanwayTP* coordinate system, i.e., the radar coordinate system.
* `calibrate`: Indicates whether the IMU has been calibrated; defaults to false, meaning not calibrated.
* `temperature`: The temperature of the IMU.
* `angular_velocity`: Angular velocity measured by the IMU, corresponding to the x, y, and z axes, in units of rad/s.
* `linear_acceleration`: Linear acceleration measured by the IMU, corresponding to the x, y, and z axes, in units of m/s².
* `gyro_noise`: Noise level of the gyroscope.
* `gyro_bias`: Bias of the gyroscope.
* `accel_noise`: Noise level of the accelerometer.
* `accel_bias`: Bias of the accelerometer.

### 1.6 TWPoint Structure

```cpp
typedef struct _ori_point {
  double x;
  double y;
  double z;

  double intensity = 0;
  double distance = 0;
  int channel = 0;
  double angle = 0;
  double pulse = 0;

  int echo = 1;
  int mirror = 0;
  int left_right = 0;
  int confidence = 0;
  int block = 0;
  unsigned int t_sec = 0;
  unsigned int t_usec = 0;
  double speed = 0;
  double encoding_interval = 0;
  double state = 0;
  double label = 0;
  bool framesplit = false;
  bool back_point = false;
  double apd_temp = 0;
  int pulseCodeInterval = 0;
  int cycle_count = 0; 
} TWPoint;

typedef PointCloud<TWPoint> TWPointCloud;
```

The `TWPoint` struct is defined to store information for each point in the point cloud data. Additionally, a type alias `TWPointCloud` is defined to represent a point cloud using `TWPoint` as the point type. Below is a detailed explanation of the parameters:

* `x`, `y`, `z`: The 3D coordinates of the point in meters. These coordinates are calculated based on the point’s distance, mirror pitch angle, channel vertical angle, and other information in the polar coordinate system, converted into the lidar’s Cartesian coordinate system.
* `intensity`: The intensity of the point, ranging from 0 to 255, related to the surface material and color of the target.
* `distance`: The target distance detected by the lidar, in meters.
* `channel`: The channel number the point belongs to. Generally corresponds to the number of scanning lines of the lidar, e.g., 128 lines correspond to 128 channels.
* `angle`: The horizontal angle of the point, defined as the angle between the scanning direction in the XOY plane and the positive X-axis, ranging from 0° to 359.99°. The effective horizontal angle range of Tanway Lidar is usually 30° to 150°.
* `pulse`: The pulse width of the echo signal received by the lidar’s receiver when detecting the target.
* `echo`: The number of echoes. Default is 1, indicating the first echo point.
* `mirror`: The mirror number corresponding to the mirror-based lidar.
* `left_right`: The lidar’s positive or negative core, where 0 indicates negative core, and 1 indicates positive core.
* `confidence`: The confidence level of the point, representing the reliability of the echo signal.
* `block`: The data block in the UDP packet; the exact number depends on the lidar’s protocol.
* `t_sec`: The seconds part of the timestamp.
* `t_usec`: The microseconds part of the timestamp.

Note: Other fields not mentioned here are for internal debugging purposes and do not require user attention.

### 1.7 DeviceInfoFrame Structure

```cpp
#ifdef _MSC_VER
struct __declspec(align(16)) DeviceInfoFrame
#elif __GNUC__
struct __attribute__((aligned(16))) DeviceInfoFrame
#endif
{
  DeviceInfoFrame() {}
  DeviceInfoFrame(const DeviceInfoFrame &other) {
    this->header = other.header;
    this->deviceType = other.deviceType;
    this->deviceNumber = other.deviceNumber;
    this->psVersion = other.psVersion;
    this->plVersion = other.plVersion;
    this->workMode = other.workMode;
    this->workStatus = other.workStatus;
    memcpy(this->privateData, other.privateData, 1024);
  }

  DeviceInfoFrame &operator=(const DeviceInfoFrame &other) {
    if (this != &other) {
      this->header = other.header;
      this->deviceType = other.deviceType;
      this->deviceNumber = other.deviceNumber;
      this->psVersion = other.psVersion;
      this->plVersion = other.plVersion;
      this->workMode = other.workMode;
      this->workStatus = other.workStatus;
      memcpy(this->privateData, other.privateData, 1024);
    }

    return *this;
  }

  uint32_t header;
  uint32_t deviceType;
  uint32_t deviceNumber;
  std::string psVersion;
  std::string plVersion;
  uint8_t workMode;
  uint8_t workStatus;
  uint8_t privateData[1024];
};
```

The `DeviceInfoFrame` struct is defined to store device information. Below is a detailed explanation of its members:

**Member variables:**

* `header`: Header information of the device info frame.
* `deviceType`: Type of the device, parsed from the DIF frame.
* `deviceNumber`: Device number, parsed from the DIF frame.
* `psVersion`: PS software version of the device.
* `plVersion`: PL software version of the device.
* `workMode`: Operating mode of the device. For example:

  `0x0`: Operating mode,

  `0x1`: Diagnostic mode,

  `0x2`: Production calibration mode,

  `0x3`: Customer calibration mode,

  `0x4`: Standby mode.
* `workStatus`: Operating status of the device. For example:

  `0x0`: Normal operation,

  `0x1`: Degraded operation mode,

  `0x2`: Fault operation mode.
* `privateData`: Raw DIF data of the device.

**Copy constructor:**

* Initializes the current object from another `DeviceInfoFrame` object.
* Uses the `memcpy` function to copy the `privateData` array because it is a fixed-size array and cannot be assigned directly.

**Assignment operator overload:**

* Assigns values from another `DeviceInfoFrame` object to the current object.
* First checks for self-assignment (`this` and `&other` are the same); if so, returns immediately. Otherwise, assigns each member variable individually and uses `memcpy` to copy the `privateData` array.

### 1.8 Algorithm list

```cpp
enum AlgoID {
  UNKNOW = 0,
  UNDISTORT_POINT,            // 1  
  SUNLIGHT_NOISE,             // 2
  SUNLIGHT_NOISE_V2,          // 3
  RAIN_POINT,                 // 4
  UNDER_GROUND_POINT,         // 5
  MIRROR_MOTION_COMPENSATION, // 6
  OUTLIER_POINT,              // 7
  CROSSTALK,                  // 8
  DISTURB_POINT,              // 9
  JOINT_ABC,                  // 10
  REFLECT_CALIB,              // 11
  DRAG_POINT,                 // 12  
  RAINFOG_FILTER,             // 13  
  HIGHREF_FILTER,             // 14  
  SUNLIGHT_NOISE_V3,          // 15  
  DELETE_POINT,               // 16  
  CROSSTALK2,                 // 17  
  SMALLBLIND,                 // 18  
  DISCRETE_POINT,             // 19  
  CloseRange_Noise,           // 20  
  Motion_Point,         	  // 21  
  Two_Pass_Connection,  	  // 22  
  CloseRange_Noise_128, 	  // 23  
  HighRef_128,          	  // 24  
  FixedNoise_128,       	  // 25  
  LidarInterfere_128,   	  // 26  
  UNDISTORT_POINT2,     	  // 27  
  SMALLBLIND_SCOPE128,  	  // 28  
  HIGHREF_FILTER_128,    	  // 29   
  HIGHREF_FILTER_TSP48,       // 30 
  ROTATE_ALL_POINTCLOUD,      // 31 
  FILTER_POINTS_OF_INTEREST,  // 32 
  HIGHREF_FILTER_FOCT,        // 33 
  UNDISTORT_POINT_MOVE,       // 34
  GROUND_DET                  // 35 
};
```

To use the point cloud preprocessing algorithm module, you can configure the algorithms according to their corresponding ID numbers listed in the above table within the `algo_table.json` file. For detailed information, please contact Tanway technical support.

## 2 user_define.h

This file defines four types of `UserPoint` structs. The specific struct used depends on the compile-time macro definition:

* When `USE_FOR_LIDAR_VIEW` is defined, the `UserPoint` for the PC host environment is used.
* When `USE_FOR_ROS` is defined, the `UserPoint` for the ROS environment is used.
* When `USE_FOR_ROS2` is defined, the `UserPoint` for the ROS2 environment is used.
* In other cases, the `UserPoint` defined in the `#else` section at the end of the file is used.

Depending on different application scenarios and requirements, users can add custom fields to the respective `UserPoint` structs. Since some fields may have similar meanings across different environments, only the parameters of the PC host environment’s `UserPoint` are listed here. The meanings of the `UserPoint` parameters in the ROS and ROS2 environments can be understood by analogy to the PC host environment.

### 2.1 PC host usage

```cpp
#ifdef USE_FOR_LIDAR_VIEW

#include <pcl/impl/point_types.hpp>
#include <pcl/point_cloud.h>

// PCL extended point cloud data
struct UserPoint // Define point type structure
{
  PCL_ADD_POINT4D; // This point type has 4 elements
  // PCL_ADD_RGB;
  float distance = 0;    // Distance
  int channel = 0;       // Channel
  float angle = 0;       // Horizontal angle, from UDP data protocol

  float pulse = 0;            // Pulse width
  float intensity = 0;        // Intensity
  int echo = 1;               // Number of echoes
  int mirror = 0;             // Mirror number
  int left_right = 0;         // Positive/negative core: 0 = negative; 1 = positive
  int confidence = 0;         // Confidence level
  float speed = 0;            // Estimated speed
  double apd_temp = 0;        // APD temperature
  unsigned short up_edge = 0;     // Edge signals (up edge)
  unsigned short down_edge = 0;   // Edge signals (down edge)
  unsigned short edge1 = 0;  
  unsigned short edge2 = 0;  
  unsigned short edge3 = 0;  
  unsigned short edge4 = 0;  
  unsigned short edge5 = 0;  
  unsigned short edge6 = 0;  
  int ch1 = 0;
  bool ch1_value = false;
  int ch2 = 0;
  bool ch2_value = false;
  
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW // Ensure alignment for new operator
} EIGEN_ALIGN16;                  // Enforce SSE alignment
```

* `PCL_ADD_POINT4D`: Used to define the x, y, z, and w coordinates in the point cloud data structure. This macro is defined in PCL header files, typically in `pcl/impl/point_types.hpp`.
* For basic parameter descriptions, please refer to the explanations of related parameters in [Section 1.6](#1.6 TWPoint结构体).
* Fields such as `speed`, `apd_temp`, `up_edge`, `down_edge`, `edge1`, and others are for internal debugging purposes and do not require user attention.

## 3 Explanation of other parameters

### 3. 1 Frame timestamp

Parameter definition: `string _stampType = "last_point"`

* *last_point* indicates using the timestamp of the last point within the FOV (field of view);
* *first_point* indicates using the timestamp of the first point within the FOV;
* Configuration method: can be set via the `SetTimeStampType` interface; for detailed explanation, please refer to the [Interface Description](./InterfaceDescription.md); in the ROS SDK, it can be defined through the `FrameTimeStampType` parameter in the launch file.

### 3.2 Point timestamp

Parameter definition: `bool _is_lidar_time = true`

* *true* means using lidar time, where each point's timestamp is assigned based on the exact scanning time of the lidar point, transmitted via UDP and parsed according to the network protocol.
* *false* means using the system time of the host computer at the moment the UDP packet containing the points is received; all points in one UDP packet share the same timestamp. In offline mode, the point timestamps are the time the UDP packet was received by the host, not the time in the PCF frame header.
* Configuration method: can be set via the `SetLidarTime` interface; for detailed explanation, please refer to the [Interface Description](./InterfaceDescription.md). In the ROS SDK, this can be defined by the `UseLidarClock` parameter in the launch file.

### 3.3 Frame segmentation mode

Parameter definition: `bool _cycle_count_frame_split = false`. **This parameter currently supports only Scope256 and Scope128H models.**

* *true* : Uses frame segmentation mode based solely on scan frame count (cycle count) and packet count. The scan frame count increments with each frame, and the packet count increments within each UDP packet of a single frame. In this mode, frame splitting is determined by detecting a change in the scan frame count between UDP packets and when the current packet’s count is less than the previous packet’s count. Note: Compared to the default frame split mode, this scan frame count mode introduces some data publishing delay because the end of the previous frame is only detected upon receiving the next frame’s data, triggering the callback.
* *false* : Default frame segmentation mode, determined jointly by the last scan point of the current frame and the scan frame count. The last scan point of the current frame is the primary trigger, identified based on the point’s horizontal angle, mirror number, and core number characteristics. When the last scan point is found, the callback is triggered. The scan frame count condition acts as a secondary check to prevent segmentation failure in case of UDP packet loss by comparing the scan frame count changes between UDP packets, improving loss
* Configuration method: Can be set via the `SetFrameSplit` interface; for detailed explanation, please refer to the [Interface Description](./InterfaceDescription.md). In the ROS SDK, it can be defined via the `CycleCountFrameSplit` parameter in the launch file.
