# Introduction to Point Cloud Calculation Process

This document provides a detailed introduction on how the SDK parses and publishes LiDAR point cloud data. Taking the Tensor48 model radar as an example, this document allows users to understand the entire data processing workflow, including data reception, parsing, and callback publishing.

# 1 Table of Contents

[toc]

# 2 LiDAR Data Processing Flowchart

![点云解算流程图](./pics/点云解算流程图.png)

The above diagram illustrates the parsing and callback process for a general radar model. The entire process can be divided into four main parts: radar initialization, data reception, UDP packet parsing, and single-frame point cloud data callback. The workflow of each part will be introduced in detail below.

# 3 Detailed Explanation of LiDAR Point Cloud Data Processing Workflow

## 3.1 Radar Initialization

1. First, create an instance of the LiDAR data processing class **LidarObserver** (using the Tensor48 model radar as an example) and an instance of the point cloud preprocessing algorithm interface class  **ILidarAlgo** .

* The **LidarObserver** class is responsible for handling data from the LiDAR, including data reception, data parsing, and invoking the preprocessing algorithms.
* The **ILidarAlgo** class defines basic methods for point cloud preprocessing algorithms. Note that the algorithm module is optional and can be created based on user needs.
* For detailed explanations of each parameter, please refer to [Section 5 of the README](../README(ENG).md).

- ```cpp
  //on-line:using network.
  LidarObserver lidarObserver;
  auto lidar = ILidarDevice::Create("192.168.111.51", "192.168.111.204", 5600, 5700, &lidarObserver, LT_Tensor48);

  //off-line:using pcap file to replay.
  //auto lidar = ILidarDevice::Create("test.pcap", "192.168.111.51", 5600, 5700, &lidarObserver, LT_Tensor48);  // use an absolute path for the pcap package.

  //use algo:
  auto algo = ILidarAlgo::Create(LT_Tensor48, "algo_table.json");  // use an absolute path for the JSON file.
  lidar->SetLidarAlgo(algo.get());

  //start lidar
  lidar->Start();
  ```

2. Establish a connection with the LiDAR device through the `Start` function, initiating the LiDAR data reception and processing workflow. This includes checking the callback class object, verifying the device status, starting the worker thread and parsing thread, among other operations.

```cpp
   bool LidarDevice::Start(bool play) 
   {  
     // Check status, create the _pointCloudPtr point cloud data structure, update _run and other parameter states
     // Code omitted here, please refer to LidarDevice.cpp for details

     if (isValidIp(_lidarIPOrPcapPath))
       _workThread =
           std::thread(std::bind(&LidarDevice::ReadFromNetworkThread, this));
     else
       _workThread =
           std::thread(std::bind(&LidarDevice::ReadFromLocalThread, this));

     _decodeThread = std::thread(std::bind(&LidarDevice::DecodeThread, this));

     _status = LD_STARTED;
     return true;
   }
```

Detailed explanation of the `Start` function code block:

* **Check current status and initialization:**
  * Verify if the callback class object pointer `_lidarObserver` is successfully created. If `_lidarObserver` is null, output an error message and return `false`.
  * Check if the current state is stopped (`LD_STOPED`). If not in the stopped state, output an error message and return `false`. In this case, the user must call `Stop()` before restarting.
  * If the running environment is Windows, initialize the Winsock library. If the initialization fails, output an error message and return `false`.
* **Create point cloud data structure:**
  * Create a shared point cloud data structure `_pointCloudPtr`, set its frame ID to `_frameID`, and reserve space.
* **Start data reception thread:**
  * Use the `isValidIp` function to determine the type of the input parameter `_lidarIPOrPcapPath`.
  * If the parameter is a valid IP address, start the `ReadFromNetworkThread` thread to read LiDAR data from the network.
  * If the parameter is not a valid IP address, start the `ReadFromLocalThread` thread to read LiDAR data from a local PCAP file.
* **Start parsing thread:**
  * Start the parsing thread `DecodeThread`, responsible for processing data received from the working thread. The parsing process refers to [Section 3.3](#3.3 Parsing UDP Packets).
* **Update device status:**
  * Update the device status to `LD_STARTED`, indicating the device has started successfully, and return `true`.

## 3.2 Data Reception Module

The SDK supports two types of data input methods: Ethernet data reception and local PCAP data reading. The following sections will introduce the processing logic for each method separately.

### 3.2.1 Ethernet Data Reception Thread `ReadFromNetworkThread`

`ReadFromNetworkThread` is based on socket communication and is responsible for reading UDP data from the network and storing it into the `_packageList` UDP buffer queue for processing by the parsing thread. The specific implementation is located in  **LidarDevice.cpp** . Below is a description of the processing workflow:

1. **Create sockets and initialize related settings**
   * Call the `CreateAndBindSocket` function to create an array of sockets `sockets`, which are used respectively for receiving network data of point cloud frames, DIF frames, and IMU frames. Configure corresponding UDP receiving IP addresses, port parameters, and other network settings.
   * If socket creation or port binding fails, the program will attempt to recreate and rebind up to 5 times. There is a 2-second wait between each retry. Exceptions are reported via `_lidarObserver`; details of these exceptions can be found in [Status Code Description](./StatusCodeDescription.md).
   * Clear `_packageList` to ensure no residual data remains from previous reading cycles.
2. **Loop to receive network data and store it into the data queue**
   * Set the timeout for the `select` function to 1 second. If no valid UDP data is received within 1 second, a timeout exception is reported. Refer to [Status Code Description](./StatusCodeDescription.md) for the detailed message.
   * If the `INPUT_SOCKET_POINT_CLOUD` socket has readable point cloud packets, check the validity of the source address and data frame. If valid, store the packet into `_packageList`.
   * If the `INPUT_SOCKET_DIF` socket has readable DIF packets, similarly verify and store valid data into `_packageList`.
3. **Clean up resources and close sockets upon termination.**

### 3.2.2 Local Reading Thread `ReadFromLocalThread`

`ReadFromLocalThread` is responsible for reading UDP data from a local PCAP file and storing it into the `_packageList` UDP buffer queue for processing by the parsing thread. The specific implementation is located in  **LidarDevice.cpp** . Below is a description of the processing workflow.

1. Open and validate the PCAP file

   * Open the PCAP file at the specified path `_lidarIPOrPcapPath` in binary mode.
   * Check the file header to ensure the file is valid. If the file is invalid or cannot be opened, report the error via `_lidarObserver` and terminate the thread. For detailed exception messages, refer to [Status Code Description](./StatusCodeDescription.md).
2. Seek to specified frame processing (for host computer use only)

   * If `_seeking` is `true`, perform a seek operation to the specified frame, including reading the target frame index, adjusting the file pointer to the corresponding position, clearing `_packageList` and point cloud data, and resetting timestamps.
   * If no seeking is required and `_play` is `false`, the thread enters a short sleep state and resets timestamps.
3. Read and process data packets

   * Read UDP packets from the PCAP file into `udpData`.
   * Validate the data packets in the `ReadUdpPacket()` function. If invalid packets are received, the PCAP reading will be interrupted.
   * Calculate the timestamp of each packet, assign frame indices, and add the packets to `_packageList`.
4. End-of-file handling

   * When reaching the end of the file, notify `_lidarObserver` that the file reading is complete.
   * If `_repeat` is `true`, reset the file reading status and continue reading the file in a loop.

Taking the Tensor48 model radar as an example, parsing a single UDP packet primarily involves five functions: `DecodeThread`, `DecodeImp`, `DecodeDIFData_Tensor48`, `DecodeTensor48`, and `UseDecodeTensor48_2`. The call relationships among these functions are shown in the diagram below. The following sections will introduce each function in detail.

![解析UDP包流程图](./pics/解析UDP包流程图.jpg)

### 3.3.1 **`DecodeThread`**

`DecodeThread` is a parsing thread responsible for retrieving packets from the `_packageList` and calling the `DecodeImp` function to decode the packets. After decoding, the packets are returned to the free list for subsequent reuse.

```cpp
void LidarDevice::DecodeThread() {
  while (_run) {
    if (_packageList.Size() <= 0) {
      std::this_thread::sleep_for(std::chrono::nanoseconds(1));
      continue;
    }

    UDPPackage::Ptr packagePtr = _packageList.PopPackage();

    if (!packagePtr)
      continue;

    if (packagePtr->m_length == 120) {
      continue;
    }

    DecodeImp(packagePtr);
    _packageList.PushFreePackage(packagePtr);
  }
}

```

Parsing process:

* **Check packet list:** The parsing thread continuously checks the packet list `_packageList`. If the list is empty, the thread briefly sleeps (1 nanosecond) before checking again.
* **Retrieve packet:** Take a packet `packagePtr` from `_packageList`.
* **Filter packet:** Skip the packet if its length is 120 bytes.
* **Parse packet:** Call the method `DecodeImp(packagePtr)` to decode the packet.
* **Release packet:** Return the decoded packet to the free queue `_packageList` for reuse.

### 3.3.2 **`DecodeImp`**

The `DecodeImp` function determines the radar model and UDP packet length to apply different decoding functions accordingly. If the radar model or UDP packet length does not meet the expected criteria, it will report an error message. For details, please refer to [Status Code Description](./StatusCodeDescription.md).

```cpp
cbool LidarDevice::DecodeImp(const UDPPackage::Ptr &udpData, float *maxAngle,
                            bool *exception) {
  bool ret = false;
  switch (_lidarType) {
  //```````````code omitted for brevity``````````
  case LT_Tensor48:
    if (udpData->m_length == 1348)
      ret = DecodeTensor48(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                           maxAngle, udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1212)
      ret = DecodeTensor48Calib(udpData->m_szData, &udpData->t_sec,
                                &udpData->t_usec, maxAngle, udpData->frameIndex,
                                udpData->framed);
    else if (udpData->m_length == 1024) {
      DecodeDIFData_Tensor48(udpData->m_szData);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else
      ON_DECODE_EXCEPTION
    break;
  //```````````code omitted for brevity``````````
  default:
    ON_DECODE_EXCEPTION
    break;
  }

  return ret;
}
```

**Input Parameters:**

* `const UDPPackage::Ptr &udpData`: A smart pointer to a `UDPPackage` object, containing the UDP packet data, timestamp, and other information.
* `float *maxAngle`: Used to store the maximum angle value of the parsed data. In online mode, `maxAngle` is null; in offline mode, it is non-null only when the host computer preloads the PCAP file.
* `bool *exception`: Indicates whether an exception occurred during parsing. If an exception happens, `*exception` is set to `true`.

**Return Value:**

* `bool`: Indicates whether the parsing was successful. Returns `true` if parsing succeeds; otherwise, returns `false`. This return value is only used when the host computer reads PCAP files.

**Detailed Parsing:**

* **Initialize return value**
  * `bool ret = false;` — initializes the return value `ret` as `false`, indicating parsing failure by default.
* **Parse according to Lidar type**
  * Use a `switch` statement on `_lidarType` to select the corresponding parsing logic.
* **Handle `LT_Tensor48` type packets by packet length:**
  * `if (udpData->m_length == 1348)` — if the packet length is 1348 bytes, it is a normal PCF packet; call `DecodeTensor48` to parse it.
  * `else if (udpData->m_length == 1212)` — if the packet length is 1212 bytes, it is a PCF packet in calibration mode; call `DecodeTensor48Calib` to parse it.
  * `else if (udpData->m_length == 1024)` — if the packet length is 1024 bytes, it is a DIF frame; call `DecodeDIFData_Tensor48` to parse it.
  * `else` — if the packet length does not match any of the above, invoke the `ON_DECODE_EXCEPTION` macro to handle the exception.
* **Default case**
  * `default:` — if the Lidar type does not match any known type, invoke the `ON_DECODE_EXCEPTION` macro to handle the exception.

### 3.3.3 **`DecodeDIFData_Tensor48`**

Taking Tensor48 as an example here, please refer to the parsing protocol chapter in the user manual for other models.

The `DecodeDIFData_Tensor48` function calculates the mirror pitch angle, PCF frame data types, and other parameters from the DIF frame. Parameters such as `m_skewing_sin_tsp48` and `m_skewing_cos_tsp48` are initialized in the `InitBasicVariables()` function, which is called during the construction of the `LidarDevice` object. This can be found in the `LidarDevice.cpp` file.

```cpp
void LidarDevice::DecodeDIFData_Tensor48(const char *udpData) {
  // ABC
  int hex8_mirrorA = (unsigned char)udpData[508 + 4 * 14 + 1];
  int hex8_mirrorB = (unsigned char)udpData[508 + 4 * 14 + 2];
  int hex8_mirrorC = (unsigned char)udpData[508 + 4 * 14 + 3];

  float mirrorA = (hex8_mirrorA - 128) * 0.01 + (-4.5);
  float mirrorB = (hex8_mirrorB - 128) * 0.01 + (0);
  float mirrorC = (hex8_mirrorC - 128) * 0.01 + (4.5);

  if (!IsEqualityFloat3(mirrorA + m_MirrorVerAngleOffset[0],
                        m_skewing_tsp48_Angle[0])) {
    m_skewing_tsp48_Angle[0] = mirrorA + m_MirrorVerAngleOffset[0];
    m_skewing_sin_tsp48[0] = sin(m_skewing_tsp48_Angle[0] * m_calRA);
    m_skewing_cos_tsp48[0] = cos(m_skewing_tsp48_Angle[0] * m_calRA);
    // std::cout << "Tensor48-Polar Mirror: A, " << mirrorA << std::endl;
  }
  //```````````code omitted for brevity``````````
  PCF_type = (udpData[31] & 0xF0) >> 4;

  DeviceInfoFrame deviceInfoFrame;
  DecodeDIFImp(udpData, deviceInfoFrame);

  _lidarObserver->OnDeviceInfoFrame(_lidarInfo, deviceInfoFrame);
}
```

Detailed explanation of the above code:

* **Extract mirror pitch angle information (according to the protocol)**
  Extract the pitch angles of the three mirrors from the UDP packet:
  * `hex8_mirrorA`: extracted from `udpData[508 + 4 * 14 + 1]`
  * `hex8_mirrorB`: extracted from `udpData[508 + 4 * 14 + 2]`
  * `hex8_mirrorC`: extracted from `udpData[508 + 4 * 14 + 3]`

    After applying the offset and precision as specified by the protocol, the pitch angles for mirrors A, B, and C are obtained.
* **Update pitch angles and sine/cosine values for each mirror**
  * For mirror A: if `mirrorA + m_MirrorVerAngleOffset[0]` differs from `m_skewing_tsp48_Angle[0]`, update `m_skewing_tsp48_Angle[0]` and recalculate `m_skewing_sin_tsp48[0]` and `m_skewing_cos_tsp48[0]`.
  * For mirror B: perform a similar check and update as mirror A.
  * For mirror C: perform a similar check and update as mirror A.
* **Extract PCF data type**
  * Extract the PCF type from `udpData[31]` and right-shift by 4 bits to get the final PCF type value. A value of `0x2` indicates a user point cloud frame; other values are reserved.
* **Parse device information frame**
  * Create a `DeviceInfoFrame` object `deviceInfoFrame`. For detailed information about this object, refer to the [Parameter Description](./ParameterDescription.md) section on `DeviceInfoFrame`.
  * Call the `DecodeDIFImp` function to parse the device information frame and store the results in `deviceInfoFrame`.
* **Trigger DIF frame callback**
  * Invoke `_lidarObserver->OnDeviceInfoFrame` to publish DIF frame-related data. This callback is effective only in the  **ROS environment** .

### 3.3.4 **`DecodeTensor48`**

Taking Tensor48 as an example here, please refer to the parsing protocol chapter in the user manual for other models.

The `DecodeTensor48` function parses the UDP packets from the Tensor48 Lidar device and passes the parsed point cloud data to the callback function `PointCloudCallback()`.

Tensor48 supports two different user protocols, distinguished by the `PCF_type` field in the DIF frame:

* `0x00` indicates User Protocol 1, parsed using `UseDecodeTensor48`.
* `0x02` indicates User Protocol 2, parsed with reference to `UseDecodeTensor48_2`.

Before parsing, please consult technical support to confirm which protocol your radar uses.

```cpp
bool LidarDevice::DecodeTensor48(const char *udpData, unsigned int *sec,
                                 unsigned int *usec, float *maxAngle,
                                 uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    if (PCF_type == 0x00) {
      UseDecodeTensor48(udpData, points, sec, usec, maxAngle);
    } else if (PCF_type == 0x02) {
      UseDecodeTensor48_2(udpData, points, sec, usec, maxAngle);
    }

    PointCloudCallback(points, framed, frameIndex);
  } else {
    if (PCF_type == 0x00) {
      UseDecodeTensor48(udpData, points, sec, usec, maxAngle);
    } else if (PCF_type == 0x02) {
      UseDecodeTensor48_2(udpData, points, sec, usec, maxAngle);
    }

    return PointCloudCallback(points, maxAngle, 1);
  }

  return framed;
}
```

**Input Parameters:**

* `const char *udpData`: Pointer to the content of the UDP data packet.
* `unsigned int *sec`: Pointer to store the seconds part of the timestamp, representing the host time when the UDP data was received.
* `unsigned int *usec`: Pointer to store the microseconds part of the timestamp.
* `float *maxAngle`: Pointer to store the maximum angle value after parsing; for detailed meaning, see the previous explanations.
* `uint64_t frameIndex`: Index of the current frame.
* `bool framed`: Indicates whether the current PCF packet should be framed. Defaults to `false`; only set to `true` when the upper computer pre-parses and reaches the framing position.

**Return Parameters:**

* `framed`: As explained above, when `true`, it means the current packet reached the framing position and should be framed. This is only returned during upper computer PCAP parsing.
* Result from `PointCloudCallback()`: Returns whether the frame assembly succeeded. `true` means successful framing; `false` means no new frame was received.

**Function Details:**

* **Initialize point cloud data**
  * `TWPointCloud::Points points`: Defines a container `points` of type `TWPointCloud::Points` to store the parsed point cloud data. `TWPointCloud` is a custom data type by Tuowei that supports adding custom fields. Users may refer to [Parameter Description Section 1.6](./ParameterDescription.md).
  * `points.reserve(300);`: Pre-allocates space for 300 points to improve performance.
* **Check parsing status**
  * `_parsed`: Indicates whether the current packet has been pre-parsed by the upper computer. Only valid during  **upper computer PCAP parsing** . `true` means pre-parsing completed; `false` means pre-parsing is ongoing.
  * If `PCF_type == 0x00`, call the `UseDecodeTensor48` function to parse.
  * Else if `PCF_type == 0x02`, call the `UseDecodeTensor48_2` function to parse.
  * Call `PointCloudCallback` to process the parsed point cloud data.

### 3.3.5 **`UseDecodeTensor48_2`**

Taking Tensor48 as an example here, please refer to the parsing protocol chapter in the user manual for other models.

The following introduces the decoding process using the `UseDecodeTensor48_2` function as an example; the `UseDecodeTensor48` parsing function is similar in logic.

The `UseDecodeTensor48_2` function is responsible for parsing the received PCF data packet and storing the parsed point cloud data in a container. This function processes the point cloud data within each data block and calculates each point’s Cartesian coordinates, intensity, confidence, and other related information.

```cpp
void LidarDevice::UseDecodeTensor48_2(const char *udpData,
                                      TWPointCloud::Points &points,
                                      unsigned int *sec, unsigned int *usec,
                                      float *maxAngle) {
  // ptp
  unsigned int frameSecond =
      FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
      FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  for (int blocks_num = 0; blocks_num < 8; blocks_num++) {
    int offset_block = blocks_num * 164;

    // calculate blockSecond and blockMicrosecond
    //```````````code omitted for brevity``````````

    // mirror
    unsigned char hexMirror = udpData[35 + offset_block];
    hexMirror = hexMirror << 5;
    unsigned short mirror = hexMirror >> 6;

    double cos_delta = m_skewing_cos_tsp48[mirror];
    double sin_delta = m_skewing_sin_tsp48[mirror];

    for (int seq = 0; seq < 16; seq++) {
      //Calculate horizontal angle, intensity, mirror normal rotated angle, etc.
  	  //```````````code omitted for brevity``````````
  
      // calculate Cartesian coordinates X, Y, and Z.
      // echo 1
      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.distance = L_1;
        basic_point.intensity = intensity_1;
        basic_point.echo = 1;
        basic_point.confidence = confidence1;
        points.push_back(std::move(basic_point));
      }

      // echo 2
      if (_echoNum & Echo2) {
      //```````````code omitted for brevity``````````
      }
    }
  }
}
```

**Input Parameters:** Refer to the previously provided descriptions.

**Detailed explanation of the function:**

* **Extract timestamp information**
  * `frameSecond`: Extract seconds from `udpData[13]` to `udpData[16]`. The exact byte positions depend on the specific lidar model protocol.
  * `frameMicrosecond`: Extract microseconds from `udpData[17]` to `udpData[20]`, then multiply by 0.1 to convert to actual microseconds.
* **Process each data block**
  * `offset_block`: Calculate the offset for the current data block.
  * `offsetMicrosecond`: Extract the microsecond offset for the current block from `udpData[32 + offset_block]` and `udpData[33 + offset_block]`.
  * `totalMicrosecond`: Calculate the total microseconds for the current block.
  * `blockSecond` and `blockMicrosecond`: Compute the current block’s seconds and microseconds based on the total microseconds.
* **Extract mirror information**
  * Extract mirror info from `udpData[35 + offset_block]` and convert it via bit operations to get the mirror ID `mirror`.
  * Use `m_skewing_cos_tsp48` and `m_skewing_sin_tsp48` arrays to obtain cosine and sine values of the mirror’s pitch angle.
* **Process 16 channels in each data block**
  * `horAngle`: Extract horizontal angle from `udpData[36 + offset_block + seq * 10]` and `udpData[37 + offset_block + seq * 10]`, then convert and apply offset.
  * `L_1` and `L_2`: Extract radial distances for two echoes from `udpData[38 + offset_block + seq * 10]` to `udpData[43 + offset_block + seq * 10]` and convert them.
  * `intensity_1` and `intensity_2`: Extract intensities of the two echoes from `udpData[40 + offset_block + seq * 10]` and `udpData[44 + offset_block + seq * 10]`.
  * `confidence1` and `confidence2`: Extract confidence values of the two echoes from `udpData[41 + offset_block + seq * 10]` and `udpData[45 + offset_block + seq * 10]`.
* **Calculate Cartesian coordinates**
  * Calculate the angle `theta` rotated by the mirror’s normal vector.
  * Calculate sine and cosine of the vertical angles for each channel.
  * Calculate the unit vector of the beam emitted by the sensor core.
  * Compute the Cartesian coordinates `x`, `y`, and `z` for each point.
* **Fill point cloud data**
  * Create a `TWPoint` object `basic_point` and fill in all point attributes.
  * Depending on the `_echoNum` parameter, decide whether to add the first echo, second echo, or both to the `points` container.

## 3.4 Point Cloud Callback

The `PointCloudCallback` function processes the parsed point cloud data and, based on specific conditions, assembles the point cloud frames, publishing the complete point cloud data through `OnPointCloud()`.

```cpp
bool LidarDevice::PointCloudCallback(TWPointCloud::Points &points,
                                     float *maxAngle, int mirror, int leftRight,
                                     int value) {
  bool onFrame = false;
  if (_isLidarReady) {
    if (_lidarAlgo && !maxAngle)
      _lidarAlgo->Process(points);

    _validPointsTimes++;

    int pointSize = points.size();

    for (int i = 0; i < pointSize; i++) {
      TWPoint &point = points[i];

      // frame Assembly Conditions
      if ((point.angle < m_startAngle &&
           (value == -1 ? true : IsEqualityFloat3(0.0, point.x)) &&
           (mirror == -1 ? true : mirror == point.mirror) &&
           (leftRight == -1 ? true : leftRight == point.left_right)) &&
          _pointCloudPtr->size() > 50 && _validPointsTimes > 50) {
        _has_framed_angle = true;
        _has_framed_cycle_count = true;
      }
      if (_pre_cycle_count != point.cycle_count &&
          _pointCloudPtr->size() > 50 && _validPointsTimes > 50) {
        if (!_has_framed_angle)
          _has_framed_cycle_count = true;
        else {
          _has_framed_angle = false;
        }
      }
      _pre_cycle_count = point.cycle_count;

      // determine whether the frame assembly is successful
      if (_has_framed_cycle_count) {
        _pointCloudPtr->height = 1;
        _pointCloudPtr->width = _pointCloudPtr->size();

       //```````````code omitted for brevity``````````

        if (!maxAngle) {
          _lidarObserver->OnPointCloud(_lidarInfo, *_pointCloudPtr);
        }
        _callbackdone.store(true);
        _pointCloudPtr->clear();
        onFrame = true; // frame detection: whether a new frame of point cloud has been detected
        _has_framed_cycle_count = false;

        _validPointsTimes = 0;
      }

      if (point.angle < m_startAngle || point.angle > m_endAngle)
        continue;

      // Calculate the timestamp of the first and last point. (Code omitted)``````````

      if (point.distance < _dis_min || point.distance >= _dis_max)
        continue;

      CalculateRotateAllPointCloud(point);

      UserPoint basic_point;
      setX(basic_point, static_cast<float>(point.x));
      //```````````code omitted for brevity``````````

      _pointCloudPtr->push_back(std::move(basic_point));
    }
  }

  return onFrame;
}
```

**Input Parameters:**

* `TWPointCloud::Points &points`: Refer to the previous explanation.
* `float *maxAngle`: Refer to the previous explanation.
* `int mirror`: Mirror ID, specifies that only points scanned by mirror `mirror` in the current data packet may trigger a frame split. `mirror = 0` indicates mirror A, `mirror = 1` indicates mirror B, `mirror = 2` indicates mirror C. If not specified, defaults to `-1`, meaning the mirror is not considered during frame detection.
* `int leftRight`: Core direction, specifies that only points scanned by the core `leftRight` in the current data packet may trigger a frame split. `leftRight = 0` indicates negative core, `leftRight = 1` indicates positive core. If not specified, defaults to `-1`, meaning the core direction is not considered.
* `int value`: Specific value, specifies that only points with an `x` coordinate of 0 in the current data packet may trigger a frame split. If not specified, defaults to `-1`, meaning the `x` coordinate is not considered.

**Output Parameter:**

* `onFrame`: Indicates whether a new frame of point cloud data is detected. Returns `true` if a new frame is detected; otherwise, returns `false`.

**Detailed Function Explanation:**

* **Check Lidar Ready Status**
  * `_isLidarReady`: If the DIF frame has already been parsed, `_isLidarReady` is set to `true`, allowing point cloud data to be processed. Otherwise, the received UDP data is considered inaccurate, and the callback function is not triggered.
* **Process Point Cloud Data**
  * If `_lidarAlgo` exists and `maxAngle` is `nullptr`, the point cloud data is processed via `_lidarAlgo->Process(points)`.
  * Each time a UDP packet is parsed, the `_validPointsTimes` counter is incremented by 1. Frame construction requires `_validPointsTimes > 50`, meaning a frame must contain data from at least 50 UDP packets.
* **Traverse Point Cloud Data**
  * Each point in `points` is iterated to check if the current position meets the frame-splitting condition. Frame-splitting conditions can be referenced in [Section 3.3 of Parameter Description](./ParameterDescription.md).
* **Frame Construction**
  * Set the height and width of the point cloud data container.
  * Set the timestamp of the point cloud data according to `_stampType` (see [Section 3.1 of Parameter Description](./ParameterDescription.md)).
  * Set the sequence number of the point cloud data.
  * If `maxAngle` is `nullptr`, call `_lidarObserver->OnPointCloud(_lidarInfo, *_pointCloudPtr)` to publish the point cloud. In this callback, users can perform operations on the point cloud data (of type `UserPointCloud`), such as visualization or printing the number of points in the frame.
  * Set `_callbackdone` to `true` to indicate the callback has been completed.
  * Clear the point cloud data container `_pointCloudPtr`.
  * Set `onFrame` to `true` to indicate a new point cloud frame has been detected.
  * Reset `_has_framed_cycle_count` and `_validPointsTimes`.
* **Point Cloud Data Handling**
  * Check whether the point's angle falls within the specified FOV range, default is 30–150°, configurable via the `SetAngleRange` function in [Interface Description](./InterfaceDescription.md).
  * When the point cloud container is empty, record the timestamp of the current point (i.e., the first point).
  * Update the timestamp of the last point.
  * Check whether the point's distance is within the specified range, configurable via the `SetDistanceRange` function in [Interface Description](./InterfaceDescription.md).
  * Call `CalculateRotateAllPointCloud` to apply rotational transformations to the point.
  * Create a `UserPoint` object `basic_point` and populate its attributes. For details on the `UserPoint` data structure, refer to [Section 2 of Parameter Description](./ParameterDescription.md).
  * Append `basic_point` to the point cloud container `_pointCloudPtr`.
