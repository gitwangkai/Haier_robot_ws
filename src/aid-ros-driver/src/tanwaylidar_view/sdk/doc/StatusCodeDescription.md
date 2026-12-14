# Status Code Description

This document provides a list of error codes and prompt messages to help customers quickly identify error information and its causes during the debugging process. Users can search for specific error keywords to locate the underlying issues more efficiently and resolve problems effectively.

## ErrorCode List

`ErrorCode` is used to define various error codes that may occur during the operation of the LiDAR device. These error codes are primarily intended to identify and log specific issues within the system, helping users quickly locate and diagnose problems.

1. **`ERR_NONE`** (`0x00`)：
   - Code 0, indicates no error.
2. **`ERR_INIT_SOCKET`** (`0x01`)：
   - Code 1, failed to create or bind socket. Will retry 5 times in total; if all 5 attempts fail, the message *Create or bind socket error, retry bind 5 times!* will be shown.
3. **`ERR_CREATE_SOCKET_POINT`** (`0x02`)：
   - Code 2, failed to create point cloud data socket.
4. **`ERR_CREATE_SOCKET_GPS`** (`0x03`)：
   - Code 3, failed to create GPS data socket.
5. **`ERR_BIND_POINT`** (`0x04`)：
   - Code 4, failed to bind point cloud data socket port.
6. **`ERR_BIND_GPS`** (`0x05`)：
   - Code 5, failed to bind GPS data socket port.
7. **`ERR_SETOPT_TIMEOUT_POINT`** (`0x06`)：
   - Code 6, failed to set timeout for point cloud data socket.
8. **`ERR_SETOPT_TIMEOUT_GPS`** (`0x07`)：
   - Code 7, failed to set timeout for GPS data socket.
9. **`ERR_SOCKET_RECV_POINT`** (`0x08`)：
   - Code 8, failed to receive data on point cloud socket; the system received a PCF frame but the frame length was less than 0. The message is  *recv point cloud failed err + system error code* .
10. **`ERR_SOCKET_RECV_GPS`** (`0x09`)：
    - Code 9, failed to receive data on GPS socket.
11. **`ERR_CREATE_SOCKET_DIF`** (`0x10`)：
    - Code 16, failed to create DIF data socket.
12. **`ERR_BIND_DIF`** (`0x11`)：
    - Code 17, failed to bind DIF data socket port.
13. **`ERR_SETOPT_TIMEOUT_DIF`** (`0x12`)：
    - Code 18, failed to set timeout for DIF data socket.
14. **`ERR_SOCKET_RECV_DIF`** (`0x13`)：
    - Code 19, failed to receive data on DIF socket; the system received a DIF frame but the frame length was less than 0. The message is  *recv dif data failed err + system error code*.
15. **`ERR_SELECT_SOCKET`** (`0x14`)：
    - Code 20, select call on socket failed, possibly due to signal interruption or invalid file descriptor. The message is  *select error + system error code*.
16. **`ERR_OPEN_PCAP_FAILED`** (`0x51`)：
    - Code 81, failed to open pcap file, possibly due to incorrect file path. The message is *Open pcap file failed!.*
17. **`ERR_PCAP_FILE_INVALID`** (`0x52`)：
    - Code 82, invalid pcap file, possibly incomplete, empty, or malformed. The message is *The pcap file is invalid!.*

## TipsCode List

`TipsCode` is used to define various tip messages that the LiDAR device may encounter during operation. These messages primarily serve to inform the user about the current status of the system.

1. **`TIPS_NONE`** (`0x00`)：

   * Code 0, indicates no tips or messages.
2. **`TIPS_TIMEOUT_POINT`** (`0x01`)：

   - Code 1, timeout receiving point cloud data. Retries 5 times in total, each retry showing the message  *Create or bind socket error, retry bind i times!* .
3. **`TIPS_TIMEOUT_GPS`** (`0x02`)：

   - Code 2, timeout receiving GPS data.
4. **`TIPS_EXIT_POINT`** (`0x03`)：

   * Code 3, point cloud data receiving thread has exited.
5. **`TIPS_EXIT_GPS`** (`0x04`)：

   - Code 4, GPS data receiving thread has exited.
6. **`TIPS_EXIT_DECODE`** (`0x05`)：

   - Code 5, decoding thread has exited.
7. **`TIPS_TIMEOUT_DIF`** (`0x06`)：

   - Code 6, timeout receiving DIF data.
8. **`TIPS_EXIT_DIF`** (`0x07`)：

   - Code 7, DIF data receiving thread has exited.
9. **`TIPS_TIMEOUT_SELECT`** (`0x08`)：

   - Code 8, select call on socket succeeded, but after waiting the specified time, no DIF or PCF frames were received. The message displayed is *select time out*.
10. **`TIPS_OPEN_PCAP_SUCCESS`** (`0x51`)：

    - Code 81, successfully opened the pcap file; effective only on the host computer. The message is *ParsePcap Open pcap file + pcap file path + successed!*.
11. **`TIPS_PCAP_EXIT`** (`0x52`)：

    - Code 82, finished reading the pcap file.
12. **`TIPS_REPEAT_PLAY`** (`0x53`)：

    - Code 83, reached the end of the pcap file and started repeat playback. The message is  *end of pcap file, repeat play data!*.
13. **`TIPS_NOMATCH_DEVICE`** (`0x54`)：

    - Code 84, LiDAR type does not match the protocol data; the input LiDAR model does not match the length of the received UDP packet. The message is *decode lidar data failed!*.
14. **`TIPS_INVALID_DEVICE`** (`0x55`)：

    - Code 85, invalid device type.

## algo module

The algo module is provided to customers in the form of a library file, so the error messages from this module cannot be directly found in the source code. If any errors occur, please refer to this document for troubleshooting or contact Tanway Technical Support.

Please refer to section [5.3 Usage of the Algorithm](../README(ENG).md) in the README document for instructions on enabling and disabling the algorithm.

1. *[algo] : algo json file is empty!*

   - Error message: The configuration file algo_table.json for the algorithm is empty
2. *[algo] : open json file + configFile file path + failed!*

   - Error message: The algo_table.json file does not exist at the specified path. Please use an absolute path
3. *[algo] : parse json failed!*

   - Error message: Failed to parse the json file. Please check if the json strings are complete, and whether there are illegal characters or formatting issues
4. *[algo] : version unmatched, current algo version: **！*

   - Error message: The algo version does not match the current SDK version. Ensure that the version in the json file matches the VERSION_NUMBER in the CMakeLists used for compilation
5. *[algo] : tanway point cloud process algo table disabled.*

   - Error message: The algorithm is not enabled in algo_table.json. Please set the “enabled” field to `true`
6. *[algo] : unknown packet algorithm id ** !*

   - Error message: Unknown algorithm ID. Please verify that the algorithm ID has not been changed
7. *[algo] : algo json string is empty!*

   - Error message: Effective only on the host computer; the json file is not properly set or the algo list is empty
8. *[algo] : ** is added!*

   - Success message: The algorithm matching the LiDAR model has been successfully enabled
