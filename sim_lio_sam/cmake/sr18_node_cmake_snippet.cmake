# =============================================================================
# SR18 LIO-SAM 仿真节点构建片段（仿真专用，Jazzy 环境）
# -----------------------------------------------------------------------------
# 本片段提取自 h01_description 包 CMakeLists.txt 中的 SR18 直订阅节点构建逻辑。
# 部署时将其并入目标工作区的 h01_description 包 CMakeLists.txt（在
# ament_package() 之前），并将 nodes/sr18_gz_direct.cpp 放到
# h01_description/src/ 下，然后 colcon build。
#
# 说明：
#   - sr18_gz_direct 直接订阅 gz transport，绕过 ros_gz_bridge（后者会把
#     600x18 的 gz.msgs.LaserScan 截断为 600 水平采样，丢失 18 环垂直信息）。
#   - gz 库以 /opt/ros/jazzy/opt 下的 vendor 包绝对路径链接（find_package
#     依赖链在此处较脆弱，故用绝对路径，Jazzy 环境已验证）。
#   - 若目标环境 ROS/gz 版本不同（如 Humble），需同步调整 GZ_ROOT 下的
#     gz 库版本目录名（gz-transport/gz-msgs/gz-common/gz-math/gz-utils 的
#     版本号后缀），不能直接套用 Jazzy 路径。
# =============================================================================

set(GZ_ROOT /opt/ros/jazzy/opt)

find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(sr18_gz_direct src/sr18_gz_direct.cpp)
target_include_directories(sr18_gz_direct PRIVATE
  ${GZ_ROOT}/gz_msgs_vendor/include/gz/msgs10
  ${GZ_ROOT}/gz_utils_vendor/include/gz/utils2
  ${GZ_ROOT}/gz_common_vendor/include/gz/common5
  ${GZ_ROOT}/gz_math_vendor/include/gz/math7
  ${GZ_ROOT}/gz_transport_vendor/include/gz/transport13
)
target_link_libraries(sr18_gz_direct
  ${GZ_ROOT}/gz_transport_vendor/lib/libgz-transport13.so
  ${GZ_ROOT}/gz_msgs_vendor/lib/libgz-msgs10.so
  ${GZ_ROOT}/gz_common_vendor/lib/libgz-common5.so
  ${GZ_ROOT}/gz_math_vendor/lib/libgz-math7.so
  ${GZ_ROOT}/gz_utils_vendor/lib/libgz-utils2.so
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
)
find_library(GZPROTO_LIB libprotobuf.so)
if(GZPROTO_LIB)
  target_link_libraries(sr18_gz_direct ${GZPROTO_LIB})
endif()

install(TARGETS sr18_gz_direct
  DESTINATION lib/${PROJECT_NAME})
