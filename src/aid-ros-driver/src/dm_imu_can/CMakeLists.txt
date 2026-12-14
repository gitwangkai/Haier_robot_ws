cmake_minimum_required(VERSION 3.5)
project(dm_imu_can)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(can_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(dm_imu_can_node src/dm_imu_can_node.cpp)

ament_target_dependencies(dm_imu_can_node
  rclcpp
  sensor_msgs
  can_msgs
  tf2
  tf2_geometry_msgs
  std_srvs
)
target_link_libraries(dm_imu_can_node
  yaml-cpp
)

install(TARGETS
  dm_imu_can_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
