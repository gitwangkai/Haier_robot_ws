cmake_minimum_required(VERSION 3.5)
project(zlac8015d_ros2)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(can_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
# Add library
add_library(zlac8015d_sdk
  src/zlac8015d_sdk.cpp
)

target_include_directories(zlac8015d_sdk PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
  
ament_target_dependencies(zlac8015d_sdk
  rclcpp
  can_msgs
  sensor_msgs
)

# Add executable
add_executable(differential_drive_node
  src/differential_drive_node.cpp
)
target_link_libraries(differential_drive_node
  zlac8015d_sdk
)
ament_target_dependencies(differential_drive_node
  rclcpp
  geometry_msgs
  nav_msgs
  tf2_ros
)

# Install
install(TARGETS
  zlac8015d_sdk
  differential_drive_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  include
  DESTINATION share/${PROJECT_NAME}/
)
ament_package()