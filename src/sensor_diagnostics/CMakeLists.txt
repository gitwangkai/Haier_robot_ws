cmake_minimum_required(VERSION 3.8)
project(sensor_diagnostics)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(aid_robot_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(can_msgs REQUIRED)
include_directories(include)

add_executable(sensor_diagnostics_node
  src/sensor_diagnostics_node.cpp
  src/main.cpp
)

ament_target_dependencies(sensor_diagnostics_node
  rclcpp
  sensor_msgs
  aid_robot_msgs
  std_srvs
  std_msgs
  geometry_msgs
  can_msgs
)

install(TARGETS sensor_diagnostics_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
