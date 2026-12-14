cmake_minimum_required(VERSION 3.8)
project(uart_bms)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(serial_driver REQUIRED)

add_executable(uart_bms_node
  src/uart_bms_node.cpp
)

add_executable(uart_bms_kvms_node
  src/uart_bms_kvms_node.cpp
)

ament_target_dependencies(uart_bms_node
  rclcpp
  sensor_msgs
  std_msgs
  std_srvs
  serial_driver
)

ament_target_dependencies(uart_bms_kvms_node
  rclcpp
  sensor_msgs
  std_msgs
  serial_driver
)

install(TARGETS
  uart_bms_node
  uart_bms_kvms_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  FILES launch/uart_bms.launch.py
  DESTINATION share/${PROJECT_NAME}/launch
)

install(
  FILES config/uart_bms.yaml
  DESTINATION share/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
