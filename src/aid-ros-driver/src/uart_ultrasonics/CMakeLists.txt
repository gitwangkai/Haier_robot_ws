cmake_minimum_required(VERSION 3.8)
project(uart_ultrasonics)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(serial_driver REQUIRED)

# Add executable
add_executable(uart_ultrasonics_node
  src/uart_ultrasonics_node.cpp
)

ament_target_dependencies(uart_ultrasonics_node
  rclcpp
  sensor_msgs
  std_srvs
  serial_driver
)

# Install targets
install(TARGETS uart_ultrasonics_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files and config
install(
  DIRECTORY 
    launch
    config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
