cmake_minimum_required(VERSION 3.5)
project(hipnuc_imu)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(hipnuc_lib_package REQUIRED)
find_package(rclcpp_components REQUIRED)

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

# SerialLink is a standalone unit: no ROS types leak into it, so it can be
# exercised offline against a pty.
add_library(serial_link STATIC
  src/serial_link.cpp
  src/at_query.cpp
  src/firmware_transaction.cpp
)
target_include_directories(serial_link PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(serial_link PUBLIC cxx_std_17)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # Offline pty-based contract test for the serial link lifecycle.
  enable_testing()
  add_executable(test_serial_link test/test_serial_link.cpp)
  target_link_libraries(test_serial_link serial_link util)
  add_test(NAME test_serial_link COMMAND test_serial_link)

  # Firmware query lifecycle: the actual transaction + parser, driven over a pty.
  add_executable(test_imu_firmware_query test/test_imu_firmware_query.cpp)
  target_link_libraries(test_imu_firmware_query serial_link util pthread)
  add_test(NAME test_imu_firmware_query COMMAND test_imu_firmware_query)

  add_executable(test_firmware_faults test/test_firmware_faults.cpp)
  target_link_libraries(test_firmware_faults serial_link util pthread)
  set_property(TARGET test_firmware_faults APPEND_STRING PROPERTY
    LINK_FLAGS " -Wl,--wrap=write -Wl,--wrap=read")
  add_test(NAME test_firmware_faults COMMAND test_firmware_faults)
  set_tests_properties(test_firmware_faults PROPERTIES TIMEOUT 10)
endif()

add_executable(talker src/serial_port.cpp)
target_link_libraries(talker serial_link)
ament_target_dependencies(talker rclcpp std_msgs std_srvs sensor_msgs hipnuc_lib_package rclcpp_components)

set_target_properties(talker PROPERTIES
    BUILD_WITH_INSTALL_RPATH TRUE
    INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib"
)

add_executable(listener src/sub_spec.cpp)
ament_target_dependencies(listener rclcpp std_msgs sensor_msgs rclcpp_components)

install(TARGETS talker listener  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY
  config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()
