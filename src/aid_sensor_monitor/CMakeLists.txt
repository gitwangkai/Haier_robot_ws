cmake_minimum_required(VERSION 3.8)
project(aid_sensor_monitor)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include_directories(
    include
    include/aid_sensor_monitor
)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(aid_robot_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(spdlog REQUIRED)

set(SRC
  src/main.cpp
  src/base/common_base.cpp
  src/log/common_log.cpp
  src/manage/manage.cpp
  src/manage/node_manage.cpp
  src/manage/sensor_manage.cpp
  src/sensor/camera_sensor.cpp
  src/sensor/cliff_sensor.cpp
  src/sensor/imu_sensor.cpp
  src/sensor/laser_sensor.cpp
  src/sensor/odom_sensor.cpp
  src/sensor/pointcloud_sensor.cpp
  src/sensor/pointcloud2_sensor.cpp
  src/sensor/ultrasonic_sensor.cpp
)


add_executable(${PROJECT_NAME}_node ${SRC})

ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  sensor_msgs
  nav_msgs
  aid_robot_msgs
  std_msgs
)
target_link_libraries(${PROJECT_NAME}_node
  # yaml-cpp
  jsoncpp
  spdlog
  fmt
)

install(TARGETS ${PROJECT_NAME}_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/system_init_manager.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
