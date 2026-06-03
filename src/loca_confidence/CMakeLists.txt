cmake_minimum_required(VERSION 3.8)
project(localization_confidence)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(aid_robot_msgs REQUIRED)
find_package(aid_filter REQUIRED)

include_directories(include)

# ─── 定位置信度评估节点 ───────────────────────────────────────────────────────
set(LC_DEPS
  rclcpp
  nav_msgs
  sensor_msgs
  geometry_msgs
  std_msgs
  tf2
  tf2_ros
  aid_robot_msgs
  aid_filter
)

add_executable(localization_confidence_node
  src/localization_confidence_node.cpp
  src/localization_confidence_main.cpp
)

target_include_directories(localization_confidence_node PRIVATE include)
ament_target_dependencies(localization_confidence_node ${LC_DEPS})

install(
  TARGETS localization_confidence_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
