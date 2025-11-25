cmake_minimum_required(VERSION 3.5)
project(ultrasonics_can)

# 设置C++标准
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)  # 推荐使用C++17
endif()

# 查找ROS 2依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(can_msgs REQUIRED)
find_package(aid_filter REQUIRED)
# 
add_executable(dyp_ultrasonics_node
  src/dyp_ultrasonics_node.cpp  # 确保路径正确
)

ament_target_dependencies(dyp_ultrasonics_node
  rclcpp
  sensor_msgs
  can_msgs
  aid_filter
)
target_link_libraries(dyp_ultrasonics_node
  yaml-cpp
)


install(TARGETS dyp_ultrasonics_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY 
    launch
    config
  DESTINATION share/${PROJECT_NAME}
)

# 生成包配置
ament_package()