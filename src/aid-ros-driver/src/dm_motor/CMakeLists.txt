cmake_minimum_required(VERSION 3.16)
project(dm_motor)

# 设置C++标准
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Threads REQUIRED)
find_package(can_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)


add_library(dm_motor_lib STATIC
    src/hardware_interface/damiao.cpp

)

target_include_directories(dm_motor_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(dm_motor_lib Threads::Threads)

ament_target_dependencies(dm_motor_lib
  rclcpp
  can_msgs
)

# add_executable(${PROJECT_NAME}
#     src/control_loop.cpp
#     src/main.cpp
# )

# target_link_libraries(${PROJECT_NAME} 
#     dm_motor_lib 
# )

# ament_target_dependencies(${PROJECT_NAME}
#   rclcpp
#   can_msgs
# )


add_executable(motor_control_node
    src/motor_control_node.cpp
)

target_link_libraries(motor_control_node
    dm_motor_lib 
)

ament_target_dependencies(motor_control_node
  rclcpp
  can_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  std_srvs
)

install(TARGETS  motor_control_node dm_motor_lib
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)
install(
  DIRECTORY
    launch
    config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_libraries(dm_motor_lib)


ament_export_dependencies(
  rclcpp
  nav_msgs
  std_msgs
  sensor_msgs
  geometry_msgs
  can_msgs
  
)

ament_package()
