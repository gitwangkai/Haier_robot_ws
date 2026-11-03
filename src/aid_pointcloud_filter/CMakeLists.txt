cmake_minimum_required(VERSION 3.5)
project(aid_pointcloud_filter)

add_compile_options(-std=c++17)
set( CMAKE_CXX_FLAGS "-std=c++17 -O3" )

list(APPEND CMAKE_PREFIX_PATH "/home/dongfang/code/robot_sim/install/aid_robot_msgs/share/aid_robot_msgs/cmake")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(aid_robot_msgs REQUIRED)
find_package(aid_opencl_process REQUIRED)

set(DEPENDENCIES
"geometry_msgs"
"nav_msgs"
"rclcpp"
"sensor_msgs"
"tf2"
"tf2_ros"
"pcl_conversions"
"tf2_eigen"
"tf2_geometry_msgs"
"pcl_ros"
"nav2_util"
"nav2_costmap_2d"
"aid_robot_msgs"
)

###########
## Build ##
###########

include_directories(
        include
        ${PCL_INCLUDE_DIRS}
)

add_executable(${PROJECT_NAME}_node src/pointcloud_filter_node.cpp)

ament_target_dependencies(${PROJECT_NAME}_node ${DEPENDENCIES} aid_opencl_process)

#############
## Install ##
#############


## Mark executables for installation
install(TARGETS ${PROJECT_NAME}_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/bin/cloud_merge_node")
  install(PROGRAMS bin/cloud_merge_node
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

install(DIRECTORY cfg launch
    DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_dependencies(aid_opencl_process rclcpp pcl_ros pcl_conversions)
ament_export_include_directories(include)
ament_package()
