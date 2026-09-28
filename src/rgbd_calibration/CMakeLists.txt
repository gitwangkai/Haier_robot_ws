cmake_minimum_required(VERSION 3.10)
project(rgbd_calibration)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters segmentation registration)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)

add_library(v_corner_locator src/v_corner_locator.cpp)
target_include_directories(v_corner_locator PUBLIC include ${EIGEN3_INCLUDE_DIR})

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

add_executable(rgbd_pose_calibration_node src/rgbd_pose_calibration.cpp)
ament_target_dependencies(rgbd_pose_calibration_node
  rclcpp sensor_msgs geometry_msgs std_msgs std_srvs pcl_conversions tf2 tf2_ros
)
target_link_libraries(rgbd_pose_calibration_node
  ${PCL_LIBRARIES}
  yaml-cpp
)

add_executable(dual_depth_calibrator_node src/dual_depth_calibrator.cpp)
target_link_libraries(dual_depth_calibrator_node v_corner_locator)
ament_target_dependencies(dual_depth_calibrator_node
  ament_index_cpp rclcpp sensor_msgs geometry_msgs std_srvs pcl_conversions
  tf2 tf2_ros tf2_sensor_msgs tf2_eigen)

target_link_libraries(dual_depth_calibrator_node
  ${PCL_LIBRARIES}
    yaml-cpp
)

install(TARGETS rgbd_pose_calibration_node dual_depth_calibrator_node
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS v_corner_locator
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/
  DESTINATION include)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config)

install(PROGRAMS restart_tf_loader.sh
  DESTINATION lib/${PROJECT_NAME})

ament_package()
