################################################################################
# Set minimum required version of cmake, project name and compile options
################################################################################
cmake_minimum_required(VERSION 3.5)
project(robot_bringup)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

################################################################################
# Find ament packages and libraries for ament and system dependencies
################################################################################
find_package(ament_cmake REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(aid_robot_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(cartographer_ros_msgs REQUIRED)
find_package(cartographer_ros REQUIRED)
find_package(cartographer REQUIRED)
find_package(LuaGoogle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(serial_driver REQUIRED)
find_package(can_msgs REQUIRED)
find_package(nav2_map_server)
find_package(std_srvs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(opennav_docking_msgs REQUIRED)
find_package(aid_filter REQUIRED)

include_directories(
  include
  ${LUA_INCLUDE_DIR}
)


set(DEPENDENCIES
  "rclcpp"
  "geometry_msgs"
  "nav_msgs"
  "nav2_msgs"
  "aid_robot_msgs"
  "cartographer_ros_msgs"
  "cartographer_ros"
  "cartographer"
  "std_msgs"
  "serial_driver"
  "can_msgs"
  "sensor_msgs"
  "nav2_util"
  "std_srvs"
  "nav2_map_server"
  "pcl_ros"
  "pcl_conversions"
  "visualization_msgs"
  "opennav_docking_msgs"
  "aid_filter"
)

add_library(robot_bringup_lib SHARED
src/map_utils.cpp
)
ament_target_dependencies(robot_bringup_lib ${DEPENDENCIES})
target_link_libraries(robot_bringup_lib
cartographer
)

add_executable(robot_status_manager_node src/robot_status_manager.cpp)
target_compile_features(robot_status_manager_node PRIVATE cxx_std_17)
ament_target_dependencies(robot_status_manager_node ${DEPENDENCIES})
target_link_libraries(robot_status_manager_node robot_bringup_lib yaml-cpp nlohmann_json::nlohmann_json)

add_executable(forbidden_map_create_node src/forbidden_map_create.cpp)
ament_target_dependencies(forbidden_map_create_node ${DEPENDENCIES})
target_link_libraries(forbidden_map_create_node robot_bringup_lib)

add_executable(ptz_motor_control src/ptz_motor_control.cpp)
ament_target_dependencies(ptz_motor_control ${DEPENDENCIES})

add_executable(can_sensor_node src/can_sensor_node.cpp)

ament_target_dependencies(can_sensor_node ${DEPENDENCIES})

add_executable(dock_pose_detector src/dock_pose_detector.cpp)
target_compile_features(dock_pose_detector PRIVATE cxx_std_17)
ament_target_dependencies(dock_pose_detector ${DEPENDENCIES})

add_executable(joint_state_aggregator src/joint_state_aggregator.cpp)
target_compile_features(joint_state_aggregator PRIVATE cxx_std_17)
ament_target_dependencies(joint_state_aggregator ${DEPENDENCIES})

add_executable(editor_map_node src/editor_map.cpp)
ament_target_dependencies(editor_map_node ${DEPENDENCIES})
target_link_libraries(editor_map_node robot_bringup_lib)

add_executable(auto_docking src/auto_docking.cpp)
target_compile_features(auto_docking PRIVATE cxx_std_17)
ament_target_dependencies(
  auto_docking
  ${DEPENDENCIES}
)
target_link_libraries(auto_docking robot_bringup_lib)

add_executable(robot_pose_pub_node src/robot_pose_pub.cpp)
ament_target_dependencies(robot_pose_pub_node ${DEPENDENCIES})

add_executable(cartographer_relocalization_bridge src/cartographer_relocalization_bridge.cpp)
ament_target_dependencies(cartographer_relocalization_bridge ${DEPENDENCIES})

add_executable(release_info_server src/release_info_server.cpp)
ament_target_dependencies(release_info_server rclcpp std_srvs)
target_link_libraries(release_info_server yaml-cpp)
################################################################################
# Install
################################################################################

install(TARGETS
  robot_bringup_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS robot_status_manager_node forbidden_map_create_node 
ptz_motor_control can_sensor_node editor_map_node dock_pose_detector joint_state_aggregator auto_docking robot_pose_pub_node cartographer_relocalization_bridge release_info_server
DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch param script urdf maps config
  DESTINATION share/${PROJECT_NAME}
)

################################################################################
# Macro for ament package
################################################################################
if(BUILD_TESTING)
  enable_testing()
  add_executable(map_save_transaction_test tests/map_save_transaction_test.cpp)
  target_compile_features(map_save_transaction_test PRIVATE cxx_std_17)
  add_test(NAME map_save_transaction_test COMMAND map_save_transaction_test)

  add_executable(lidar_dock_detector_test tests/lidar_dock_detector_test.cpp)
  target_compile_features(lidar_dock_detector_test PRIVATE cxx_std_17)
  target_link_libraries(lidar_dock_detector_test nlohmann_json::nlohmann_json)
  add_test(NAME lidar_dock_detector_test COMMAND lidar_dock_detector_test)
  # exit 77 == telemetry dataset missing on this host; treat as skipped, not failed
  set_tests_properties(lidar_dock_detector_test PROPERTIES SKIP_RETURN_CODE 77)

  # /chassis_stop aggregation contract (pure state machine, no ROS runtime).
  add_executable(estop_state_test tests/estop_state_test.cpp)
  target_compile_features(estop_state_test PRIVATE cxx_std_17)
  add_test(NAME estop_state_test COMMAND estop_state_test)

  # Dock-based conservative auto-relocalization core unit tests (pure C++17, no ROS runtime).
  add_executable(dock_relocalization_core_test tests/dock_relocalization_core_test.cpp)
  target_compile_features(dock_relocalization_core_test PRIVATE cxx_std_17)
  add_test(NAME dock_relocalization_core_test COMMAND dock_relocalization_core_test)
endif()

ament_package()
