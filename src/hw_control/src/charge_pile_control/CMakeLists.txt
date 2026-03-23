cmake_minimum_required(VERSION 3.8)
project(charge_pile_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(can_msgs REQUIRED)
find_package(openfsm REQUIRED)
find_package(aid_log REQUIRED)
find_package(glog REQUIRED)

# Build the pile_control node
add_executable(pile_control_node src/pile_control.cpp)

target_include_directories(pile_control_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(pile_control_node
  rclcpp
  std_msgs
  std_srvs
  can_msgs
  aid_log
)

target_link_libraries(pile_control_node
  openfsm::openfsm
  glog::glog
)

install(TARGETS pile_control_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
