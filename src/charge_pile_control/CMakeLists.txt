cmake_minimum_required(VERSION 3.8)
project(charge_pile_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(can_msgs REQUIRED)
find_package(aid_robot_msgs REQUIRED)

add_library(pile_control src/pile_control.cpp)
target_include_directories(pile_control PUBLIC include)
ament_target_dependencies(pile_control
  rclcpp
  std_srvs
  can_msgs
)

add_library(set_pile src/pile_set.cpp)
target_include_directories(set_pile PUBLIC include)
ament_target_dependencies(set_pile
  rclcpp
  std_srvs
  can_msgs
  aid_robot_msgs
)
target_link_libraries(set_pile pile_control)

add_executable(pile_control_node src/pile_control_main.cpp)
target_link_libraries(pile_control_node pile_control)

add_executable(set_pile_node src/pile_set_main.cpp)
target_link_libraries(set_pile_node set_pile)

install(TARGETS pile_control_node set_pile_node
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
