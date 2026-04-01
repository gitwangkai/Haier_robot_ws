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

add_library(pile_control src/pile_control.cpp)
target_include_directories(pile_control PUBLIC include)
ament_target_dependencies(pile_control
  rclcpp
  std_srvs
  can_msgs
)

add_executable(pile_control_node src/pile_control_main.cpp)
target_include_directories(pile_control_node PUBLIC include)
ament_target_dependencies(pile_control_node
  rclcpp
  std_srvs
  can_msgs
)
target_link_libraries(pile_control_node pile_control)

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
