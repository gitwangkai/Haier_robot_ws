cmake_minimum_required(VERSION 3.8)
project(haier_opt_driver)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(aid_robot_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)

# ── PallasSDK static library (auto-detect x64 or arm) ──
set(PALLAS_SDK_INCLUDE "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/include")

# 根据目标处理器架构选择对应的静态库
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|armv7l|armv8l|arm")
    set(PALLAS_ARCH "arm")
    message(STATUS "PallasSDK: detected ARM architecture (${CMAKE_SYSTEM_PROCESSOR})")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|amd64|x64|AMD64")
    set(PALLAS_ARCH "x64")
    message(STATUS "PallasSDK: detected x86_64 architecture (${CMAKE_SYSTEM_PROCESSOR})")
else()
    # 回退：尝试通过编译器目标三元组判断
    if(CMAKE_CXX_COMPILER_TARGET MATCHES "aarch64|arm")
        set(PALLAS_ARCH "arm")
    else()
        set(PALLAS_ARCH "x64")
    endif()
    message(WARNING "PallasSDK: unknown CMAKE_SYSTEM_PROCESSOR (${CMAKE_SYSTEM_PROCESSOR}), "
                    "fallback to ${PALLAS_ARCH} based on compiler target")
endif()

set(PALLAS_SDK_LIB "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/${PALLAS_ARCH}/libPallasSDK_static.a")
message(STATUS "PallasSDK library: ${PALLAS_SDK_LIB}")

# ── Libraries ──
set(LIBRARY_SOURCES
  src/hand_agreement.cpp
  src/joint_state_shm.cpp
  src/opt_arm_driver.cpp
  src/decoupled_wrist_kinematics.cpp
)

add_library(haier_opt_driver_lib STATIC ${LIBRARY_SOURCES})
target_include_directories(haier_opt_driver_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
# PallasSDK include (headers only, link after ament_target_dependencies)
if(EXISTS "${PALLAS_SDK_LIB}")
  target_include_directories(haier_opt_driver_lib PUBLIC
    $<BUILD_INTERFACE:${PALLAS_SDK_INCLUDE}>
    $<INSTALL_INTERFACE:include/haier_opt_driver/thirdparty>
  )
endif()
# ROS2 依赖统一用 ament_target_dependencies（内部使用 plain 风格）
ament_target_dependencies(haier_opt_driver_lib rclcpp std_msgs aid_robot_msgs nlohmann_json)
# 非 ROS 库用 plain 风格 target_link_libraries，紧跟 ament_target_dependencies
target_link_libraries(haier_opt_driver_lib Eigen3::Eigen Threads::Threads)
if(EXISTS "${PALLAS_SDK_LIB}")
    target_link_libraries(haier_opt_driver_lib ${PALLAS_SDK_LIB} pthread dl rt)
endif()

add_library(haier_joint_state_shm SHARED src/joint_state_shm.cpp)
target_include_directories(haier_joint_state_shm PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(haier_joint_state_shm Threads::Threads rt)
set_target_properties(haier_joint_state_shm PROPERTIES
    OUTPUT_NAME haier_joint_state_shm
)

# ── Executable ──
add_executable(fish_driver_node src/main.cpp src/fish_driver_node.cpp)
target_include_directories(fish_driver_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(fish_driver_node rclcpp std_msgs aid_robot_msgs nlohmann_json)
target_link_libraries(fish_driver_node haier_opt_driver_lib)

add_executable(decoupled_wrist_kinematics_test
  src/decoupled_wrist_kinematics_test.cpp
)
target_include_directories(decoupled_wrist_kinematics_test PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(decoupled_wrist_kinematics_test haier_opt_driver_lib)

# ── Install ──
install(TARGETS
    haier_opt_driver_lib
    haier_joint_state_shm
    fish_driver_node
    decoupled_wrist_kinematics_test
  EXPORT haier_opt_driver_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/${PALLAS_ARCH}/libaidlux_arm_shm.so")
  install(FILES thirdparty/${PALLAS_ARCH}/libaidlux_arm_shm.so DESTINATION lib)
endif()

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY thirdparty/include/
  DESTINATION include/haier_opt_driver/thirdparty
)

# ── 安装配置文件 ──
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# ── 安装 launch 文件 (可执行) ──
install(DIRECTORY launch/
    DESTINATION share/${PROJECT_NAME}/launch
    USE_SOURCE_PERMISSIONS
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include)
ament_export_libraries(haier_opt_driver_lib haier_joint_state_shm)
ament_export_targets(haier_opt_driver_targets HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp std_msgs aid_robot_msgs nlohmann_json Eigen3 Threads)

ament_package()
