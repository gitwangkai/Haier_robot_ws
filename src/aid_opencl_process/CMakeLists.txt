cmake_minimum_required(VERSION 3.5)
project(aid_opencl_process)

add_compile_options(-std=c++17)
set(CMAKE_CXX_FLAGS "-std=c++17 -O3")

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(sensor_msgs REQUIRED)

option(AID_OPENCL_PROCESS_ENABLE_OPENCL "Enable OpenCL point filtering" ON)
if(AID_OPENCL_PROCESS_ENABLE_OPENCL)
  find_package(OpenCL QUIET)
  if(NOT OpenCL_FOUND)
    find_path(OpenCL_INCLUDE_DIR CL/cl.h PATHS /usr/include /usr/local/include /system/include)
    find_library(OpenCL_LIBRARY NAMES OpenCL libOpenCL.so PATHS
      /usr/lib
      /usr/lib/aarch64-linux-gnu
      /lib/aarch64-linux-gnu
      /vendor/lib64
      /system/vendor/lib64
      /system/lib64
      /vendor/lib
      /system/lib
    )
    if(OpenCL_INCLUDE_DIR AND OpenCL_LIBRARY)
      set(OpenCL_FOUND TRUE)
      set(OpenCL_INCLUDE_DIRS ${OpenCL_INCLUDE_DIR})
      set(OpenCL_LIBRARIES ${OpenCL_LIBRARY})
    endif()
  endif()
  if(OpenCL_FOUND)
    message(STATUS "aid_opencl_process OpenCL backend enabled: ${OpenCL_LIBRARIES}")
  else()
    message(WARNING "OpenCL not found. aid_opencl_process will use CPU fallback.")
  endif()
endif()

add_library(${PROJECT_NAME} SHARED
  src/opencl_image_processor.cpp
  src/opencl_occupied_space_cost_2d_c_api.cpp
  src/opencl_pointcloud_processor.cpp
  src/opencl_pointcloud_ros_converter.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  pcl_ros
  pcl_conversions
  sensor_msgs
)

target_link_libraries(${PROJECT_NAME}
  Eigen3::Eigen
)

if(AID_OPENCL_PROCESS_ENABLE_OPENCL AND OpenCL_FOUND)
  target_include_directories(${PROJECT_NAME} PRIVATE ${OpenCL_INCLUDE_DIRS})
  target_compile_definitions(${PROJECT_NAME} PRIVATE AID_POINTCLOUD_FILTER_HAS_OPENCL CL_TARGET_OPENCL_VERSION=120)
  target_link_libraries(${PROJECT_NAME} ${OpenCL_LIBRARIES})
endif()

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(Eigen3 rclcpp pcl_ros pcl_conversions sensor_msgs)
ament_export_include_directories(include)
ament_package()
