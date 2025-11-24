cmake_minimum_required(VERSION 3.8)
project(aid_filter)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_typesupport_cpp REQUIRED)
find_package(builtin_interfaces REQUIRED)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})


include_directories(include)

file(GLOB_RECURSE FILTER_SOURCES src/*.cpp)

add_library(aid_filter SHARED ${FILTER_SOURCES})

# include(GNUInstallDirs)
# install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
# install(TARGETS aid_filter EXPORT aidluxFilterTargets
#   ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
#   LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
# )

# include(CMakePackageConfigHelpers)
# configure_package_config_file(
#   ${CMAKE_CURRENT_SOURCE_DIR}/cmake/aidluxFilterConfig.cmake.in
#   ${CMAKE_CURRENT_BINARY_DIR}/aidluxFilterConfig.cmake
#   INSTALL_DESTINATION ${CMAKE_INSTALL_DATAROOTDIR}/aid_filter
# )

# install(EXPORT aidluxFilterTargets
#   FILE aidluxFilterTargets.cmake
#   NAMESPACE aidluxFilter::
#   DESTINATION ${CMAKE_INSTALL_DATAROOTDIR}/aid_filter
# )

install(
  TARGETS ${PROJECT_NAME}
  EXPORT aidluxFilterExport
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
	EXPORT aidluxFilterExport
  DESTINATION share/aid_filter/cmake/
  FILE aidluxFilterTargets.cmake
)

install(
  DIRECTORY include
  DESTINATION .
)

ament_package()
