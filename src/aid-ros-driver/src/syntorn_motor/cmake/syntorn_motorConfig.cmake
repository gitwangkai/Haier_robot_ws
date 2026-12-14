# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_syntorn_motor_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED syntorn_motor_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(syntorn_motor_FOUND FALSE)
  elseif(NOT syntorn_motor_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(syntorn_motor_FOUND FALSE)
  endif()
  return()
endif()
set(_syntorn_motor_CONFIG_INCLUDED TRUE)

# output package information
if(NOT syntorn_motor_FIND_QUIETLY)
  message(STATUS "Found syntorn_motor: 0.1.0 (${syntorn_motor_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'syntorn_motor' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${syntorn_motor_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(syntorn_motor_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${syntorn_motor_DIR}/${_extra}")
endforeach()
