# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_aging_control_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED aging_control_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(aging_control_FOUND FALSE)
  elseif(NOT aging_control_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(aging_control_FOUND FALSE)
  endif()
  return()
endif()
set(_aging_control_CONFIG_INCLUDED TRUE)

# output package information
if(NOT aging_control_FIND_QUIETLY)
  message(STATUS "Found aging_control: 0.0.0 (${aging_control_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'aging_control' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${aging_control_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(aging_control_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${aging_control_DIR}/${_extra}")
endforeach()
