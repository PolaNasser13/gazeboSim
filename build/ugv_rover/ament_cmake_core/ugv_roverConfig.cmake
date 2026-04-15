# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_ugv_rover_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED ugv_rover_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(ugv_rover_FOUND FALSE)
  elseif(NOT ugv_rover_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(ugv_rover_FOUND FALSE)
  endif()
  return()
endif()
set(_ugv_rover_CONFIG_INCLUDED TRUE)

# output package information
if(NOT ugv_rover_FIND_QUIETLY)
  message(STATUS "Found ugv_rover: 0.0.1 (${ugv_rover_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'ugv_rover' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ugv_rover_DEPRECATED_QUIET)
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(ugv_rover_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${ugv_rover_DIR}/${_extra}")
endforeach()
