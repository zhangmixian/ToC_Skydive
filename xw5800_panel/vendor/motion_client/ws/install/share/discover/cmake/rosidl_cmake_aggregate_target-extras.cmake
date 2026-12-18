# generated from rosidl_cmake/cmake/rosidl_cmake_aggregate_target-extras.cmake.in

# Create a convenience aggregate target discover::discover
# that links all generated interface targets, so downstream packages can use
# a single modern CMake target name instead of ${discover_TARGETS}.
if(discover_TARGETS AND NOT TARGET discover::discover)
  add_library(discover::discover INTERFACE IMPORTED)
  set_target_properties(discover::discover PROPERTIES
    INTERFACE_LINK_LIBRARIES "${discover_TARGETS}")
endif()
