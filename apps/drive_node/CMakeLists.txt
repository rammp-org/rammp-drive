# drive_node: drive a RAMMP base from a gamepad or the HMI over RTPS (host only).
if(ESP_PLATFORM)
  return()
endif()
add_executable(drive_node main.cpp)
target_link_libraries(drive_node PRIVATE rammp::drive_rtps)
rammp_drive_link_espp(drive_node)
rammp_drive_warnings(drive_node)
install(TARGETS drive_node RUNTIME DESTINATION bin)
