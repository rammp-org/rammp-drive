# rammp_drive_rtps: rammp_drive's RTPS I/O (the boards' topics, the HMI's stick).
if(ESP_PLATFORM)
  idf_component_register(
    SRC_DIRS "src"
    INCLUDE_DIRS "include"
    REQUIRES rammp_drive rtps rammp_rtps_messages)
  return()
endif()

add_library(rammp_drive_rtps
  src/motor_link.cpp
  src/hmi_input.cpp)
add_library(rammp::drive_rtps ALIAS rammp_drive_rtps)
target_include_directories(rammp_drive_rtps PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(rammp_drive_rtps PUBLIC rammp::drive)
rammp_drive_warnings(rammp_drive_rtps)
