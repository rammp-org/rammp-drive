# rammp_drive: the drive logic (planner, kinematics, the boards' commands), no I/O.
if(ESP_PLATFORM)
  idf_component_register(
    SRC_DIRS "src"
    INCLUDE_DIRS "include"
    REQUIRES base_component trajectory_planner drive_kinematics gamepad_map rammp_rtps_messages)
  return()
endif()

add_library(rammp_drive
  src/base_drive.cpp
  src/drive_commander.cpp)
add_library(rammp::drive ALIAS rammp_drive)
target_include_directories(rammp_drive PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(rammp_drive PUBLIC espp::espp rammp::rtps_messages)
rammp_drive_warnings(rammp_drive)
