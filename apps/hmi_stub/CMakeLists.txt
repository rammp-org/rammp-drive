# hmi_stub: publish the HMI joystick's drive topics from the command line (scripted tests).
if(ESP_PLATFORM)
  return()
endif()
add_executable(hmi_stub main.cpp)
target_link_libraries(hmi_stub PRIVATE rammp::drive)
rammp_drive_link_espp(hmi_stub)
rammp_drive_warnings(hmi_stub)
install(TARGETS hmi_stub RUNTIME DESTINATION bin)
