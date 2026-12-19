# fake_boards: the two drive boards, emulated, on RTPS (a bench without RAMMS or a chair).
if(ESP_PLATFORM)
  return()
endif()
add_executable(fake_boards main.cpp)
target_link_libraries(fake_boards PRIVATE rammp::drive rammp::pace_racer_sim)
rammp_drive_link_espp(fake_boards)
rammp_drive_warnings(fake_boards)
install(TARGETS fake_boards RUNTIME DESTINATION bin)
