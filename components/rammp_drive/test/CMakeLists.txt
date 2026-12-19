add_executable(rammp_drive_tests
  main.cpp
  drive_profile_test.cpp
  stick_test.cpp
  base_drive_test.cpp
  drive_commander_test.cpp
  motor_monitor_test.cpp
  drive_session_test.cpp)
target_include_directories(rammp_drive_tests SYSTEM PRIVATE ${doctest_SOURCE_DIR})
target_link_libraries(rammp_drive_tests PRIVATE rammp::drive)
rammp_drive_link_espp(rammp_drive_tests)
rammp_drive_warnings(rammp_drive_tests)
add_test(NAME rammp_drive_tests COMMAND rammp_drive_tests)
