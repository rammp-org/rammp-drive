# pace_racer_sim: a PACE RACER board's network behaviour (state machine, limits,
# watchdog, faults) for simulators to put in front of a simulated wheel.
# Header-only, on rammp-rtps's messages alone.
if(ESP_PLATFORM)
  idf_component_register(INCLUDE_DIRS "include" REQUIRES rammp_rtps_messages)
  return()
endif()

add_library(pace_racer_sim INTERFACE)
add_library(rammp::pace_racer_sim ALIAS pace_racer_sim)
target_include_directories(pace_racer_sim INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pace_racer_sim INTERFACE rammp::rtps_messages)
target_compile_features(pace_racer_sim INTERFACE cxx_std_20)
