# espp (its PC library) and the rammp-rtps messages, for the host build.
include(FetchContent)

# --- espp -------------------------------------------------------------------
# One of, in order:
#   RAMMP_DRIVE_ESPP_SOURCE  an espp checkout: its lib/ is built here
#   find_package(espp)       an installed espp (CMAKE_PREFIX_PATH / espp_DIR)
#   RAMMP_DRIVE_ESPP_GIT_TAG fetched from RAMMP_DRIVE_ESPP_GIT_REPOSITORY
# espp needs: trajectory_planner, drive_kinematics, gamepad_map (with the host
# decoders and espp::HostGamepad) and rtps.
set(RAMMP_DRIVE_ESPP_SOURCE "" CACHE PATH "An espp checkout to build espp's PC library from")
set(RAMMP_DRIVE_ESPP_GIT_REPOSITORY "https://github.com/esp-cpp/espp.git"
    CACHE STRING "Where to fetch espp from when it is neither given nor installed")
# espp's rammp/integration branch (the components below, ahead of their pull requests into espp's main).
set(RAMMP_DRIVE_ESPP_GIT_TAG "f65ffe0e374e3c44e364c3321ced3218b468c491" CACHE STRING
    "The espp commit or tag to fetch when it is neither given nor installed (empty: do not fetch)")

if(TARGET espp::espp)
  # a parent project provides it
elseif(RAMMP_DRIVE_ESPP_SOURCE)
  # SYSTEM: espp's headers are a dependency's, so this project's warning level is not applied to them.
  if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.25)
    add_subdirectory(${RAMMP_DRIVE_ESPP_SOURCE}/lib ${CMAKE_BINARY_DIR}/_deps/espp-build EXCLUDE_FROM_ALL SYSTEM)
  else()
    add_subdirectory(${RAMMP_DRIVE_ESPP_SOURCE}/lib ${CMAKE_BINARY_DIR}/_deps/espp-build EXCLUDE_FROM_ALL)
  endif()
else()
  find_package(espp CONFIG QUIET)
  if(NOT espp_FOUND)
    if(NOT RAMMP_DRIVE_ESPP_GIT_TAG)
      message(FATAL_ERROR
        "espp not found. Set RAMMP_DRIVE_ESPP_SOURCE to an espp checkout, put an installed "
        "espp on CMAKE_PREFIX_PATH, or set RAMMP_DRIVE_ESPP_GIT_TAG to fetch one.")
    endif()
    # Only the submodules espp's PC library compiles (the rest are ESP-IDF only).
    FetchContent_Declare(espp
      GIT_REPOSITORY ${RAMMP_DRIVE_ESPP_GIT_REPOSITORY}
      GIT_TAG ${RAMMP_DRIVE_ESPP_GIT_TAG}
      GIT_SHALLOW FALSE
      GIT_SUBMODULES
        components/cdr/detail/cdr components/cli/detail/cli components/csv/detail/csv2
        components/format/detail/fmt components/hid-rp/detail/hid-rp
        components/reflect_cpp/detail/reflect-cpp components/serialization/detail/alpaca
        components/state_machine/detail/magic_enum components/tabulate/detail/tabulate
      SOURCE_SUBDIR lib
      SYSTEM)
    FetchContent_MakeAvailable(espp)
  endif()
endif()

# espp's archive holds registration code (static constructors) that a plain
# static link drops: link it whole into executables.
# The libraries here link espp::espp plainly, and an executable gets it through
# them (linking it again directly would put it in the link line twice, and twice
# whole-archived is duplicate symbols); the override makes that one use whole-archive.
function(rammp_drive_link_espp target)
  set_property(TARGET ${target} PROPERTY LINK_LIBRARY_OVERRIDE_espp::espp WHOLE_ARCHIVE)
endfunction()

# --- rammp-rtps messages ------------------------------------------------------
# Header-only: the wire structs and topic names (external/rammp-rtps, a submodule).
set(RAMMP_DRIVE_RTPS_SOURCE ${CMAKE_CURRENT_LIST_DIR}/../external/rammp-rtps CACHE PATH
    "The rammp-rtps checkout")
if(NOT EXISTS ${RAMMP_DRIVE_RTPS_SOURCE}/components/rammp_rtps_messages/include/messages.hpp)
  message(FATAL_ERROR "rammp-rtps not found at ${RAMMP_DRIVE_RTPS_SOURCE}: "
                      "git submodule update --init external/rammp-rtps")
endif()
if(NOT TARGET rammp_rtps_messages)
  add_library(rammp_rtps_messages INTERFACE)
  target_include_directories(rammp_rtps_messages INTERFACE
    ${RAMMP_DRIVE_RTPS_SOURCE}/components/rammp_rtps_messages/include)
  add_library(rammp::rtps_messages ALIAS rammp_rtps_messages)
endif()

# --- warnings -----------------------------------------------------------------
function(rammp_drive_warnings target)
  if(MSVC)
    target_compile_options(${target} PRIVATE /W4 $<$<BOOL:${RAMMP_DRIVE_WERROR}>:/WX>)
  else()
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wshadow -Wconversion
                           -Wno-sign-conversion $<$<BOOL:${RAMMP_DRIVE_WERROR}>:-Werror>)
  endif()
endfunction()
