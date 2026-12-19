# rammp-drive: driving a RAMMP base from a stick, on a PC (against RAMMS or a
# chair's boards over RTPS) and on the MIB (an ESP-IDF component).
#
# The components are ESP-IDF components too: an ESP-IDF project lists
# components/ in EXTRA_COMPONENT_DIRS and this file is not used.
#
# Host build:
#   cmake -S . -B build -DRAMMP_DRIVE_ESPP_SOURCE=/path/to/espp   # or an installed espp
#   cmake --build build && ctest --test-dir build
cmake_minimum_required(VERSION 3.24) # $<LINK_LIBRARY:WHOLE_ARCHIVE,...>
project(rammp_drive VERSION 0.1.0 LANGUAGES C CXX)

option(RAMMP_DRIVE_BUILD_TESTS "Build the unit tests" ${PROJECT_IS_TOP_LEVEL})
option(RAMMP_DRIVE_BUILD_APPS "Build the host apps (drive_node)" ${PROJECT_IS_TOP_LEVEL})
option(RAMMP_DRIVE_WERROR "Treat warnings as errors" OFF)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)
include(RammpDriveDependencies)

add_subdirectory(components/rammp_drive)
add_subdirectory(components/rammp_drive_rtps)
add_subdirectory(components/pace_racer_sim)

if(RAMMP_DRIVE_BUILD_APPS)
  add_subdirectory(apps/drive_node)
  add_subdirectory(apps/fake_boards)
  add_subdirectory(apps/hmi_stub)
endif()

if(RAMMP_DRIVE_BUILD_TESTS)
  enable_testing()
  include(FetchContent)
  # doctest; offline, point FETCHCONTENT_SOURCE_DIR_DOCTEST at a checkout.
  FetchContent_Declare(doctest
    GIT_REPOSITORY https://github.com/doctest/doctest.git
    GIT_TAG v2.4.11
    GIT_SHALLOW TRUE)
  FetchContent_GetProperties(doctest)
  if(NOT doctest_POPULATED)
    FetchContent_Populate(doctest)
  endif()
  add_subdirectory(components/rammp_drive/test)
  add_subdirectory(components/pace_racer_sim/test)
endif()
