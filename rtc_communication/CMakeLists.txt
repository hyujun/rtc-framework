cmake_minimum_required(VERSION 3.16)
project(rtc_communication VERSION 5.21.0 LANGUAGES CXX)

# Source-built dependencies: one build for every package (before find_package).
include("${CMAKE_CURRENT_SOURCE_DIR}/../repo_scripts/cmake/rtc_deps.cmake")

# ── C++20 requirement (concepts, jthread, span, stop_token) ───────────────────
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(
  -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion
  -Werror=switch  # enum switch 누락은 dead topic 을 낳는다 (#211)
)

# ── Coverage (gcov/lcov) ─────────────────────────────────────────────────────
option(ENABLE_COVERAGE "Enable gcov code coverage" OFF)
if(ENABLE_COVERAGE)
  add_compile_options(--coverage -fprofile-arcs -ftest-coverage)
  add_link_options(--coverage)
endif()

find_package(ament_cmake REQUIRED)
find_package(rtc_base REQUIRED)

# Only include/ ships. test/include/rtc_communication/testing/ holds the
# gtest-coupled vcan skip helpers — test-only, never installed (rule:
# agent_docs/conventions.md §Code Conventions); sibling driver tests reach them
# through rtc_communication_add_test_includes() from the CONFIG_EXTRAS template
# at the bottom of this file, which bakes in this source tree's real path.
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)
ament_export_dependencies(rtc_base)
set(RTC_COMMUNICATION_TEST_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/test/include")

# ── Tests ────────────────────────────────────────────────────────────────────
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_udp_loopback test/test_udp_loopback.cpp)
  if(TARGET test_udp_loopback)
    target_include_directories(test_udp_loopback PRIVATE include ${rtc_base_INCLUDE_DIRS})
  endif()

  ament_add_gtest(test_can_loopback test/test_can_loopback.cpp)
  if(TARGET test_can_loopback)
    target_include_directories(test_can_loopback PRIVATE include test/include ${rtc_base_INCLUDE_DIRS})
  endif()

  ament_add_gtest(test_canfd_loopback test/test_canfd_loopback.cpp)
  if(TARGET test_canfd_loopback)
    target_include_directories(test_canfd_loopback PRIVATE include test/include ${rtc_base_INCLUDE_DIRS})
  endif()

  ament_add_gtest(test_serial_loopback test/test_serial_loopback.cpp)
  if(TARGET test_serial_loopback)
    target_include_directories(test_serial_loopback PRIVATE include ${rtc_base_INCLUDE_DIRS} ${CMAKE_CURRENT_SOURCE_DIR}/test)
  endif()

  # Both suites below wait on rtc_base/testing/wait_until.hpp, which is
  # test-only and never installed — ${rtc_base_INCLUDE_DIRS} (the installed
  # surface) does not reach it. rtc_base_add_test_includes() owns that path
  # (rtc_base/cmake/rtc_base-test-include.cmake.in) and fails loudly if the
  # source tree is absent (#356).
  ament_add_gtest(test_rs485_transport test/test_rs485_transport.cpp)
  if(TARGET test_rs485_transport)
    target_include_directories(test_rs485_transport PRIVATE include ${rtc_base_INCLUDE_DIRS} ${CMAKE_CURRENT_SOURCE_DIR}/test)
    rtc_base_add_test_includes(test_rs485_transport)
    target_link_libraries(test_rs485_transport pthread)
  endif()

  ament_add_gtest(test_transceiver test/test_transceiver.cpp)
  if(TARGET test_transceiver)
    target_include_directories(test_transceiver PRIVATE include ${rtc_base_INCLUDE_DIRS} ${CMAKE_CURRENT_SOURCE_DIR})
    rtc_base_add_test_includes(test_transceiver)
    target_link_libraries(test_transceiver pthread)
  endif()
endif()

ament_package(CONFIG_EXTRAS "cmake/rtc_communication-test-include.cmake.in")
