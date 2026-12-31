cmake_minimum_required(VERSION 3.16)
project(rtc_controller_interface VERSION 5.17.0 LANGUAGES CXX)

# Source-built dependencies: one build for every package (before find_package).
include("${CMAKE_CURRENT_SOURCE_DIR}/../repo_scripts/cmake/rtc_deps.cmake")

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ── Coverage (gcov/lcov) ─────────────────────────────────────────────────────
option(ENABLE_COVERAGE "Enable gcov code coverage" OFF)
if(ENABLE_COVERAGE)
  add_compile_options(--coverage -fprofile-arcs -ftest-coverage)
  add_link_options(--coverage)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(
    -Wall
    -Wextra
    -Wpedantic
    -Wshadow
    -Wconversion
    -Wsign-conversion
    -Werror=switch  # enum switch 누락은 dead topic 을 낳는다 (#211)
  )
endif()

# ── Dependencies ──────────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rtc_base REQUIRED)
find_package(rtc_msgs REQUIRED)
find_package(rtc_urdf_bridge REQUIRED)
find_package(pinocchio REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(yaml-cpp REQUIRED)

# ── Library ───────────────────────────────────────────────────────────────────
add_library(rtc_controller_interface SHARED
  src/rt_controller_interface.cpp
  src/controller_registry.cpp
)
target_include_directories(rtc_controller_interface PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(rtc_controller_interface
  rtc_base
  rtc_msgs
  rtc_urdf_bridge
  pinocchio
  rclcpp
  rclcpp_lifecycle
)
target_link_libraries(rtc_controller_interface yaml-cpp)

# ── Install ───────────────────────────────────────────────────────────────────
install(TARGETS rtc_controller_interface
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

# ── Export ────────────────────────────────────────────────────────────────────
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  rtc_base
  rtc_msgs
  rtc_urdf_bridge
  pinocchio
  rclcpp
  rclcpp_lifecycle
  yaml-cpp
)
ament_export_include_directories(include)

if(BUILD_TESTING)
  # NOTE: ament_lint_common (test_depend in package.xml) pulls in uncrustify,
  # which enforces ROS 2 / Eclipse-CDT style (Allman braces, `T *p`, `T &r`,
  # `template <T>`). That is fundamentally incompatible with our `.clang-format`
  # (Google base, PointerAlignment Left, Attach braces) — the PostToolUse hook
  # already enforces clang-format on every Edit, so uncrustify is dead lint.
  # The `_FOUND TRUE` skip trick only works for lints whose extras hook gates
  # on that variable; ament_cmake_uncrustify does not, so we depend on the
  # surviving component lints individually (see package.xml test_depend list)
  # instead of pulling them in via ament_lint_common.
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_controller_registry test/test_controller_registry.cpp)
  target_link_libraries(test_controller_registry rtc_controller_interface)

  # Opens a ROS context, so it needs this package's dedicated test domain --
  # unclaimed participant tests all land on the shared default 0 and can hang
  # each other in rmw endpoint create/destroy (#401). Enforced by
  # repo_scripts/scripts/validate_test_domains.py; `--list` shows the allocation.
  ament_add_gtest(test_rt_controller_interface test/test_rt_controller_interface.cpp
    ENV ROS_DOMAIN_ID=56)
  target_link_libraries(test_rt_controller_interface rtc_controller_interface)
  ament_target_dependencies(test_rt_controller_interface rtc_urdf_bridge)

  ament_add_gtest(test_activation_generation test/test_activation_generation.cpp)
  target_link_libraries(test_activation_generation rtc_controller_interface)

  ament_add_gtest(test_target_mailbox test/test_target_mailbox.cpp)
  target_link_libraries(test_target_mailbox rtc_controller_interface)

  ament_add_gtest(test_reset_fault_contract test/test_reset_fault_contract.cpp)
  target_link_libraries(test_reset_fault_contract rtc_controller_interface)

  ament_add_gtest(test_output_validation test/test_output_validation.cpp)
  target_link_libraries(test_output_validation rtc_controller_interface)

  ament_add_gtest(test_device_readability test/test_device_readability.cpp)
  target_link_libraries(test_device_readability rtc_controller_interface)

  ament_add_gtest(test_controller_log_set test/test_controller_log_set.cpp)
  target_link_libraries(test_controller_log_set rtc_controller_interface)

  ament_add_gtest(test_controller_log_set_switch
    test/test_controller_log_set_switch.cpp)
  target_link_libraries(test_controller_log_set_switch rtc_controller_interface)

  # Every gtest binary logs into its own throwaway session directory (#935):
  # rtc_base's IsolatedSessionDir, which ScopedSessionDir also needs. Covers
  # only the test targets defined above it. Keep this call last.
  rtc_base_isolate_test_sessions()
endif()

ament_package()
