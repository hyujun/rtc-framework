cmake_minimum_required(VERSION 3.16)
project(ur5e_bt_coordinator VERSION 5.17.0 LANGUAGES CXX)

# Source-built dependencies: one build for every package (before find_package).
include("${CMAKE_CURRENT_SOURCE_DIR}/../repo_scripts/cmake/rtc_deps.cmake")

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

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

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rtc_msgs REQUIRED)
find_package(shape_estimation_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)

# ── Library: all BT nodes + ROS bridge ─────────────────────────────────────
add_library(bt_nodes SHARED
  src/bt_ros_bridge.cpp
  src/bt_node_registration.cpp
  src/nodes/move_to_pose.cpp
  src/nodes/move_to_joints.cpp
  src/nodes/grasp_control.cpp
  src/nodes/track_trajectory.cpp
  src/nodes/set_gains.cpp
  src/nodes/switch_controller.cpp
  src/nodes/compute_offset_pose.cpp
  src/nodes/set_pose_z.cpp
  src/nodes/compute_sweep_trajectory.cpp
  src/nodes/compute_tilt_sequence.cpp
  src/nodes/get_current_pose.cpp
  src/nodes/wait_duration.cpp
  src/nodes/is_force_above.cpp
  src/nodes/is_grasp_phase.cpp
  src/nodes/is_grasped.cpp
  src/nodes/is_object_detected.cpp
  src/nodes/is_vision_target_ready.cpp
  src/nodes/move_finger.cpp
  src/nodes/flex_extend_finger.cpp
  src/nodes/set_hand_pose.cpp
  src/nodes/ur5e_hold_pose.cpp
  src/nodes/move_opposition.cpp
  src/nodes/trigger_shape_estimation.cpp
  src/nodes/wait_shape_result.cpp
  src/nodes/check_shape_type.cpp
  src/nodes/start_tof_collection.cpp
  src/nodes/stop_tof_collection.cpp
  src/nodes/process_search_data.cpp
)
target_include_directories(bt_nodes PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(bt_nodes
  rclcpp rclcpp_lifecycle behaviortree_cpp std_msgs std_srvs geometry_msgs sensor_msgs rtc_msgs shape_estimation_msgs tf2 tf2_ros tf2_msgs
)
target_link_libraries(bt_nodes Eigen3::Eigen)

# ── Executable: coordinator node ───────────────────────────────────────────
add_executable(bt_coordinator_node
  src/bt_coordinator_node.cpp
  src/main.cpp
)
target_include_directories(bt_coordinator_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(bt_coordinator_node bt_nodes)
ament_target_dependencies(bt_coordinator_node
  rclcpp rclcpp_lifecycle behaviortree_cpp std_msgs std_srvs geometry_msgs sensor_msgs rtc_msgs shape_estimation_msgs tf2 tf2_ros tf2_msgs ament_index_cpp
)

# ── Executable: offline tree validator ─────────────────────────────────────
add_executable(validate_tree
  src/validate_tree.cpp
)
target_include_directories(validate_tree PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(validate_tree bt_nodes)
ament_target_dependencies(validate_tree
  rclcpp behaviortree_cpp std_msgs std_srvs geometry_msgs rtc_msgs shape_estimation_msgs ament_index_cpp
)

# ── Install ────────────────────────────────────────────────────────────────
install(TARGETS bt_coordinator_node validate_tree
  DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS bt_nodes
  EXPORT ${PROJECT_NAME}Targets
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY config launch trees
  DESTINATION share/${PROJECT_NAME}
)

# ── Tests ──────────────────────────────────────────────────────────────────
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Test-only (<test_depend> in package.xml, no production TU here includes
  # rtc_base): brings in rtc_base_add_test_includes() for the e2e fixture's
  # sleep-poll wait. See rtc_base/cmake/rtc_base-test-include.cmake.in.
  find_package(rtc_base REQUIRED)

  # Tier 1: Pure computation tests (no ROS2 fixture needed)
  # Every test here links bt_nodes, sees the same include roots, and needs the
  # same dependency floor. Only two things genuinely vary — extra ament deps and
  # extra sources — so a helper makes those the only thing a test declares.
  # Hand-rolling the whole block per target is what let the tiers drift apart.
  set(BT_TEST_DEPS
    rclcpp behaviortree_cpp std_msgs std_srvs geometry_msgs rtc_msgs shape_estimation_msgs
  )
  # Additional deps for tests that build a BtRosBridge / BtCoordinatorNode
  # themselves instead of reaching them through bt_nodes' registered nodes:
  # the LifecycleNode plus the tf/sensor types on the bridge's own surface.
  set(BT_BRIDGE_DEPS rclcpp_lifecycle sensor_msgs tf2 tf2_ros tf2_msgs)

  # Every tier above Tier 1 builds a LifecycleNode per TEST (inject_fixture.hpp
  # and test_helpers.hpp both do), so one binary opens and closes ~20 DDS
  # participants. Without this the whole package ran on the default domain 0,
  # sharing a discovery bus and the Fast DDS SHM port objects with every other
  # unisolated node-creating test in the battery -- #401 is a suite that hung
  # inside rmw node/endpoint create-destroy until ctest killed it at 60 s with
  # no result file (3 occurrences on this box). Under load, with participants
  # being killed on the shared domain, that hang reproduces 13/38; with the
  # victim on its own domain and the same pressure outside, 0/20. See #401 for
  # what that does and does NOT establish about the three field occurrences.
  #
  # ONE id for the whole package, not one per target: colcon parallelises
  # PACKAGES, while ctest runs this package's tests sequentially (the #401 logs
  # show "12/24", "14/24", "15/24" in order), so siblings never overlap.
  # validate_test_domains.py enforces cross-package uniqueness and permits this
  # repeat; if ctest is ever run with -j here, that assumption is what breaks.
  #
  # The id is a literal, not a `set()` variable: the gate reads CMakeLists as
  # text, so `ENV ROS_DOMAIN_ID=${SOME_VAR}` would make this package look like
  # it claims nothing and 55 look free. The gate rejects the non-literal form
  # for that reason -- it is one call site, so there is nothing to de-duplicate.
  #
  # add_bt_gtest(<name> [EXTRA_DEPS ...] [EXTRA_SOURCES ...])
  #   Sources default to test/<name>.cpp.
  function(add_bt_gtest test_name)
    cmake_parse_arguments(ARG "" "" "EXTRA_DEPS;EXTRA_SOURCES" ${ARGN})
    ament_add_gtest(${test_name} test/${test_name}.cpp ${ARG_EXTRA_SOURCES}
      ENV ROS_DOMAIN_ID=55)
    target_link_libraries(${test_name} bt_nodes)
    target_include_directories(${test_name} PRIVATE
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/test>
    )
    ament_target_dependencies(${test_name} ${BT_TEST_DEPS} ${ARG_EXTRA_DEPS})
  endfunction()

  set(TIER1_TESTS
    test_bt_types
    test_bt_utils
    test_topic_naming
    test_finger_resolver
    test_node_registration
    test_compute_offset_pose
    test_set_pose_z
    test_compute_sweep_trajectory
    test_compute_tilt_sequence
    test_wait_duration
  )
  foreach(test_name ${TIER1_TESTS})
    add_bt_gtest(${test_name})
  endforeach()

  # Tier 2 inject: DDS-free state-inject tests (use inject_fixture.hpp) —
  # cached-state consumers driven through the BridgeStateInjector handler seam,
  # no cross-node pub/sub delivery (issue #154).
  set(TIER2_INJECT
    test_move_to_pose
    test_move_to_joints
    test_condition_nodes
    test_hand_nodes
    test_shape_nodes
    test_data_nodes
    test_task_frame
    test_target_frame
  )
  # Tier 2 e2e: real-DDS fixture tests (use test_helpers.hpp) — the
  # service/rebind path itself is the test subject, so these keep the mock
  # controllers + background spin.
  set(TIER2_E2E
    test_switch_controller
    test_set_gains
    test_service_singlethread
    test_grasp_control
  )
  foreach(test_name ${TIER2_INJECT} ${TIER2_E2E})
    add_bt_gtest(${test_name})
  endforeach()

  # test_helpers.hpp waits on rtc_base/testing/wait_until.hpp — test-only and
  # never installed, so rtc_base's exported include dirs do not reach it (#356).
  # Scoped to the three suites that actually include test_helpers.hpp rather
  # than added inside add_bt_gtest(): the other ~19 targets never touch it, and
  # a package-wide source-tree coupling to rtc_base is not free — it is exactly
  # the kind of edge that outlives the reason it was added. Note this list is
  # NOT all of TIER2_E2E (test_service_singlethread does not include the
  # header), and inject_fixture.hpp only mentions test_helpers.hpp in prose, so
  # TIER2_INJECT does not pull it in either.
  rtc_base_add_test_includes(
    test_switch_controller
    test_set_gains
    test_grasp_control
  )

  # Tier 3: XML tree validation — ament_index_cpp resolves the tree share dir.
  add_bt_gtest(test_tree_validation EXTRA_DEPS ament_index_cpp)

  # Rewire-gap regression (issue #158) — drives the real BtCoordinatorNode
  # lifecycle + tick/step paths, so it compiles the node TU in (bt_coordinator_node
  # is an executable, not a library) and needs ament_index_cpp for LoadTree.
  # DDS-free: the active-controller transition is injected via the bridge
  # handler seam, so this stays out of the e2e tier.
  add_bt_gtest(test_rewire_gate
    EXTRA_DEPS ${BT_BRIDGE_DEPS} ament_index_cpp
    EXTRA_SOURCES src/bt_coordinator_node.cpp
  )

  # on_configure safety-net coverage — capability gating + finger_map range
  # check, exercised at the RegisterBtNodes / BtRosBridge level (bt_nodes).
  add_bt_gtest(test_lifecycle_config EXTRA_DEPS ${BT_BRIDGE_DEPS})
endif()

ament_package()
