cmake_minimum_required(VERSION 3.16)
project(rtc_mujoco_sim VERSION 5.21.1 LANGUAGES CXX)

# Source-built dependencies: one build for every package (before find_package).
include("${CMAKE_CURRENT_SOURCE_DIR}/../repo_scripts/cmake/rtc_deps.cmake")

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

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

# ── Coverage (gcov/lcov) ─────────────────────────────────────────────────────
# Directory-scoped: instruments mujoco_simulator_lib + all tests when ON.
option(ENABLE_COVERAGE "Enable gcov code coverage" OFF)
if(ENABLE_COVERAGE)
  add_compile_options(--coverage -fprofile-arcs -ftest-coverage)
  add_link_options(--coverage)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rtc_msgs REQUIRED)
find_package(rtc_base REQUIRED)
find_package(tinyxml2_vendor QUIET)
find_package(tinyxml2 REQUIRED)

# ── mujoco_simulator_node (optional — requires MuJoCo >= 3.2 C++ library) ─────
# 3.2 is a hard floor, not a preference: the object pool attaches candidate
# bodies through the mjSpec API (mj_parseXML / mjs_attach / mjs_addFreeJoint /
# mj_compile), which does not exist in 3.0/3.1. object_pool.hpp carries an
# #error guard so an older SDK fails at compile time with that reason rather
# than as a pile of unknown-identifier errors.
# Install MuJoCo (binary tarball — no cmake config included):
#   wget https://github.com/google-deepmind/mujoco/releases/download/3.x.x/mujoco-3.x.x-linux-x86_64.tar.gz
#   sudo tar -xzf mujoco-*.tar.gz -C /opt/
#   colcon build --cmake-args -Dmujoco_ROOT=/opt/mujoco-3.x.x
#
# Two-stage detection:
#   1. find_package(mujoco) — succeeds only when built from source (cmake config present)
#   2. find_library + find_path — works with binary tarball (.so only)
find_package(mujoco QUIET)
find_package(glfw3 QUIET)

if(NOT mujoco_FOUND)
  # Fallback for binary tarball layout: /opt/mujoco-X.Y.Z/{lib/libmujoco.so, include/mujoco/mujoco.h}
  find_library(MUJOCO_LIBRARY
    NAMES mujoco
    HINTS "${mujoco_ROOT}" "$ENV{MUJOCO_DIR}"
    PATH_SUFFIXES lib
    NO_DEFAULT_PATH
  )
  find_path(MUJOCO_INCLUDE_DIR
    NAMES mujoco/mujoco.h
    HINTS "${mujoco_ROOT}" "$ENV{MUJOCO_DIR}"
    PATH_SUFFIXES include
    NO_DEFAULT_PATH
  )
  if(MUJOCO_LIBRARY AND MUJOCO_INCLUDE_DIR)
    message(STATUS "MuJoCo found via find_library: ${MUJOCO_LIBRARY}")
    add_library(mujoco::mujoco SHARED IMPORTED)
    set_target_properties(mujoco::mujoco PROPERTIES
      IMPORTED_LOCATION             "${MUJOCO_LIBRARY}"
      INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_INCLUDE_DIR}"
    )
    set(mujoco_FOUND TRUE)
  endif()
endif()

if(mujoco_FOUND)
  message(STATUS "MuJoCo found — building mujoco_simulator_node")

  # Core simulator logic as STATIC library so tests can link against it.
  add_library(mujoco_simulator_lib STATIC
    src/mujoco_simulator.cpp
    src/mujoco_sim_loop.cpp
    src/imu_noise_model.cpp
    src/imu_rate_export.cpp
    src/object_pool.cpp
    src/projectile_ball.cpp
    src/ros2_resource_provider.cpp
    src/viewer/viewer_loop.cpp
    src/viewer/viewer_callbacks.cpp
    src/viewer/viewer_overlays.cpp
  )
  target_include_directories(mujoco_simulator_lib PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  target_include_directories(mujoco_simulator_lib PRIVATE src)
  set_property(TARGET mujoco_simulator_lib PROPERTY POSITION_INDEPENDENT_CODE ON)
  ament_target_dependencies(mujoco_simulator_lib
    rclcpp
    ament_index_cpp
    rtc_base
  )
  target_link_libraries(mujoco_simulator_lib
    mujoco::mujoco
    tinyxml2::tinyxml2
  )

  # ── RT tracing (opt-in) ────────────────────────────────────────────────────
  # Activates the RTC_TRACE_SCOPE spans in SimLoop + MuJoCoSimulator members
  # (sim_step → member fns → sim_substep → mj_step). Links rtc_base's exported
  # rtc_tracing target (PUBLIC RTC_TRACING_ENABLED + lttng includes) only under
  # -DRTC_ENABLE_TRACING=ON; default OFF is a no-op. See rtc_base/CMakeLists.txt.
  option(RTC_ENABLE_TRACING "Compile rtc:* LTTng UST tracepoints (RT tracing)" OFF)
  if(RTC_ENABLE_TRACING)
    target_link_libraries(mujoco_simulator_lib rtc_base::rtc_tracing)
    # PRIVATE (not inherited from rtc_tracing) — see interface-leak note in
    # rtc_base/CMakeLists.txt. Keeps the opt-in local to this target.
    target_compile_definitions(mujoco_simulator_lib PRIVATE RTC_TRACING_ENABLED)
  endif()

  if(glfw3_FOUND)
    message(STATUS "GLFW found — MuJoCo viewer enabled")
    target_compile_definitions(mujoco_simulator_lib PRIVATE MUJOCO_HAVE_GLFW)
    target_link_libraries(mujoco_simulator_lib glfw)
  else()
    message(STATUS "GLFW not found — MuJoCo viewer disabled (headless only)")
  endif()

  add_executable(mujoco_simulator_node
    src/mujoco_simulator_node.cpp
  )
  target_include_directories(mujoco_simulator_node PRIVATE include src)
  ament_target_dependencies(mujoco_simulator_node
    rclcpp
    rclcpp_lifecycle
    std_msgs
    sensor_msgs
    nav_msgs
    geometry_msgs
    std_srvs
    tf2_msgs
    ament_index_cpp
    rtc_msgs
    rtc_base
  )
  target_link_libraries(mujoco_simulator_node
    mujoco_simulator_lib
  )

  install(TARGETS mujoco_simulator_node
    DESTINATION lib/${PROJECT_NAME}
  )

  # ── Tests ────────────────────────────────────────────────────────────────
  if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    set(MJCF_FIXTURE "${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/minimal.xml")
    set(MJCF_SCENE_FIXTURE "${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/scene_with_object.xml")
    set(MJCF_CONTACT_FIXTURE "${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/contact_minimal.xml")
    set(MJCF_PINCH_FIXTURE "${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/pinch_known_wrench.xml")

    # Phase 1: pure helpers (no MJCF fixture needed)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_pure_helpers.cpp")
      ament_add_gtest(test_pure_helpers test/test_pure_helpers.cpp)
      target_link_libraries(test_pure_helpers mujoco_simulator_lib)
    endif()

    # IMU export noise: pure helper (white + bias + bias walk), no MJCF needed.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_imu_noise_model.cpp")
      ament_add_gtest(test_imu_noise_model test/test_imu_noise_model.cpp)
      target_link_libraries(test_imu_noise_model mujoco_simulator_lib)
    endif()

    # IMU tick-mean export: pure helper (SO(3) log, Γ₁⁻¹), no MJCF needed.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_imu_rate_export_model.cpp")
      ament_add_gtest(test_imu_rate_export_model test/test_imu_rate_export_model.cpp)
      target_link_libraries(test_imu_rate_export_model mujoco_simulator_lib)
    endif()

    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_projectile_ball.cpp")
      ament_add_gtest(test_projectile_ball test/test_projectile_ball.cpp)
      target_link_libraries(test_projectile_ball mujoco_simulator_lib)
      target_compile_definitions(test_projectile_ball PRIVATE
        MINIMAL_MJCF_PATH="${MJCF_FIXTURE}"
        POOL_SCENE_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/pool_scene.xml"
        BALL_SCENE_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/ball_scene.xml"
        BALL_SCENE_HIGH_PRIORITY_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/ball_scene_high_priority.xml"
        BALL_SCENE_HIDDEN_GROUP_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/ball_scene_hidden_default_group.xml"
        # The ball is attached to the spec BEFORE the pool objects, so a pool
        # object's geoms outrank it by id and a ball-vs-object contact puts the
        # ball on the FIRST side of the pair. Nothing else in these fixtures
        # does, so without a pool object the sign-flip branch is unreachable.
        BALL_POOL_OBJECTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/objects")
    endif()

    # Object pool sampling/selection: pure helpers, no MJCF fixture needed.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_object_pool_sampling.cpp")
      ament_add_gtest(test_object_pool_sampling test/test_object_pool_sampling.cpp)
      target_link_libraries(test_object_pool_sampling mujoco_simulator_lib)
      # Scan tests build their own throwaway tree under this directory.
      target_compile_definitions(test_object_pool_sampling PRIVATE
        OBJECT_POOL_SCAN_FIXTURE_DIR="${CMAKE_CURRENT_BINARY_DIR}/object_pool_scan")
    endif()

    # Shipped ros__parameters YAML must survive rclcpp's own parameter loader.
    # No MJCF and no node — this guards the config files, not the simulator.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_shipped_config.cpp")
      ament_add_gtest(test_shipped_config test/test_shipped_config.cpp)
      target_link_libraries(test_shipped_config mujoco_simulator_lib)
      # The negative control writes its own throwaway YAML under this directory.
      target_compile_definitions(test_shipped_config PRIVATE
        MUJOCO_DEFAULT_YAML_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/mujoco_default.yaml"
        SOLVER_PARAM_YAML_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/solver_param.yaml"
        SHIPPED_CONFIG_SCRATCH_DIR="${CMAKE_CURRENT_BINARY_DIR}/shipped_config_scratch")
    endif()

    # viewer_input_enabled key gate: GLFW-free header under src/viewer/, so the
    # test needs the private src/ include path; no MJCF fixture, no window.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_viewer_input_gate.cpp")
      ament_add_gtest(test_viewer_input_gate test/test_viewer_input_gate.cpp)
      target_link_libraries(test_viewer_input_gate mujoco_simulator_lib)
      target_include_directories(test_viewer_input_gate PRIVATE src)
    endif()

    # ResolveModelPath: pure string + ament, no MJCF fixture needed.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_resource_provider.cpp")
      ament_add_gtest(test_resource_provider test/test_resource_provider.cpp)
      target_link_libraries(test_resource_provider mujoco_simulator_lib)
    endif()

    # add_sim_suite_gtest(<target> <file>...): files that share a fixture and
    # the link share one binary, so the suite pays one process start and one
    # link instead of one per file. TIMEOUT is the default 60 s per file, so the
    # shared binary keeps the budget each file had on its own.
    function(add_sim_suite_gtest name)
      list(LENGTH ARGN _n)
      math(EXPR _timeout "60 * ${_n}")
      ament_add_gtest(${name} ${ARGN} TIMEOUT ${_timeout})
      target_link_libraries(${name} mujoco_simulator_lib)
    endfunction()

    # Phase 2 + 3: MJCF-fixture-based tests on minimal.xml.
    set(_minimal_mjcf_tests)
    foreach(t test_simulator_init
              test_solver_config
              test_command_state_io
              test_lifecycle
              test_runtime_controls
              test_data_flow
              test_sync_timeout_armed
              test_sim_effort_force)
      if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/${t}.cpp")
        list(APPEND _minimal_mjcf_tests test/${t}.cpp)
      endif()
    endforeach()
    if(_minimal_mjcf_tests)
      add_sim_suite_gtest(test_simulator_core ${_minimal_mjcf_tests})
      rtc_base_add_test_includes(test_simulator_core)  # rtc::testing::WaitUntil
      target_compile_definitions(test_simulator_core PRIVATE
        MINIMAL_MJCF_PATH="${MJCF_FIXTURE}")
    endif()

    # initial_qpos precedence (YAML > keyframe > zeros): needs BOTH a scene
    # whose keyframe is non-zero and the keyframe-less minimal fixture, since
    # the fallback lane and the override lane are only distinguishable against
    # different scenes.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_initial_qpos.cpp")
      ament_add_gtest(test_initial_qpos test/test_initial_qpos.cpp)
      target_link_libraries(test_initial_qpos mujoco_simulator_lib)
      target_compile_definitions(test_initial_qpos PRIVATE
        MINIMAL_MJCF_PATH="${MJCF_FIXTURE}"
        KEYFRAME_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/keyframe_scene.xml")
    endif()

    # reset_keyframe (W0-F02, #976): the whole qpos — free joint included —
    # starts at and resets to a NAMED keyframe, bit-exact; initial_qpos still
    # overrides the command joints on top; the unset key keeps qpos0 + first
    # keyframe. Needs a scene with a free joint and two keyframes.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_reset_keyframe.cpp")
      ament_add_gtest(test_reset_keyframe test/test_reset_keyframe.cpp)
      target_link_libraries(test_reset_keyframe mujoco_simulator_lib)
      target_compile_definitions(test_reset_keyframe PRIVATE
        MINIMAL_MJCF_PATH="${MJCF_FIXTURE}"
        FLOATING_KEYFRAME_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/floating_keyframe_scene.xml")
    endif()

    # settle_steps (#991): a closed-loop scene started or reset off its qpos0
    # assembly closes the loop before the first publish. Needs a scene with an
    # equality/connect loop and an assembled-pose keyframe.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_reset_settle.cpp")
      ament_add_gtest(test_reset_settle test/test_reset_settle.cpp)
      target_link_libraries(test_reset_settle mujoco_simulator_lib)
      target_compile_definitions(test_reset_settle PRIVATE
        CLOSURE_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/closure_scene.xml")
    endif()

    # Per-body gravcomp regression: needs a scene with both a robot and a
    # free body.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_gravcomp_scene.cpp")
      ament_add_gtest(test_gravcomp_scene test/test_gravcomp_scene.cpp)
      target_link_libraries(test_gravcomp_scene mujoco_simulator_lib)
      target_compile_definitions(test_gravcomp_scene PRIVATE
        SCENE_WITH_OBJECT_MJCF_PATH="${MJCF_SCENE_FIXTURE}")
    endif()

    # Position-servo gains on torque-motor actuators: needs a scene whose
    # actuators are `<motor>` (biastype none) — every other fixture here uses
    # `<position>`, which is already affine and cannot show the difference.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_motor_servo_gains.cpp")
      ament_add_gtest(test_motor_servo_gains test/test_motor_servo_gains.cpp)
      target_link_libraries(test_motor_servo_gains mujoco_simulator_lib)
      target_compile_definitions(test_motor_servo_gains PRIVATE
        MOTOR_ARM_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/motor_arm.xml"
        MOTOR_ARM_GEARED_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/motor_arm_geared.xml")
    endif()

    # The pd_feedforward servo's velocity target: the motor arm (the servo the
    # gain lane installs) and the ctrl-limited arm (an actuator force limit).
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_servo_velocity_target.cpp")
      ament_add_gtest(test_servo_velocity_target test/test_servo_velocity_target.cpp)
      target_link_libraries(test_servo_velocity_target mujoco_simulator_lib)
      target_compile_definitions(test_servo_velocity_target PRIVATE
        MOTOR_ARM_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/motor_arm.xml"
        SERVO_ARM_CTRL_LIMITED_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/servo_arm_ctrl_limited.xml")
    endif()

    # Torque mode on actuators the XML wrote as servos: needs `<position>` and
    # `<velocity>` actuators WITH a ctrlrange next to a ctrl-limited `<motor>`,
    # so the same switch has a clamp to lift and a clamp to keep.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_torque_mode_ctrl_range.cpp")
      ament_add_gtest(test_torque_mode_ctrl_range test/test_torque_mode_ctrl_range.cpp)
      target_link_libraries(test_torque_mode_ctrl_range mujoco_simulator_lib)
      target_compile_definitions(test_torque_mode_ctrl_range PRIVATE
        SERVO_ARM_CTRL_LIMITED_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/servo_arm_ctrl_limited.xml")
    endif()

    # Floating-base humanoid plant model (W0-F01, #975): the derived MJCF under
    # robot_descriptions must carry the agreed sole / sensor / servo / keyframe
    # contract and stand still on its own. Pure MuJoCo C API — no node, no ROS.
    # The model comes through the ament index at run time (robot_descriptions
    # is data-only, ARCH-5: test_depend + lookup, never find_package). Four
    # 10 s runs of a 29-DoF model with mesh collision take ~4 s here; 120 s
    # keeps a slow host from turning that into a timeout.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_g1_floating_stance.cpp")
      ament_add_gtest(test_g1_floating_stance test/test_g1_floating_stance.cpp TIMEOUT 120)
      target_link_libraries(test_g1_floating_stance
        mujoco::mujoco ament_index_cpp::ament_index_cpp)
    endif()

    # The contact FSM + InEKF sequencer of rtc_controllers against MuJoCo
    # contact truth (in-process sim scenarios on the public floating-base
    # humanoid: quiet stance, pushes, a crane welded to a mocap body, low
    # friction). rtc_controllers is a test-only dependency of this package
    # (sibling rtc_* — not an upward edge); the model comes through the ament
    # index at run time like test_g1_floating_stance.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_contact_fsm_sim.cpp")
      find_package(rtc_controllers REQUIRED)
      ament_add_gtest(test_contact_fsm_sim test/test_contact_fsm_sim.cpp TIMEOUT 600)
      target_link_libraries(test_contact_fsm_sim
        mujoco_simulator_lib rtc_controllers::rtc_controllers ament_index_cpp::ament_index_cpp)
    endif()

    # imu_noise in the simulator: needs a scene whose export mixes a gyro and
    # an accelerometer (with MJCF noise=) with frame and contact sensors, so
    # the noised and the must-stay-raw entries share one export.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_imu_noise_export.cpp")
      ament_add_gtest(test_imu_noise_export test/test_imu_noise_export.cpp)
      target_link_libraries(test_imu_noise_export mujoco_simulator_lib)
      target_compile_definitions(test_imu_noise_export PRIVATE
        IMU_NOISE_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/imu_noise_scene.xml"
        CONTACT_MJCF_PATH="${MJCF_CONTACT_FIXTURE}")
    endif()

    # imu_rate_export in the simulator: needs a scene whose IMU site turns
    # about more than one axis, with frame sensors on that site as the
    # reference and an accelerometer cutoff the motion reaches.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_imu_rate_export.cpp")
      ament_add_gtest(test_imu_rate_export test/test_imu_rate_export.cpp TIMEOUT 120)
      target_link_libraries(test_imu_rate_export mujoco_simulator_lib)
      target_compile_definitions(test_imu_rate_export PRIVATE
        IMU_RATE_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/imu_rate_scene.xml")
    endif()

    # Object pool against a compiled model: needs a scene with a floor and a
    # keyframe, plus a directory of candidate objects.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_object_pool.cpp")
      ament_add_gtest(test_object_pool test/test_object_pool.cpp)
      target_link_libraries(test_object_pool mujoco_simulator_lib)
      target_compile_definitions(test_object_pool PRIVATE
        POOL_SCENE_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/pool_scene.xml"
        POOL_OBJECTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/objects")
    endif()

    # Contact wrench pipeline: requires a fixture with mjSENS_CONTACT sensor.
    # Shares its binary with the viewer force-arrow suite: the snapshot the
    # renderer draws from must agree with the wrench the topic carries, which
    # reuses contact_minimal.xml — the property is about the two read paths,
    # not about the scene.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_contact_wrench.cpp")
      add_sim_suite_gtest(test_contact_wrench
        test/test_contact_wrench.cpp
        test/test_contact_wrench_viz.cpp)
      target_compile_definitions(test_contact_wrench PRIVATE
        CONTACT_MJCF_PATH="${MJCF_CONTACT_FIXTURE}")
    endif()

    # #177 crit#4 positive control: known external wrench on a pinched free
    # body -> contact sensor lane. Separate fixture (rotated pad link frames +
    # a graspable object), so a separate target.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_contact_wrench_known_load.cpp")
      ament_add_gtest(test_contact_wrench_known_load test/test_contact_wrench_known_load.cpp)
      target_link_libraries(test_contact_wrench_known_load mujoco_simulator_lib)
      target_compile_definitions(test_contact_wrench_known_load PRIVATE
        PINCH_MJCF_PATH="${MJCF_PINCH_FIXTURE}")
    endif()

    # contact_wrench.reference_frame (body vs site). Own fixture: the scene
    # needs TWO reference sites on one body so both modes run on identical
    # physics, which contact_minimal.xml deliberately does not have.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_contact_wrench_site_frame.cpp")
      ament_add_gtest(test_contact_wrench_site_frame test/test_contact_wrench_site_frame.cpp)
      target_link_libraries(test_contact_wrench_site_frame mujoco_simulator_lib)
      target_compile_definitions(test_contact_wrench_site_frame PRIVATE
        CONTACT_SITE_FRAME_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/contact_site_frame.xml")
    endif()

    # object_state lane: freejoint selection + reference-frame transform. Reuses
    # the object pool's candidate fixtures so the park/unpark filtering is
    # exercised against the same pool the feature has to cooperate with.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_object_state.cpp")
      ament_add_gtest(test_object_state test/test_object_state.cpp)
      target_link_libraries(test_object_state mujoco_simulator_lib)
      target_compile_definitions(test_object_state PRIVATE
        OBJECT_STATE_MJCF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/object_state_scene.xml"
        OBJECT_STATE_POOL_OBJECTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/objects")
    endif()
  endif()
else()
  message(WARNING
    "MuJoCo not found — mujoco_simulator_node will NOT be built.\n"
    "  Install MuJoCo 3.x binary tarball under /opt/, then re-run colcon with:\n"
    "    --cmake-args -Dmujoco_ROOT=/opt/mujoco-3.x.x\n"
    "  Or set environment variable MUJOCO_DIR=/opt/mujoco-3.x.x"
  )
endif()

# ── Install ────────────────────────────────────────────────────────────────────
install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_package()
