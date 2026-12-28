cmake_minimum_required(VERSION 3.16)
project(rtc_mpc VERSION 0.1.0 LANGUAGES CXX)

# ── C++20 requirement ────────────────────────────────────────────────────────
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ── Strict warning flags (CLAUDE.md compiler policy) ─────────────────────────
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(
    -Wall -Wextra -Wpedantic
    -Wshadow -Wconversion -Wsign-conversion
    -Werror=switch  # enum switch 누락은 dead topic 을 낳는다 (#211)
  )
endif()

# ── Coverage (gcov/lcov) ─────────────────────────────────────────────────────
# Directory-scoped: instruments the STATIC lib + all tests when ON.
option(ENABLE_COVERAGE "Enable gcov code coverage" OFF)
if(ENABLE_COVERAGE)
  add_compile_options(--coverage -fprofile-arcs -ftest-coverage)
  add_link_options(--coverage)
endif()

# ── Dependencies ─────────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rtc_base REQUIRED)
find_package(rtc_urdf_bridge REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

# ── MPC deps (isolated to deps/install/ via scripts/setup_env.sh) ────────────
# pinocchio 4.0 은 충돌 라이브러리로 coal 을 사용 (hpp-fcl 폐기). coal 은 ROS
# distribution 판만 존재하고 pinocchioConfig 가 find_dependency(coal) 로 강제하므로
# 별도 *_DIR 강제 불필요 (구 hpp-fcl_DIR ABI-pin 코드 제거).
# fmt: deps/install (v11.1.4) 를 CMAKE_PREFIX_PATH 에서 찾음. v10 이상 요구.
# apt libfmt-dev (9.1.0) 가 ROS transitive 로 들어와도 HINT 는 필요 없음 —
# scripts/setup_env.sh 가 CMAKE_PREFIX_PATH 앞에 deps/install 을 둠.
find_package(fmt 10 REQUIRED)
find_package(pinocchio REQUIRED)
# aligator: deps/install (v0.19.0). CMAKE_PREFIX_PATH 로 찾음.
find_package(aligator REQUIRED)

# ── Library target (STATIC) ──────────────────────────────────────────────────
add_library(rtc_mpc STATIC
  src/interpolation/trajectory_interpolator.cpp
  src/feedback/riccati_feedback.cpp
  src/manager/mpc_solution_manager.cpp
  src/thread/mpc_thread.cpp
  src/thread/mock_mpc_thread.cpp
  src/thread/handler_mpc_thread.cpp
  src/thread/solve_trigger_channel.cpp
  src/model/robot_model_handler.cpp
  src/model/wb_layout.cpp
  src/dynamics/kinodynamic_dynamics.cpp
  src/ocp/barrier_costs.cpp
  src/ocp/capsule_barrier_cost.cpp
  src/ocp/contact_constraints.cpp
  src/ocp/contact_kinematics.cpp
  src/ocp/contact_tracking_residual.cpp
  src/ocp/kinodynamic_ocp_config.cpp
  src/ocp/kinodynamic_ocp.cpp
  src/ocp/kinodynamic_stage_model.cpp
  src/ocp/structured_quadratic_costs.cpp
  src/phase/phase_cost_config.cpp
  src/phase/locomotion_phase_manager.cpp
  src/ocp/cost_factory.cpp
  src/ocp/contact_light_ocp.cpp
  src/ocp/contact_rich_ocp.cpp
  src/handler/internal/mpc_handler_core.cpp
  src/handler/contact_light_mpc.cpp
  src/handler/contact_rich_mpc.cpp
  src/handler/kinodynamic_mpc.cpp
  src/handler/mpc_factory.cpp
  src/reference/command_filter.cpp
  src/reference/contact_schedule.cpp
  src/reference/dcm_step_planner.cpp
  src/reference/contact_mode_manager.cpp
  src/reference/gait_policy.cpp
  src/reference/gait_table.cpp
  src/reference/stage_reference_builder.cpp
  src/reference/swing_trajectory.cpp
)

target_include_directories(rtc_mpc PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Private build-tree include so TUs under src/ can #include the shared helpers
# of "ocp/internal/..." and "reference/internal/...". Not installed or exported.
target_include_directories(rtc_mpc PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
)

target_include_directories(rtc_mpc SYSTEM PUBLIC
  ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(rtc_mpc PUBLIC
  yaml-cpp
  pinocchio::pinocchio
  fmt::fmt
  aligator::aligator
)

ament_target_dependencies(rtc_mpc PUBLIC
  rtc_base
  rtc_urdf_bridge  # the free-flyer root rule shared with rtc_tsid (#1016); the capsule spec and workspace (#1312)
)

# ── RT tracing (opt-in) ──────────────────────────────────────────────────────
# When rtc_base was built with -DRTC_ENABLE_TRACING=ON it exports the
# `rtc_tracing` target (lttng include path + probe .so). Linking it activates
# the RTC_TRACE_SCOPE spans in the MPC thread loop (mpc_tick → sub-phases).
# Default OFF → no-op, no lttng dependency. PRIVATE (this target uses keyword
# signatures): spans live only in this lib's TUs and the define below never
# leaks to consumers. See rtc_base/CMakeLists.txt.
option(RTC_ENABLE_TRACING "Compile rtc:* LTTng UST tracepoints (RT tracing)" OFF)
if(RTC_ENABLE_TRACING)
  target_link_libraries(rtc_mpc PRIVATE rtc_base::rtc_tracing)
  # Define set here (PRIVATE), not inherited from rtc_tracing — see the
  # interface-leak note in rtc_base/CMakeLists.txt. This keeps the opt-in local
  # so an ON rtc_base never silently instruments an OFF consumer.
  target_compile_definitions(rtc_mpc PRIVATE RTC_TRACING_ENABLED)
endif()

# ── Install & Export ─────────────────────────────────────────────────────────
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)

install(TARGETS rtc_mpc EXPORT rtc_mpcTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(EXPORT rtc_mpcTargets
  DESTINATION share/${PROJECT_NAME}/cmake
  NAMESPACE rtc_mpc::
)

ament_export_targets(rtc_mpcTargets)
ament_export_include_directories(include)
ament_export_dependencies(rtc_base rtc_urdf_bridge Eigen3 yaml-cpp pinocchio fmt aligator)

# ── Tests ────────────────────────────────────────────────────────────────────
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # Path to the Panda URDF used by integration / OCP tests as a generic 7-DOF
  # fixture. Default resolves to the repo-vendored copy under robot_descriptions
  # (checked in, so present at build time both locally and in CI — unlike the old
  # deps/src or /usr/local paths that the deps artifact does not ship).
  # pinocchio::buildModel parses kinematics/dynamics only, so the package://
  # meshes are not needed. Override-able via -D or env.
  #
  # NOT an ARCH-5/E-10 violation (user decision, 2026-07 docs audit): this is a
  # test-only configure-time path — no find_package/<depend>/
  # ament_target_dependencies edge on robot_descriptions exists, so no colcon
  # build-graph edge is created. Do not "fix" it toward ament_index or
  # vendoring (regression risk for zero gain); the only harmless strengthening
  # would be a <test_depend>robot_descriptions</test_depend> for install order.
  get_filename_component(_rtc_panda_default
      "${CMAKE_CURRENT_SOURCE_DIR}/../robot_descriptions/robots/panda/urdf/panda.urdf"
      ABSOLUTE)
  set(RTC_PANDA_URDF_PATH "${_rtc_panda_default}"
      CACHE FILEPATH "Path to panda.urdf used by rtc_mpc tests")
  if(DEFINED ENV{RTC_PANDA_URDF_PATH})
    set(RTC_PANDA_URDF_PATH "$ENV{RTC_PANDA_URDF_PATH}" CACHE FILEPATH
        "Path to panda.urdf used by rtc_mpc tests" FORCE)
  endif()

  # The public G1 floating-base URDF (23 actuated joints, sole frames): the
  # floating-base fixture of the dynamics tests. Same configure-time path rule
  # as the Panda above.
  get_filename_component(_rtc_g1_default
      "${CMAKE_CURRENT_SOURCE_DIR}/../robot_descriptions/robots/g1/urdf/g1_29dof_floating.urdf"
      ABSOLUTE)
  set(RTC_G1_URDF_PATH "${_rtc_g1_default}"
      CACHE FILEPATH "Path to the floating G1 URDF used by rtc_mpc tests")
  if(DEFINED ENV{RTC_G1_URDF_PATH})
    set(RTC_G1_URDF_PATH "$ENV{RTC_G1_URDF_PATH}" CACHE FILEPATH
        "Path to the floating G1 URDF used by rtc_mpc tests" FORCE)
  endif()

  # rtc_base/testing/wait_until.hpp: the sleep-poll wait the thread tests use,
  # a test-only, never-installed header (#356 — promoted out of this package's
  # own test/wait_until.hpp). rtc_base owns the path and fails loudly if its
  # source tree is not reachable — see rtc_base/cmake/rtc_base-test-include.cmake.in.
  rtc_base_test_include_dir(rtc_base_test_include)

  # One test binary per file: linked to rtc_mpc, with the test-local headers
  # (test_utils/), wait_until.hpp, the Panda / G1 paths (test_utils/panda_fixture.hpp,
  # test_utils/g1_fixture.hpp) and the test data directory (test/data: the G1
  # capsule spec of the self-collision tests).
  function(add_mpc_gtest name)
    ament_add_gtest(${name} test/${name}.cpp)
    if(TARGET ${name})
      target_include_directories(${name} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/test ${rtc_base_test_include})
      target_link_libraries(${name} rtc_mpc)
      target_compile_definitions(${name} PRIVATE
        RTC_PANDA_URDF_PATH="${RTC_PANDA_URDF_PATH}"
        RTC_G1_URDF_PATH="${RTC_G1_URDF_PATH}"
        RTC_MPC_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
    endif()
  endfunction()

  add_mpc_gtest(test_scaffold)
  add_mpc_gtest(test_mpc_types)
  add_mpc_gtest(test_wbc_reference)
  add_mpc_gtest(test_mpc_solution_copy_cost)
  add_mpc_gtest(test_triple_buffer)
  add_mpc_gtest(test_trajectory_interpolator)
  add_mpc_gtest(test_riccati_feedback)
  add_mpc_gtest(test_riccati_gain_layout)
  add_mpc_gtest(test_wb_layout)
  add_mpc_gtest(test_mpc_layout_alloc_gate)
  add_mpc_gtest(test_mpc_solve_record_alloc_gate)
  add_mpc_gtest(test_solve_trigger_channel)
  add_mpc_gtest(test_mpc_solution_manager)
  add_mpc_gtest(test_mpc_state_epoch_threads)
  add_mpc_gtest(test_policy_sampler)
  add_mpc_gtest(test_policy_sampler_cost)
  add_mpc_gtest(test_mpc_timing_logger)
  add_mpc_gtest(test_mpc_thread_skeleton)
  add_mpc_gtest(test_mpc_thread_mock)
  # Pins threads to slots and reads them back by name: alone, so another
  # test's threads neither share its cores nor its /proc/self view.
  add_mpc_gtest(test_mpc_solver_pool)
  if(TEST test_mpc_solver_pool)
    # A hostile OpenMP environment on purpose: dynamic teams on, and a default
    # team size above one. The loop entry must override both on the MPC thread
    # (the pool's exact size, and no Eigen team on the one-thread path).
    set_tests_properties(test_mpc_solver_pool PROPERTIES RUN_SERIAL TRUE
        ENVIRONMENT "OMP_DYNAMIC=true;OMP_NUM_THREADS=8")
  endif()
  add_mpc_gtest(test_robot_model_handler)
  add_mpc_gtest(test_phase_cost_config)
  add_mpc_gtest(test_cost_factory)
  add_mpc_gtest(test_contact_light_ocp)
  add_mpc_gtest(test_contact_rich_ocp)
  add_mpc_gtest(test_contact_light_mpc)
  add_mpc_gtest(test_contact_rich_mpc)
  add_mpc_gtest(test_mpc_factory)
  add_mpc_gtest(test_mpc_thread_integration)
  add_mpc_gtest(test_mpc_thread_publish)
  add_mpc_gtest(test_mpc_handler_alloc_tracer)
  # Drives the handler core directly with a stub OCP, so it needs the
  # package-private src/ headers.
  add_mpc_gtest(test_mpc_handler_core_guards)
  if(TARGET test_mpc_handler_core_guards)
    target_include_directories(test_mpc_handler_core_guards PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src)
  endif()
  add_mpc_gtest(test_aligator_api)
  add_mpc_gtest(test_mpc_handler_core_floating)
  if(TARGET test_mpc_handler_core_floating)
    target_include_directories(test_mpc_handler_core_floating PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src)
  endif()
  add_mpc_gtest(test_kinodynamic_dynamics)
  add_mpc_gtest(test_kinodynamic_alloc_gate)
  add_mpc_gtest(test_kinodynamic_derivatives)
  add_mpc_gtest(test_contact_tracking_residual)
  add_mpc_gtest(test_contact_tracking_alloc_gate)
  add_mpc_gtest(test_contact_constraints)
  add_mpc_gtest(test_contact_constraints_alloc_gate)
  add_mpc_gtest(test_barrier_costs)
  add_mpc_gtest(test_capsule_barrier_cost)
  add_mpc_gtest(test_kinodynamic_ocp)
  if(TEST test_kinodynamic_ocp)
    # ~48 s alone on a dev PC; the 60 s default is overrun when the whole
    # workspace's tests run in parallel.
    set_tests_properties(test_kinodynamic_ocp PROPERTIES TIMEOUT 300)
  endif()
  add_mpc_gtest(test_kinodynamic_ocp_alloc_gate)
  if(TARGET test_kinodynamic_ocp_alloc_gate)
    # Checks the default build's costs are the package-private structured ones.
    target_include_directories(test_kinodynamic_ocp_alloc_gate PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src)
  endif()
  # Compares the package-private structured quadratic costs (src/ headers)
  # with Aligator's.
  add_mpc_gtest(test_structured_quadratic_costs)
  if(TARGET test_structured_quadratic_costs)
    target_include_directories(test_structured_quadratic_costs PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src)
  endif()
  # The receding walk window through the handler core (package-private src/
  # headers): four 40-tick runs, past the 60 s default.
  add_mpc_gtest(test_kinodynamic_receding)
  if(TARGET test_kinodynamic_receding)
    target_include_directories(test_kinodynamic_receding PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src)
  endif()
  if(TEST test_kinodynamic_receding)
    # RUN_SERIAL: its stage-parallel cases spawn solver teams, and the armed
    # speed-up case (RTC_RUN_TIMING_GATES=1) needs the host to itself.
    set_tests_properties(test_kinodynamic_receding PROPERTIES TIMEOUT 900 RUN_SERIAL TRUE)
  endif()
  # The headless soak: a 3 s smoke of each of its twelve combinations by
  # default; armed (RTC_RUN_MPC_SOAK=1, docs/kinodynamic-mpc-soak.md) it runs
  # RTC_MPC_SOAK_SECONDS each, by hand and outside the verification hook.
  # It defines the C allocator to count allocations, so it stays out of the
  # mimalloc preload list below.
  add_mpc_gtest(test_kinodynamic_mpc_soak)
  if(TARGET test_kinodynamic_mpc_soak)
    # Recorded in the summary next to the timings it qualifies.
    target_compile_definitions(test_kinodynamic_mpc_soak PRIVATE
        RTC_SOAK_BUILD_TYPE="${CMAKE_BUILD_TYPE}")
  endif()
  if(TEST test_kinodynamic_mpc_soak)
    set_tests_properties(test_kinodynamic_mpc_soak PROPERTIES TIMEOUT 10800)
  endif()
  add_mpc_gtest(test_kinodynamic_integrator)
  if(TEST test_kinodynamic_integrator)
    # The order gate integrates a 1024-sub-step reference; past the 60 s default.
    set_tests_properties(test_kinodynamic_integrator PROPERTIES TIMEOUT 300)
  endif()
  add_mpc_gtest(test_command_filter)
  if(TARGET test_command_filter)
    target_compile_definitions(test_command_filter PRIVATE
        RTC_MPC_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
  endif()
  add_mpc_gtest(test_dcm_step_planner)
  add_mpc_gtest(test_gait_schedule)
  if(TARGET test_gait_schedule)
    target_compile_definitions(test_gait_schedule PRIVATE
        RTC_MPC_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
  endif()
  add_mpc_gtest(test_gait_schedule_alloc_gate)
  add_mpc_gtest(test_swing_trajectory)
  if(TARGET test_swing_trajectory)
    target_compile_definitions(test_swing_trajectory PRIVATE
        RTC_MPC_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
  endif()
  add_mpc_gtest(test_swing_trajectory_alloc_gate)
  add_mpc_gtest(test_contact_mode_manager)
  add_mpc_gtest(test_stage_reference)
  if(TARGET test_stage_reference)
    target_compile_definitions(test_stage_reference PRIVATE
        RTC_MPC_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
  endif()
  add_mpc_gtest(test_stage_reference_alloc_gate)
  add_mpc_gtest(test_foothold_reference)
  add_mpc_gtest(test_locomotion_phase_manager)
  add_mpc_gtest(test_locomotion_phase_manager_alloc_gate)

  # Aligator's ProxDDP solve path allocates via mimalloc but frees can route
  # through glibc (and vice-versa) across the pinocchio/aligator boundary; with
  # Pinocchio 4.0 this surfaces as `free(): invalid pointer` / `double free` in
  # the contact_rich solve tests. mimalloc must be the FIRST-resolved allocator
  # to interpose globally, which a plain link cannot guarantee. Preload it for
  # the aligator-solve tests under ctest (the sanctioned workaround — do not
  # deactivate isolation or run gtest binaries bare instead).
  find_library(RTC_MPC_MIMALLOC NAMES mimalloc
    HINTS $ENV{RTC_DEPS_PREFIX}/lib "${aligator_DIR}/../.."
    DOC "mimalloc lib for LD_PRELOAD in aligator-solve ctest runs")
  if(RTC_MPC_MIMALLOC)
    foreach(_solve_test
        test_contact_light_ocp test_contact_rich_ocp test_contact_light_mpc
        test_contact_rich_mpc test_mpc_factory test_mpc_thread_integration
        test_mpc_handler_alloc_tracer test_mpc_handler_core_guards test_aligator_api
        test_kinodynamic_integrator test_mpc_handler_core_floating)
      if(TEST ${_solve_test})
        set_property(TEST ${_solve_test} APPEND PROPERTY
            ENVIRONMENT "LD_PRELOAD=${RTC_MPC_MIMALLOC}")
      endif()
    endforeach()
  else()
    message(WARNING
      "mimalloc not found — aligator-solve tests may double-free under Pinocchio 4.0. "
      "Set RTC_DEPS_PREFIX or build deps via repo_scripts/scripts/build_deps.sh.")
  endif()

  # Every gtest binary logs into its own throwaway session directory (#935):
  # rtc_base's IsolatedSessionDir, which ScopedSessionDir also needs. Covers
  # only the test targets defined above it. Keep this call last.
  rtc_base_isolate_test_sessions()
endif()

# Baked into the CONFIG_EXTRAS template (@ONLY): the real source location of
# rtc_mpc's never-installed test headers, for consumers' test suites.
set(RTC_MPC_TEST_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/test")
ament_package(CONFIG_EXTRAS "cmake/rtc_mpc-test-include.cmake.in")
