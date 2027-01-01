cmake_minimum_required(VERSION 3.16)
project(repo_scripts VERSION 5.17.0 LANGUAGES)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  # RT system setup + verification
  scripts/setup_irq_affinity.sh
  scripts/setup_udp_optimization.sh
  scripts/setup_nvidia_rt.sh
  scripts/setup_grub_rt.sh
  scripts/setup_display_rt.sh
  scripts/setup_cpu_governor.sh
  scripts/build_rt_kernel.sh
  scripts/check_rt_setup.sh
  scripts/cpu_shield.sh
  scripts/verify_rt_runtime.sh
  scripts/timeline.sh
  scripts/enroll_lttng_mok.sh
  # CAN FD host (issue #896): virtual bus for tests / SIL, IXXAT driver, can0 + systemd
  scripts/setup_vcan.sh
  scripts/setup_can_interface.sh
  scripts/install_ixxat_socketcan.sh
  # Dependency isolation (see README.md "격리 환경 배포 가이드")
  scripts/setup_env.sh
  scripts/build_deps.sh
  scripts/verify_isolation.sh
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/lib/rt_common.sh
  # Generated CPU layout table (issue #153 M1). rt_common.sh sources it from its
  # own directory, so it must ship beside it or every installed RT script loses
  # get_rt_cores / get_nrt_cores / rtc_expected_threads. Generated from
  # config/thread_layout.yaml by scripts/gen_thread_layout.py -- never edit it.
  scripts/lib/thread_layout_generated.sh
  scripts/lib/rt_report.sh
  scripts/lib/kernel_verify.sh
  DESTINATION lib/${PROJECT_NAME}/lib
)
install(FILES scripts/lib/kernel_release_keys.gpg
  DESTINATION lib/${PROJECT_NAME}/lib)

# install/setup.bash puts <rtc_ws>/deps/stack/lib on LD_LIBRARY_PATH. colcon reads
# the .dsv ament writes from this description, ament's own local_setup the .sh.
get_filename_component(RTC_DEPS_LIB_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../deps/stack/lib" ABSOLUTE)
set(AMENT_CMAKE_ENVIRONMENT_HOOKS_DESC_deps_library_path
  "prepend-non-duplicate;LD_LIBRARY_PATH;${RTC_DEPS_LIB_DIR}")
ament_environment_hooks(cmake/deps_library_path.sh.in)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  # About 40 s alone on a desktop; other packages' tests run beside it.
  ament_add_test(test_rt_common
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/test_rt_common.sh
    TIMEOUT 180
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  ament_add_test(test_install_deps
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/test_install_deps.sh
    TIMEOUT 60
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # Build parallelism and memory cap: one package at a time, make jobs =
  # min(physical cores, RAM / 4 GB), the build inside a MemoryMax scope. Runs
  # setup_env.sh, build.sh and build_deps.sh in a fake workspace with stub
  # colcon / cmake / systemd-run and judges by what those actually received.
  ament_add_test(test_build_jobs
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/test_build_jobs.sh
    TIMEOUT 60
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # One build of the source dependencies for every C++ package: what makes
  # build_deps.sh start over, and what makes rtc_deps.cmake stop a configure.
  ament_add_test(test_build_deps
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/test_build_deps.sh
    TIMEOUT 60
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # ensure_venv must base the workspace .venv on the distro Python — a uv-managed
  # base hides the apt catkin_pkg and fails the first ament configure (rtc_base).
  ament_add_test(test_install_python
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/test_install_python.sh
    TIMEOUT 60
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # CAN FD host scripts (issue #896, D32): the `ip link set ... type can` line the
  # generated oneshot carries, txqueuelen, service + udev wiring, idempotence.
  # ip / systemctl / udevadm are stubs and the system dirs are redirected
  # (RTC_ETC_ROOT), so no root and no CAN hardware; whether the real `ip`
  # accepts the line is the hardware gate of #896, not this test.
  ament_add_test(test_can_setup
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/test_can_setup.sh
    TIMEOUT 60
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # Hand CAN FD gate: exit codes, and one E-Stop before the node stop on Ctrl-C.
  # ros2 / candump are stubs and the sysfs root is redirected: no CAN, no node.
  ament_add_test(test_hand_gate_exit
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/test_hand_gate_exit.sh
    TIMEOUT 120
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # Kernel source signature gate and GRUB default: throwaway key, stubs, no root.
  ament_add_test(test_kernel_verify
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/test_kernel_verify.sh
    TIMEOUT 120
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # The root-owned cpu_shield.sh copy: its sudoers rules, a failed install, an occupied shield.
  ament_add_test(test_shield_copy
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/test_shield_copy.sh
    TIMEOUT 60
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # RT checkers: exit codes, SKIP, GRUB / IRQ judgement on fake /proc trees.
  ament_add_test(test_rt_checkers
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/test_rt_checkers.sh
    TIMEOUT 60
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # install.sh: option refusals, failure accounting, read-only verify.
  ament_add_test(test_install_cli
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/test_install_cli.sh
    TIMEOUT 60
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # Host setup scripts (GRUB / IRQ / UDP / governor / display / NVIDIA / MOK):
  # fake root trees and stubs, so no root and nothing on the host changes.
  ament_add_test(test_host_setup
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/test_host_setup.sh
    TIMEOUT 60
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # Stale-shield detection (issue #349 D14). Drives the pure comparison only —
  # cset is not installed on every dev box, so the mask *reader* is stubbed.
  ament_add_test(test_cpu_shield_mask
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/test_cpu_shield_mask.sh
    TIMEOUT 60
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )

  # ── Thread layout manifest (issue #153 M1) ────────────────────────────────
  # The drift gate: fails if any checked-in artifact (C++ header, shell table,
  # Python mirror, the two README tables) is stale or was edited by hand. CI
  # runs the same command; registering it here means `colcon test` and the Stop
  # hook catch it too, without waiting for a push.
  # TIMEOUT covers the slow path, not the normal one: with a system clang-format
  # this runs in well under a second, but on a box without one the generator
  # falls back to the pinned clang-format through uvx (the same fallback the
  # PostToolUse hook uses) and the first run downloads it.
  ament_add_test(test_gen_thread_layout_check
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/scripts/gen_thread_layout.py --check
    TIMEOUT 180
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # The generator's own invariants: emitters are formatter-stable (so the
  # PostToolUse clang-format/ruff hook cannot make --check fail) and the layout
  # keeps its structural rules on every tier.
  ament_add_test(test_gen_thread_layout_self_test
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/scripts/gen_thread_layout.py --self-test
    TIMEOUT 180
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # Semantic equivalence, not just fresh files: manifest vs *executed* shell
  # helpers vs the imported Python mirror, for ncpu 1..17 and 24. The C++ axis
  # is rtc_base/test/test_thread_layout_tiers.cpp (it needs a compiler).
  ament_add_test(test_thread_layout_equivalence
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/test_thread_layout_equivalence.py
    TIMEOUT 120
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )

  # ── Test DDS domain allocation (issue #401) ───────────────────────────────
  # Two packages on one ROS_DOMAIN_ID share a discovery bus and Fast DDS SHM
  # port objects while colcon runs them in parallel; #401 is the suite that hung
  # in rmw endpoint create/destroy until ctest killed it at 60 s. Lives here
  # rather than in any one package because the invariant is cross-package --
  # no single CMakeLists can see the collision (udp_hand_driver's comment
  # asserted "44-52 are taken" and was wrong).
  ament_add_test(test_domain_allocation
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/scripts/validate_test_domains.py
    TIMEOUT 60
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # The gate's own firing proof: it must still report a duplicate, reject a
  # non-literal id, and not read its own explanatory comments as claims.
  ament_add_test(test_domain_allocation_self_test
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/scripts/validate_test_domains.py --self-test
    TIMEOUT 60
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )

  # ── Test fixture package resolution (issue #454) ──────────────────────────
  # A fixture that resolves a package CI cannot acquire fails there and only
  # there, and `integrated_bringup` is a continue-on-error lane, so the throw
  # never turns a PR red -- #452's joint-order oracle was 13-of-14 red in CI for
  # its whole life and nobody saw it. Lives here, not in integrated_bringup,
  # because "which packages can CI acquire" is a workspace-wide fact (*/package.xml
  # + deps.repos) that no single package's CMakeLists can see.
  ament_add_test(test_fixture_package_resolution
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/scripts/validate_test_fixtures.py
    TIMEOUT 60
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # The gate's own firing proof: it must still catch a bare literal, a
  # non-literal argument, and a violation reached only through an included
  # fixture header -- and must not read its own prose as a resolution.
  ament_add_test(test_fixture_package_resolution_self_test
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/scripts/validate_test_fixtures.py --self-test
    TIMEOUT 60
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )

  # ── Test registration ─────────────────────────────────────────────────────
  # A test file of a CMake package runs only if that package's CMakeLists.txt
  # names it, and a file nobody named changes nothing a build or a test run
  # reports. On #711 a pytest of integrated_bringup was registered seven
  # commits after it was added.
  # Lives here because it reads every package's CMakeLists and test/ at once.
  ament_add_test(test_registration
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/scripts/validate_test_registration.py
    TIMEOUT 60
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # The gate's own firing proof: an unregistered file is reported whether it is
  # a .py or a .cpp, a mention in a comment registers nothing, and a gtest
  # target's name does not vouch for a .py of the same stem.
  ament_add_test(test_registration_self_test
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/scripts/validate_test_registration.py --self-test
    TIMEOUT 60
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
  )
  # The one test file here that `colcon test` does not run. It drives the Stop
  # hook, and that hook's --run is what runs this package's tests.
  # test-registration-exempt: test_verify_changes.sh -- run by CI's docs-validate job, not by colcon test
endif()

ament_package()
