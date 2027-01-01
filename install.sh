#!/bin/bash
# install.sh — RTC (Real-Time Controller) Installation
#
# Requires: GCC 11+ or Clang 13+ (C++20 support).
# All C++ packages use CMAKE_CXX_STANDARD 20 with strict compiler warnings.
#
# Contract:
#   - exit 0 only when every requested step worked. A failed step is listed at the end; the RT
#     steps and the optional downloads do not stop the steps after them, a failed build does.
#   - verify changes nothing and exits non-zero when something is missing.
#   - Options that cannot take effect together are refused (64) before anything runs.
#   - Run it as your own user; it calls sudo itself. `sudo ./install.sh` is accepted only for
#     --rt and verify, because deps/, .venv and build/ would end up owned by root.
#
# Usage:
#   ./install.sh              # deps + build (default, no RT setup)
#   ./install.sh sim          # MuJoCo simulation only
#   ./install.sh robot        # Real robot deps + build (no RT setup)
#   ./install.sh robot --all  # Real robot deps + build + RT setup
#   ./install.sh robot --rt   # RT setup only (skip deps/build)
#   ./install.sh --all --skip-rt  # deps + build, no RT setup
#   ./install.sh --help       # Show this help
#
# Function bodies for ROS2 / Python / external deps / dev tools / RT system
# setup live in repo_scripts/scripts/lib/install_*.sh. This file owns argument
# parsing, top-level orchestration, banner / quick-start summary.

set -eo pipefail

# ── 공통 부트스트랩 (rt_common source + logger + setup_env auto-source) ────
# shellcheck source=repo_scripts/scripts/lib/bootstrap.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/repo_scripts/scripts/lib/bootstrap.sh" "INSTALL"
INSTALL_SCRIPT_DIR="$_RT_SCRIPT_DIR"

# ── Modular install steps (functions live in lib/install_*.sh) ─────────────
# shellcheck source=repo_scripts/scripts/lib/install_ros2.sh
source "${INSTALL_SCRIPT_DIR}/repo_scripts/scripts/lib/install_ros2.sh"
# shellcheck source=repo_scripts/scripts/lib/install_uv.sh
source "${INSTALL_SCRIPT_DIR}/repo_scripts/scripts/lib/install_uv.sh"
# shellcheck source=repo_scripts/scripts/lib/install_python.sh
source "${INSTALL_SCRIPT_DIR}/repo_scripts/scripts/lib/install_python.sh"
# shellcheck source=repo_scripts/scripts/lib/install_deps.sh
source "${INSTALL_SCRIPT_DIR}/repo_scripts/scripts/lib/install_deps.sh"
# shellcheck source=repo_scripts/scripts/lib/install_dev.sh
source "${INSTALL_SCRIPT_DIR}/repo_scripts/scripts/lib/install_dev.sh"
# shellcheck source=repo_scripts/scripts/lib/install_rt.sh
source "${INSTALL_SCRIPT_DIR}/repo_scripts/scripts/lib/install_rt.sh"

# ── apt-get update 이중 호출 방지 ─────────────────────────────────────────────
_LAST_APT_UPDATE=0
apt_update_if_stale() {
  local now; now=$(date +%s)
  if (( now - _LAST_APT_UPDATE > 300 )); then
    sudo apt-get update -qq
    _LAST_APT_UPDATE=$now
  fi
}

# ── MuJoCo version (install_mujoco 에서 소비; pin: rt_common.sh) ───────────
MJ_VERSION="$RTC_MUJOCO_VERSION"

# ── ONNX Runtime version (install_onnxruntime 에서 소비) ────────────────────
# ⚠ 이 값을 올리면 lib/install_deps.sh 의 ONNXRT_SHA256 에 `<새버전>:<arch>`
#   digest 를 추가해야 한다 (거기 bump 절차 주석 참조). 누락 시 tarball 경로는
#   검증 없이 통과하는 대신 fail-closed 로 skip 된다.
# 설치된 버전이 이 값과 다르면 핀 버전을 받아 /opt/onnxruntime 을 옮기고, 그 뒤
# /opt 의 다른 버전 트리 (`onnxruntime-linux-<arch>-<ver>`) 를 지운다. 옛 트리를
# 다른 프로젝트가 쓰는 머신이면 ONNXRT_KEEP_OTHER_VERSIONS=1 ./install.sh … 로 보존.
ONNXRT_VERSION="1.30.0"   # ≥ 1.18 필요: ur5e_p1b demo_inference 정책이 IR 10

# ── Mode & argument parsing ────────────────────────────────────────────────────
SKIP_DEPS=0
SKIP_BUILD=0
WITH_TESTS=0
SKIP_MPC=0
MODE_VERIFY=0
DO_RT=0
SKIP_DEBUG_SETUP=0
SET_PTRACE_SCOPE=0
SET_TRACING_TOOLS=0
SKIP_RT=0
# Test seam: the effective user.
RTC_EUID="${RTC_EUID:-$EUID}"
# Steps that failed without stopping the installation. Any entry makes the exit non-zero.
INSTALL_FAILURES=()

show_help() {
  echo ""
  echo -e "${BOLD}RTC (Real-Time Controller) — install.sh${NC}"
  echo ""
  echo "Usage: $0 [MODE] [OPTIONS]"
  echo ""
  echo "Modes:"
  echo "  sim    — MuJoCo simulation only"
  echo "             Installs: ROS2 build tools, Pinocchio, ProxSuite, MPC deps (deps.repos), MuJoCo 3.x"
  echo "             Skips:    UR robot driver"
  echo ""
  echo "  robot  — Real robot only"
  echo "             Installs: ROS2 build tools, UR driver, Pinocchio, ProxSuite, MPC deps"
  echo "             Skips:    MuJoCo"
  echo ""
  echo "  full   — Complete installation (default)"
  echo "             Installs: everything above"
  echo ""
  echo "  verify — Check the installation. Installs and changes nothing; exits 1 if something is missing"
  echo "             Checks: MPC libraries under deps/stack, workspace install/"
  echo ""
  echo "Scope:"
  echo "  --all             Install everything: deps + build + RT system setup"
  echo "  --rt              RT system setup only (skip deps and build)"
  echo "                    Configures: RT permissions, IRQ affinity, UDP optimization,"
  echo "                    NVIDIA RT setup, CPU governor, kernel params"
  echo ""
  echo "Options:"
  echo "  -d, --debug       Build with CMAKE_BUILD_TYPE=Debug"
  echo "  -r, --release     Build with CMAKE_BUILD_TYPE=Release (default)"
  echo "  -c, --clean       Remove build/, install/, and log/ before building"
  echo "  -p, --packages    Comma-separated list of specific packages to build"
  echo "  -j, --jobs N      make jobs for the deps build and the package build (packages build"
  echo "                    one at a time). Default: min(physical cores, RAM / 4 GB)"
  echo "  --tests           Also build the tests (build.sh --tests). Default: not built —"
  echo "                    they are more than half the build time"
  echo "  --skip-deps       Skip every dependency step: apt, .venv, ONNX Runtime, MuJoCo, deps/stack"
  echo "  --skip-build      Skip compiling the packages (only download/setup)"
  echo "  --skip-rt         Skip RT system setup (wins over --all and --rt, in any order)"
  echo "  --skip-mpc        Do not build the source deps (deps.repos); deps/stack must already hold them"
  echo "  --skip-debug      Skip developer tooling (GDB/debugger + clangd/libomp-dev)"
  echo "  --ptrace-scope    Set ptrace_scope=0 for VS Code Attach debugger"
  echo "                    (Required for 'Attach to Node' launch configuration)"
  echo "                    Not with --rt, --skip-deps or --skip-debug"
  echo "  --tracing         Install ros2_tracing stack (lttng-modules-dkms + lttng-tools"
  echo "                    + ros-<distro>-ros2trace + tracetools-launch/read + python3-bt2)"
  echo "                    and add the current user to the 'tracing' group."
  echo "                    Required for 'ros2 launch ... enable_tracing:=true'."
  echo "                    Not with --rt or --skip-deps"
  echo "  --mujoco <path>   Use this MuJoCo instead of installing one (must exist)"
  echo "  --help            Show this help"
  echo ""
  echo "Exit code: 0 every step worked · 1 a step failed (listed at the end) · 64 options refused"
  echo "Run without sudo; only --rt and verify may be run with it."
  echo ""
  echo "Examples:"
  echo "  chmod +x install.sh"
  echo "  ./install.sh sim                # deps + build (simulation only)"
  echo "  ./install.sh robot --all        # deps + build + RT setup (real robot)"
  echo "  ./install.sh robot --rt         # RT setup only (already built)"
  echo "  ./install.sh full -c -j 4       # clean build, 4 make jobs"
  echo ""
  exit 0
}

# 공통 옵션 파싱 (rt_common.sh parse_common_args)
parse_common_args "$@"
MODE="$_COMMON_MODE"
BUILD_TYPE="$_COMMON_BUILD_TYPE"
CLEAN_BUILD="$_COMMON_CLEAN_BUILD"
PARALLEL_JOBS="$_COMMON_PARALLEL_JOBS"
# -j 는 build.sh 뿐 아니라 build_deps.sh 에도 걸려야 한다 — 둘 다
# RTC_BUILD_JOBS 를 읽는다 (rt_common.sh resolve_build_makeflags).
[[ -n "$PARALLEL_JOBS" ]] && export RTC_BUILD_JOBS="$PARALLEL_JOBS"
MJ_DIR="$_COMMON_MJ_DIR"
CUSTOM_PACKAGES=("${_COMMON_CUSTOM_PACKAGES[@]}")
set -- "${REMAINING_ARGS[@]}"

# install.sh 고유 옵션 파싱
while [[ $# -gt 0 ]]; do
  case "$1" in
    --skip-deps)
      SKIP_DEPS=1
      shift
      ;;
    --skip-build)
      SKIP_BUILD=1
      shift
      ;;
    --tests)
      WITH_TESTS=1
      shift
      ;;
    --all)
      DO_RT=1
      shift
      ;;
    --rt)
      DO_RT=1
      SKIP_DEPS=1
      SKIP_BUILD=1
      shift
      ;;
    --skip-rt)
      SKIP_RT=1
      shift
      ;;
    --skip-mpc)
      SKIP_MPC=1
      shift
      ;;
    --skip-debug)
      SKIP_DEBUG_SETUP=1
      shift
      ;;
    verify)
      MODE_VERIFY=1
      SKIP_DEPS=1
      SKIP_BUILD=1
      DO_RT=0
      shift
      ;;
    --ptrace-scope)
      SET_PTRACE_SCOPE=1
      shift
      ;;
    --tracing)
      SET_TRACING_TOOLS=1
      shift
      ;;
    -h|--help|help)
      show_help
      ;;
    *)
      error "Unknown argument: '$1'  (run $0 --help for usage)"
      ;;
  esac
done

# ── Refusals: options that would be ignored, before anything runs ─────────────
refuse() {
  echo -e "${RED}✘ $*${NC} (see $0 --help)" >&2
  exit 64
}
RT_ONLY=$((DO_RT && SKIP_DEPS && SKIP_BUILD))
if [[ "$SET_TRACING_TOOLS" -eq 1 && "$SKIP_DEPS" -eq 1 ]]; then
  refuse "--tracing installs packages, which --rt, --skip-deps and verify skip. Run it on its own."
fi
if [[ "$SET_PTRACE_SCOPE" -eq 1 && ( "$SKIP_DEPS" -eq 1 || "$SKIP_DEBUG_SETUP" -eq 1 ) ]]; then
  refuse "--ptrace-scope is part of the developer tooling, which --rt, --skip-deps, --skip-debug and verify skip."
fi
if [[ "$MODE" == "sim" && "$RT_ONLY" -eq 1 ]]; then
  refuse "sim mode has no RT setup. For the RT setup of this host: $0 robot --rt"
fi
if [[ "$RTC_EUID" -eq 0 && "$RT_ONLY" -eq 0 && "$MODE_VERIFY" -eq 0 ]]; then
  if [[ -n "${SUDO_USER:-}" && "$SUDO_USER" != "root" ]]; then
    refuse "Run without sudo: deps/, .venv and build/ would be owned by root. This script calls sudo itself."
  fi
  warn "Running as root — deps/, .venv and build/ will be owned by root"
fi
[[ "$SKIP_RT" -eq 1 ]] && DO_RT=0
if [[ -n "$MJ_DIR" ]]; then
  mujoco_dir_ok "$MJ_DIR" || refuse "--mujoco ${MJ_DIR}: no lib/libmujoco.so and include/mujoco/mujoco.h there."
else
  MJ_DIR="/opt/mujoco-${MJ_VERSION}"
fi

case "$MODE" in
  sim)   MODE_DESC="Simulation  (MuJoCo + Pinocchio + ProxSuite + MPC deps, no RT perms)" ;;
  robot) MODE_DESC="Real Robot  (UR driver + Pinocchio + ProxSuite + MPC deps, no MuJoCo; RT setup: --rt/--all)" ;;
  full)  MODE_DESC="Full        (UR driver + Pinocchio + ProxSuite + MPC deps + MuJoCo; RT setup: --rt/--all)" ;;
esac
[[ "$MODE_VERIFY" -eq 1 ]] && MODE_DESC="Verify      (no deps, no build — check install artifacts only)"

# ── Banner ─────────────────────────────────────────────────────────────────────
echo ""
echo -e "${BOLD}${BLUE}╔══════════════════════════════════════════════════════╗${NC}"
echo -e "${BOLD}${BLUE}║    RTC (Real-Time Controller) — Installation Script  ║${NC}"
echo -e "${BOLD}${BLUE}╚══════════════════════════════════════════════════════╝${NC}"
echo ""
echo -e "  Mode : ${CYAN}${BOLD}${MODE_DESC}${NC}"
echo ""

# ── System info (physical vs logical core detection) ──────────────────────────
{
  LOGICAL_CORES=$(nproc --all)
  PHYS_CORES=$(get_physical_cores)
  echo -e "  CPU  : ${CYAN}${BOLD}${PHYS_CORES} physical cores${NC} (${LOGICAL_CORES} logical)"
  if [[ "$LOGICAL_CORES" -ne "$PHYS_CORES" ]]; then
    echo -e "         ${YELLOW}SMT/HT detected — thread_config.hpp uses physical core count${NC}"
  fi
  if has_nvidia_display; then
    echo -e "  GPU  : ${CYAN}${BOLD}NVIDIA detected${NC} (RT-safe setup will be applied)"
  fi
  echo ""
}

# ── Build (build.sh에 위임) ───────────────────────────────────────────────────
build_package() {
  info "Building packages via build.sh..."

  local BUILD_ARGS=("$MODE" "--no-banner")
  [[ "$BUILD_TYPE" == "Debug" ]] && BUILD_ARGS+=("--debug")
  [[ "$CLEAN_BUILD" -eq 1 ]] && BUILD_ARGS+=("--clean")
  [[ -n "$PARALLEL_JOBS" ]] && BUILD_ARGS+=("--jobs" "$PARALLEL_JOBS")
  # Without one, build.sh looks for another installed version itself.
  mujoco_dir_ok "$MJ_DIR" && BUILD_ARGS+=("--mujoco" "$MJ_DIR")
  [[ "$WITH_TESTS" -eq 1 ]] && BUILD_ARGS+=("--tests")
  [[ ${#CUSTOM_PACKAGES[@]} -gt 0 ]] && BUILD_ARGS+=("--packages" "$(IFS=','; echo "${CUSTOM_PACKAGES[*]}")")

  bash "${INSTALL_SCRIPT_DIR}/build.sh" "${BUILD_ARGS[@]}" || {
    [[ "$DO_RT" -eq 1 ]] && warn "RT setup was not started. It does not need the build: $0 $MODE --rt"
    error "Build failed!"
  }

  # 빌드 후 최신 overlay 소싱 (verify_installation 등 후속 작업용)
  source "${WORKSPACE}/install/setup.bash" || true
  success "All packages built and sourced"
}

# ── Verify installation ─────────────────────────────────────────────────────────
verify_installation() {
  info "Verifying installation..."
  source "$WORKSPACE/install/setup.bash" || true
  local failed=0
  local all_pkgs
  if [[ ${#CUSTOM_PACKAGES[@]} -gt 0 ]]; then
    all_pkgs=("${CUSTOM_PACKAGES[@]}")
  else
    read -r -a all_pkgs <<< "$(get_base_packages) $(get_robot_packages)"
    [[ "$MODE" == "sim" ]] && all_pkgs+=(rtc_mujoco_sim)
  fi
  for pkg in "${all_pkgs[@]}"; do
    # Check ament index directly (more reliable than ros2 pkg list in scripts)
    if [[ -d "$WORKSPACE/install/${pkg}" ]]; then
      success "Package installed: $pkg"
    else
      warn "Package not found: $pkg"
      failed=1
    fi
  done
  [[ $failed -eq 1 ]] && INSTALL_FAILURES+=("colcon packages missing from ${WORKSPACE}/install")

  info "Available executables (rtc_controller_manager):"
  ros2 pkg executables rtc_controller_manager 2>/dev/null || true
  info "Available executables (udp_hand_driver):"
  ros2 pkg executables udp_hand_driver 2>/dev/null || true

  # 빌드 보호 장치 (job 수 · 메모리 상한 · ccache) 가 이 호스트에서 실제로 걸리는지.
  # 셋 다 없어도 빌드는 되므로 여기서 알리지 않으면 드러나지 않는다.
  print_build_host_summary

  if [[ "$WITH_TESTS" -eq 0 && "$SKIP_BUILD" -eq 0 ]]; then
    info "Tests were not built (default). For development: ./build.sh --tests, then colcon test"
  fi

  # RT 환경 검증 (robot/full 모드; verify 모드에선 skip)
  if [[ "$MODE_VERIFY" -eq 0 ]] && [[ "$MODE" == "robot" || "$MODE" == "full" ]]; then
    local CHECK_SCRIPT
    CHECK_SCRIPT="${INSTALL_SCRIPT_DIR}/repo_scripts/scripts/check_rt_setup.sh"
    if [[ -f "$CHECK_SCRIPT" ]]; then
      echo ""
      info "━━━ RT System Configuration Check ━━━"
      bash "$CHECK_SCRIPT" --verbose || true
    fi
  fi
}

# ── Quick start summary ─────────────────────────────────────────────────────────
# Exits 1 when a step failed.
finish() {
  if [[ ${#INSTALL_FAILURES[@]} -gt 0 ]]; then
    echo ""
    warn "━━━ Not complete: ${#INSTALL_FAILURES[@]} step(s) failed ━━━"
    local f
    for f in "${INSTALL_FAILURES[@]}"; do warn "  ✗ ${f}"; done
    error "Fix the above and run the same command again"
  fi
}

print_summary() {
  echo ""
  echo -e "${BOLD}${GREEN}╔══════════════════════════════════════════════════════╗${NC}"
  echo -e "${BOLD}${GREEN}║               Installation Complete!                 ║${NC}"
  echo -e "${BOLD}${GREEN}╚══════════════════════════════════════════════════════╝${NC}"
  echo ""

  echo "  # In every new shell, before ros2 launch / run:"
  echo "  source ${INSTALL_SCRIPT_DIR}/repo_scripts/scripts/setup_env.sh"
  echo ""

  case "$MODE" in
    sim)
      echo -e "${CYAN}${BOLD}── Simulation Quick Start ──────────────────────────────${NC}"
      echo ""
      echo "  # Simulation with the controller (viewer opens automatically)"
      echo "  ros2 launch integrated_bringup sim_ur5e_p1a.launch.py"
      echo ""
      echo "  # Headless (no viewer window)"
      echo "  ros2 launch integrated_bringup sim_ur5e_p1a.launch.py enable_viewer:=false"
      echo ""
      echo "  # Monitor RTF and steps"
      echo "  ros2 topic echo /sim/status"
      echo ""
      echo "  MuJoCo path : ${MJ_DIR}"
      ;;

    robot)
      echo -e "${CYAN}${BOLD}── Real Robot Quick Start ──────────────────────────────${NC}"
      echo ""
      echo "  # Full system launch (replace IP as needed)"
      echo "  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
      echo "  ros2 launch integrated_bringup robot_ur5e_p1a.launch.py robot_ip:=192.168.1.10"
      echo ""
      echo "  # Fake hardware (no physical robot — for testing)"
      echo "  ros2 launch integrated_bringup robot_ur5e_p1a.launch.py use_fake_hardware:=true"
      echo ""
      echo "  # Hand UDP nodes only"
      echo "  ros2 launch udp_hand_driver udp_hand.launch.py"
      echo ""
      echo "  # Monitor control loop rate (should be ~500 Hz)"
      echo "  ros2 topic hz /forward_position_controller/commands"
      echo ""
      echo "  # Check E-STOP status"
      echo "  ros2 topic echo /system/estop_status"
      echo ""
      echo -e "  ${YELLOW}RT permissions: log out and back in, then verify:${NC}"
      echo "    ulimit -r   # should print 99"
      echo "    ulimit -l   # should print unlimited (Required to prevent RMW load failure)"
      ;;

    full)
      echo -e "${CYAN}${BOLD}── Quick Start ─────────────────────────────────────────${NC}"
      echo ""
      echo "  # Real robot"
      echo "  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
      echo "  ros2 launch integrated_bringup robot_ur5e_p1a.launch.py robot_ip:=192.168.1.10"
      echo ""
      echo "  # MuJoCo simulation"
      echo "  ros2 launch integrated_bringup sim_ur5e_p1a.launch.py"
      echo ""
      echo "  # Fake hardware (no robot, no simulation)"
      echo "  ros2 launch integrated_bringup robot_ur5e_p1a.launch.py use_fake_hardware:=true"
      echo ""
      echo "  # Hand UDP only"
      echo "  ros2 launch udp_hand_driver udp_hand.launch.py"
      echo ""
      echo -e "  ${YELLOW}RT permissions: log out and back in, then verify:${NC}"
      echo "    ulimit -r   # should print 99"
      echo "    ulimit -l   # should print unlimited (Required to prevent RMW load failure)"
      ;;
  esac

  echo ""
  echo -e "${CYAN}${BOLD}── Monitoring & Validation ─────────────────────────────${NC}"
  echo "  ros2 run rtc_tools plot_rtc_log <workspace>/logging_data/<session>/timing/cm_timing_log.csv"
  echo "  ros2 run rtc_tools compare_mjcf_urdf        # MJCF vs URDF parameter comparison"
  echo "  ros2 launch rtc_teleop_input teleop_input.launch.py joy_topic:=<topic>  # virtual / real pad -> Joy"
  echo ""
  echo -e "${CYAN}${BOLD}── VS Code Debugging ───────────────────────────────────${NC}"
  echo "  # Debug build + IntelliSense:"
  echo "  ./build.sh -d                 # or Ctrl+Shift+B in VS Code"
  echo ""
  echo "  # Launch debugger (F5 in VS Code):"
  echo "  #   C++: Launch integrated_rt_controller (Debug)"
  echo "  #   C++: Launch mujoco_simulator_node (Debug)"
  echo ""
  echo "  # Attach to running node:"
  echo "  #   C++: Attach to Node (Pick Process)"
  echo "  #   Requires: ptrace_scope=0"
  echo "  #   Run: echo 0 | sudo tee /proc/sys/kernel/yama/ptrace_scope"
  echo "  #   Or re-run: ./install.sh --ptrace-scope"
  echo ""
  echo "  See: docs/vscode-debugging.md"
  echo ""
  echo -e "${CYAN}${BOLD}── Documentation ───────────────────────────────────────${NC}"
  echo "  AGENTS.md                — agent constitution (invariants, workflow, escalation)"
  echo "  CLAUDE.md                — Claude Code entry (@AGENTS.md import + hooks/rules)"
  echo "  docs/vscode-debugging.md — VS Code GDB debugging guide"
  echo "  docs/rt-optimization.md  — RT tuning guide"
  echo "  repo_scripts/README.md   — shell scripts usage guide (RT setup, env, build)"
  echo ""
}

# ══════════════════════════════════════════════════════════════════════════════
# Main installation sequence
# ══════════════════════════════════════════════════════════════════════════════

# ── Verify-only short circuit ─────────────────────────────────────────────────
if [[ "$MODE_VERIFY" -eq 1 ]]; then
  check_workspace_structure "$INSTALL_SCRIPT_DIR"
  # check_prerequisites would install ROS 2 when it is missing.
  if [[ -n "${ROS_DISTRO:-}" ]] || command -v ros2 &>/dev/null; then
    success "ROS2 detected: ${ROS_DISTRO:-on PATH}"
  else
    INSTALL_FAILURES+=("ROS 2 (no /opt/ros/jazzy)")
  fi
  verify_mpc_deps || INSTALL_FAILURES+=("source-built dependencies (repo_scripts/scripts/build_deps.sh)")
  if [[ -d "${WORKSPACE}/install" ]]; then
    verify_installation
  else
    INSTALL_FAILURES+=("the workspace is not built (./build.sh)")
  fi
  finish
  success "Everything is in place"
  exit 0
fi

if [[ "$SKIP_DEPS" -eq 0 ]]; then
  check_workspace_structure "$INSTALL_SCRIPT_DIR"
  check_prerequisites
  ensure_venv
  setup_workspace
  # rosdep으로 풀리는 ROS apt 의존성을 일괄 설치. 기존 install_ur_driver /
  # install_pinocchio / install_proxsuite / install_behaviortree와 멱등.
  install_rosdep_deps || INSTALL_FAILURES+=("rosdep: package.xml dependencies")

  install_python_base_deps

  install_onnxruntime

  install_behaviortree

  case "$MODE" in
    sim)
      install_pinocchio
      install_proxsuite
      install_mpc_deps
      install_mujoco || error "sim mode needs MuJoCo. Install it yourself and pass --mujoco <path>."
      ;;
    robot)
      install_ur_driver
      install_pinocchio
      install_proxsuite
      install_mpc_deps
      ;;
    full)
      install_ur_driver
      install_pinocchio
      install_proxsuite
      install_mpc_deps
      install_mujoco || INSTALL_FAILURES+=("MuJoCo ${MJ_VERSION} (rtc_mujoco_sim needs it)")
      ;;
  esac

  install_python_deps

  if [[ "$SKIP_DEBUG_SETUP" -eq 0 ]]; then
    install_vscode_debug_tools
    install_code_intelligence_tools
  else
    info "Skipping developer tooling (GDB/debugger + clangd) installation (--skip-debug)"
  fi

  if [[ "$SET_TRACING_TOOLS" -eq 1 ]]; then
    install_tracing_tools
  fi
else
  info "Skipping system dependencies installation (--skip-deps)"
  check_workspace_structure "$INSTALL_SCRIPT_DIR"
fi

if [[ "$SKIP_BUILD" -eq 0 ]]; then
  auto_release_cpu_shield
  build_package
else
  info "Skipping colcon build (--skip-build)"
fi

if [[ "$DO_RT" -eq 1 ]]; then
  case "$MODE" in
    robot|full)
      run_rt_step "cset tools" install_cset_tools
      run_rt_step "RT permissions (limits.conf, realtime group)" install_rt_permissions
      run_rt_step "sudoers for cpu_shield.sh" setup_rt_sudoers
      setup_rt_kernel_params
      setup_irq_affinity
      setup_udp_optimization
      setup_nvidia_rt
      setup_cpu_governor
      report_rt_setup_failures \
        || INSTALL_FAILURES+=("${#RT_SETUP_FAILURES[@]} RT setup step(s), listed above. Again: $0 ${MODE} --rt")
      ;;
    sim)
      info "Skipping RT setup (sim mode does not require RT configuration)"
      ;;
  esac
else
  if [[ "$MODE" == "robot" || "$MODE" == "full" ]]; then
    info "RT setup skipped (use --all or --rt to configure RT permissions, kernel params, etc.)"
  fi
fi

# --skip-build/--rt 는 workspace 를 빌드하지 않으므로 package 검증을 건너뛴다
# (안 그러면 모든 sudo RT 작업 후 미빌드 workspace 로 hard-fail).
if [[ "$SKIP_BUILD" -eq 0 ]]; then
  verify_installation
else
  info "Skipping package verification (--skip-build/--rt: workspace not built this run)"
fi
# --rt does not touch the deps, and a host may be set up before they are built.
if [[ "$RT_ONLY" -eq 0 ]]; then
  verify_mpc_deps || INSTALL_FAILURES+=("source-built dependencies (repo_scripts/scripts/build_deps.sh)")
fi
finish
print_summary
