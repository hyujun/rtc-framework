#!/bin/bash
# build.sh — RTC (Real-Time Controller) Build Script
#
# All C++ packages require C++20 (CMAKE_CXX_STANDARD 20) and strict compiler
# warnings (-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion),
# configured individually in each package's CMakeLists.txt.
#
# Usage:
#   ./build.sh                              # full build (robot + sim)
#   ./build.sh sim                          # simulation only (MuJoCo required)
#   ./build.sh robot                        # real robot only (no MuJoCo)
#   ./build.sh full                         # explicit full build
#   ./build.sh sim --mujoco /opt/mujoco-3.7.0  # sim with custom MuJoCo path
#   ./build.sh -d                           # debug build
#   ./build.sh --help                       # show help

set -eo pipefail

# ── 공통 부트스트랩 (rt_common source + logger + setup_env auto-source) ────
# shellcheck source=repo_scripts/scripts/lib/bootstrap.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/repo_scripts/scripts/lib/bootstrap.sh" "BUILD"
_SCRIPT_DIR_BUILD="$_RT_SCRIPT_DIR"

# ── Mode & argument parsing ────────────────────────────────────────────────────
NO_SYMLINK=0
BUILD_TESTS="${RTC_BUILD_TESTS:-off}"  # on | off
USE_CCACHE="${RTC_CCACHE:-auto}"  # auto | on | off
SHOW_BANNER=1

# Default MuJoCo (pin: rt_common.sh)
MJ_DEFAULT="/opt/mujoco-${RTC_MUJOCO_VERSION}"

show_help() {
  # Package lists are read from rt_common.sh (SSoT for build.sh/install.sh).
  local _base _robot
  _base="$(get_base_packages)"
  _robot="$(get_robot_packages)"

  echo ""
  echo -e "${BOLD}RTC (Real-Time Controller) — build.sh${NC}"
  echo ""
  echo "Usage: $0 [MODE] [OPTIONS]"
  echo ""
  echo "Modes:"
  echo "  robot   Build packages for real robot (no MuJoCo)"
  echo "            Packages: ${_base} ${_robot}"
  echo ""
  echo "  sim     Build for simulation (MuJoCo required, hands simulated by MuJoCo)"
  echo "            Packages: <robot list> + rtc_mujoco_sim"
  echo ""
  echo "  full    Build all packages (default)"
  echo "            Packages: <sim list> + rtc_digital_twin"
  echo ""
  echo "Options:"
  echo "  -d, --debug                Build with CMAKE_BUILD_TYPE=Debug"
  echo "  -r, --release              Build with CMAKE_BUILD_TYPE=Release (default)"
  echo "  -c, --clean                Remove build/, install/, and log/ before building"
  echo "  -p, --packages             Comma-separated list of specific packages to build"
  echo "                             (Overrides default packages for the chosen mode)"
  echo "  -j, --jobs N               make jobs (compilers running at once). Packages always build"
  echo "                             one at a time. Default: \$RTC_BUILD_JOBS, else a -j already"
  echo "                             in \$MAKEFLAGS, else min(physical cores, RAM / 4 GB)"
  echo "  --no-symlink               Install copies instead of links into the source tree. A tree"
  echo "                             built with links is refused: add -c to rebuild it"
  echo "  --tests / --no-tests       Build the tests, or not. Default: NOT built — they are more"
  echo "                             than half the compile time. 'colcon test' finds nothing in a"
  echo "                             package until it is built with --tests"
  echo "  --no-banner                Suppress the build banner (used by install.sh)"
  echo "  --ccache / --no-ccache     Compile through ccache, or never. Default: use it when it is"
  echo "                             installed (sudo apt install ccache). Pays off on clean"
  echo "                             rebuilds and branch switches, not on ordinary incremental builds"
  echo "  --mujoco <path>            Path to MuJoCo install dir (e.g. $MJ_DEFAULT)"
  echo "                             Default: $MJ_DEFAULT, else the newest /opt/mujoco-*"
  echo "  --tracing                  Compile rtc:* LTTng UST tracepoints (RT trace spans)"
  echo "                             Adds -DRTC_ENABLE_TRACING=ON. Needs liblttng-ust-dev"
  echo "                             (install.sh --tracing). Default OFF = zero RT overhead."
  echo "                             Set on every build: without it the packages go back to OFF"
  echo "  --help                     Show this help"
  echo ""
  echo "Environment:"
  echo "  RTC_BUILD_JOBS=N           Same as -j N (also read by build_deps.sh and setup_env.sh)"
  echo "  RTC_BUILD_TESTS=on|off     Same as --tests / --no-tests; default off. A development shell"
  echo "                             can export on to build tests on every ./build.sh"
  echo "  RTC_CCACHE=auto|on|off     Same as --ccache (on) / --no-ccache (off); default auto"
  echo "  RTC_BUILD_MEM_MAX=<size>   Memory cap for the build: 24G, 20000M, 60%, or off (strict:"
  echo "                             no swap). Default: the smaller of 75% of RAM and 90% of what"
  echo "                             is free now, plus swap worth 25% of RAM. Past it the build is"
  echo "                             stopped, not the host"
  echo ""
  echo "Examples:"
  echo "  ./build.sh robot"
  echo "  ./build.sh sim"
  echo "  ./build.sh sim --mujoco /opt/mujoco-3.7.0"
  echo "  ./build.sh sim --tracing                 # sim build with RT trace spans"
  echo "  ./build.sh full"
  echo "  ./build.sh full -j 8                     # 8 make jobs instead of the default"
  echo "  ./build.sh --tests -p rtc_base           # build one package with its tests"
  echo ""
}

# 공통 옵션 파싱 (rt_common.sh parse_common_args)
parse_common_args "$@"
MODE="$_COMMON_MODE"
BUILD_TYPE="$_COMMON_BUILD_TYPE"
CLEAN_BUILD="$_COMMON_CLEAN_BUILD"
PARALLEL_JOBS="$_COMMON_PARALLEL_JOBS"
MJ_DIR="$_COMMON_MJ_DIR"
CUSTOM_PACKAGES=("${_COMMON_CUSTOM_PACKAGES[@]}")
set -- "${REMAINING_ARGS[@]}"

# build.sh 고유 옵션 파싱
while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-symlink)
      NO_SYMLINK=1
      shift
      ;;
    --tests)
      BUILD_TESTS=on
      shift
      ;;
    --no-tests)
      BUILD_TESTS=off
      shift
      ;;
    --ccache)
      USE_CCACHE=on
      shift
      ;;
    --no-ccache)
      USE_CCACHE=off
      shift
      ;;
    --no-banner)
      SHOW_BANNER=0
      shift
      ;;
    --tracing)
      ENABLE_TRACING=1
      shift
      ;;
    -h|--help|help)
      show_help
      exit 0
      ;;
    *)
      error "Unknown argument: '$1'  (run $0 --help for usage)"
      ;;
  esac
done

# ── Preflight: every knob is resolved before anything is touched ──────────────
# Further down -c deletes build/ install/ log/ and the CPU shield is released. A
# knob that turned out to be unusable only after that (RTC_BUILD_TESTS=maybe,
# --ccache without ccache, RTC_BUILD_MEM_MAX=24GB) left a workspace with no
# install tree and no build. Everything that can be refused is refused here;
# the sections below only use the results.
BUILD_TESTS="$(normalize_on_off "$BUILD_TESTS")" \
  || error "RTC_BUILD_TESTS must be on or off (got '${RTC_BUILD_TESTS:-}')"

CCACHE_BIN=""
USE_CCACHE="${USE_CCACHE,,}"
case "$USE_CCACHE" in
  on)
    CCACHE_BIN="$(command -v ccache || true)"
    [[ -n "$CCACHE_BIN" ]] || error "--ccache: ccache is not installed (sudo apt install ccache)"
    ;;
  auto) CCACHE_BIN="$(command -v ccache || true)" ;;
  off) ;;
  *) error "RTC_CCACHE must be auto, on or off (got '${RTC_CCACHE:-}')" ;;
esac

# Where the job count comes from, for the Parallelism line: a -j left in
# MAKEFLAGS by the user's own shell rc is honoured, and should not be silent
# when it differs from what this host would get.
if [[ -n "$PARALLEL_JOBS" ]]; then
  JOBS_SOURCE="-j"
elif [[ -n "${RTC_BUILD_JOBS:-}" ]]; then
  JOBS_SOURCE="RTC_BUILD_JOBS"
elif makeflags_has_jobs "${MAKEFLAGS:-}"; then
  JOBS_SOURCE="MAKEFLAGS"
else
  JOBS_SOURCE="default"
fi
MAKEFLAGS="$(resolve_build_makeflags "$PARALLEL_JOBS")" \
  || error "RTC_BUILD_JOBS must be a positive integer (got '${RTC_BUILD_JOBS:-}')"
export MAKEFLAGS
BUILD_JOBS="$(makeflags_get_jobs "$MAKEFLAGS")"

get_build_mem_max >/dev/null \
  || error "RTC_BUILD_MEM_MAX must be a size like 24G / 20000M / 60% (at least 64M), or 'off' (got '${RTC_BUILD_MEM_MAX:-}')"

# ── MuJoCo path resolution ─────────────────────────────────────────────────────
# 사용자가 준 경로가 틀리면 다른 버전으로 바꿔 빌드하지 않고 거부한다.
if [[ -n "$MJ_DIR" ]] && ! mujoco_dir_ok "$MJ_DIR"; then
  error "--mujoco ${MJ_DIR}: no lib/libmujoco.so and include/mujoco/mujoco.h there"
fi
# sim/full 모드에서 --mujoco 미지정 시 기본 경로 자동 탐색
if [[ "$MODE" != "robot" && -z "$MJ_DIR" ]]; then
  if mujoco_dir_ok "$MJ_DEFAULT"; then
    MJ_DIR="$MJ_DEFAULT"
    info "MuJoCo auto-detected: $MJ_DIR"
  else
    # /opt/mujoco-* 패턴 중 가장 최신 버전 탐색
    LATEST_MJ=$(ls -d /opt/mujoco-* 2>/dev/null | sort -V | tail -1 || true)
    if [[ -n "$LATEST_MJ" ]]; then
      MJ_DIR="$LATEST_MJ"
      warn "MuJoCo auto-detected (non-default): $MJ_DIR"
    fi
  fi
fi

# sim 모드에서 MuJoCo 없으면 에러
if [[ "$MODE" == "sim" && ( -z "$MJ_DIR" || ! -d "$MJ_DIR" ) ]]; then
  error "MuJoCo not found for sim mode. Install MuJoCo or specify --mujoco <path>"
fi

# full 모드에서 MuJoCo 없으면 경고 후 robot 패키지만 빌드
if [[ "$MODE" == "full" && ( -z "$MJ_DIR" || ! -d "$MJ_DIR" ) ]]; then
  warn "MuJoCo not found — rtc_mujoco_sim will be skipped"
  warn "Specify --mujoco <path> to include simulation packages"
  MJ_DIR=""
fi

# ── Banner ─────────────────────────────────────────────────────────────────────
case "$MODE" in
  robot) MODE_DESC="Real Robot  (rtc_* framework + ur5e_* robot-specific)" ;;
  sim)   MODE_DESC="Simulation  (rtc_* + rtc_mujoco_sim)" ;;
  full)  MODE_DESC="Full        (all packages)" ;;
esac

if [[ "$SHOW_BANNER" -eq 1 ]]; then
  echo ""
  echo -e "${BOLD}${BLUE}╔══════════════════════════════════════════════════════╗${NC}"
  echo -e "${BOLD}${BLUE}║       RTC (Real-Time Controller) — Build Script      ║${NC}"
  echo -e "${BOLD}${BLUE}╚══════════════════════════════════════════════════════╝${NC}"
  echo ""
  echo -e "  Mode : ${CYAN}${BOLD}${MODE_DESC}${NC}"
  echo -e "  Build: ${CYAN}${BOLD}${BUILD_TYPE}${NC}"
  echo ""
fi

# ── ROS2 environment ──────────────────────────────────────────────────────────
ensure_ros2_sourced

# ── Workspace detection ────────────────────────────────────────────────────────
check_workspace_structure "$_SCRIPT_DIR_BUILD"

# ── Package selection by mode ──────────────────────────────────────────────────
if [[ ${#CUSTOM_PACKAGES[@]} -gt 0 ]]; then
  PACKAGES=("${CUSTOM_PACKAGES[@]}")
  info "Using custom package list"
else
  # ── Base packages (build order matters for colcon dependency resolution) ──
  read -r -a BASE_PACKAGES <<< "$(get_base_packages)"
  read -r -a ROBOT_PACKAGES <<< "$(get_robot_packages)"

  case "$MODE" in
    robot)
      PACKAGES=("${BASE_PACKAGES[@]}" "${ROBOT_PACKAGES[@]}")
      ;;
    sim)
      PACKAGES=("${BASE_PACKAGES[@]}" rtc_mujoco_sim "${ROBOT_PACKAGES[@]}")
      ;;
    full)
      PACKAGES=("${BASE_PACKAGES[@]}" "${ROBOT_PACKAGES[@]}")
      if [[ -n "$MJ_DIR" && -d "$MJ_DIR" ]]; then
        PACKAGES+=(rtc_mujoco_sim)
      fi
      PACKAGES+=(rtc_digital_twin)
      ;;
  esac
fi

# A misspelled -p is an error before -c deletes anything; colcon only warns.
# --log-base: `colcon list` would otherwise write a log directory.
if [[ ${#CUSTOM_PACKAGES[@]} -gt 0 ]]; then
  if _known="$(cd "$WORKSPACE" && colcon --log-base /dev/null list --names-only 2>/dev/null)" && [[ -n "$_known" ]]; then
    for _pkg in "${PACKAGES[@]}"; do
      grep -qxF -- "$_pkg" <<<"$_known" || error "--packages: no package named '${_pkg}' in ${WORKSPACE}/src"
    done
  else
    warn "Could not list the workspace packages — the names given to --packages are not checked"
  fi
fi

# --no-symlink over a tree built with links: cmake and setuptools keep those links, so the
# result would still need the source tree and build/.
if [[ "$NO_SYMLINK" -eq 1 && "$CLEAN_BUILD" -eq 0 ]]; then
  for _pkg in "${PACKAGES[@]}"; do
    [[ -d "${WORKSPACE}/install/${_pkg}" ]] || continue
    _link="$(install_link_into_sources "${WORKSPACE}/install/${_pkg}" "$_SCRIPT_DIR_BUILD" "${WORKSPACE}/build")"
    [[ -z "$_link" ]] || error "--no-symlink: install/${_pkg} was built with links (${_link}). Rebuild it with -c."
  done
fi

# --no-warn-unused-cli: this script passes ONE argument set to packages that do
# not all use every variable — a package with no C/C++ target never reads the
# compiler launcher, a message-only package never reads mujoco_ROOT — and CMake
# answers each with "Manually-specified variables were not used" on stderr at
# every reconfigure. The leading space is colcon's rule for --cmake-args values
# that look like options.
CMAKE_ARGS=(" --no-warn-unused-cli" "-DCMAKE_BUILD_TYPE=${BUILD_TYPE}")

# ── CMake Python: always the distro interpreter ───────────────────────────────
# A venv Python may lack the numpy headers eigenpy/pinocchio configure needs, and
# ament_cmake parses every package.xml with this interpreter (package_xml_2_cmake.py
# → catkin_pkg, an apt module). Pinned with or without a venv: FindPython searches
# PATH directory by directory, so a python3.X earlier on PATH (e.g. the
# ~/.local/bin/python3.12 that `uv python install` links) wins otherwise.
# append_cmake_python_args (rt_common.sh) also warns when the active venv's base
# is wrong — the build is unaffected, so nothing else would surface it.
append_cmake_python_args \
  || error "CMake Python ${CMAKE_PYTHON} is missing or cannot import catkin_pkg / ament_package (ament_cmake needs both to parse package.xml). Install ROS 2 from apt (python3-catkin-pkg-modules) and source /opt/ros/<distro>/setup.bash."
info "CMake Python: ${CMAKE_PYTHON}"

# ── Source-built dependencies ──────────────────────────────────────────────────
# Every C++ package stops its configure without them (rtc_deps.cmake). Refused here,
# before -c deletes the install tree. Not built from here: it needs the network and
# removes the libraries a running stack has loaded.
for _pkg in "${PACKAGES[@]}"; do
  if grep -qs 'rtc_deps\.cmake' "${_SCRIPT_DIR_BUILD}/${_pkg}/CMakeLists.txt"; then
    _problem="$(deps_stack_problem "${WORKSPACE}/deps/stack" "${_SCRIPT_DIR_BUILD}/deps.repos")"
    [[ -z "$_problem" ]] || error "The source-built dependencies are ${_problem}. Stop any running stack, run ./repo_scripts/scripts/build_deps.sh, then build again."
    break
  fi
done

# ── CPU isolation ─────────────────────────────────────────────────────────────
# A running controller keeps its cores: the build uses what is left.
read -r _isolation _isolated_cpus <<<"$(shield_isolation_method)"
if [[ "$_isolation" != "none" ]]; then
  _free_cpus="$(nproc)"
  warn "CPU isolation is active (${_isolation}: ${_isolated_cpus}) — building on the other ${_free_cpus} CPUs"
  if [[ "$_isolation" == "cset" ]]; then
    info "  To build on all of them: stop the controller, then sudo ./repo_scripts/scripts/cpu_shield.sh off"
    if [[ "$JOBS_SOURCE" != "-j" && "$JOBS_SOURCE" != "RTC_BUILD_JOBS" && "${BUILD_JOBS:-0}" -gt "$_free_cpus" ]]; then
      MAKEFLAGS="$(resolve_build_makeflags "$_free_cpus")"
      BUILD_JOBS="$_free_cpus"
      JOBS_SOURCE="CPUs outside the shield"
    fi
  fi
fi

# ── Build ──────────────────────────────────────────────────────────────────────
info "Building: ${PACKAGES[*]}"
cd "$WORKSPACE"

if [[ "$CLEAN_BUILD" -eq 1 ]]; then
  info "Cleaning previous build artifacts..."
  rm -rf build/ install/ log/
  success "Clean complete"
fi

# ── Tests: not built unless asked ─────────────────────────────────────────────
# More than half the compile time is test code, and a host that only runs the
# software never needs it. BUILD_TESTING is passed on EVERY build, in both
# directions: CMake caches it, so a tree would otherwise keep whatever the last
# explicit build chose. With OFF, `colcon test` reports zero tests for these
# packages — which reads as green — so whatever tests must build with --tests
# first (the Stop hook does).
if [[ "$BUILD_TESTS" == on ]]; then
  CMAKE_ARGS+=("-DBUILD_TESTING=ON")
  info "Tests: built (--tests)"
else
  CMAKE_ARGS+=("-DBUILD_TESTING=OFF")
  info "Tests: NOT built (default) — build with --tests before 'colcon test'"
fi
if [[ -n "$MJ_DIR" && -d "$MJ_DIR" ]]; then
  # -U: find_library / find_path keep the first path they cached, whatever mujoco_ROOT says.
  CMAKE_ARGS+=("-UMUJOCO_LIBRARY" "-UMUJOCO_INCLUDE_DIR" "-Umujoco_DIR" "-Dmujoco_ROOT=${MJ_DIR}")
  info "MuJoCo root path: ${MJ_DIR}"
fi

# ── ccache ────────────────────────────────────────────────────────────────────
# Used when installed unless turned off. Like BUILD_TESTING, the launcher is
# passed on every build — an empty value included — because CMake caches it: a
# tree configured with ccache would keep calling it after --no-ccache, or after
# ccache was uninstalled (and then fail with "ccache: not found"). The absolute
# path is passed so later builds do not depend on PATH.
# (CCACHE_BIN was resolved in the preflight.)
CMAKE_ARGS+=("-DCMAKE_C_COMPILER_LAUNCHER=${CCACHE_BIN}" "-DCMAKE_CXX_COMPILER_LAUNCHER=${CCACHE_BIN}")
if [[ -n "$CCACHE_BIN" ]]; then
  info "ccache: ${CCACHE_BIN}"
else
  info "ccache: not used (${USE_CCACHE})"
fi

# compile_commands.json — clangd / IDE 통합용. 항상 켠다 (오버헤드 무시 가능).
# 빌드 후 merge_compile_commands.py 가 패키지별 산출물을 단일 파일로 머지한다
# (.clangd 의 CompilationDatabase: . 와 일치 — repo-root 에 직접 둔다).
CMAKE_ARGS+=("-DCMAKE_EXPORT_COMPILE_COMMANDS=ON")

# RT tracing (--tracing): compile the rtc:* LTTng UST spans. OFF by default so
# production builds pay zero RT hot-path cost and pull no lttng-ust dependency.
# Passed on every build, both ways: CMake caches it, so a traced tree would stay traced.
TRACING=OFF
if [[ "${ENABLE_TRACING:-0}" -eq 1 ]]; then
  TRACING=ON
  info "RT tracing ENABLED (rtc:* UST spans; needs liblttng-ust-dev)"
fi
CMAKE_ARGS+=("-DRTC_ENABLE_TRACING=${TRACING}")
_mixed=()
for _cache in build/*/CMakeCache.txt; do
  _pkg="$(basename "$(dirname "$_cache")")"
  [[ " ${PACKAGES[*]} " == *" ${_pkg} "* ]] && continue
  if grep -qs '^RTC_ENABLE_TRACING:' "$_cache" && ! grep -q "^RTC_ENABLE_TRACING:[A-Z]*=${TRACING}\$" "$_cache"; then
    _mixed+=("$_pkg")
  fi
done
if [[ ${#_mixed[@]} -gt 0 ]]; then
  warn "Tracing is ${TRACING} for this build but not for: ${_mixed[*]} — their spans will not match. Build them the same way."
fi

COLCON_ARGS=("--packages-select" "${PACKAGES[@]}")

if [[ "$NO_SYMLINK" -eq 0 ]]; then
  COLCON_ARGS+=("--symlink-install")
else
  # .colcon/defaults.yaml turns symlink-install on, and CMake caches it per package.
  export COLCON_DEFAULTS_FILE=/dev/null
  CMAKE_ARGS+=("-DAMENT_CMAKE_SYMLINK_INSTALL=OFF")
fi

# ── Parallelism: one package at a time, N make jobs inside it ─────────────────
# The job count is the only knob (rt_common.sh resolve_build_makeflags). colcon
# adds its own `-j<logical cores> -l<...>` per package unless MAKEFLAGS already
# carries a -j, and N packages × that is what exhausts RAM on a many-core host.
# Splitting the same budget over two packages (2 × j/2) was not measurably
# faster on a clean build and far slower for the single-package rebuilds this
# script mostly does.
# (MAKEFLAGS and BUILD_JOBS were resolved in the preflight.)
COLCON_ARGS+=("--parallel-workers" "1")
JOBS_NOTE=""
if [[ "$JOBS_SOURCE" == "MAKEFLAGS" ]]; then
  # setup_env.sh exports the default into MAKEFLAGS, so "from MAKEFLAGS" is only
  # worth saying when the value is not the one this host would get anyway.
  DEFAULT_JOBS="$(get_default_build_jobs)"
  if [[ "$BUILD_JOBS" == "$DEFAULT_JOBS" ]]; then
    JOBS_SOURCE="default"
  else
    JOBS_NOTE=" — from MAKEFLAGS in your environment; this host's default is -j${DEFAULT_JOBS}"
  fi
fi
info "Parallelism: 1 package at a time, make -j${BUILD_JOBS:-<unlimited>} (${JOBS_SOURCE})${JOBS_NOTE}"

# ── Memory cap: the build may fail, the host may not ──────────────────────────
# The job count sizes the build for the typical TU; this bounds the worst case.
# colcon runs inside a systemd user scope with MemoryMax — by default the
# smaller of 75% of RAM and 90% of what is free right now, plus swap worth 25%
# of RAM; RTC_BUILD_MEM_MAX to set it or turn it off — so crossing the limit
# ends this build instead of the session (rt_common.sh build_mem_scope_prefix).
build_mem_scope_prefix \
  || error "RTC_BUILD_MEM_MAX is not usable (got '${RTC_BUILD_MEM_MAX:-}')"
if [[ -n "$BUILD_MEM_SCOPE_UNIT" ]]; then
  info "Memory cap: $(describe_build_mem_scope) (RTC_BUILD_MEM_MAX; the build is stopped if it needs more)"
elif [[ -n "$BUILD_MEM_SCOPE_MAX" ]]; then
  warn "Memory cap: $(describe_build_mem_scope); building without one"
else
  info "Memory cap: off"
fi

# ONNX Runtime: /opt/onnxruntime 수동 설치 경로 cmake 전파.
# `-DCMAKE_PREFIX_PATH` 로 주면 onnxruntime 을 안 쓰는 패키지에서 "Manually-specified
# variables were not used" 경고가 발생하므로 환경변수로 export 한다 (colcon 이
# 각 패키지에 전파, 사용 안 해도 경고 없음).
# setup_env.sh 가 같은 일을 하지만, 그 뒤에 install.sh 가 처음 설치한 경우에는 이미
# 활성화된 환경에 경로가 없다. 그때만 더한다.
if [[ -d "/opt/onnxruntime" && ":${CMAKE_PREFIX_PATH:-}:" != *":/opt/onnxruntime:"* ]]; then
  export CMAKE_PREFIX_PATH="${CMAKE_PREFIX_PATH:+${CMAKE_PREFIX_PATH}:}/opt/onnxruntime"
fi

COLCON_ARGS+=("--cmake-args" "${CMAKE_ARGS[@]}")

BUILD_RC=0
"${BUILD_MEM_SCOPE_PREFIX[@]}" colcon build "${COLCON_ARGS[@]}" || BUILD_RC=$?
build_mem_scope_end
if [[ "$BUILD_RC" -ne 0 ]]; then
  if [[ "$BUILD_MEM_SCOPE_OOM" -eq 1 ]]; then
    error "Build stopped: it needed more than the memory cap (${BUILD_MEM_SCOPE_MAX} RAM + ${BUILD_MEM_SCOPE_SWAP} swap) at make -j${BUILD_JOBS:-?}. Free memory on this host, lower the job count (./build.sh -j N), or set the cap yourself (RTC_BUILD_MEM_MAX=<size>|off)."
  fi
  error "Build failed!"
fi

# ── 지운 소스 파일의 install 링크 정리 ────────────────────────────────────────
# --symlink-install 은 소스에서 지운 파일의 링크를 남긴다 (rt_common.sh
# prune_dangling_install_links). 방금 빌드한 패키지에서만, 이 repo 를 가리키던
# 끊긴 링크만 지운다.
if [[ "$NO_SYMLINK" -eq 0 ]]; then
  for _pkg in "${PACKAGES[@]}"; do
    while IFS= read -r _pruned; do
      info "Removed a stale install link (its source file is gone): ${_pruned}"
    done < <(prune_dangling_install_links "${WORKSPACE}/install/${_pkg}" "$_SCRIPT_DIR_BUILD")
  done
fi

# 빌드 후 최신 overlay 소싱 (check_rt_setup.sh 등 후속 작업용)
source "${WORKSPACE}/install/setup.bash" || true

# ── compile_commands.json 머지 (clangd / VS Code IntelliSense) ────────────────
# colcon 은 <ws>/build/<pkg>/compile_commands.json 을 패키지별로 생성한다. clangd
# 는 단일 DB 를 기대하므로 merge_compile_commands.py 로 합쳐 repo-root 에 둔다
# (.clangd 의 CompilationDatabase: . 와 매칭). repo-root 에 build/ 디렉토리를
# 만들지 않는 것이 핵심 — colcon build 는 ws-root 에서만 (AGENTS.md §9.1).
# Use _SCRIPT_DIR_BUILD (bootstrap-resolved absolute path to this script's dir);
# `dirname "${BASH_SOURCE[0]}"` here would resolve relative to cwd and silently
# point at ws-root when build.sh is invoked as `./build.sh` from <ws>.
MERGE_SCRIPT="${_SCRIPT_DIR_BUILD}/merge_compile_commands.py"
if [[ -f "$MERGE_SCRIPT" ]]; then
  if python3 "$MERGE_SCRIPT" >/dev/null 2>&1; then
    success "compile_commands.json merged → ${_SCRIPT_DIR_BUILD}/compile_commands.json"
  else
    warn "merge_compile_commands.py failed — clangd may use stale per-package DBs"
  fi
fi

# ── RT Setup Verification ─────────────────────────────────────────────────────
CHECK_SCRIPT="${_SCRIPT_DIR_BUILD}/repo_scripts/scripts/check_rt_setup.sh"

if [[ -f "$CHECK_SCRIPT" ]]; then
  case "$MODE" in
    robot|full)
      echo ""
      info "Verifying RT system configuration..."
      bash "$CHECK_SCRIPT" --summary || true
      ;;
    sim)
      # sim 모드: RT permissions만 간략 체크
      MEMLOCK=$(ulimit -l)
      if [[ "$MEMLOCK" != "unlimited" ]]; then
        echo ""
        warn "Your current memlock limit is $MEMLOCK (not unlimited)."
        warn "Running integrated_rt_controller may fail with RMW load errors due to mlockall()."
        warn "Run: ./install.sh robot --rt, then log out and back in"
        echo ""
      fi
      ;;
  esac
fi

# ── GDB/Debugger Hint ────────────────────────────────────────────────────────
if [[ "$BUILD_TYPE" == "Debug" ]]; then
  echo ""
  echo -e "${CYAN}${BOLD}── VS Code Debugging ───────────────────────────────────${NC}"
  echo "  Debug build complete — ready for GDB debugging in VS Code."
  echo ""
  echo "  Launch debugger : F5 → 'C++: Launch integrated_rt_controller (Debug)'"
  echo "  Attach debugger : F5 → 'C++: Attach to Node (Pick Process)'"
  echo ""
  echo "  If attach fails with 'Operation not permitted', run:"
  echo "    echo 0 | sudo tee /proc/sys/kernel/yama/ptrace_scope"
  echo ""
  echo "  See: docs/vscode-debugging.md"
fi

success "Build complete [mode: $MODE, type: $BUILD_TYPE]"
