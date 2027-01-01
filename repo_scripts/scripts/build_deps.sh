#!/usr/bin/env bash
# build_deps.sh — deps.repos 의 다섯 라이브러리를 deps/stack/ 로 소스 빌드.
#
#   build_deps.sh [--variant base|avx2]
#
# 순서: fmt → mimalloc → coal → pinocchio → aligator.
#
# 왜 coal · pinocchio 까지인가: 이들과 aligator · 워크스페이스는 Eigen 객체를 주고받으므로
# 같은 컴파일 옵션으로 빌드해야 한다 (AVX 는 Eigen 고정 크기 타입의 정렬을 16 → 32 로
# 바꾼다). ROS 배포판의 coal · pinocchio 는 Python binding 이 쓰므로 그대로 깔려 있다 —
# 그래서 여기서 만든 것은 파일 이름과 SONAME 에 `_rtc_<variant>` 를 달아, 이름이 같아서
# 다른 쪽이 load 되는 일을 막는다.
#
# variant: 컴파일 옵션의 이름 (아래 표). 기본값은 CPU 가 x86-64-v3 를 지원하면 avx2, 아니면
# base 다. 직접 고른 값은 deps/variant 에 남아 다음 실행에도 쓴다.
#
# 산출물: deps/stack/{lib,include,...} 와 마지막에 쓰는 rtc_deps_stamp.cmake. 패키지는
# repo_scripts/cmake/rtc_deps.cmake 로 그 stamp 를 읽어 같은 옵션으로 빌드하고, stamp 가
# 없으면 (빌드 중 · 실패) configure 를 멈춘다.

set -eo pipefail

# 위치: src/rtc-framework/repo_scripts/scripts/build_deps.sh → 4 up = <rtc_ws>
_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "${_SCRIPT_DIR}/../../../.." && pwd)"
REPO="$(cd "${_SCRIPT_DIR}/../.." && pwd)"
DEPS_PREFIX="${WS}/deps/stack"
STAMP="${DEPS_PREFIX}/rtc_deps_stamp.cmake"

# ── ROS 소싱 (eigenpy 등 나머지 의존성의 CMAKE_PREFIX_PATH 용) ──────
# NOTE: /opt/ros/*/setup.bash references unbound vars, so we don't use `set -u`.
if [[ -z "${ROS_DISTRO:-}" ]]; then
  # shellcheck source=/dev/null
  [[ ! -f /opt/ros/jazzy/setup.bash ]] || source /opt/ros/jazzy/setup.bash
fi

if [[ -z "${ROS_DISTRO:-}" ]]; then
  echo "ERROR: ROS 2 not found. Install ROS 2 Jazzy first:" >&2
  echo "       ./install.sh --skip-build  # apt deps + ROS auto-install only" >&2
  exit 1
fi

# make job 수 — build.sh 와 같은 knob (lib/rt_common.sh resolve_build_makeflags):
# PARALLEL_JOBS (이 스크립트의 기존 변수) > RTC_BUILD_JOBS > MAKEFLAGS 의 -j >
# min(물리 코어, RAM/4GB). aligator 의 TU 는 워크스페이스에서 가장 무거운 축에
# 들므로 nproc 을 그대로 쓰면 코어 많은 호스트의 RAM 이 여기서 먼저 바닥난다.
# shellcheck source=lib/rt_common.sh
source "${_SCRIPT_DIR}/lib/rt_common.sh"
_mf="$(resolve_build_makeflags "${PARALLEL_JOBS:-}")" || {
  echo "ERROR: PARALLEL_JOBS / RTC_BUILD_JOBS must be a positive integer" \
    "(got '${PARALLEL_JOBS:-${RTC_BUILD_JOBS:-}}')" >&2
  exit 1
}
PARALLEL_JOBS="$(makeflags_get_jobs "$_mf")"
PARALLEL_JOBS="${PARALLEL_JOBS:-$(get_default_build_jobs)}"
unset _mf
# 메모리 상한 표기는 첫 dep 을 빌드하기 전에 확인한다 (rt_common.sh get_build_mem_max).
get_build_mem_max >/dev/null || {
  echo "ERROR: RTC_BUILD_MEM_MAX must be a size like 24G / 20000M / 60% (at least 64M), or 'off'" \
    "(got '${RTC_BUILD_MEM_MAX:-}')" >&2
  exit 1
}

log() { printf '\n\033[1;34m▶ %s\033[0m\n' "$*"; }

# ── variant ──────────────────────────────────────────────────────────────────
mkdir -p "${WS}/deps/src"
VARIANT=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --variant)
      VARIANT="${2:-}"
      [[ -n "$VARIANT" ]] || { echo "ERROR: --variant needs a value (base | avx2)" >&2; exit 1; }
      shift 2
      ;;
    -h | --help) echo "Usage: $0 [--variant base|avx2]"; exit 0 ;;
    *) echo "ERROR: unknown argument '$1' (usage: $0 [--variant base|avx2])" >&2; exit 1 ;;
  esac
done
# x86-64-v3 에 필요한데 이 CPU 에 없는 첫 flag. 다 있으면 아무것도 쓰지 않는다.
missing_v3_flag() {
  local cpu f
  cpu=" $(awk -F: '/^flags/ { print $2; exit }' "${RTC_PROC_CPUINFO:-/proc/cpuinfo}") "
  for f in avx avx2 bmi1 bmi2 f16c fma abm movbe; do
    if [[ "$cpu" != *" $f "* ]]; then echo "$f"; return; fi
  done
}

_chosen="$VARIANT"
[[ -z "$VARIANT" && -f "${WS}/deps/variant" ]] && VARIANT="$(<"${WS}/deps/variant")"
if [[ -z "$VARIANT" ]]; then
  VARIANT=base
  if [[ "${RTC_HOST_ARCH:-$(uname -m)}" == x86_64 ]]; then
    _missing="$(missing_v3_flag)"
    if [[ -z "$_missing" ]]; then
      VARIANT=avx2
    else
      echo "NOTE: this CPU does not support x86-64-v3 (no '$_missing') — building the 'base' variant"
    fi
  fi
fi

case "$VARIANT" in
  base) CXX_ISA_FLAGS="" LINK_ISA_FLAGS="" ;;
  avx2)
    # FMA 는 뺀다: Eigen 이 대입의 앞부분은 scalar 로, 나머지는 packet 으로 계산하고 그
    # 경계가 결과 버퍼의 주소로 갈려, packet 쪽만 융합되면 같은 문제의 답이 실행마다 달라진다.
    CXX_ISA_FLAGS="-march=x86-64-v3 -mno-fma -ffp-contract=off"
    # 이 CPU 수준이 없는 호스트에서는 loader 가 SIGILL 대신 이유를 말하고 멈춘다.
    LINK_ISA_FLAGS="-Wl,-z,x86-64-v3"
    _missing="$(missing_v3_flag)"
    if [[ -n "$_missing" ]]; then
      echo "ERROR: this CPU does not support x86-64-v3 (no '$_missing') — use: $0 --variant base" >&2
      exit 1
    fi
    ;;
  *) echo "ERROR: unknown variant '$VARIANT' (base | avx2)" >&2; exit 1 ;;
esac
if [[ -n "$_chosen" ]]; then echo "$_chosen" >"${WS}/deps/variant"; fi
SUFFIX="_rtc_${VARIANT}"

stamp_text() {
  printf 'set(RTC_DEPS_VARIANT "%s")\n' "$VARIANT"
  printf 'set(RTC_DEPS_CXX_FLAGS "%s")\n' "$CXX_ISA_FLAGS"
  printf 'set(RTC_DEPS_LINK_FLAGS "%s")\n' "$LINK_ISA_FLAGS"
  printf 'set(RTC_DEPS_REPOS_SHA256 "%s")\n' "$(sha256sum "${REPO}/deps.repos" | cut -d' ' -f1)"
}

# ── 소스 ─────────────────────────────────────────────────────────────────────
# COLCON_IGNORE: deps/ 안의 package.xml 을 colcon 이 워크스페이스 패키지로 줍지 않게 한다.
touch "${WS}/deps/COLCON_IGNORE"

# deps/src/<name> 을 deps.repos 의 버전에 맞춘다. 고친 소스는 덮어쓰지 않고 멈춘다.
sync_source() {
  local name="$1" src="${WS}/deps/src/$1" url version
  url="$(deps_repo_field "${REPO}/deps.repos" "$name" url)"
  version="$(deps_repo_field "${REPO}/deps.repos" "$name" version)"
  if [[ -z "$url" || -z "$version" ]]; then
    echo "ERROR: $name has no url/version in ${REPO}/deps.repos" >&2
    exit 1
  fi
  if [[ ! -e "$src/.git" ]]; then
    if [[ -d "$src" ]] && ! rmdir "$src" 2>/dev/null; then
      echo "ERROR: $src is not empty and not a git checkout — move it away" >&2
      exit 1
    fi
    log "Fetching $name $version"
    git init -q "$src"
  fi
  if [[ -n "$(git -C "$src" status --porcelain --untracked-files=no --ignore-submodules=all)" ]]; then
    echo "ERROR: $src has local changes — commit them elsewhere or discard them first" >&2
    exit 1
  fi
  if ! git -C "$src" rev-parse -q --verify "refs/tags/${version}^{commit}" >/dev/null; then
    git -C "$src" fetch -q --depth 1 "$url" "refs/tags/${version}:refs/tags/${version}"
  fi
  if [[ "$(git -C "$src" rev-parse -q --verify HEAD || true)" != \
    "$(git -C "$src" rev-parse "refs/tags/${version}^{commit}")" ]]; then
    git -C "$src" checkout -q --detach "refs/tags/${version}"
  fi
  # jrl-cmakemodules 만 빌드에 쓰인다 — 예제 모델 · 문서 submodule 은 받지 않는다.
  if [[ -f "$src/.gitmodules" ]]; then
    git -C "$src" submodule update -q --init --depth 1 cmake
  fi
}

DEPS=(fmt mimalloc coal pinocchio aligator)
for _dep in "${DEPS[@]}"; do sync_source "$_dep"; done

# 다른 variant · 다른 버전의 산출물과 섞이지 않게 비우고 시작한다. 끝날 때까지 stamp 는
# 없다 — 중간에 멈춘 prefix 로는 어느 패키지도 configure 되지 않는다.
if [[ ! -f "$STAMP" || "$(<"$STAMP")" != "$(stamp_text)" ]]; then
  rm -rf -- "$DEPS_PREFIX"
fi
rm -f -- "$STAMP"

build_one() {
  local name="$1"; shift
  local src="${WS}/deps/src/${name}"
  local bld="${WS}/deps/build/${VARIANT}/${name}"
  log "Configuring $name"
  # 여기나 아래 build_one 호출의 cmake 인자를 바꾸면 deps.repos 도 고친다 (주석 한 줄이라도).
  # 패키지 빌드는 deps.repos 의 hash 로만 stack 이 낡았는지 안다 (rtc_deps_stamp.cmake).
  cmake -S "$src" -B "$bld" \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX="$DEPS_PREFIX" \
        -DCMAKE_INSTALL_LIBDIR=lib \
        -DCMAKE_PREFIX_PATH="$DEPS_PREFIX" \
        -DCMAKE_INSTALL_RPATH="\$ORIGIN;${DEPS_PREFIX}/lib" \
        -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON \
        -DBUILD_SHARED_LIBS=ON \
        -DCMAKE_C_FLAGS="$CXX_ISA_FLAGS" \
        -DCMAKE_CXX_FLAGS="$CXX_ISA_FLAGS" \
        -DCMAKE_SHARED_LINKER_FLAGS="$LINK_ISA_FLAGS" \
        "$@"
  # build.sh 와 같은 상한 안에서 빌드한다 — 한도를 넘으면 이 빌드만 끝난다.
  build_mem_scope_prefix
  local rc=0
  log "Building $name (-j${PARALLEL_JOBS}, memory cap: $(describe_build_mem_scope))"
  "${BUILD_MEM_SCOPE_PREFIX[@]}" cmake --build "$bld" --parallel "$PARALLEL_JOBS" || rc=$?
  build_mem_scope_end
  if [[ "$rc" -ne 0 ]]; then
    if [[ "$BUILD_MEM_SCOPE_OOM" -eq 1 ]]; then
      echo "ERROR: $name build stopped: it needed more than the memory cap" \
        "(${BUILD_MEM_SCOPE_MAX} RAM + ${BUILD_MEM_SCOPE_SWAP} swap) at -j${PARALLEL_JOBS}." \
        "Free memory, lower RTC_BUILD_JOBS, or set RTC_BUILD_MEM_MAX (<size>|off)." >&2
    fi
    exit "$rc"
  fi
  log "Installing $name → $DEPS_PREFIX"
  cmake --install "$bld"
}

build_one fmt \
  -DFMT_TEST=OFF \
  -DFMT_DOC=OFF

build_one mimalloc \
  -DMI_BUILD_TESTS=OFF \
  -DMI_BUILD_OBJECT=OFF

# jrl-cmakemodules 를 쓰는 셋의 공통 옵션. 서로를 *_DIR 로 직접 가리킨다 — 검색에 맡기면
# ROS 배포판의 coal · pinocchio 를 잡을 수 있다.
JRL_ARGS=(
  -DBUILD_TESTING=OFF
  -DBUILD_PYTHON_INTERFACE=OFF
  -DBUILD_DOCUMENTATION=OFF
  -DINSTALL_DOCUMENTATION=OFF
  -DBUILD_EXAMPLES=OFF
  -DCMAKE_RELEASE_POSTFIX="$SUFFIX"
)

build_one coal "${JRL_ARGS[@]}" \
  -DPKGCONFIG_POSTFIX="$SUFFIX"

build_one pinocchio "${JRL_ARGS[@]}" \
  -DBUILD_BENCHMARK=OFF \
  -DBUILD_UTILS=OFF \
  -DBUILD_WITH_COLLISION_SUPPORT=ON \
  -DBUILD_WITH_URDF_SUPPORT=ON \
  -Dcoal_DIR="${DEPS_PREFIX}/lib/cmake/coal"

build_one aligator "${JRL_ARGS[@]}" \
  -DBUILD_BENCHMARKS=OFF \
  -DBUILD_WITH_PINOCCHIO_SUPPORT=ON \
  -Dcoal_DIR="${DEPS_PREFIX}/lib/cmake/coal" \
  -Dpinocchio_DIR="${DEPS_PREFIX}/lib/cmake/pinocchio" \
  -Dfmt_DIR="${DEPS_PREFIX}/lib/cmake/fmt"

mkdir -p "$DEPS_PREFIX"
stamp_text >"${STAMP}.tmp"
mv -- "${STAMP}.tmp" "$STAMP"

log "All deps built (${VARIANT}): $DEPS_PREFIX"
if [[ -d "${WS}/deps/install" ]]; then
  echo "  ${WS}/deps/install is the previous prefix; nothing uses it any more."
fi
