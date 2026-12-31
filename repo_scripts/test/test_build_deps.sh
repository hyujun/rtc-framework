#!/bin/bash
# test_build_deps.sh — build_deps.sh 와 rtc_deps.cmake 의 계약: 모든 C++ 패키지가 **한 번에
# 빌드된** 의존성 하나를 쓴다. 어기면 컴파일 · 링크는 되고 실행 중에 깨지므로 (Eigen 정렬이
# 다른 코드의 혼합), 섞일 수 있는 길마다 멈추는지를 고정한다.
#
# build_deps.sh: 소스는 deps.repos 의 tag 를 따라가고 고친 소스는 덮어쓰지 않는다. variant ·
# deps.repos 가 바뀌면 prefix 를 비운다. stamp 는 끝까지 성공했을 때만 있다.
# rtc_deps.cmake: stamp 가 없거나 다른 deps.repos 것이면, 상류 패키지가 다른 variant 면
# configure 를 멈춘다. 옛 트리가 캐시한 *_DIR 을 이긴다.
#
# git 원격은 로컬 디렉토리이고, 의존성을 빌드하는 cmake 는 stub 이다 (받은 인자를 남긴다).
# rtc_deps.cmake 쪽은 실물 cmake 로 컴파일러 없는 프로젝트를 configure 한다.
#
# 실행: ./test_build_deps.sh   (exit 0 = PASS)
set -eu -o pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/assert.sh"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/fake_deps.sh"

TMP="$(mktemp -d)"
trap 'rm -rf -- "$TMP"' EXIT

WS="$TMP/ws"
REPO="$WS/src/repo"
STACK="$WS/deps/stack"
STAMP="$STACK/rtc_deps_stamp.cmake"
STUB="$TMP/bin"
CMAKE_LOG="$TMP/cmake.log"
V3_FLAGS="fpu avx avx2 bmi1 bmi2 f16c fma abm movbe"

mkdir -p "$REPO/repo_scripts/scripts" "$STUB"
ln -s "$REPO_DIR/repo_scripts/scripts/lib" "$REPO/repo_scripts/scripts/lib"
ln -s "$REPO_DIR/repo_scripts/scripts/build_deps.sh" "$REPO/repo_scripts/scripts/build_deps.sh"
cp -r "$REPO_DIR/repo_scripts/cmake" "$REPO/repo_scripts/cmake"
make_fake_deps "$TMP/home" "$TMP/remotes" "$REPO/deps.repos"
# 실물처럼 CPU 마다 한 줄이고 파이프 버퍼 (64 KB) 보다 크다 — 첫 줄만 읽고 닫는 파이프는
# 여기서 SIGPIPE 로 죽는다.
for _ in {1..2000}; do printf 'flags\t\t: %s\n' "$V3_FLAGS"; done >"$TMP/cpu_v3"
printf 'flags\t\t: %s\n' "${V3_FLAGS/ avx2/}" >"$TMP/cpu_old"

# cmake stub: `--install <bld>` 는 그 dep 의 CMake 패키지 dir 을 prefix 에 만든다.
# STUB_FAIL=<dep> 이면 그 dep 의 빌드가 실패한다.
cat >"$STUB/cmake" <<EOF
#!/bin/bash
echo "cmake \$*" >>"$CMAKE_LOG"
if [[ "\$1" == --build && "\$(basename "\$2")" == "\${STUB_FAIL:-}" ]]; then exit 7; fi
if [[ "\$1" == --install ]]; then
  n="\$(basename "\$2")"
  [[ "\$n" == mimalloc ]] && n=mimalloc-2.1
  mkdir -p "$STACK/lib/cmake/\$n"
fi
EOF
chmod +x "$STUB/cmake"

run_deps() {  # [VAR=value ...] -- [인자 ...]; rc 를 출력
  local -a envs=()
  local rc=0
  while [[ "$1" != "--" ]]; do envs+=("$1"); shift; done
  shift
  rm -f "$CMAKE_LOG"
  env -i PATH="$STUB:/usr/bin:/bin" HOME="$TMP/home" ROS_DISTRO=test RTC_BUILD_JOBS=1 \
    RTC_BUILD_MEM_MAX=off RTC_PROC_CPUINFO="$TMP/cpu_v3" "${envs[@]}" \
    bash "$REPO/repo_scripts/scripts/build_deps.sh" "$@" >"$TMP/deps.out" 2>&1 || rc=$?
  echo "$rc"
}
variant_of_stamp() { sed -n 's/^set(RTC_DEPS_VARIANT "\(.*\)")$/\1/p' "$STAMP"; }
exists() { if [[ -e "$1" ]]; then echo yes; else echo no; fi; }
out_has() { if grep -qF -- "$1" "$TMP/deps.out"; then echo yes; else echo no; fi; }

# ── build_deps.sh ───────────────────────────────────────────────────────────
test_sources_follow_deps_repos() {
  expect_eq "fresh: rc" 0 "$(run_deps --)"
  expect_eq "coal at v1" "coal v1" "$(cat "$WS/deps/src/coal/VERSION")"
  expect_eq "cmake submodule fetched" "jrl v1" "$(cat "$WS/deps/src/coal/cmake/VERSION")"

  # 버전을 올리면 이미 있는 checkout 도 따라간다 (전에는 있는 소스를 그대로 썼다).
  fake_dep_release "$TMP/remotes" coal v2
  sed -i '/^  coal:/,/version/ s/version: v1/version: v2/' "$REPO/deps.repos"
  expect_eq "bump: rc" 0 "$(run_deps --)"
  expect_eq "coal at v2" "coal v2" "$(cat "$WS/deps/src/coal/VERSION")"
  expect_eq "others stay" "fmt v1" "$(cat "$WS/deps/src/fmt/VERSION")"
}

test_edited_source_is_refused_not_overwritten() {
  echo mine >"$WS/deps/src/fmt/VERSION"
  expect_eq "edited source: rc" 1 "$(run_deps --)"
  expect_eq "says which" yes "$(out_has "deps/src/fmt has local changes")"
  expect_eq "edit kept" mine "$(cat "$WS/deps/src/fmt/VERSION")"
  expect_eq "nothing built" no "$(exists "$CMAKE_LOG")"
  fake_git -C "$WS/deps/src/fmt" checkout -q -- VERSION
}

test_stamp_exists_only_after_a_complete_build() {
  expect_eq "rc" 0 "$(run_deps --)"
  expect_eq "stamp written" yes "$(exists "$STAMP")"
  expect_eq "failed build: rc" 7 "$(run_deps STUB_FAIL=pinocchio --)"
  expect_eq "no stamp after a failure" no "$(exists "$STAMP")"
  expect_eq "rebuild: rc" 0 "$(run_deps --)"
  expect_eq "stamp back" yes "$(exists "$STAMP")"
}

test_same_request_keeps_the_prefix_and_another_empties_it() {
  expect_eq "rc" 0 "$(run_deps -- --variant base)"
  touch "$STACK/leftover"
  expect_eq "rc" 0 "$(run_deps --)"
  expect_eq "same request keeps the prefix" yes "$(exists "$STACK/leftover")"
  expect_eq "rc" 0 "$(run_deps -- --variant avx2)"
  expect_eq "another variant empties it" no "$(exists "$STACK/leftover")"
  expect_eq "stamp names it" avx2 "$(variant_of_stamp)"
  touch "$STACK/leftover"
  echo "# touched" >>"$REPO/deps.repos"
  expect_eq "rc" 0 "$(run_deps --)"
  expect_eq "another deps.repos empties it" no "$(exists "$STACK/leftover")"
  expect_eq "the chosen variant is remembered" avx2 "$(variant_of_stamp)"
}

test_variant_reaches_every_dependency() {
  expect_eq "rc" 0 "$(run_deps -- --variant avx2)"
  # 다섯 dep 모두 같은 옵션이어야 한다 — 하나라도 빠지면 그것이 혼합이다.
  expect_eq "five configured with the flags" 5 \
    "$(grep -c -- "^cmake -S .* -DCMAKE_CXX_FLAGS=-march=x86-64-v3 -mno-fma -ffp-contract=off " "$CMAKE_LOG")"
  expect_eq "three carry the variant in their names" 3 \
    "$(grep -c -- "-DCMAKE_RELEASE_POSTFIX=_rtc_avx2" "$CMAKE_LOG")"
  expect_eq "rc" 0 "$(run_deps -- --variant base)"
  expect_eq "base clears cached flags" 5 "$(grep -c -- " -DCMAKE_CXX_FLAGS= " "$CMAKE_LOG")"
}

test_bad_variant_or_cpu_is_refused_before_anything_changes() {
  expect_eq "rc" 0 "$(run_deps -- --variant base)"
  expect_eq "unknown variant" 1 "$(run_deps -- --variant avx512)"
  expect_eq "CPU without AVX2" 1 "$(run_deps RTC_PROC_CPUINFO="$TMP/cpu_old" -- --variant avx2)"
  expect_eq "says what to run" yes "$(out_has "--variant base")"
  expect_eq "prefix untouched" base "$(variant_of_stamp)"
  expect_eq "choice untouched" base "$(cat "$WS/deps/variant")"
  # 전에 고른 avx2 도 고른 것이다 — 조용히 base 로 바꾸지 않는다.
  expect_eq "rc" 0 "$(run_deps -- --variant avx2)"
  expect_eq "remembered avx2, CPU without it" 1 "$(run_deps RTC_PROC_CPUINFO="$TMP/cpu_old" --)"
  expect_eq "prefix still avx2" avx2 "$(variant_of_stamp)"
}

test_default_variant_is_the_hosts() {
  rm -f "$WS/deps/variant"
  expect_eq "x86_64: rc" 0 "$(run_deps RTC_HOST_ARCH=x86_64 --)"
  expect_eq "x86_64" avx2 "$(variant_of_stamp)"
  expect_eq "aarch64: rc" 0 "$(run_deps RTC_HOST_ARCH=aarch64 --)"
  expect_eq "aarch64" base "$(variant_of_stamp)"
  # AVX2 가 없는 CPU 에서도 인자 없는 실행 (install.sh 가 부르는 형태) 은 빌드된다.
  expect_eq "x86_64 without AVX2: rc" 0 \
    "$(run_deps RTC_HOST_ARCH=x86_64 RTC_PROC_CPUINFO="$TMP/cpu_old" --)"
  expect_eq "x86_64 without AVX2" base "$(variant_of_stamp)"
  expect_eq "says why it is not avx2" yes "$(out_has "no 'avx2'")"
  # 기본값은 고른 것이 아니다 — 남기면 기본값이 바뀌어도 이 호스트는 따라오지 않는다.
  expect_eq "a default is not remembered" no "$(exists "$WS/deps/variant")"
}

# ── rtc_deps.cmake ──────────────────────────────────────────────────────────
make_package() {  # <이름> [상류 패키지]
  local dir="$REPO/$1"
  mkdir -p "$dir"
  cat >"$dir/CMakeLists.txt" <<EOF
cmake_minimum_required(VERSION 3.16)
project($1 LANGUAGES NONE)
include("\${CMAKE_CURRENT_SOURCE_DIR}/../repo_scripts/cmake/rtc_deps.cmake")
${2:+find_package($2 REQUIRED)}
file(WRITE "\${CMAKE_BINARY_DIR}/${1}Config.cmake" "")
install(FILES "\${CMAKE_BINARY_DIR}/${1}Config.cmake" DESTINATION share/$1/cmake)
message(STATUS "pinocchio_DIR=\${pinocchio_DIR}")
get_directory_property(o COMPILE_OPTIONS)
message(STATUS "options=\${o}")
EOF
}
configure() {  # <패키지> [인자 ...]; rc 를 출력, 로그는 $TMP/deps.out
  local pkg="$1" rc=0
  shift
  /usr/bin/env cmake -S "$REPO/$pkg" -B "$TMP/build/$pkg" -DCMAKE_INSTALL_PREFIX="$TMP/install/$pkg" \
    -DCMAKE_PREFIX_PATH="$TMP/install/up" "$@" >"$TMP/deps.out" 2>&1 || rc=$?
  echo "$rc"
}

test_cmake_uses_the_prefix_over_what_an_older_tree_cached() {
  expect_eq "rc" 0 "$(run_deps -- --variant avx2)"
  make_package up
  expect_eq "configure" 0 "$(configure up -Dpinocchio_DIR=/opt/ros/jazzy/lib/cmake/pinocchio)"
  expect_eq "pinocchio_DIR" yes "$(out_has "pinocchio_DIR=$STACK/lib/cmake/pinocchio")"
  expect_eq "the variant's flags" yes \
    "$(out_has "options=-march=x86-64-v3;-mno-fma;-ffp-contract=off;")"
}

test_cmake_refuses_a_missing_or_foreign_prefix() {
  expect_eq "rc" 0 "$(run_deps --)"
  mv "$STAMP" "$TMP/stamp"
  expect_eq "no stamp" 1 "$(configure up)"
  expect_eq "says what to run" yes "$(out_has build_deps.sh)"
  mv "$TMP/stamp" "$STAMP"
  cp "$REPO/deps.repos" "$TMP/deps.repos"
  echo "# touched again" >>"$REPO/deps.repos"
  expect_eq "another deps.repos" 1 "$(configure up)"
  cp "$TMP/deps.repos" "$REPO/deps.repos"
  expect_eq "back to normal" 0 "$(configure up)"
}

test_cmake_refuses_an_upstream_of_another_variant() {
  make_package down up
  expect_eq "rc" 0 "$(run_deps -- --variant avx2)"
  expect_eq "up" 0 "$(configure up)"
  cmake --install "$TMP/build/up" >/dev/null
  expect_eq "same variant" 0 "$(configure down)"
  expect_eq "rc" 0 "$(run_deps -- --variant base)"
  expect_eq "up is still avx2" 1 "$(configure down)"
  expect_eq "names it" yes "$(out_has "up (avx2)")"
  expect_eq "up" 0 "$(configure up)"
  # cmake --install 은 mtime 이 같은 초인 파일을 다시 복사하지 않는다.
  rm -rf -- "$TMP/install/up"
  cmake --install "$TMP/build/up" >/dev/null
  expect_eq "up rebuilt" 0 "$(configure down)"
}

test_units_of_different_alignment_do_not_link() {
  # 표식은 폭이 같으면 몇 개든 링크되고 다르면 거부된다. 벡터 폭을 켜고 끌 수 있는
  # x86_64 에서만 두 값을 만들 수 있다.
  [[ "$(uname -m)" == x86_64 ]] || return 0
  local dir="$REPO/abi" rc=0
  mkdir -p "$dir"
  cat >"$dir/CMakeLists.txt" <<'EOF'
cmake_minimum_required(VERSION 3.16)
project(abi LANGUAGES CXX)
include("${CMAKE_CURRENT_SOURCE_DIR}/../repo_scripts/cmake/rtc_deps.cmake")
file(WRITE ${CMAKE_BINARY_DIR}/f.cpp "int f() { return 0; }\n")
file(WRITE ${CMAKE_BINARY_DIR}/m.cpp "int f(); int main() { return f(); }\n")
add_library(f STATIC ${CMAKE_BINARY_DIR}/f.cpp)
target_compile_options(f PRIVATE ${F_OPTIONS})
add_executable(m ${CMAKE_BINARY_DIR}/m.cpp)
target_link_libraries(m f)
EOF
  expect_eq "rc" 0 "$(run_deps -- --variant avx2)"
  expect_eq "configure" 0 "$(configure abi)"
  cmake --build "$TMP/build/abi" >"$TMP/deps.out" 2>&1 || rc=$?
  expect_eq "one alignment links" 0 "$rc"
  expect_eq "configure" 0 "$(configure abi -DF_OPTIONS=-mno-avx)"
  rc=0
  cmake --build "$TMP/build/abi" >"$TMP/deps.out" 2>&1 || rc=$?
  if [[ "$rc" -ne 0 ]]; then pass; else fail "[two alignments] linked"; fi
  expect_eq "the linker names the reason" yes "$(out_has rtc_eigen_abi_align)"
}

test_the_overlay_alone_reaches_the_prefix() {
  # launch 는 mimalloc 을 이름만으로 LD_PRELOAD 한다 — setup_env.sh 없이 install/setup.bash
  # 만 source 한 셸에서도 찾아야 한다. ament 가 있는 셸 (colcon test) 에서만 잴 수 있다.
  [[ -n "${AMENT_PREFIX_PATH:-}" ]] || return 0
  local prefix="$TMP/install/repo_scripts" env_dir want got
  want="$(cd "$REPO_DIR/../.." && pwd)/deps/stack/lib"
  env_dir="$prefix/share/repo_scripts/environment"
  cmake -S "$REPO_DIR/repo_scripts" -B "$TMP/build/repo_scripts" -DBUILD_TESTING=OFF \
    -DCMAKE_INSTALL_PREFIX="$prefix" >"$TMP/deps.out" 2>&1
  cmake --install "$TMP/build/repo_scripts" >/dev/null
  # colcon 은 .dsv 를, ament 의 local_setup 은 .sh 를 읽는다.
  expect_eq "dsv" "prepend-non-duplicate;LD_LIBRARY_PATH;$want" "$(cat "$env_dir/deps_library_path.dsv")"
  # shellcheck disable=SC2016  # 자식 bash 가 펼친다
  got="$(env -i PATH=/usr/bin:/bin bash -c 'source "$1/share/repo_scripts/local_setup.bash"; echo "$LD_LIBRARY_PATH"' _ "$prefix")"
  expect_eq "local_setup" "$want" "$got"
}

test_every_cxx_package_goes_through_it() {
  # include 를 빠뜨린 새 패키지는 배포판의 pinocchio 를 다른 정렬로 섞는다.
  local f line count=0
  for f in "$REPO_DIR"/*/CMakeLists.txt; do
    grep -Eq '^[[:space:]]*(ament_)?(add_library|add_executable|ament_auto_add_library)\(' "$f" || continue
    count=$((count + 1))
    line="$(grep -E '^(find_package|include)\(' "$f" | head -n1)"
    case "$line" in
      *repo_scripts/cmake/rtc_deps.cmake*) pass ;;
      *) fail "[${f#"$REPO_DIR"/}] does not include rtc_deps.cmake before its first find_package" ;;
    esac
  done
  if (( count >= 10 )); then pass; else fail "[every package] only $count found"; fi
}

test_sources_follow_deps_repos
test_edited_source_is_refused_not_overwritten
test_stamp_exists_only_after_a_complete_build
test_same_request_keeps_the_prefix_and_another_empties_it
test_variant_reaches_every_dependency
test_bad_variant_or_cpu_is_refused_before_anything_changes
test_default_variant_is_the_hosts
test_cmake_uses_the_prefix_over_what_an_older_tree_cached
test_cmake_refuses_a_missing_or_foreign_prefix
test_cmake_refuses_an_upstream_of_another_variant
test_units_of_different_alignment_do_not_link
test_the_overlay_alone_reaches_the_prefix
test_every_cxx_package_goes_through_it

summary_and_exit test_build_deps.sh
