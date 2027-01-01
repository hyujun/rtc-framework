#!/bin/bash
# test_install_cli.sh — install.sh 의 계약 (파일 헤더의 "Contract").
#
# 잡는 회귀: 단계가 실패했는데 "Complete" 와 exit 0 으로 끝난다 / 한 단계의 실패가 뒤
# 단계를 막는다 / verify 가 무언가를 설치한다 / 함께 쓸 수 없는 옵션이 조용히 무시된다 /
# sudo 로 돌려 deps · build 가 root 소유가 된다 / 빌드가 실패했는데 RT 설정을 시작한다.
#
# 격리: 임시 가짜 워크스페이스 (<tmp>/ws/src/repo) 에서 돈다 — install.sh 와 lib 은 실물의
# symlink, build.sh 와 시스템을 바꾸는 명령은 stub 이다. stub sudo 는 받은 줄만 남기고
# 실행하지 않는다 (shield 사본을 만드는 파일 명령만 임시 디렉토리에서 실행한다). 의존성 설치 단계 (apt · uv · MuJoCo) 는 여기서 돌리지 않는다.
#
# 실행: ./test_install_cli.sh   (exit 0 = PASS)
set -eu -o pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="${RTC_TEST_REPO:-$(cd "${SCRIPT_DIR}/../.." && pwd)}"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/assert.sh"

TMP="$(mktemp -d)"
trap 'rm -rf -- "$TMP"' EXIT
WS="$TMP/ws" REPO="$TMP/ws/src/repo" BIN="$TMP/bin" LOG="$TMP/cmd.log" OUT="$TMP/out"
mkdir -p "$REPO/repo_scripts/scripts" "$BIN" "$WS/deps/stack" "$TMP/root/etc/"{sudoers.d,security}
touch "$TMP/root/etc/security/limits.conf"
ln -s "$REPO_DIR/install.sh" "$REPO/install.sh"
ln -s "$REPO_DIR/repo_scripts/scripts/lib" "$REPO/repo_scripts/scripts/lib"
ln -s "$REPO_DIR/repo_scripts/scripts/setup_env.sh" "$REPO/repo_scripts/scripts/setup_env.sh"
ln -s "$REPO_DIR/repo_scripts/scripts/cpu_shield.sh" "$REPO/repo_scripts/scripts/cpu_shield.sh"
for s in setup_grub_rt setup_irq_affinity setup_udp_optimization setup_nvidia_rt setup_cpu_governor; do
  echo 'exit 99' >"$REPO/repo_scripts/scripts/$s.sh"
done
# 버전이 모두 1 인 deps.repos.
{
  echo "repositories:"
  for d in fmt mimalloc coal pinocchio aligator; do
    printf '  %s:\n    type: git\n    url: https://example.invalid/%s\n    version: v1.0.0\n' "$d" "$d"
  done
} >"$REPO/deps.repos"

# sudo: 받은 줄을 남긴다. SUDO_FAIL (정규식) 에 맞으면 1.
cat >"$BIN/sudo" <<'STUB'
#!/bin/bash
echo "sudo $*" >>"$LOG"
[[ "$1" != tee ]] || cat >/dev/null
[[ -z "${SUDO_FAIL:-}" || ! "$*" =~ $SUDO_FAIL ]] || exit 1
# cpu_shield.sh 의 사본은 설치 뒤 읽어서 확인하므로 실제로 만든다 (소유자 지정만 뺀다).
if [[ "$1" =~ ^(install|mv|rm|rmdir)$ ]]; then
  args=()
  while (($#)); do
    case "$1" in -o | -g) shift 2 ;; *) args+=("$1"); shift ;; esac
  done
  exec "${args[@]}"
fi
STUB
for c in apt-get wget uv rosdep dpkg; do
  printf '#!/bin/bash\necho "%s $*" >>"$LOG"\nexit 1\n' "$c" >"$BIN/$c"
done
printf '#!/bin/bash\nexit 0\n' | tee "$BIN/cset" "$BIN/ros2" "$BIN/lspci" >/dev/null
# build.sh: 성공하면 진짜처럼 install/<pkg> 를 만든다.
cat >"$REPO/build.sh" <<'STUB'
echo "build.sh $*" >>"$LOG"
[[ "${BUILD_RC:-0}" == 0 ]] || exit "$BUILD_RC"
mkdir -p "$WS_DIR/install/pkg_a"; touch "$WS_DIR/install/setup.bash"
STUB
chmod +x "$BIN"/*

# run [VAR=value ...] -- <install.sh 인자> → rc
run() {
  local -a envs=()
  while [[ "$1" != "--" ]]; do envs+=("$1"); shift; done
  shift
  local rc=0
  : >"$LOG"
  env -i PATH="$BIN:/usr/bin:/bin" HOME="$TMP" LOG="$LOG" WS_DIR="$WS" ROS_DISTRO=test RTC_EUID=1000 \
    RTC_ETC_ROOT="$TMP/root" RTC_SHIELD_COPY_DIR="$TMP/libexec/rtc" RTC_SHIELD_COPY_UID="$(id -u)" \
    "${envs[@]}" bash "$REPO/install.sh" "$@" >"$OUT" 2>&1 </dev/null || rc=$?
  echo "$rc"
}
called() { grep -qE -- "$1" "$LOG" && echo yes || echo no; }
says() { grep -qE -- "$1" "$OUT" && echo yes || echo no; }
deps_present() {
  printf 'set(RTC_DEPS_REPOS_SHA256 "%s")\nset(RTC_DEPS_VARIANT "base")\n' \
    "$(sha256sum "$REPO/deps.repos" | cut -d' ' -f1)" >"$WS/deps/stack/rtc_deps_stamp.cmake"
  mkdir -p "$WS/deps/stack/lib"
  touch "$WS"/deps/stack/lib/{libfmt,libpinocchio_default_rtc_base,libcoal_rtc_base,libaligator_rtc_base}.so.1.0.0 \
    "$WS/deps/stack/lib/libmimalloc.so.1.0"
}

test_rt_steps_run_to_the_end_and_failures_reach_the_exit_code() {
  expect_eq "all steps worked" 0 "$(run -- robot --rt)"
  expect_eq "says complete" yes "$(says 'Installation Complete')"
  local step
  for step in setup_grub_rt 'groupadd' 'usermod' 'visudo' 'install -m 0755'; do
    expect_eq "$step failed" 1 "$(run SUDO_FAIL="$step" -- robot --rt)"
    expect_eq "$step failed: later steps still run" yes "$(called 'sudo bash .*setup_cpu_governor.sh')"
    expect_eq "$step failed: not complete" no "$(says 'Installation Complete')"
  done
}

test_verify_changes_nothing() {
  rm -rf "$WS/install" "$WS/deps/stack/rtc_deps_stamp.cmake"
  expect_eq "nothing installed" 1 "$(run -- verify)"
  expect_eq "no command ran" "" "$(cat "$LOG")"
  expect_eq "no ROS either" 1 "$(run ROS_DISTRO= -- verify)"
  expect_eq "still no command" no "$(called 'sudo|apt-get')"

  deps_present
  mkdir -p "$WS/install/pkg_a"
  expect_eq "packages missing" 1 "$(run -- verify)"
  expect_eq "the named package is there" 0 "$(run -- verify -p pkg_a)"
  echo "# changed" >>"$REPO/deps.repos"
  expect_eq "deps built from another deps.repos" 1 "$(run -- verify -p pkg_a)"
  expect_eq "verify under sudo" 1 "$(run RTC_EUID=0 SUDO_USER=me -- verify)"
  deps_present
}

test_options_that_would_be_ignored_are_refused() {
  local args
  for args in "--tracing --rt" "--tracing --skip-deps" "--tracing verify" "--ptrace-scope --rt" \
    "--ptrace-scope --skip-deps" "--ptrace-scope --skip-debug" "sim --rt" "--mujoco $TMP/nowhere"; do
    # shellcheck disable=SC2086  # word splitting intended
    expect_eq "refused: $args" 64 "$(run -- $args)"
    expect_eq "refused before anything ran: $args" "" "$(cat "$LOG")"
  done
}

test_sudo_is_only_for_rt_and_verify() {
  deps_present
  expect_eq "sudo ./install.sh" 64 "$(run RTC_EUID=0 SUDO_USER=me -- --skip-deps --skip-build)"
  expect_eq "sudo ./install.sh --rt" 0 "$(run RTC_EUID=0 SUDO_USER=me -- robot --rt)"
  expect_eq "realtime group goes to the caller" yes "$(called 'usermod -aG realtime me$')"
  expect_eq "root without sudo (container)" 0 "$(run RTC_EUID=0 -- --skip-deps --skip-build)"
  expect_eq "own user" 0 "$(run -- --skip-deps --skip-build)"
}

test_skip_rt_wins_in_any_order() {
  deps_present
  local args
  for args in "--all --skip-rt" "--skip-rt --all"; do
    # shellcheck disable=SC2086  # word splitting intended
    expect_eq "$args" 0 "$(run -- robot --skip-deps -p pkg_a $args)"
    expect_eq "$args: no RT setup" no "$(called '^sudo ')"
  done
  expect_eq "--all" 0 "$(run -- robot --skip-deps -p pkg_a --all)"
  expect_eq "--all: RT setup" yes "$(called 'setup_grub_rt')"
}

test_failed_build_stops_before_rt_setup() {
  deps_present
  expect_eq "build failed" 1 "$(run BUILD_RC=3 -- robot --all --skip-deps)"
  expect_eq "RT setup not started" no "$(called '^sudo ')"
  expect_eq "names the way on" yes "$(says 'robot --rt')"
}

test_rt_steps_run_to_the_end_and_failures_reach_the_exit_code
test_verify_changes_nothing
test_options_that_would_be_ignored_are_refused
test_sudo_is_only_for_rt_and_verify
test_skip_rt_wins_in_any_order
test_failed_build_stops_before_rt_setup

summary_and_exit test_install_cli.sh
