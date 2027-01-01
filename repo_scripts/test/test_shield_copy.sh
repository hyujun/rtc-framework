#!/bin/bash
# test_shield_copy.sh — 암호 없이 root 로 도는 cpu_shield.sh 사본의 계약.
#
# 잡는 회귀: 사용자가 고칠 수 있는 파일이나 여분의 인자가 sudoers 로 허용된다 / 검증에
# 실패한 사본이나 sudoers 가 기존 것을 바꾼다 / 다른 프로세스가 도는 shield 를 재구성하거나
# 거기에 둘째 프로세스를 넣는다 / cset 이 답하지 못하는 것을 "shield 없음" 으로 읽는다.
#
# 격리: 사본 · sudoers · /proc 은 임시 디렉토리다 (root 불필요). stub sudo 는 소유자 지정만
# 빼고 실제로 실행하고, cset · sysctl 은 받은 줄만 남긴다. 실제 sudo 가 이 규칙을 어떻게
# 맞추는지와 실제 cpuset 은 이 테스트가 보지 못한다 — 실기가 본다.
#
# 실행: ./test_shield_copy.sh   (exit 0 = PASS)
set -eu -o pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/assert.sh"

TMP="$(mktemp -d)"
trap 'rm -rf -- "$TMP"' EXIT
export LOG="$TMP/cmd.log" BIN="$TMP/bin"
mkdir -p "$BIN" "$TMP/etc/sudoers.d" "$TMP/proc"

cat >"$BIN/sudo" <<'STUB'
#!/bin/bash
echo "sudo $*" >>"$LOG"
[[ -z "${SUDO_FAIL:-}" || ! "$*" =~ $SUDO_FAIL ]] || exit 1
args=()
while (($#)); do
  case "$1" in
    -o | -g) shift 2 ;;
    *) args+=("$1"); shift ;;
  esac
done
exec "${args[@]}"
STUB
# cset: CSET_OUT 를 답한다. --reset · --cpu · --pid 는 기록만 한다.
cat >"$BIN/cset" <<'STUB'
#!/bin/bash
echo "cset $*" >>"$LOG"
[[ "$*" == "shield -s" ]] || exit 0
[[ -n "${CSET_OUT:-}" ]] && echo "$CSET_OUT"
STUB
printf '#!/bin/bash\nexit 0\n' >"$BIN/sysctl"
# 지원 OS (24.04) 가 아닌 호스트의 visudo 는 인자 정규식을 모를 수 있다 (26.04 의 sudo-rs).
# 진짜 visudo 는 규칙 test 에서 따로 부른다.
printf '#!/bin/bash\nexit 0\n' >"$BIN/visudo"
chmod +x "$BIN"/*
export PATH="$BIN:/usr/sbin:/usr/bin:/bin"

export RTC_ETC_ROOT="$TMP" RTC_PROC_ROOT="$TMP/proc" RTC_SHIELD_COPY_DIR="$TMP/libexec/rtc" \
  RTC_SHIELD_MARKER_FILE="$TMP/run/marker"
RTC_SHIELD_COPY_UID="$(id -u)"
export RTC_SHIELD_COPY_UID
# shellcheck disable=SC2034  # install_rt.sh 가 caller scope 에서 읽는다
INSTALL_SCRIPT_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)" WORKSPACE="$TMP/ws"
SHIELD="${SCRIPT_DIR}/../scripts/cpu_shield.sh"
COPY="$RTC_SHIELD_COPY_DIR" SUDOERS="$TMP/etc/sudoers.d/ur5e-rt-controller"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/../scripts/lib/rt_common.sh"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/../scripts/lib/install_rt.sh"
info() { :; }; success() { :; }; warn() { :; }

rc_of() { local rc=0; "$@" >/dev/null 2>&1 || rc=$?; echo "$rc"; }
logged() { grep -qE -- "$1" "$LOG" && echo yes || echo no; }

test_install_then_state() {
  expect_eq "nothing installed" missing "$(shield_copy_state)"
  expect_eq "install" 0 "$(rc_of setup_rt_sudoers)"
  expect_eq "installed" current "$(shield_copy_state)"
  expect_eq "no staging left" "rtc" "$(ls "$TMP/libexec")"
  expect_eq "install again" 0 "$(rc_of setup_rt_sudoers)"
  expect_eq "still installed" current "$(shield_copy_state)"

  chmod g+w "$COPY/lib/rt_common.sh"
  expect_eq "group can write a library" stale "$(shield_copy_state)"
  chmod g-w "$COPY/lib/rt_common.sh"
  expect_eq "owned by someone else" stale "$(RTC_SHIELD_COPY_UID=1 shield_copy_state)"
  echo 'rtc_layout_profiles() { echo mpc_on; }' >>"$COPY/lib/rt_common.sh"
  expect_eq "shields other cores" stale "$(shield_copy_state)"
  expect_eq "reinstall repairs it" 0 "$(rc_of setup_rt_sudoers)"
  expect_eq "repaired" current "$(shield_copy_state)"
}

test_sudoers_allow_only_the_copy_with_exact_arguments() {
  local rules
  rules=$(grep -v '^#' "$SUDOERS" | sed "s|^%realtime ALL=(root) NOPASSWD: $COPY/cpu_shield.sh ||" | sort)
  expect_eq "every rule" "$(sort <<'EOF'
on --robot --profile mpc_on
on --sim --profile mpc_on
on --robot --profile mpc_off
on --sim --profile mpc_off
on --robot --profile mpc_par
on --sim --profile mpc_par
on --sim --profile mpc_par_sim
off
^adopt [0-9]+$
EOF
)" "$rules"
  local real probe="$TMP/probe"
  real=$(PATH=/usr/sbin:/usr/bin:/sbin command -v visudo) || real=false
  echo 'root ALL=(root) /bin/true ^a [0-9]+$' >"$probe"
  if [[ "$(rc_of "$real" -cf "$probe")" == 0 ]]; then
    expect_eq "visudo accepts the file" 0 "$(rc_of "$real" -cf "$SUDOERS")"
  else
    echo "NOTE: no visudo with argument regex here — the sudoers syntax was not checked"
  fi
}

test_other_rules_for_the_shield_are_reported_and_kept() {
  local dir="$TMP/etc/sudoers.d" out
  out=$(warn() { echo "$*"; }; setup_rt_sudoers)
  expect_eq "only our file: no warning" "" "$out"
  echo 'me ALL=(ALL) NOPASSWD: /home/me/cpu_shield.sh' >"$dir/cpu-shield"
  echo '%x ALL=(ALL) NOPASSWD: /usr/bin/cset shield *' >"$dir/old-cset"
  echo '# me ALL=(ALL) NOPASSWD: /home/me/cpu_shield.sh' >"$dir/commented"
  echo 'me ALL=(ALL) NOPASSWD: /usr/bin/apt' >"$dir/unrelated"
  out=$(warn() { echo "$*"; }; setup_rt_sudoers)
  expect_eq "files named" "$dir/cpu-shield $dir/old-cset" \
    "$(grep -o 'sudo rm .*' <<<"$out" | cut -d' ' -f3 | sort | xargs)"
  expect_eq "not removed" yes "$([[ -e "$dir/cpu-shield" && -e "$dir/old-cset" ]] && echo yes || echo no)"
  rm "$dir/cpu-shield" "$dir/old-cset" "$dir/commented" "$dir/unrelated"
}

test_a_failed_install_changes_nothing() {
  local before step
  rm -f "$SUDOERS"  # 설치된 파일은 0440 이다
  echo "# old" >"$SUDOERS"
  before=$(stat -c %i "$COPY/cpu_shield.sh")
  # 사본이 다른 코어를 내는 경우: 검증이 읽는 표를 바꾼다.
  expect_eq "other cores" 1 "$( (shield_cores_table() { echo "mpc_on 99"; }; rc_of setup_rt_sudoers))"
  expect_eq "other cores: sudoers kept" "# old" "$(cat "$SUDOERS")"
  for step in 'visudo' 'install -m 0755'; do
    expect_eq "$step failed" 1 "$(SUDO_FAIL="$step" rc_of setup_rt_sudoers)"
    expect_eq "$step failed: sudoers kept" "# old" "$(cat "$SUDOERS")"
  done
  expect_eq "the old copy is untouched" "$before" "$(stat -c %i "$COPY/cpu_shield.sh")"
  expect_eq "no staging left" "rtc" "$(ls "$TMP/libexec")"
  # sudoers 를 못 쓰면 허용되지 않은 사본도 남기지 않는다.
  expect_eq "sudoers not written" 1 "$(SUDO_FAIL='install -m 0440' rc_of setup_rt_sudoers)"
  expect_eq "sudoers not written: kept" "# old" "$(cat "$SUDOERS")"
  expect_eq "sudoers not written: copy removed" missing "$(shield_copy_state)"
}

# member PID CPUSET — 그 cpuset 에 든 가짜 프로세스.
member() { mkdir -p "$TMP/proc/$1"; echo "$2" >"$TMP/proc/$1/cpuset"; echo node >"$TMP/proc/$1/comm"; }
shield() { : >"$LOG"; RTC_EUID=0 rc_of bash "$SHIELD" "$@"; }
# /cpusets · /sys/fs/cgroup 이 이 호스트에 없으면 마스크는 cset 출력에서 읽는다.
user_set() { echo "cset: \"user\" cpuset of CPUSPEC($1) with 1 task"; }

test_an_occupied_shield_is_not_rebuilt() {
  local on_mask other
  on_mask=$(get_cm_shield_cpus mpc_on)
  other=0
  rm -rf "$TMP/proc"; member 10 /system; member 20 /user
  expect_eq "other mask, occupied" 1 "$(CSET_OUT="$(user_set $other)" shield on --sim --profile mpc_on)"
  expect_eq "other mask, occupied: no reset" no "$(logged 'reset|--cpu')"
  expect_eq "same mask, occupied" 0 "$(CSET_OUT="$(user_set "$on_mask")" shield on --sim --profile mpc_on)"
  expect_eq "same mask, occupied: no reset" no "$(logged 'reset|--cpu')"
  expect_eq "marker readable by all" "-rw-r--r--" "$(stat -c %A "$RTC_SHIELD_MARKER_FILE")"
  rm -rf "$TMP/proc/20"
  expect_eq "other mask, empty" 0 "$(CSET_OUT="$(user_set $other)" shield on --sim --profile mpc_on)"
  expect_eq "other mask, empty: rebuilt" yes "$(logged 'reset')"
}

test_adopt() {
  local up; up=$(user_set 1-3)
  rm -rf "$TMP/proc"; member 10 /system; member 20 /user
  expect_eq "occupied" 1 "$(CSET_OUT="$up" shield adopt 10)"
  expect_eq "occupied: not moved" no "$(logged '--pid')"
  expect_eq "already inside" 0 "$(CSET_OUT="$up" shield adopt 20)"
  rm -rf "$TMP/proc/20"
  expect_eq "empty shield" 0 "$(CSET_OUT="$up" shield adopt 10)"
  expect_eq "moved" yes "$(logged '--pid 10')"
  expect_eq "no shield" 0 "$(shield adopt 10)"
  expect_eq "no shield: not moved" no "$(logged '--pid')"
  # cset 은 답하지 못하지만 kernel 에는 user cpuset 이 있다.
  echo "none $TMP/cpusets cpuset rw 0 0" >"$TMP/proc/mounts"
  mkdir -p "$TMP/cpusets"
  expect_eq "mounted, no user set" no "$(shield_is_up && echo yes || echo no)"
  mkdir -p "$TMP/cpusets/user"
  expect_eq "cset silent, shield up" 0 "$(shield adopt 10)"
  expect_eq "cset silent: moved" yes "$(logged '--pid 10')"
}

test_install_then_state
test_sudoers_allow_only_the_copy_with_exact_arguments
test_other_rules_for_the_shield_are_reported_and_kept
test_a_failed_install_changes_nothing
test_an_occupied_shield_is_not_rebuilt
test_adopt

summary_and_exit test_shield_copy.sh
