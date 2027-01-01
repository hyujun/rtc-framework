#!/bin/bash
# test_rt_checkers.sh — check_rt_setup.sh · verify_rt_runtime.sh 의 판정 계약.
#
# 계약 (두 스크립트와 lib/rt_report.sh 의 헤더):
#   - 잘못된 옵션 · profile 은 64 이고 검사를 시작하지 않는다.
#   - 판정이 하나도 없던 카테고리는 PASS 가 아니라 SKIP 이다.
#   - --watch 는 매 회 이전 결과를 버린다.
#   - 도구 출력은 영문으로 파싱한다.
#   - GRUB 은 rt_grub_params 의 값을 이번 부팅의 /proc/cmdline 과 대조한다.
#   - 커널이 이동을 막는 IRQ (smp_affinity 0444) 는 RT 코어 침범으로 세지 않는다.
#
# 격리 방식: 스크립트를 source 해 카테고리 함수만 부른다. /proc · /etc 는 RTC_PROC_ROOT ·
# RTC_ETC_ROOT 로, 외부 명령은 같은 이름의 셸 함수로 가린다. root · ROS 불필요.
#
# 실행: ./test_rt_checkers.sh   (exit 0 = PASS)
set -eu -o pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CHECKER="${SCRIPT_DIR}/../scripts/check_rt_setup.sh"
VERIFIER="${SCRIPT_DIR}/../scripts/verify_rt_runtime.sh"

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/assert.sh"

TMP="$(mktemp -d)"
trap 'chmod -R u+w "$TMP"; rm -rf "$TMP"' EXIT
mkdir -p "$TMP/proc" "$TMP/etc"

# in_script <script> <snippet>: source 한 서브셸에서 snippet 을 돌린 stdout.
in_script() {
  (
    set +eu
    export RTC_PROC_ROOT="$TMP/proc" RTC_ETC_ROOT="$TMP/etc"
    export RTC_SHIELD_MARKER_FILE="$TMP/no_marker"
    local script="$1" snippet="$2"
    set --
    # shellcheck disable=SC1090
    source "$script" >/dev/null 2>&1
    eval "$snippet"
  ) 2>/dev/null
}

rc_of() {
  local rc=0
  RTC_SHIELD_MARKER_FILE="$TMP/no_marker" timeout 20 bash "$@" >"$TMP/stdout" 2>/dev/null || rc=$?
  echo "$rc"
}

# ── 사용법 오류 ─────────────────────────────────────────────────────────────
# 오타가 도움말 + exit 0 이면 CI · 운영자가 "검사 통과" 로 읽는다.
expect_eq "check: typo" 64 "$(rc_of "$CHECKER" --sumary)"
expect_eq "check: --help" 0 "$(rc_of "$CHECKER" --help)"
expect_eq "verify: typo" 64 "$(rc_of "$VERIFIER" --sumary)"
expect_eq "verify: typo leaves stdout clean" "" "$(cat "$TMP/stdout")"
expect_eq "verify: --help" 0 "$(rc_of "$VERIFIER" --help)"
expect_eq "verify: unknown profile" 64 "$(rc_of "$VERIFIER" --profile nosuch)"
# 값 없는 --profile 은 인자를 소비하지 못해 무한 루프였다 (timeout 이면 124).
expect_eq "verify: --profile without a value" 64 "$(rc_of "$VERIFIER" --profile)"
expect_eq "verify: --profile= without a value" 64 "$(rc_of "$VERIFIER" --profile=)"
expect_eq "verify: valid profile is accepted" 0 "$(rc_of "$VERIFIER" --profile mpc_off --help)"

# ── 판정 없는 카테고리 = SKIP ───────────────────────────────────────────────
# shellcheck disable=SC2016
report='_category_start c; eval "$calls"; echo "${CATEGORY_STATUS[c]}"'
status_after() { in_script "$CHECKER" "OUTPUT_MODE=json; calls='$1'; $report"; }
expect_eq "category: skip only" SKIP "$(status_after '_skip x')"
expect_eq "category: nothing observed" SKIP "$(status_after ':')"
expect_eq "category: one pass beside a skip" PASS "$(status_after '_skip x; _pass y')"
expect_eq "category: fail after a skip" FAIL "$(status_after '_skip x; _fail y; _category_update c FAIL')"

# ── --watch: 컨트롤러가 죽은 회차에 직전 회차의 판정이 남지 않는다 ──────────
# shellcheck disable=SC2016
expect_eq "watch: stale category dropped" '"cpu_affinity": {"status": "SKIP"' \
  "$(in_script "$VERIFIER" '
    OUTPUT_MODE=json
    discover_controller_pid() { :; }
    CATEGORY_STATUS[cpu_affinity]=PASS
    run_checks' | grep -o '"cpu_affinity": {"status": "[A-Z]*"')"

# ── 도구 출력의 언어 ────────────────────────────────────────────────────────
# 번역된 chrt 출력에서는 "priority" 줄을 못 찾아 정책이 미검증으로 떨어진다.
mkdir -p "$TMP/bin"
cat >"$TMP/bin/chrt" <<'STUB'
#!/bin/bash
if [[ "$LC_ALL" == C* && -z "${LANGUAGE:-}" ]]; then
  echo "pid 1's current scheduling priority: 90"
else
  echo "PID 1의 현재 우선순위: 90"
fi
STUB
chmod +x "$TMP/bin/chrt"
expect_eq "locale: chrt is parsed on a Korean host" 90 \
  "$(export LC_ALL=ko_KR.UTF-8 LANGUAGE=ko PATH="$TMP/bin:$PATH"
     in_script "$VERIFIER" 'get_thread_sched_priority 1' 2>/dev/null)"

# ── GRUB ────────────────────────────────────────────────────────────────────
# grub_case <cmdline> [<drop-in 내용>] → "<status>|<detail 의 pending 여부>"
grub_case() {
  echo "$1" >"$TMP/proc/cmdline"
  rm -rf "$TMP/etc/etc"
  if [[ -n "${2:-}" ]]; then
    mkdir -p "$TMP/etc/etc/default/grub.d"
    echo "$2" >"$TMP/etc/etc/default/grub.d/zz-rtc-rt.cfg"
  fi
  # shellcheck disable=SC2016
  in_script "$CHECKER" '
    is_jetson() { return 1; }
    rt_grub_params() { printf "%s\n" '"${GRUB_EXPECTED-nohz_full=1-3 tsc=reliable threadirqs}"'; }
    OUTPUT_MODE=json
    check_grub_params
    pending=no; [[ "${CATEGORY_DETAIL[grub_params]}" == *pending* ]] && pending=yes
    echo "${CATEGORY_STATUS[grub_params]}|${pending}"'
}
GOOD="nohz_full=1-3 tsc=reliable threadirqs"
expect_eq "grub: all values booted" "PASS|no" "$(grub_case "quiet $GOOD")"
expect_eq "grub: same cpu set, other notation" "PASS|no" "$(grub_case "nohz_full=1,2,3 tsc=reliable threadirqs")"
# 이름만 보던 검사는 코어 수가 바뀐 뒤의 옛 값을 통과시켰다.
expect_eq "grub: stale value" "FAIL|no" "$(grub_case "nohz_full=1-5 tsc=reliable threadirqs")"
expect_eq "grub: the last duplicate wins" "FAIL|no" "$(grub_case "$GOOD nohz_full=1-5")"
expect_eq "grub: bare flag missing" "WARN|no" "$(grub_case "nohz_full=1-3 tsc=reliable")"
expect_eq "grub: configured, not booted yet" "FAIL|yes" \
  "$(grub_case "quiet" "GRUB_CMDLINE_LINUX_DEFAULT=\"\${_rtc_out:+\$_rtc_out }$GOOD\"")"
# 옛 값을 담은 drop-in 은 재부팅으로 해결되지 않는다.
expect_eq "grub: drop-in holds another value" "FAIL|no" \
  "$(grub_case "quiet" "GRUB_CMDLINE_LINUX_DEFAULT=\"nohz_full=1-5 tsc=reliable threadirqs\"")"
# 기대 목록을 못 얻은 것은 통과가 아니다.
expect_eq "grub: no expected list" "SKIP|no" "$(GRUB_EXPECTED='' grub_case "quiet $GOOD")"

# ── IRQ ─────────────────────────────────────────────────────────────────────
# irq_case <service 상태 enabled|disabled|failed> <mode:mask>... → "<status>"
irq_case() {
  local service="$1" n=10 spec
  shift
  rm -rf "$TMP/proc/irq"
  for spec in "$@"; do
    mkdir -p "$TMP/proc/irq/$n"
    echo "${spec#*:}" >"$TMP/proc/irq/$n/smp_affinity"
    chmod "${spec%%:*}" "$TMP/proc/irq/$n/smp_affinity"
    n=$((n + 1))
  done
  in_script "$CHECKER" '
    svc_state='"$service"'
    systemctl() {
      case "$1" in
        is-enabled) [[ "$svc_state" != disabled ]] ;;
        is-failed) [[ "$svc_state" == failed ]] ;;
      esac
    }
    IS_RT_LOGICAL_CPU=([1]=1 [2]=1 [3]=1)
    OUTPUT_MODE=json
    check_irq_affinity
    echo "${CATEGORY_STATUS[irq_affinity]}"'
}
expect_eq "irq: movable ones on the OS core" PASS "$(irq_case enabled 644:1 644:1)"
expect_eq "irq: kernel-fixed ones are not counted" PASS "$(irq_case enabled 644:1 444:f 444:f 444:f 444:f)"
expect_eq "irq: movable ones on RT cores" FAIL "$(irq_case enabled 644:f 644:f 644:f 644:f)"
expect_eq "irq: a fixed one does not hide a movable one" WARN "$(irq_case enabled 444:f 644:f)"
expect_eq "irq: boot service not enabled" WARN "$(irq_case disabled 644:1)"
expect_eq "irq: boot service failed" WARN "$(irq_case failed 644:1)"

# ── RT 커널 이름 ────────────────────────────────────────────────────────────
# kernel_case <release> → 카테고리 상태. uname -v 에 PREEMPT_RT 가 없는 커널만 이름을 본다.
kernel_case() {
  printf 'nodev\tcpuset\n' >"$TMP/proc/filesystems"
  in_script "$CHECKER" '
    uname() { [[ "$1" == -r ]] && echo "'"$1"'" || echo "#1 SMP"; }
    OUTPUT_MODE=json
    check_rt_kernel
    echo "${CATEGORY_STATUS[rt_kernel]}"'
}
expect_eq "kernel: -rt-custom" PASS "$(kernel_case 6.12.91-rt-custom)"
expect_eq "kernel: -rt17" PASS "$(kernel_case 5.15.0-rt17)"
expect_eq "kernel: -realtime" PASS "$(kernel_case 6.8.1-1015-realtime)"
expect_eq "kernel: rt inside another word" FAIL "$(kernel_case 6.8.0-51-virtual)"

# ── shield 사본 상태 줄 ─────────────────────────────────────────────────────
# PC 별 이행 여부를 이 줄로 판단한다.
for state in current stale missing; do
  expect_eq "summary: shield copy $state" 1 "$(in_script "$CHECKER" '
    shield_copy_state() { echo '"$state"'; }
    OUTPUT_MODE=summary
    print_summary' | grep -c "shield copy: $state")"
done

summary_and_exit "test_rt_checkers.sh"
