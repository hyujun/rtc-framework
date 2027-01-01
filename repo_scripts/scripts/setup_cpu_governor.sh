#!/bin/bash
# setup_cpu_governor.sh — 모든 CPU 의 governor 를 performance 로 두고 부팅마다 다시 적용한다
#
# powersave 는 클럭을 동적으로 낮춰 RT 제어 루프의 jitter 를 키운다.
#
# 계약:
#   - 지금 적용하고, cpu-governor-performance.service 로 부팅 때도 적용한다.
#   - governor 를 powersave 로 되돌리는 power-profiles-daemon 은 mask 한다.
#   - governor 를 하나라도 못 바꾸거나 재부팅 뒤에 남길 수 없으면 실패다.
#   - cpufreq 가 없는 호스트 (가상 머신) 는 경고하고 성공한다 — 바꿀 것이 없다.
#   - 인자 오류는 64.
#
# Usage:
#   sudo ./setup_cpu_governor.sh
# 검증:
#   cat /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor   # performance
#   systemctl is-enabled power-profiles-daemon                  # masked
#
# 테스트 훅: RTC_ETC_ROOT · RTC_SYSFS_ROOT (rt_common.sh enter_root_script)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/rt_common.sh
source "${SCRIPT_DIR}/lib/rt_common.sh"
make_logger "CPU-GOV"

show_help() {
  echo "Usage: sudo $0"
  echo ""
  echo "모든 CPU governor 를 performance 로 설정하고 cpu-governor-performance.service 로 부팅마다"
  echo "다시 적용한다. governor 를 powersave 로 되돌리는 power-profiles-daemon 은 mask 한다."
  echo ""
  echo "검증:"
  echo "  cat /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor"
  echo "  systemctl is-enabled power-profiles-daemon   # masked"
  echo ""
  echo "되돌리기:"
  echo "  sudo systemctl disable --now cpu-governor-performance.service"
  echo "  sudo systemctl unmask --now power-profiles-daemon.service"
  echo "  재부팅"
}

parse_setup_args 0 show_help "$@"
enter_root_script RTC_ETC_ROOT RTC_SYSFS_ROOT
CPU_ROOT="${RTC_SYSFS_ROOT:-/sys}/devices/system/cpu"
FAILED=0

# ── 지금 적용 ───────────────────────────────────────────────────────────────
section "governor"
total=0 refused=()
for gov_file in "$CPU_ROOT"/cpu[0-9]*/cpufreq/scaling_governor; do
  [[ -f "$gov_file" ]] || continue
  total=$((total + 1))
  [[ "$(cat "$gov_file" 2>/dev/null)" == performance ]] && continue
  { echo performance >"$gov_file"; } 2>/dev/null \
    || refused+=("$(basename "$(dirname "$(dirname "$gov_file")")")")
done
if (( total == 0 )); then
  warn "cpufreq 가 없다 (가상 머신이거나 드라이버가 로드되지 않았다) — 바꿀 governor 가 없다"
elif (( ${#refused[@]} )); then
  warn "governor 를 바꾸지 못한 CPU: ${refused[*]}"
  FAILED=1
else
  success "CPU ${total}개 모두 performance"
fi

# ── 부팅 서비스 ─────────────────────────────────────────────────────────────
section "cpu-governor-performance.service"
SERVICE="${RTC_ETC_ROOT:-}/etc/systemd/system/cpu-governor-performance.service"
read -r -d '' SERVICE_CONTENT <<'UNIT' || true
[Unit]
Description=Set CPU governor to performance for RT kernel
After=sysinit.target systemd-modules-load.service
ConditionPathIsDirectory=/sys/devices/system/cpu/cpu0/cpufreq

[Service]
Type=oneshot
# sysfs 에 직접 쓴다 — Ubuntu 의 /usr/bin/cpupower 는 linux-tools-<release> 로
# 넘기는 wrapper 라 직접 빌드한 RT 커널에서는 exit 2 로 실패한다 (-x 로는 못 거른다).
# 한 CPU 도 performance 로 못 바꾸면 실패로 끝나 systemctl 에 드러나게 한다.
ExecStart=/bin/bash -c 'ok=0; for f in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do echo performance > "$f" 2>/dev/null && ok=1; done; [ "$ok" -eq 1 ]'
RemainAfterExit=yes

[Install]
WantedBy=multi-user.target
UNIT
mkdir -p "$(dirname "$SERVICE")"
if write_file_if_changed "$SERVICE" "$SERVICE_CONTENT"; then
  info "  ${SERVICE} 작성"
fi
if systemctl daemon-reload && systemctl enable cpu-governor-performance.service; then
  success "부팅마다 적용된다"
else
  warn "서비스를 등록하지 못했다 — 재부팅하면 governor 가 돌아간다"
  FAILED=1
fi

# ── power-profiles-daemon mask ─────────────────────────────────────────────
# PPD (Ubuntu 데스크톱 기본) 은 pstate 드라이버가 active 모드이면 시작할 때마다 모든 policy
# 의 governor 를 powersave 로 쓴다 (조건: rt_common.sh::ppd_resets_governor). 위 서비스와
# 부팅 순서가 정해져 있지 않아 늦게 뜬 쪽이 이긴다 — 현장 PC 에서 서비스 9.87 s, PPD
# 10.11 s 로 매 부팅 powersave 로 돌아갔다. After= 로는 못 막는다: probe 는 D-Bus 이름을
# 잡은 뒤 (systemd 가 started 로 보는 시점 이후) 돌고, 런타임 probe 요청에도 다시 돈다.
# D-Bus 활성화로도 뜨므로 disable 이 아니라 mask 한다. 잃는 것은 GNOME 의 "전원 모드"
# 메뉴뿐이다.
section "power-profiles-daemon"
PPD_UNIT="power-profiles-daemon.service"
if ! ppd_state="$(ppd_resets_governor)"; then
  info "governor 를 덮어쓰지 않는다 (없음 · mask 됨 · pstate 비활성)"
elif systemctl mask --now "$PPD_UNIT" >/dev/null 2>&1; then
  success "mask 했다 (${ppd_state} → masked). 되돌리기: sudo systemctl unmask --now ${PPD_UNIT}"
else
  warn "mask 하지 못했다 — 재부팅하면 governor 가 powersave 로 돌아갈 수 있다"
  FAILED=1
fi

# ── Turbo Boost 상태 (보고만) ───────────────────────────────────────────────
# 어느 쪽도 결함이 아니다 — 켜면 MPC solve 가 빨라지고, 끄면 열 쓰로틀링 jitter 를 피한다.
case "$(cat "$CPU_ROOT/intel_pstate/no_turbo" 2>/dev/null || true)" in
  0) info "Turbo Boost 켜짐 (기본값 — 열 쓰로틀링 jitter 가 보이면 no_turbo=1 과 비교한다)" ;;
  1) info "Turbo Boost 꺼짐 — P-core 가 base 클럭에 묶인다 (측정으로 고른 값이어야 한다)" ;;
esac

(( FAILED == 0 )) || fatal "CPU governor 설정이 끝나지 않았다 (위 오류)"
success "CPU governor 설정 완료"
