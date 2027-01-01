#!/bin/bash
# install_rt.sh — RT system setup helpers for install.sh
#
# 제공 함수:
#   run_setup_script DESC SCRIPT_BASENAME [ARGS...]
#       repo_scripts/scripts/<SCRIPT_BASENAME> 을 sudo bash 로 실행하는
#       공통 wrapper. 7개 setup_* 함수가 같은 패턴을 공유한다.
#   install_rt_permissions   — /etc/security/limits.conf @realtime 그룹
#   setup_rt_sudoers         — root 소유 cpu_shield.sh 사본 + /etc/sudoers.d/ur5e-rt-controller
#   install_cset_tools       — apt: cpuset / python3-cpuset
#   setup_rt_kernel_params   — setup_grub_rt.sh wrapper
#   setup_irq_affinity       — setup_irq_affinity.sh wrapper
#   setup_udp_optimization   — setup_udp_optimization.sh wrapper
#   setup_nvidia_rt          — NVIDIA GPU 감지 + setup_nvidia_rt.sh wrapper
#   setup_cpu_governor       — 비-NVIDIA 시스템용 wrapper
#
# Caller scope 의존:
#   INSTALL_SCRIPT_DIR, WORKSPACE, 로거 (info/warn/success/error), rt_common.sh 의
#   layout profile · shield_copy_state

if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  echo "ERROR: This file should be sourced, not executed." >&2
  exit 1
fi

[[ -n "${_INSTALL_RT_LOADED:-}" ]] && return 0
_INSTALL_RT_LOADED=1

# RT host 구성 중 실패한 단계 누적 (report_rt_setup_failures 가 요약 출력).
RT_SETUP_FAILURES=()

# ── 공통 wrapper ────────────────────────────────────────────────────────────
# Usage: run_setup_script "Description" "script_basename.sh" [extra args...]
# 동작:
#   1) repo_scripts/scripts/<basename> 존재 확인 (없으면 warn + 실패 기록)
#   2) info "Description..." → sudo bash <script> [args] 실행
#   3) 성공 시 success + return 0, 실패/미존재 시 warn + RT_SETUP_FAILURES 기록 + return 1
# 반환: 실제 상태 (0=성공, 1=실패). RT 구성 실패를 install 성공으로 숨기지 않는다.
#   호출자는 `|| true` 로 set -e 중단을 막되 실패는 RT_SETUP_FAILURES 에 남는다.
run_setup_script() {
  local desc="$1"
  local basename="$2"
  shift 2

  local script="${INSTALL_SCRIPT_DIR}/repo_scripts/scripts/${basename}"

  if [[ ! -f "$script" ]]; then
    warn "${basename} not found — skipping ${desc,,}"
    warn "Run manually: sudo ${script} [args]"
    RT_SETUP_FAILURES+=("${desc} (script not found: ${basename})")
    return 1
  fi

  info "${desc}..."
  if sudo bash "$script" "$@"; then
    success "${desc} complete"
    return 0
  fi
  warn "${desc} failed — continuing (RT host not fully configured)"
  warn "Run manually: sudo ${script} [args]"
  RT_SETUP_FAILURES+=("${desc}")
  return 1
}

# 이 파일의 단계 하나를 실행하고 실패를 기록한다 (다음 단계는 계속한다). `||` 문맥에서는
# set -e 가 꺼지므로 단계 함수는 실패를 return 1 로 직접 알린다.
run_rt_step() {
  local desc="$1"
  shift
  "$@" || RT_SETUP_FAILURES+=("$desc")
}

# RT 구성 중 누적된 실패를 눈에 띄게 요약. 실패가 있으면 1 반환 — install.sh 는 모든
# 단계를 마친 뒤 non-zero 로 끝난다.
report_rt_setup_failures() {
  [[ ${#RT_SETUP_FAILURES[@]} -eq 0 ]] && return 0
  warn "━━━ RT host 구성이 완전하지 않습니다 (${#RT_SETUP_FAILURES[@]}개 단계 실패) ━━━"
  local f
  for f in "${RT_SETUP_FAILURES[@]}"; do
    warn "  ✗ ${f}"
  done
  warn "  위 단계는 수동 재실행이 필요하다. check_rt_setup.sh 로 상태 확인 권장."
  return 1
}

# ── RT permissions (robot + full) ──────────────────────────────────────────────
# limits.conf 에 "@realtime - <item> <value>" 한 줄만 남긴다. 주석이나 다른 값인 줄은
# 설정된 것이 아니다.
ensure_realtime_limit() {
  local file="${RTC_ETC_ROOT:-}/etc/security/limits.conf" item="$1" value="$2"
  grep -qE "^@realtime[[:space:]]+-[[:space:]]+${item}[[:space:]]+${value}[[:space:]]*$" "$file" && return 0
  sudo sed -i -E "/^@realtime[[:space:]].*[[:space:]]${item}[[:space:]]/d" "$file" || return 1
  echo "@realtime - ${item} ${value}" | sudo tee -a "$file" >/dev/null
}

install_rt_permissions() {
  info "Configuring RT scheduling permissions..."
  # sudo 로 실행하면 $USER 가 root 일 수 있다 — 그룹은 실제 사용자에게 준다.
  sudo groupadd -f realtime || return 1
  sudo usermod -aG realtime "${SUDO_USER:-$(id -un)}" || return 1
  ensure_realtime_limit rtprio 99 || return 1
  ensure_realtime_limit memlock unlimited || return 1

  success "RT permissions configured (rtprio=99, memlock=unlimited)"
  warn "IMPORTANT: Log out and log back in for RT permissions to take effect"
  warn "Verify with: ulimit -l  (MUST be 'unlimited' to avoid RMW load errors with mlockall)"
}

# ── Passwordless sudo for RT scripts (robot + full) ────────────────────────
# cpu_shield.sh는 launch 파일에서 비대화형으로 sudo 호출되므로
# 비밀번호 없이 실행 가능하도록 sudoers drop-in 파일을 설정한다.
#
# 암호 없이 root 로 도는 파일은 사용자가 고칠 수 없어야 한다. 그래서 cpu_shield.sh 의
# root 소유 사본을 RTC_SHIELD_COPY_DIR 에 두고 그 경로와 정확한 인자만 허용한다.
# 게이트를 통과시키려고 여기에 명령을 더하지 말 것 (issue #386 B) — 권한만 넓어진다.

# 사본이 받는 명령 전부. adopt 의 `^…$` 는 sudoers 의 정규식 인자다 (sudo ≥ 1.9.10) —
# glob 의 `*` 는 공백도 받아 인자를 더 붙일 수 있다.
shield_sudoers_rules() {
  local shield="%realtime ALL=(root) NOPASSWD: ${RTC_SHIELD_COPY_DIR}/cpu_shield.sh" profile
  for profile in $(rtc_layout_profiles); do
    rtc_layout_profile_sim_only "$profile" || echo "${shield} on --robot --profile ${profile}"
    echo "${shield} on --sim --profile ${profile}"
  done
  echo "${shield} off"
  echo "${shield} ^adopt [0-9]+\$"
}

# remove_shield_copy DIR — 이 파일이 설치하는 것만 지운다.
remove_shield_copy() {
  [[ -e "$1" ]] || return 0
  sudo rm -f -- "$1/cpu_shield.sh" "$1/lib/rt_common.sh" "$1/lib/thread_layout_generated.sh"
  sudo rmdir -- "$1/lib" "$1"
}

# install_shield_copy DIR — root 소유 사본을 만들고 이 checkout 과 같은 코어를 내는지 본다.
install_shield_copy() {
  local dir="$1" src="${INSTALL_SCRIPT_DIR}/repo_scripts/scripts"
  sudo install -d -m 0755 -o root -g root "$(dirname "$dir")" "$dir" "$dir/lib" &&
    sudo install -m 0755 -o root -g root "$src/cpu_shield.sh" "$dir/cpu_shield.sh" &&
    sudo install -m 0644 -o root -g root "$src/lib/rt_common.sh" \
      "$src/lib/thread_layout_generated.sh" "$dir/lib/" || return 1
  [[ "$(shield_copy_state "$dir")" == "current" ]]
}

# 순서가 계약이다: 새 사본과 sudoers 를 둘 다 검증한 뒤에만 기존 것을 바꾼다.
setup_rt_sudoers() {
  info "Configuring passwordless sudo for RT scripts..."

  local SUDOERS_FILE="${RTC_ETC_ROOT:-}/etc/sudoers.d/ur5e-rt-controller"

  # 설치된 cpu_shield.sh 경로 — repo_scripts/CMakeLists.txt 가 install (PROGRAMS) 로
  # DESTINATION lib/${PROJECT_NAME} 에 박는다. 2026-04-30 패키지 rename
  # (rtc_scripts → repo_scripts) 이후 경로는 install/repo_scripts/lib/repo_scripts/.
  local INSTALLED_SHIELD="${WORKSPACE}/install/repo_scripts/lib/repo_scripts/cpu_shield.sh"
  # 소스 cpu_shield.sh 경로
  local SOURCE_SHIELD="${INSTALL_SCRIPT_DIR}/repo_scripts/scripts/cpu_shield.sh"

  # cset 명령 경로
  local CSET_PATH
  CSET_PATH="$(command -v cset 2>/dev/null || echo "/usr/bin/cset")"

  local SUDOERS_CONTENT
  SUDOERS_CONTENT="# RTC (Real-Time Controller) — passwordless sudo for CPU shield management
# Generated by install.sh — do not edit manually
# cpu_shield.sh: launch 파일에서 비대화형 sudo 호출에 필요
%realtime ALL=(ALL) NOPASSWD: ${INSTALLED_SHIELD} *
%realtime ALL=(ALL) NOPASSWD: ${SOURCE_SHIELD} *
%realtime ALL=(ALL) NOPASSWD: ${CSET_PATH} shield *
$(shield_sudoers_rules)"

  local TEMP_SUDOERS new="${RTC_SHIELD_COPY_DIR}.new" rc=0
  TEMP_SUDOERS=$(mktemp) || return 1
  echo "$SUDOERS_CONTENT" > "$TEMP_SUDOERS"
  _install_shield_and_sudoers "$TEMP_SUDOERS" "$SUDOERS_FILE" "$new" || rc=1
  rm -f "$TEMP_SUDOERS"
  remove_shield_copy "$new" || rc=1
  [[ "$rc" -eq 0 ]] || return 1
  success "Passwordless sudo configured for ${RTC_SHIELD_COPY_DIR}/cpu_shield.sh"
  info "  Sudoers file: $SUDOERS_FILE"
}

_install_shield_and_sudoers() {
  local tmp="$1" file="$2" new="$3"
  if ! sudo visudo -cf "$tmp" &>/dev/null; then
    warn "Sudoers syntax check failed — ${file} is unchanged"
    return 1
  fi
  remove_shield_copy "$new" || return 1
  if ! install_shield_copy "$new"; then
    warn "The root-owned cpu_shield.sh could not be installed or shields other cores — nothing was changed"
    return 1
  fi
  remove_shield_copy "$RTC_SHIELD_COPY_DIR" || return 1
  sudo mv -T -- "$new" "$RTC_SHIELD_COPY_DIR" || return 1
  if ! sudo install -m 0440 -o root -g root "$tmp" "$file"; then
    warn "${file} could not be written — removing the copy it would have allowed"
    remove_shield_copy "$RTC_SHIELD_COPY_DIR"
    return 1
  fi
}

# ── cpuset tools for dynamic CPU isolation ──────────────────────────────────
# cset shield 명령을 사용하여 런타임에 CPU 격리를 on/off 할 수 있다.
# isolcpus GRUB 파라미터 없이도 빌드 시 전체 코어, 실행 시 격리 코어를 사용.
install_cset_tools() {
  info "Installing cpuset tools for dynamic CPU isolation..."
  if command -v cset &>/dev/null; then
    success "cset already installed"
    return
  fi
  if sudo apt-get install -y cpuset > /dev/null 2>&1; then
    success "cset installed via cpuset package"
  elif sudo apt-get install -y python3-cpuset > /dev/null 2>&1; then
    success "cset installed via python3-cpuset"
  else
    warn "cset 설치 실패 — cset 없이는 CPU shield 를 켤 수 없다"
    warn "수동 설치: sudo apt-get install -y cpuset"
    return 1
  fi
}

# ── [RT] GRUB 커널 파라미터 + sysctl (NVIDIA 무관, robot + full) ──────────────
# clocksource=tsc, nmi_watchdog=0, sched_rt_runtime_us=-1 등 RT 필수 설정.
# NVIDIA 시스템은 setup_nvidia_rt.sh 의 연관 스크립트 단계에서도 setup_grub_rt.sh 를 부르지만,
# 이미 설정돼 있으면 건너뛰므로 중복 문제는 없다. Jetson 은 sysctl 만 적용된다.
setup_rt_kernel_params() {
  # || true: bare 호출이라 set -e 중단을 막는다 (실패는 RT_SETUP_FAILURES 에 기록됨).
  run_setup_script "Configuring GRUB RT kernel parameters" "setup_grub_rt.sh" || true
}

# ── [방안 D] IRQ affinity (robot + full) ────────────────────────────────────
# 모든 하드웨어 IRQ 를 OS 코어로 제한하고 rtc-irq-affinity.service 로 부팅마다 다시 적용한다.
setup_irq_affinity() {
  run_setup_script "Configuring IRQ affinity" "setup_irq_affinity.sh" || true
}

# ── [UDP/DDS] NIC & kernel network stack optimization (robot + full) ──────────
setup_udp_optimization() {
  # sysctl 값은 /etc/sysctl.d, NIC 설정은 rtc-udp-optimization.service 로 재부팅 뒤에도 남는다.
  run_setup_script "Configuring NIC & kernel network stack for real-time UDP/DDS" \
                   "setup_udp_optimization.sh" || true
}

# ── [NVIDIA] RT-safe GPU configuration (robot + full) ────────────────────────
# NVIDIA GPU가 감지되면 RT 커널 호환성 + 화면 티어링 방지를 설정한다.
setup_nvidia_rt() {
  # NVIDIA GPU 존재 여부 확인 (wrapper 호출 전 분기)
  if ! has_nvidia_display; then
    info "No NVIDIA GPU detected — skipping NVIDIA RT setup"
    return
  fi

  info "NVIDIA GPU detected — configuring RT-safe GPU settings..."
  info "  Includes: modprobe, GRUB, IRQ affinity, persistence, nouveau blacklist,"
  info "            X11 anti-tearing, compositor boost, DKMS RT build, CPU governor"
  run_setup_script "NVIDIA RT setup" "setup_nvidia_rt.sh" --no-reboot-prompt || true
}

# ── CPU Governor → performance (비-NVIDIA 시스템용) ───────────────────────────
# NVIDIA GPU가 있는 시스템은 setup_nvidia_rt.sh 의 연관 스크립트 단계에서 처리.
# NVIDIA가 없는 시스템에서도 powersave → performance 전환이 필요하다.
setup_cpu_governor() {
  # NVIDIA GPU가 있는 시스템은 setup_nvidia_rt.sh에서 호출됨 (분기는 wrapper 호출 전)
  if has_nvidia_display; then
    return
  fi
  # || true: bare 호출이라 set -e 중단을 막는다 (실패는 RT_SETUP_FAILURES 에 기록됨).
  run_setup_script "Setting CPU governor to performance" "setup_cpu_governor.sh" || true
}
