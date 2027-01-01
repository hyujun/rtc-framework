#!/bin/bash
# check_rt_setup.sh — RT 환경 설정 검증 스크립트
#
# RT 제어 루프(500Hz) 실행 전 시스템 설정 상태를 점검한다.
# sudo 불필요 (read-only). 일부 항목은 권한 없으면 SKIP 표시.
#
# Usage:
#   ./check_rt_setup.sh              # 상세 출력 (기본)
#   ./check_rt_setup.sh --summary    # 카테고리당 1줄 (build.sh용)
#   ./check_rt_setup.sh --json       # CI용 JSON 출력
#   ./check_rt_setup.sh --fix        # 실패 항목별 수정 명령 제안
#   ./check_rt_setup.sh --benchmark  # cyclictest 실행 (sudo 필요)
#   ./check_rt_setup.sh --help
#
# 검증 카테고리 (9개):
#   1. RT Kernel          — PREEMPT_RT 활성 여부
#   2. CPU Isolation      — isolcpus 설정 확인 (thread_config.hpp 매칭)
#   3. Scheduler & Memory — clocksource, sched_rt_runtime_us, THP 등
#   4. GRUB Parameters    — isolcpus, nohz_full, rcu_nocbs, threadirqs 등
#   5. RT Permissions     — ulimit, realtime 그룹, limits.conf
#   6. IRQ Affinity       — 모든 IRQ가 OS 코어에 pinned 여부
#   7. Network/UDP        — sysctl 버퍼, NIC coalescing/offload
#   8. NVIDIA (optional)  — persistence mode, IRQ affinity, modprobe
#   9. CPU Frequency      — governor=performance 여부
#  [B] Benchmark (--benchmark) — cyclictest RT 지터 실측
#
# 판정이 하나도 없던 카테고리는 PASS 가 아니라 SKIP 이다 (종료 코드에는 영향 없음).
#
# Exit codes: 0=all pass, 1=warnings only, 2=failures exist, 64=usage error

set -u

# 도구 출력 (chrt · ethtool · apt-cache …) 을 영문으로 파싱한다.
export LC_ALL=C.UTF-8 LANGUAGE=

# ── 공통 라이브러리 로드 ────────────────────────────────────────────────────
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/rt_common.sh
source "${SCRIPT_DIR}/lib/rt_common.sh"

# ── Output mode ──────────────────────────────────────────────────────────────
OUTPUT_MODE="verbose"   # verbose | summary | json
SHOW_FIX=0
BENCHMARK_MODE=0

# ── Shared reporter infrastructure ───────────────────────────────────────────
# _pass/_warn/_fail/_skip/_section, _category_*, print_category_row,
# print_result_line, emit_json_*  — see lib/rt_report.sh.
# shellcheck source=lib/rt_report.sh
source "${SCRIPT_DIR}/lib/rt_report.sh"
init_report_state

# SCRIPT_DIR — rt_common.sh 로드 시 이미 설정됨 (for --fix suggestions)

# ── Argument parsing ────────────────────────────────────────────────────────
show_help() {
  echo ""
  echo -e "${BOLD}check_rt_setup.sh — RT 환경 설정 검증${NC}"
  echo ""
  echo "Usage: $0 [OPTIONS]"
  echo ""
  echo "Options:"
  echo "  --verbose     상세 출력 (기본)"
  echo "  --summary     카테고리당 1줄 요약"
  echo "  --json        JSON 출력 (CI용)"
  echo "  --fix         실패 항목별 수정 명령 표시"
  echo "  --benchmark   cyclictest RT 지터 실측 (sudo 필요)"
  echo "  --help        이 도움말"
  echo ""
  echo "Exit codes:"
  echo "  0  모든 항목 PASS"
  echo "  1  경고(WARN)만 있음"
  echo "  2  실패(FAIL) 항목 존재"
  echo " 64  잘못된 옵션"
  echo ""
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --verbose)  OUTPUT_MODE="verbose"; shift ;;
    --summary)  OUTPUT_MODE="summary"; shift ;;
    --json)     OUTPUT_MODE="json"; shift ;;
    --fix)      SHOW_FIX=1; shift ;;
    --benchmark) BENCHMARK_MODE=1; shift ;;
    -h|--help)  show_help; exit 0 ;;
    *)          { echo "Unknown option: $1"; show_help; } >&2; exit 64 ;;
  esac
done

# ── Local helper: --fix 안내 한 줄 (check_rt_setup 전용) ────────────────────
_fix() {
  if [[ "$SHOW_FIX" -eq 1 && "$OUTPUT_MODE" == "verbose" ]]; then
    echo -e "         ${CYAN}fix:${NC} $*"
  fi
}

# get_physical_cores() — rt_common.sh에서 제공

# ── CPU layout auto-detection ────────────────────────────────────────────────
# compute_cpu_layout()는 rt_common.sh에서 제공.
# LOGICAL_CORES, TOTAL_CORES, HAS_SMT, IRQ_AFFINITY_MASK, OS_CORES_DESC,
# OS_PHYS_START, OS_PHYS_END, RT_CORES_START, RT_CORES_END를 설정한다.
compute_cpu_layout
EXPECTED_IRQ_MASK="$IRQ_AFFINITY_MASK"

# get_os_logical_cpus(), compute_expected_isolated() — rt_common.sh에서 제공

EXPECTED_ISOLATED=$(compute_expected_isolated)

# IRQ affinity 체크에 사용할 논리 RT CPU 목록 (RT 물리 코어 + HT 시블링 포함)
# should_be_isolated[cpu]=1 이면 해당 논리 CPU에 IRQ가 있으면 안 됨
declare -A IS_RT_LOGICAL_CPU
if [[ "$HAS_SMT" -eq 0 ]]; then
  for ((core=RT_CORES_START; core<=RT_CORES_END; core++)); do
    IS_RT_LOGICAL_CPU[$core]=1
  done
else
  _os_cpus=$(get_os_logical_cpus)
  for ((_cpu=0; _cpu<LOGICAL_CORES; _cpu++)); do
    _is_os=0
    for _os_cpu in $_os_cpus; do
      [[ "$_cpu" -eq "$_os_cpu" ]] && { _is_os=1; break; }
    done
    if [[ "$_is_os" -eq 0 ]]; then
      IS_RT_LOGICAL_CPU[$_cpu]=1
    fi
  done
  unset _os_cpus _cpu _is_os _os_cpu
fi

# 커널 release 이름의 rt / realtime 은 구분자로 끊긴 토큰일 때만 RT 다 ("virt" 는 아니다).
_is_rt_kernel_name() {
  grep -qiE '(^|[-_.+])(rt[0-9]*|realtime)([-_.+]|$)' <<<"$1"
}

# ══════════════════════════════════════════════════════════════════════════════
# [1/9] RT Kernel
# ══════════════════════════════════════════════════════════════════════════════
check_rt_kernel() {
  _section "1/9" "RT Kernel"
  _category_start "rt_kernel"

  local kernel_ver kernel_detail
  kernel_ver=$(uname -r)
  kernel_detail=$(uname -v)

  if echo "$kernel_detail" | grep -q "PREEMPT_RT"; then
    _pass "PREEMPT_RT 커널 활성: ${kernel_ver}"
    _category_set_detail "rt_kernel" "PREEMPT_RT ${kernel_ver}"
  elif _is_rt_kernel_name "$kernel_ver"; then
    _pass "RT 커널 감지: ${kernel_ver}"
    _category_set_detail "rt_kernel" "RT ${kernel_ver}"
  elif echo "$kernel_detail" | grep -q "PREEMPT_DYNAMIC"; then
    _warn "LowLatency 커널 (PREEMPT_DYNAMIC): ${kernel_ver}"
    _warn "PREEMPT_RT보다 RT 성능이 낮습니다"
    _fix "sudo ${SCRIPT_DIR}/build_rt_kernel.sh"
    _category_update "rt_kernel" "WARN"
    _category_set_detail "rt_kernel" "PREEMPT_DYNAMIC ${kernel_ver}"
  else
    _fail "일반 커널: ${kernel_ver} (PREEMPT_RT 아님)"
    _fix "sudo ${SCRIPT_DIR}/build_rt_kernel.sh"
    _fix "또는: sudo apt install linux-lowlatency-hwe-\$(lsb_release -rs)"
    _category_update "rt_kernel" "FAIL"
    _category_set_detail "rt_kernel" "Generic ${kernel_ver}"
  fi

  # cpu_shield.sh 의 cset 은 legacy cpuset 파일시스템을 mount 한다. 없으면 RT
  # 커널이어도 shield 가 서지 않는다 (6.12+ 의 CONFIG_CPUSETS_V1, default n).
  if kernel_has_cpuset_fs "${RTC_PROC_ROOT:-/proc}/filesystems"; then
    _pass "legacy cpuset 파일시스템 사용 가능 (cset shield)"
  else
    _fail "legacy cpuset 파일시스템 없음 — cset shield 불가 (CONFIG_CPUSETS_V1 미설정)"
    _fix "sudo ${SCRIPT_DIR}/build_rt_kernel.sh --batch --force-step 4  # 재빌드 후 재부팅"
    _category_update "rt_kernel" "FAIL"
  fi
}

# ══════════════════════════════════════════════════════════════════════════════
# [2/9] CPU Isolation
# ══════════════════════════════════════════════════════════════════════════════
check_cpu_isolation() {
  _section "2/9" "CPU Isolation"
  _category_start "cpu_isolation"

  # 무엇이 격리를 실제로 걸고 있는지는 rt_common.sh::shield_isolation_method 가
  # 판정한다 (cset shield → isolcpus → none). 이 함수는 그 답을 기대값과 대조만
  # 한다 — 예전에는 /sys/devices/system/cpu/isolated 하나만 보고 판정했는데
  # **그 파일은 isolcpus 만 쓴다**. 그래서 CPUSPEC(1-3,7-9) 로 살아 있는 cset
  # shield 를 "격리 미활성 — 실행 시 자동 활성화됩니다" 로 보고했고, 그 아래
  # "cset shield 탐지" 분기는 `isolated` 가 비어있지 않고 동시에 cmdline 에
  # isolcpus 가 없을 것을 요구해 사실상 도달 불가였다 (라벨 오귀속, issue #386 A).
  local method cpus
  read -r method cpus <<<"$(shield_isolation_method)"

  if [[ "$method" == "none" ]]; then
    _warn "CPU 격리 미활성 — 로봇/시뮬 실행 시 자동 활성화됩니다"
    _fix "수동 활성화: sudo ${SCRIPT_DIR}/cpu_shield.sh on [--robot|--sim]"
    _category_update "cpu_isolation" "WARN"
    _category_set_detail "cpu_isolation" "none (auto-activate on launch)"
    return
  fi

  # 양변을 정규화해서 비교한다. 두 축의 표기가 다르기 때문이다: cset 축은
  # normalise_cpu_set 을 통과한 공백 구분 목록("1 2 3 7 8 9"), isolcpus 축은
  # /sys 원문("2-5"), 기대값은 _format_cpu_range 산출물("2-5,8-11"). 문자열로
  # 직접 비교하면 cset 축이 **항상 불일치**로 떨어져 오귀속이 형태만 바꾼다.
  local want have display note=""
  have=$(normalise_cpu_set "$cpus")

  # 기대값은 축마다 다르다. isolcpus 는 비-OS 코어 전체이고, cset 은 shield 를 세운
  # profile 의 cpuset (cpu_shield.sh on 과 같은 get_cm_shield_cpus) 이다. marker 가
  # 없으면 어느 profile 인지 모르므로 선언된 profile 중 하나와 맞으면 일치로 본다.
  local profile="" profile_source=""
  if [[ "$method" == "cset" ]]; then
    read -r profile profile_source <<<"$(shield_marker_profile_with_source)"
    if [[ "$profile_source" == "shield marker"* ]]; then
      want=$(normalise_cpu_set "$(get_cm_shield_cpus "$profile")")
    else
      profile=""
      note=", profile unknown"
      want=""
      local candidate mask
      for candidate in $(rtc_layout_profiles); do
        mask=$(normalise_cpu_set "$(get_cm_shield_cpus "$candidate")")
        [[ "$mask" == "$have" ]] && { want="$mask"; break; }
      done
    fi
  else
    want=$(normalise_cpu_set "$EXPECTED_ISOLATED")
  fi
  # shellcheck disable=SC2086  # word splitting intended: normalised id list
  display=$(_format_cpu_range $have)

  if [[ "$have" == "$want" ]]; then
    if [[ "$method" == "isolcpus" ]]; then
      _pass "CPU 격리 일치 (isolcpus): ${display}"
      _warn "isolcpus는 빌드 성능에 영향. cset shield 전환 권장"
      _fix "GRUB에서 isolcpus 제거 후 sudo cpu_shield.sh on --robot 사용"
      _category_update "cpu_isolation" "WARN"
    else
      _pass "CPU 격리 일치 (cset shield${profile:+, profile ${profile}}${note}): ${display}"
    fi
    if [[ "$HAS_SMT" -eq 1 ]]; then
      _pass "SMT/HT 시블링 포함 격리 확인됨 (${LOGICAL_CORES} logical CPUs)"
    fi
    _category_set_detail "cpu_isolation" "${display} (${method}${note})"
  else
    local expected_display
    # shellcheck disable=SC2086  # word splitting intended: normalised id list
    expected_display=$(_format_cpu_range $want)
    expected_display="${expected_display:-any declared profile}"
    _warn "CPU 격리 불일치: ${display} (기대값: ${expected_display})"
    if [[ "$HAS_SMT" -eq 1 && "$method" == "isolcpus" ]]; then
      _warn "SMT/HT 시스템: 물리 ${TOTAL_CORES}코어 / 논리 ${LOGICAL_CORES}코어"
      _warn "isolcpus는 논리 CPU 번호를 사용해야 합니다 (HT 시블링 포함)"
    fi
    if [[ "$method" == "cset" ]]; then
      _fix "shield 재구성: sudo ${SCRIPT_DIR}/cpu_shield.sh off && sudo ${SCRIPT_DIR}/cpu_shield.sh on --robot --profile ${profile:-<$(rtc_layout_profiles | tr -s ' \n' '|' | sed 's/|$//')>}"
    else
      _fix "GRUB의 isolcpus=${display} → isolcpus=${expected_display} 로 변경"
      _fix "sudo ${SCRIPT_DIR}/setup_grub_rt.sh"
    fi
    _category_update "cpu_isolation" "WARN"
    _category_set_detail "cpu_isolation" "${display} (${method}${note}, expected ${expected_display})"
  fi
}

# ══════════════════════════════════════════════════════════════════════════════
# [2.5/9] Hybrid CPU Detection (Stage A)
# ──────────────────────────────────────────────────────────────────────────────
# Intel hybrid CPU(NUC 13/14/15 Pro)에서 P-core / E-core / LP E-core 구성을
# 감지하여 표시한다. Stage A는 레이아웃을 바꾸지 않으며 감지 결과만 소비한다.
#
# FAIL 조건:
#   - NUC_GENERATION == "raptor_lake_p_ht_off"
#     (hybrid이지만 P-core SMT가 없음 → BIOS에서 Hyper-Threading 비활성 상태.
#      Stage B에서 RT 코어의 SMT sibling 격리가 불가능해지므로 FAIL.)
#
# WARN 조건:
#   - RTC_FORCE_HYBRID_GENERATION 환경변수가 설정됨 (production에서 남으면 위험)
#
# INFO 로만 표시:
#   - NOT_NUC_HYBRID (AMD/homogeneous Intel — 정상)
#   - RAPTOR_LAKE_P / METEOR_LAKE / ARROW_LAKE_H (지원 세대)
# ══════════════════════════════════════════════════════════════════════════════
check_hybrid_cpu() {
  _section "2.5/9" "Hybrid CPU Detection"
  _category_start "hybrid_cpu"

  if ! declare -F detect_hybrid_capability >/dev/null; then
    _skip "detect_hybrid_capability 미로드 — rt_common.sh 갱신 필요"
    _category_set_detail "hybrid_cpu" "detector missing"
    return
  fi

  detect_hybrid_capability

  # Platform identifier — prefer the human-readable label looked up from
  # CPUID family.model (intel-family.h) over the topology-shape-only
  # NUC_GENERATION enum. Falls back to the enum text on unknown silicon.
  local platform_id="${PLATFORM_LABEL:-}"
  if [[ -z "$platform_id" ]]; then
    platform_id="$NUC_GENERATION"
  fi

  case "$NUC_GENERATION" in
    none)
      if [[ "$IS_HYBRID" -eq 1 ]]; then
        # is_hybrid but not classified into any supported generation.
        # This should not happen with current classifier — surface it.
        _warn "Hybrid CPU 감지되었으나 세대 분류 실패"
        _category_update "hybrid_cpu" "WARN"
        _category_set_detail "hybrid_cpu" "unclassified hybrid"
      else
        _pass "Homogeneous CPU (AMD 또는 non-hybrid Intel) — hybrid 처리 불필요"
        _category_set_detail "hybrid_cpu" "none"
        # Guard against a false "homogeneous" verdict. On a genuine Intel hybrid
        # part whose kernel does not expose types/ sysfs (kernel < 6.9, or a
        # custom RT .config without the nuc-profile options), detection falls
        # back to the CPUID 0x1A path — which needs the `cpuid` tool. If it is
        # absent, every detection path fails and a hybrid CPU is silently
        # mis-classified as homogeneous. Surface the one-command fix.
        if [[ "${CPU_VENDOR:-}" == "GenuineIntel" ]] && ! command -v cpuid >/dev/null 2>&1; then
          _warn "Intel CPU인데 hybrid 미감지 — \`cpuid\` 미설치로 인한 오검출일 수 있습니다"
          _fix "sudo apt install -y cpuid  후 재실행 (Raptor/Meteor Lake 등 hybrid는 kernel<6.9 시 fallback 감지에 cpuid 필요)"
          _category_update "hybrid_cpu" "WARN"
          _category_set_detail "hybrid_cpu" "none (cpuid 미설치 — 오검출 가능)"
        fi
      fi
      ;;
    raptor_lake_p)
      _pass "Hybrid: ${platform_id} (${NUM_P_PHYSICAL}P + ${NUM_E_CORES}E, P-HT)"
      if [[ "$NUM_LPE_CORES" -gt 0 ]]; then
        _warn "LP E-core ${NUM_LPE_CORES}개 감지 — Raptor Lake-class 토폴로지에는 없어야 함"
      fi
      _category_set_detail "hybrid_cpu" "${platform_id} ${NUM_P_PHYSICAL}P+${NUM_E_CORES}E"
      ;;
    meteor_lake)
      _pass "Hybrid: ${platform_id} (${NUM_P_PHYSICAL}P + ${NUM_E_CORES}E + ${NUM_LPE_CORES}LP-E)"
      _info "Phase 2 지원 예정 — 현재 Stage A는 감지만 수행 (레이아웃은 tier dispatch 사용)"
      _category_set_detail "hybrid_cpu" "${platform_id} ${NUM_P_PHYSICAL}P+${NUM_E_CORES}E+${NUM_LPE_CORES}LP-E (Phase 2 pending)"
      ;;
    arrow_lake_h)
      _pass "Hybrid: ${platform_id} (${NUM_P_PHYSICAL}P + ${NUM_E_CORES}E + ${NUM_LPE_CORES}LP-E, no P-HT)"
      _info "Phase 3 지원 예정 — 현재 Stage A는 감지만 수행"
      _category_set_detail "hybrid_cpu" "${platform_id} (Phase 3 pending)"
      ;;
    raptor_lake_p_ht_off)
      # Two distinct cases share the (no P-HT, no LP-E) fingerprint:
      #   (a) Raptor/Alder-class chip with BIOS Hyper-Threading disabled →
      #       fixable in BIOS. FAIL with the existing actionable message.
      #   (b) Lion Cove / Cougar Cove silicon (Arrow Lake-S/H/U, Lunar Lake,
      #       Panther Lake) where HT is
      #       absent by design. PASS — there is no BIOS toggle to enable.
      if [[ "${PLATFORM_NO_HT_BY_DESIGN:-0}" -eq 1 ]]; then
        _pass "Hybrid: ${platform_id} (${NUM_P_PHYSICAL}P + ${NUM_E_CORES}E, HT not applicable — P-cores have no HT by design)"
        _info "Phase 3 지원 예정 — 현재 Stage A는 감지만 수행"
        _category_set_detail "hybrid_cpu" "${platform_id} (silicon has no HT, Phase 3 pending)"
      else
        _fail "Intel hybrid 감지되었으나 Hyper-Threading이 비활성 상태입니다 (${platform_id})"
        _fail "RT 코어의 SMT sibling 격리가 불가능 — BIOS에서 HT를 활성화해야 합니다"
        _fix "Reboot → BIOS/UEFI 설정 → Advanced → CPU Configuration → Hyper-Threading = Enabled"
        _category_update "hybrid_cpu" "FAIL"
        _category_set_detail "hybrid_cpu" "${platform_id} (BIOS HT disabled)"
      fi
      ;;
    *)
      _warn "알 수 없는 NUC_GENERATION 값: ${NUC_GENERATION}"
      _category_update "hybrid_cpu" "WARN"
      _category_set_detail "hybrid_cpu" "unknown (${NUC_GENERATION})"
      ;;
  esac

  # Surface which detection path fired. The fallback paths still classify P/E
  # cores correctly — the WARN is about the *primary* sysfs path being absent,
  # not a functional failure. `/sys/.../cpu/types/{intel_core,intel_atom}` is
  # only created on kernel >= 6.9 built with the nuc-profile options; on older
  # or minimally-configured RT kernels the dir is missing, so detection relies
  # on the CPUID 0x1A fallback (needs `cpuid`), CPPC highest_perf clustering
  # (Intel) or freq clustering.
  if [[ "$IS_HYBRID" -eq 1 ]]; then
    case "${HYBRID_DETECT_SOURCE:-none}" in
      sysfs_types)
        [[ "$OUTPUT_MODE" == "verbose" ]] \
          && echo -e "         ${DIM}detect source: sysfs_types (primary)${NC}"
        ;;
      cpuid_0x1a)
        _warn "Hybrid 감지 경로: CPUID leaf 0x1A fallback (sysfs types/ 미노출 — 감지는 정상)"
        _fix "primary(sysfs) 경로 복구: 커널 >= 6.9 + nuc 프로파일 재빌드 (sudo ${SCRIPT_DIR}/build_rt_kernel.sh --profile nuc)"
        _fix "  └ nuc 프로파일이 SCHED_MC_PRIO / SCHED_CLUSTER / INTEL_HFI_THERMAL 활성화 (types/ 노출은 kernel >= 6.9 도 필요)"
        _fix "  └ 이미 6.9+ nuc 커널인데 이 경고면 그 커널이 이 CPU 의 types/ 를 노출하지 않는 것 — 감지는 정상이라 조치 불필요"
        _category_update "hybrid_cpu" "WARN"
        ;;
      cppc_cluster)
        # CPUID 가 못 닿을 때 (cset shield 안의 셸은 taskset 으로 격리 코어에 못 간다)
        # 또는 cpuid 미설치일 때 여기까지 온다. highest_perf 는 no_turbo 와 무관해 정확하다.
        _warn "Hybrid 감지 경로: ACPI CPPC highest_perf clustering fallback (sysfs types/ 미노출 — 감지는 정상)"
        _fix "primary(sysfs) 경로 복구: 커널 >= 6.9 + nuc 프로파일 재빌드 (sudo ${SCRIPT_DIR}/build_rt_kernel.sh --profile nuc)"
        _fix "  └ 이미 6.9+ nuc 커널인데 이 경고면 그 커널이 이 CPU 의 types/ 를 노출하지 않는 것 — 감지는 정상이라 조치 불필요"
        _category_update "hybrid_cpu" "WARN"
        ;;
      cpufreq_cluster)
        _warn "Hybrid 감지 경로: cpuinfo_max_freq clustering fallback"
        _warn "sysfs 도 CPUID 도 hybrid 를 노출하지 않음 — \`sudo apt install cpuid\` 후 재검사 또는 커널 재빌드"
        _fix "sudo apt install -y cpuid  && 재실행  (CPUID 0x1A fallback 활성화 — 가장 빠름)"
        _fix "또는 primary(sysfs) 복구: 커널 >= 6.9 + nuc 프로파일 재빌드 (sudo ${SCRIPT_DIR}/build_rt_kernel.sh --profile nuc)"
        _category_update "hybrid_cpu" "WARN"
        ;;
    esac
  fi

  # Env-var override warning — production image에 값이 남으면 실제 hardware와
  # 불일치하는 레이아웃이 적용될 수 있으므로 반드시 경고한다.
  if [[ -n "${RTC_FORCE_HYBRID_GENERATION:-}" ]]; then
    _warn "RTC_FORCE_HYBRID_GENERATION='${RTC_FORCE_HYBRID_GENERATION}' 감지됨"
    _warn "개발 환경 override는 괜찮지만 production 배포 전에 반드시 unset하세요"
    _category_update "hybrid_cpu" "WARN"
  fi

  # Always show the id lists when hybrid detected — useful for debugging
  # Stage B layout issues later.
  if [[ "$IS_HYBRID" -eq 1 && "$OUTPUT_MODE" == "verbose" ]]; then
    echo -e "         ${DIM}P-core logical CPUs: ${P_CORE_PHYSICAL_IDS:-<none>}${NC}"
    if [[ "$P_CORE_HAS_SMT" -eq 1 ]]; then
      echo -e "         ${DIM}P-core SMT siblings: ${P_CORE_SIBLING_IDS}${NC}"
    fi
    [[ -n "${E_CORE_IDS}" ]]   && echo -e "         ${DIM}E-core logical CPUs: ${E_CORE_IDS}${NC}"
    [[ -n "${LPE_CORE_IDS}" ]] && echo -e "         ${DIM}LP E-core logical CPUs: ${LPE_CORE_IDS}${NC}"
  fi
}

# ══════════════════════════════════════════════════════════════════════════════
# [3/9] Scheduler & Memory
# ══════════════════════════════════════════════════════════════════════════════
check_scheduler_memory() {
  _section "3/9" "Scheduler & Memory"
  _category_start "scheduler_memory"

  local issues=0

  # 3.1 Clocksource — tsc가 아니면 타이머 정밀도 저하
  local clock_file="/sys/devices/system/clocksource/clocksource0/current_clocksource"
  if [[ -r "$clock_file" ]]; then
    local clock
    clock=$(cat "$clock_file" 2>/dev/null || echo "unknown")
    if [[ "$clock" == "tsc" ]]; then
      _pass "Clocksource: tsc"
    else
      _warn "Clocksource: ${clock} (tsc 권장 — 타이머 정밀도 저하)"
      _fix "echo tsc | sudo tee /sys/devices/system/clocksource/clocksource0/current_clocksource"
      _fix "GRUB에 clocksource=tsc tsc=reliable 추가 (영구 적용)"
      _category_update "scheduler_memory" "WARN"
      ((issues++)) || true
    fi
  else
    _skip "Clocksource: 파일 없음 (${clock_file})"
  fi

  # 3.2 sched_rt_runtime_us — -1이 아니면 RT 스레드 95% 쓰로틀링
  local rt_runtime
  rt_runtime=$(sysctl -n kernel.sched_rt_runtime_us 2>/dev/null || echo "unknown")
  if [[ "$rt_runtime" == "-1" ]]; then
    _pass "sched_rt_runtime_us: -1 (RT 쓰로틀링 없음)"
  elif [[ "$rt_runtime" == "unknown" ]]; then
    _skip "sched_rt_runtime_us: 읽기 실패"
  else
    _fail "sched_rt_runtime_us: ${rt_runtime} (기본 950000 → RT 스레드 95% 제한)"
    _fix "sudo sysctl -w kernel.sched_rt_runtime_us=-1"
    _fix "영구 적용: echo 'kernel.sched_rt_runtime_us=-1' | sudo tee /etc/sysctl.d/99-rt-sched.conf"
    _category_update "scheduler_memory" "FAIL"
    ((issues++)) || true
  fi

  # 3.3 timer_migration — isolated core에 타이머 이동 방지
  local timer_mig
  timer_mig=$(sysctl -n kernel.timer_migration 2>/dev/null || echo "unknown")
  if [[ "$timer_mig" == "0" ]]; then
    _pass "timer_migration: 0"
  elif [[ "$timer_mig" == "unknown" ]]; then
    _skip "timer_migration: 읽기 실패"
  else
    _warn "timer_migration: ${timer_mig} (0 권장 — isolated core에 타이머 이동 방지)"
    _fix "sudo sysctl -w kernel.timer_migration=0"
    _category_update "scheduler_memory" "WARN"
    ((issues++)) || true
  fi

  # 3.4 Transparent Huge Pages — THP compaction이 latency spike 유발
  local thp_file="/sys/kernel/mm/transparent_hugepage/enabled"
  if [[ -r "$thp_file" ]]; then
    local thp_val
    thp_val=$(cat "$thp_file" 2>/dev/null || echo "")
    if [[ "$thp_val" == *"[never]"* ]]; then
      _pass "Transparent Huge Pages: never"
    else
      local active
      active=$(echo "$thp_val" | grep -oP '\[\K[^\]]+')
      _warn "Transparent Huge Pages: ${active} (never 권장 — compaction이 latency spike 유발)"
      _fix "echo never | sudo tee ${thp_file}"
      _fix "영구 적용: GRUB에 transparent_hugepage=never 추가"
      _category_update "scheduler_memory" "WARN"
      ((issues++)) || true
    fi
  else
    _skip "THP: sysfs 파일 없음"
  fi

  if [[ "$issues" -eq 0 ]]; then
    _category_set_detail "scheduler_memory" "all optimal"
  else
    _category_set_detail "scheduler_memory" "${issues} issue(s)"
  fi
}

# ══════════════════════════════════════════════════════════════════════════════
# [4/9] GRUB Parameters
# ══════════════════════════════════════════════════════════════════════════════
# 판정 대상은 이번 부팅의 /proc/cmdline 이다. drop-in 은 "설정은 됐고 재부팅만
# 남았는가" 를 가르는 데만 쓴다.
GRUB_DROPIN="${RTC_ETC_ROOT:-}/etc/default/grub.d/zz-rtc-rt.cfg"

# $1 = 기대 토큰, $2 = 부팅된 토큰 ("" = 없음). CPU 목록은 표기가 달라도 같은 집합이면 같다.
_grub_token_matches() {
  [[ "$1" == "$2" ]] && return 0
  case "$1" in
    nohz_full=* | rcu_nocbs=*) ;;
    *) return 1 ;;
  esac
  local want have
  want=$(normalise_cpu_set "${1#*=}" 2>/dev/null) || return 1
  have=$(normalise_cpu_set "${2#*=}" 2>/dev/null) || return 1
  [[ -n "$want" && "$want" == "$have" ]]
}

# 인자로 받은 토큰이 모두 drop-in 의 주석 아닌 줄에 있는가.
# drop-in 은 셸 코드라 첫 토큰이 `${var:+$var }` 에 붙어 있다 — } 도 구분자다.
_grub_dropin_has() {
  local content token
  content=$(grep -v '^[[:space:]]*#' "$GRUB_DROPIN" 2>/dev/null | tr "\"'}\n\t" '     ') || return 1
  for token in "$@"; do
    [[ " $content " == *" $token "* ]] || return 1
  done
}

check_grub_params() {
  _section "4/9" "GRUB Parameters"
  _category_start "grub_params"

  local cmdline
  cmdline=$(cat "${RTC_PROC_ROOT:-/proc}/cmdline" 2>/dev/null || echo "")

  if [[ -z "$cmdline" ]]; then
    _skip "/proc/cmdline 읽기 실패"
    _category_set_detail "grub_params" "unknown"
    return
  fi

  # 기대 목록의 단일 출처는 rt_grub_params 다 (setup_grub_rt.sh 와 공유). 못 얻으면
  # 아무것도 대조하지 못한 것이므로 isolcpus 판정도 내지 않고 SKIP 으로 남긴다.
  local expected
  expected=$(rt_grub_params) || expected=""
  if [[ -z "$expected" ]]; then
    _skip "기대 파라미터 목록(rt_grub_params) 을 얻지 못함 — 대조 불가"
    _category_set_detail "grub_params" "expected list unavailable"
    return
  fi

  # 같은 이름이 두 번 있으면 커널처럼 뒤의 값을 쓴다.
  local -A booted=()
  local -a tokens=()
  local token name value
  read -ra tokens <<<"$cmdline"
  for token in "${tokens[@]}"; do
    booted["${token%%=*}"]="$token"
  done

  local found=0 total=0
  local -a absent=()
  while IFS= read -r token; do
    [[ -n "$token" ]] || continue
    ((total++)) || true
    name="${token%%=*}"
    if _grub_token_matches "$token" "${booted[$name]:-}"; then
      _pass "${token} 적용됨"
      ((found++)) || true
      continue
    fi
    absent+=("$token")
    value="${booted[$name]:-미설정}"
    if [[ "$token" == *=* ]]; then
      _fail "${name}: 현재 부팅값 ${value} (기대값: ${token})"
      _category_update "grub_params" "FAIL"
    else
      _warn "${name}: 현재 부팅값 ${value} (권장)"
      _category_update "grub_params" "WARN"
    fi
  done <<<"$expected"

  # isolcpus: 선택 사항 (cset shield로 대체 가능)
  ((total++)) || true
  ((found++)) || true
  if [[ -n "${booted[isolcpus]:-}" ]]; then
    _warn "isolcpus 설정됨 (cset shield로 전환 권장 — 빌드 성능 향상)"
    _fix "GRUB에서 isolcpus 제거 후 cpu_shield.sh 사용"
    _category_update "grub_params" "WARN"
  else
    _pass "isolcpus 미사용 (cset shield 동적 격리 방식 — 정상)"
  fi

  local pending=""
  if [[ ${#absent[@]} -gt 0 ]]; then
    if is_jetson; then
      _fix "sudo ${SCRIPT_DIR}/setup_grub_rt.sh 가 출력하는 값을 /boot/extlinux/extlinux.conf 의 APPEND 에 추가 후 재부팅"
    elif _grub_dropin_has "${absent[@]}"; then
      pending=", reboot pending"
      _info "재부팅 대기: 위 값은 ${GRUB_DROPIN} 에 있으나 이번 부팅에는 적용되지 않았다"
      _info "재부팅 뒤에도 이 안내가 나오면 부팅한 GRUB 항목과 update-grub 결과를 확인할 것"
      _fix "sudo reboot"
    else
      _fix "sudo ${SCRIPT_DIR}/setup_grub_rt.sh && sudo reboot"
    fi
  fi
  _category_set_detail "grub_params" "${found}/${total} params${pending}"
}

# ══════════════════════════════════════════════════════════════════════════════
# [5/9] RT Permissions
# ══════════════════════════════════════════════════════════════════════════════
check_rt_permissions() {
  _section "5/9" "RT Permissions"
  _category_start "rt_permissions"

  # ulimit -r (rtprio)
  local rtprio
  rtprio=$(ulimit -r 2>/dev/null || echo "0")
  if [[ "$rtprio" == "99" ]]; then
    _pass "rtprio = 99"
  elif [[ "$rtprio" -ge 90 ]]; then
    _warn "rtprio = ${rtprio} (99 권장)"
    _category_update "rt_permissions" "WARN"
  else
    _fail "rtprio = ${rtprio} (99 필요, SCHED_FIFO 90 사용 불가)"
    _fix "sudo groupadd -f realtime && sudo usermod -aG realtime \$USER"
    _fix "echo '@realtime - rtprio 99' | sudo tee -a /etc/security/limits.conf"
    _fix "로그아웃 후 재로그인 필요"
    _category_update "rt_permissions" "FAIL"
  fi

  # ulimit -l (memlock)
  local memlock
  memlock=$(ulimit -l 2>/dev/null || echo "0")
  if [[ "$memlock" == "unlimited" ]]; then
    _pass "memlock = unlimited"
  else
    _fail "memlock = ${memlock} (unlimited 필요, mlockall() 실패 위험)"
    _fix "echo '@realtime - memlock unlimited' | sudo tee -a /etc/security/limits.conf"
    _fix "로그아웃 후 재로그인 필요"
    _category_update "rt_permissions" "FAIL"
  fi

  # realtime 그룹 멤버십
  if id -nG 2>/dev/null | grep -qw "realtime"; then
    _pass "realtime 그룹 멤버"
  else
    _warn "realtime 그룹에 속하지 않음 (현재 세션에서는 OK일 수 있음)"
    _fix "sudo usermod -aG realtime \$USER && newgrp realtime"
    _category_update "rt_permissions" "WARN"
  fi

  # limits.conf 엔트리
  if [[ -f /etc/security/limits.conf ]]; then
    if grep -q "@realtime.*rtprio" /etc/security/limits.conf 2>/dev/null; then
      _pass "limits.conf: rtprio 엔트리 존재"
    else
      _warn "limits.conf: @realtime rtprio 엔트리 없음"
      _category_update "rt_permissions" "WARN"
    fi
    if grep -q "@realtime.*memlock" /etc/security/limits.conf 2>/dev/null; then
      _pass "limits.conf: memlock 엔트리 존재"
    else
      _warn "limits.conf: @realtime memlock 엔트리 없음"
      _category_update "rt_permissions" "WARN"
    fi
  fi

  _category_set_detail "rt_permissions" "rtprio=${rtprio}, memlock=${memlock}"
}

# ══════════════════════════════════════════════════════════════════════════════
# [6/9] IRQ Affinity
# ══════════════════════════════════════════════════════════════════════════════
# 재부팅 뒤에도 affinity 를 다시 거는 것은 setup_irq_affinity.sh 가 만드는 서비스다.
_check_irq_service() {
  local service="rtc-irq-affinity.service"
  if ! command -v systemctl &>/dev/null; then
    _skip "${service}: systemctl 없음"
  elif ! systemctl is-enabled --quiet "$service" 2>/dev/null; then
    _warn "${service}: not enabled (재부팅하면 IRQ affinity 가 초기화된다)"
    _fix "sudo ${SCRIPT_DIR}/setup_irq_affinity.sh"
    _category_update "irq_affinity" "WARN"
  elif systemctl is-failed --quiet "$service" 2>/dev/null; then
    _warn "${service}: 마지막 실행 실패 (systemctl status ${service})"
    _category_update "irq_affinity" "WARN"
  else
    _pass "${service}: enabled"
  fi
}

check_irq_affinity() {
  _section "6/9" "IRQ Affinity"
  _category_start "irq_affinity"

  local rt_irq_count=0
  local os_irq_count=0
  local unreadable=0
  local total_irqs=0
  local fixed_on_rt=0   # RT 코어에 걸리지만 커널이 이동을 막는 IRQ
  local fixed_marked=0  # 이 커널이 고정 IRQ 를 0444 로 표시하는가

  for irq_dir in "${RTC_PROC_ROOT:-/proc}"/irq/*/; do
    local irq
    irq=$(basename "$irq_dir")
    [[ "$irq" == "0" || "$irq" == "default_smp_affinity" ]] && continue

    local smp_file="${irq_dir}smp_affinity"
    [[ -f "$smp_file" ]] || continue

    ((total_irqs++)) || true

    local mask="" mask_rc=0
    mask=$(cat "$smp_file" 2>/dev/null) || mask_rc=$?
    if [[ "$mask_rc" -ne 0 || -z "$mask" ]]; then
      ((unreadable++)) || true
      continue
    fi

    # mask를 10진수로 변환 (선행 0 및 콤마 제거)
    mask=$(echo "$mask" | tr -d ',' | sed 's/^0*//' | tr '[:upper:]' '[:lower:]')
    [[ -z "$mask" ]] && mask="0"
    local mask_dec=$((16#${mask}))

    # RT 논리 CPU에 IRQ가 할당되어 있는지 확인 (SMT 시블링 포함)
    local on_rt=0
    for cpu in "${!IS_RT_LOGICAL_CPU[@]}"; do
      if (( mask_dec & (1 << cpu) )); then
        on_rt=1
        break
      fi
    done

    # affinity 를 바꿀 수 없는 IRQ 의 smp_affinity 는 쓰기 비트가 없다 (0444).
    local mode fixed=0
    mode=$(stat -c '%a' "$smp_file" 2>/dev/null || echo "")
    if [[ -n "$mode" ]] && (( (8#$mode & 8#222) == 0 )); then
      fixed=1
      fixed_marked=1
    fi

    if [[ "$on_rt" -eq 1 && "$fixed" -eq 1 ]]; then
      ((fixed_on_rt++)) || true
    elif [[ "$on_rt" -eq 1 ]]; then
      ((rt_irq_count++)) || true
    else
      ((os_irq_count++)) || true
    fi
  done

  if [[ "$total_irqs" -eq 0 ]]; then
    _skip "IRQ 정보를 읽을 수 없음"
    _category_set_detail "irq_affinity" "unknown"
    return
  fi

  if [[ "$unreadable" -eq "$total_irqs" ]]; then
    _skip "모든 IRQ 파일 읽기 권한 없음 (sudo 없이는 확인 불가)"
    _category_set_detail "irq_affinity" "no permission"
    return
  fi

  local fixed_detail=""
  if [[ "$fixed_on_rt" -gt 0 ]]; then
    fixed_detail=", ${fixed_on_rt} kernel-fixed"
    _info "kernel-fixed IRQ ${fixed_on_rt}개 (smp_affinity 0444) — 옮길 수 없어 아래 개수에서 제외"
  elif [[ "$fixed_marked" -eq 0 && "$rt_irq_count" -gt 0 ]]; then
    _info "0444 로 표시된 IRQ 가 없다 — 고정 여부를 표시하지 않는 구형 커널이면 아래 개수에 옮길 수 없는 IRQ 가 섞였을 수 있다"
  fi

  if [[ "$rt_irq_count" -eq 0 ]]; then
    _pass "옮길 수 있는 모든 IRQ가 OS 코어(Core ${OS_CORES_DESC})에 pinned (${os_irq_count}개)"
    _category_set_detail "irq_affinity" "all on OS cores (${os_irq_count} IRQs${fixed_detail})"
  elif [[ "$rt_irq_count" -le 3 ]]; then
    _warn "RT 코어에 ${rt_irq_count}개 IRQ 존재 (OS: ${os_irq_count}개)"
    _fix "sudo ${SCRIPT_DIR}/setup_irq_affinity.sh"
    _category_update "irq_affinity" "WARN"
    _category_set_detail "irq_affinity" "${rt_irq_count} on RT cores${fixed_detail}"
  else
    _fail "RT 코어에 ${rt_irq_count}개 IRQ 존재 — 제어 루프 jitter 위험"
    _fix "sudo ${SCRIPT_DIR}/setup_irq_affinity.sh"
    _category_update "irq_affinity" "FAIL"
    _category_set_detail "irq_affinity" "${rt_irq_count} on RT cores${fixed_detail}"
  fi

  if [[ "$unreadable" -gt 0 ]]; then
    _skip "${unreadable}개 IRQ 파일 읽기 불가 (권한 부족)"
  fi

  _check_irq_service
}

# ══════════════════════════════════════════════════════════════════════════════
# [7/9] Network / UDP
# ══════════════════════════════════════════════════════════════════════════════
check_network_udp() {
  _section "7/9" "Network / UDP"
  _category_start "network_udp"

  # sysctl 값 검증 (setup_udp_optimization.sh와 일치)
  # rmem_default/wmem_default는 Linux 기본값(212992) 유지 — 모든 소켓에 거대 버퍼 할당 방지
  local -A expected_sysctl=(
    ["net.core.rmem_max"]="2147483647"
    ["net.core.wmem_max"]="2147483647"
    ["net.core.rmem_default"]="212992"
    ["net.core.wmem_default"]="212992"
    ["net.core.netdev_max_backlog"]="5000"
  )

  local sysctl_ok=0
  local sysctl_total=0

  for key in "${!expected_sysctl[@]}"; do
    ((sysctl_total++)) || true
    local proc_path="/proc/sys/${key//.//}"
    local actual expected
    expected="${expected_sysctl[$key]}"

    if [[ -f "$proc_path" ]]; then
      actual=$(cat "$proc_path" 2>/dev/null || echo "?")
      if [[ "$actual" == "$expected" ]]; then
        _pass "${key} = ${actual}"
        ((sysctl_ok++)) || true
      elif [[ "$key" == *_default ]]; then
        # rmem/wmem_default 는 상한이 아니라 "모든 소켓에 거대 버퍼 방지" 목표값이다.
        # 초과는 회귀(소켓별 과다 버퍼) → WARN, 미만 → FAIL. `>= expected` 로 통과시키면
        # 정확히 경고 대상인 과대 설정이 false-pass 한다.
        if [[ "$actual" -gt "$expected" ]] 2>/dev/null; then
          _warn "${key} = ${actual} (기대 ${expected} 초과 — 소켓별 과다 버퍼 가능)"
          _category_update "network_udp" "WARN"
        else
          _fail "${key} = ${actual} (기대값: ${expected})"
          _category_update "network_udp" "FAIL"
        fi
      elif [[ "$actual" -ge "$expected" ]] 2>/dev/null; then
        # _max / backlog 는 상한이므로 기대값 이상이면 OK
        _pass "${key} = ${actual} (>= ${expected})"
        ((sysctl_ok++)) || true
      else
        _fail "${key} = ${actual} (기대값: ${expected})"
        _category_update "network_udp" "FAIL"
      fi
    else
      _skip "${key}: 파일 없음 (${proc_path})"
    fi
  done

  # 영구 설정 파일 존재 여부
  local sysctl_conf="/etc/sysctl.d/99-ros2-udp.conf"
  if [[ -f "$sysctl_conf" ]]; then
    _pass "영구 설정 파일 존재: ${sysctl_conf}"
  else
    _warn "영구 설정 파일 없음: ${sysctl_conf} (재부팅 시 sysctl 초기화)"
    _category_update "network_udp" "WARN"
  fi

  # NIC coalescing/offload (ethtool — 권한 필요할 수 있음)
  if command -v ethtool &>/dev/null; then
    # 물리 NIC 자동 감지 (rt_common.sh)
    local nic=""
    nic=$(detect_physical_nic)

    if [[ -n "$nic" ]]; then
      # Coalescing 확인
      # 주의: `var=$(cmd); if [[ $? -eq 0 ]]` 패턴은 항상 $?=0 (assignment 종료코드).
      # if 안에서 직접 명령을 실행하거나, 별도 변수에 exit code 를 캡쳐해야 한다.
      local coal_out="" coal_rc=0
      coal_out=$(ethtool -c "$nic" 2>&1) || coal_rc=$?
      if [[ "$coal_rc" -eq 0 ]]; then
        local rx_usecs
        rx_usecs=$(echo "$coal_out" | grep "rx-usecs:" | awk '{print $2}')
        if [[ "$rx_usecs" == "0" ]]; then
          _pass "NIC ${nic}: rx-usecs = 0 (coalescing off)"
        elif [[ -n "$rx_usecs" ]]; then
          _warn "NIC ${nic}: rx-usecs = ${rx_usecs} (0 권장)"
          _category_update "network_udp" "WARN"
        fi
      else
        _skip "NIC ${nic}: ethtool -c 권한 부족 또는 미지원"
      fi

      # Adaptive interrupt moderation 확인 (coal_out 이 유효할 때만)
      local adaptive_rx=""
      if [[ "$coal_rc" -eq 0 ]]; then
        adaptive_rx=$(echo "$coal_out" | awk '/^Adaptive RX:/ {print $3}')
      fi
      if [[ "${adaptive_rx:-}" == "on" ]]; then
        _warn "NIC ${nic}: Adaptive RX coalescing ON (jitter 유발)"
        _fix "sudo ethtool -C ${nic} adaptive-rx off"
        _category_update "network_udp" "WARN"
      elif [[ -n "${adaptive_rx:-}" ]]; then
        _pass "NIC ${nic}: Adaptive RX coalescing off"
      fi

      # Offload 확인 — $? 마스킹 버그 회피 (coalescing 와 동일)
      local offload_out="" offload_rc=0
      offload_out=$(ethtool -k "$nic" 2>&1) || offload_rc=$?
      if [[ "$offload_rc" -eq 0 ]]; then
        local gro_status
        gro_status=$(echo "$offload_out" | grep "generic-receive-offload:" | awk '{print $2}')
        if [[ "$gro_status" == "off" ]]; then
          _pass "NIC ${nic}: GRO off"
        elif [[ -n "$gro_status" ]]; then
          _warn "NIC ${nic}: GRO ${gro_status} (off 권장)"
          _category_update "network_udp" "WARN"
        fi
      else
        _skip "NIC ${nic}: ethtool -k 권한 부족 또는 미지원"
      fi
    fi
  else
    _skip "ethtool 미설치 — NIC 설정 확인 생략"
  fi

  _fix "sudo ${SCRIPT_DIR}/setup_udp_optimization.sh"
  _category_set_detail "network_udp" "sysctl ${sysctl_ok}/${sysctl_total}"
}

# ══════════════════════════════════════════════════════════════════════════════
# [8/9] NVIDIA (optional)
# ══════════════════════════════════════════════════════════════════════════════
check_nvidia() {
  _section "8/9" "NVIDIA (optional)"
  _category_start "nvidia"

  # GPU 존재 확인
  if ! has_nvidia_display; then
    _skip "NVIDIA GPU 미감지 — 건너뜀"
    _category_set_detail "nvidia" "no GPU"
    return
  fi

  # nvidia-smi 동작 여부 (DKMS 모듈 빌드 상태 반영)
  if command -v nvidia-smi &>/dev/null; then
    if nvidia-smi &>/dev/null; then
      _pass "nvidia-smi 정상 작동"

      # Persistence mode
      local persist
      persist=$(nvidia-smi -q -d PERFORMANCE 2>/dev/null | grep -i "persistence" | head -1 || echo "")
      if echo "$persist" | grep -qi "enabled"; then
        _pass "Persistence mode: Enabled"
      elif [[ -n "$persist" ]]; then
        _warn "Persistence mode: Disabled (RT 지연 원인 가능)"
        _category_update "nvidia" "WARN"
      fi
    else
      _fail "nvidia-smi 실행 실패 — NVIDIA 커널 모듈 미로드 (DKMS 빌드 필요)"
      _fix "sudo IGNORE_PREEMPT_RT_PRESENCE=1 dkms autoinstall && sudo modprobe nvidia"
      _fix "또는: sudo ${SCRIPT_DIR}/setup_nvidia_rt.sh"
      _category_update "nvidia" "FAIL"
    fi
  else
    _fail "nvidia-smi 미설치 — NVIDIA 드라이버 패키지 또는 DKMS 빌드 필요"
    _fix "sudo ${SCRIPT_DIR}/setup_nvidia_rt.sh"
    _category_update "nvidia" "FAIL"
  fi

  # nvidia-powerd — GPU 전력 관리가 jitter 유발
  if systemctl is-active --quiet nvidia-powerd 2>/dev/null; then
    _warn "nvidia-powerd 실행 중 (GPU 전력 관리가 latency spike 유발)"
    _fix "sudo systemctl disable --now nvidia-powerd"
    _category_update "nvidia" "WARN"
  else
    _pass "nvidia-powerd: 미실행"
  fi

  # DKMS 모듈 상태
  if command -v dkms &>/dev/null; then
    local dkms_status
    dkms_status=$(dkms status nvidia 2>/dev/null | grep -F -- ", $(uname -r), " || true)
    if echo "$dkms_status" | grep -q "installed"; then
      _pass "NVIDIA DKMS 모듈: installed ($(uname -r))"
    elif [[ -n "$dkms_status" ]]; then
      _warn "NVIDIA DKMS 모듈: $(echo "$dkms_status" | head -1)"
      _category_update "nvidia" "WARN"
    else
      _warn "NVIDIA DKMS 모듈: 현재 커널($(uname -r))용 미빌드"
      _fix "sudo IGNORE_PREEMPT_RT_PRESENCE=1 dkms autoinstall"
      _category_update "nvidia" "WARN"
    fi
  fi

  # IGNORE_PREEMPT_RT_PRESENCE 영구 설정 확인
  if [[ -f /etc/environment ]] && grep -q "IGNORE_PREEMPT_RT_PRESENCE" /etc/environment 2>/dev/null; then
    _pass "IGNORE_PREEMPT_RT_PRESENCE=1 영구 설정 (/etc/environment)"
  else
    local kernel_ver
    kernel_ver=$(uname -r)
    if _is_rt_kernel_name "$kernel_ver"; then
      _warn "IGNORE_PREEMPT_RT_PRESENCE=1 미설정 — DKMS 자동 빌드 시 실패 가능"
      _fix "echo 'IGNORE_PREEMPT_RT_PRESENCE=1' | sudo tee -a /etc/environment"
      _category_update "nvidia" "WARN"
    fi
  fi

  # modprobe 설정
  local modprobe_conf="/etc/modprobe.d/nvidia-rt.conf"
  if [[ -f "$modprobe_conf" ]]; then
    if grep -q "NVreg_EnableGpuFirmware=0" "$modprobe_conf" 2>/dev/null; then
      _pass "modprobe: NVreg_EnableGpuFirmware=0 설정됨"
    else
      _warn "modprobe: NVreg_EnableGpuFirmware=0 미설정"
      _category_update "nvidia" "WARN"
    fi
  else
    _warn "${modprobe_conf} 파일 없음"
    _category_update "nvidia" "WARN"
  fi

  # NVIDIA IRQ affinity systemd 서비스
  if systemctl is-enabled nvidia-irq-affinity.service &>/dev/null; then
    _pass "nvidia-irq-affinity.service: enabled"
  else
    _warn "nvidia-irq-affinity.service: not enabled"
    _category_update "nvidia" "WARN"
  fi

  # nouveau 블랙리스트
  if [[ -f "/etc/modprobe.d/blacklist-nouveau.conf" ]]; then
    _pass "nouveau 블랙리스트 존재"
  else
    _warn "nouveau 블랙리스트 파일 없음"
    _category_update "nvidia" "WARN"
  fi

  _fix "sudo ${SCRIPT_DIR}/setup_nvidia_rt.sh"
  _category_set_detail "nvidia" "GPU detected"
}

# ══════════════════════════════════════════════════════════════════════════════
# [9/9] CPU Frequency
# ══════════════════════════════════════════════════════════════════════════════
check_cpu_frequency() {
  _section "9/9" "CPU Frequency"
  _category_start "cpu_frequency"

  local gov_dir="/sys/devices/system/cpu/cpu0/cpufreq"
  if [[ ! -d "$gov_dir" ]]; then
    _skip "cpufreq 미지원 (고정 클럭 CPU 또는 VM)"
    _category_set_detail "cpu_frequency" "not available"
    return
  fi

  # 모든 코어의 governor 확인 (OS 코어도 powersave이면 compositor 프레임 드롭 발생)
  local non_perf=0
  local checked=0
  local rt_non_perf=0

  for ((core=0; core<LOGICAL_CORES; core++)); do
    local gov_file="/sys/devices/system/cpu/cpu${core}/cpufreq/scaling_governor"
    if [[ -f "$gov_file" ]]; then
      local gov
      gov=$(cat "$gov_file" 2>/dev/null || echo "unknown")
      ((checked++)) || true
      if [[ "$gov" != "performance" ]]; then
        ((non_perf++)) || true
        # RT 코어인지 확인
        if [[ -n "${IS_RT_LOGICAL_CPU[$core]:-}" ]]; then
          ((rt_non_perf++)) || true
        fi
        if [[ "$OUTPUT_MODE" == "verbose" ]]; then
          _warn "Core ${core}: governor = ${gov} (performance 권장)"
        fi
      fi
    fi
  done

  if [[ "$checked" -eq 0 ]]; then
    _skip "cpufreq 정보 없음"
    _category_set_detail "cpu_frequency" "unknown"
    return
  fi

  if [[ "$non_perf" -eq 0 ]]; then
    _pass "모든 코어(${checked}개) performance governor"
    _category_set_detail "cpu_frequency" "all performance"
  else
    if [[ "$rt_non_perf" -gt 0 ]]; then
      _warn "RT 코어 중 ${rt_non_perf}개가 performance 아님 — 제어 루프 jitter 위험"
      _category_update "cpu_frequency" "WARN"
    fi
    if [[ "$((non_perf - rt_non_perf))" -gt 0 ]]; then
      _warn "OS 코어 중 $((non_perf - rt_non_perf))개가 performance 아님 — 화면 끊김 위험"
      _category_update "cpu_frequency" "WARN"
    fi
    # cpupower 는 안내하지 않는다 — Ubuntu 의 /usr/bin/cpupower 는 linux-tools-<release>
    # wrapper 라 직접 빌드한 RT 커널에서 실패한다. setup_cpu_governor.sh 가 sysfs 로 쓴다.
    _fix "sudo ${SCRIPT_DIR}/setup_cpu_governor.sh  (즉시 적용 + 영구 서비스)"
    _category_set_detail "cpu_frequency" "${non_perf}/${checked} non-performance"
  fi

  # cpu-governor-performance.service 상태 확인
  if systemctl is-enabled cpu-governor-performance.service &>/dev/null; then
    _pass "cpu-governor-performance.service: enabled (재부팅 시 자동 적용)"
  else
    if [[ "$non_perf" -gt 0 ]]; then
      _warn "cpu-governor-performance.service: not enabled (재부팅 시 powersave 복원)"
      _fix "sudo ${SCRIPT_DIR}/setup_cpu_governor.sh  (서비스 자동 생성)"
      _category_update "cpu_frequency" "WARN"
    fi
  fi

  # power-profiles-daemon (Ubuntu 데스크톱 기본) 은 시작할 때마다 governor 를 powersave 로
  # 쓴다 (조건: rt_common.sh::ppd_resets_governor). 위 서비스와 부팅 순서가 정해져 있지 않아
  # 늦게 뜬 쪽이 이긴다 — 지금 performance 여도 다음 부팅에 되돌아갈 수 있다.
  local ppd_state
  if ppd_state=$(ppd_resets_governor); then
    _warn "power-profiles-daemon: ${ppd_state} — 시작할 때마다 governor 를 powersave 로 되돌림"
    _fix "sudo ${SCRIPT_DIR}/setup_cpu_governor.sh  (PPD mask 포함)"
    _category_update "cpu_frequency" "WARN"
  fi

  # Turbo / Boost 는 어느 쪽도 결함이 아니다 — 켜면 MPC solve 가 빨라지고, 끄면 열
  # 쓰로틀링 jitter 를 피한다. 제어 PC 에서 재서 고르는 값이라 상태만 보고한다
  # (기준: docs/rt-optimization.md §6 BIOS 체크리스트).
  local turbo_file="/sys/devices/system/cpu/intel_pstate/no_turbo"
  if [[ -f "$turbo_file" ]]; then
    local no_turbo
    no_turbo=$(cat "$turbo_file" 2>/dev/null || echo "unknown")
    if [[ "$no_turbo" == "1" ]]; then
      _pass "Intel Turbo Boost: 비활성 (OS no_turbo=1 — 측정으로 고른 값이어야 한다)"
    else
      _pass "Intel Turbo Boost: 활성 (기본값 — 열 쓰로틀링 jitter 가 보이면 no_turbo=1 과 비교)"
      _fix "비교: echo 1 | sudo tee ${turbo_file}  (재부팅 시 원복) — docs/rt-optimization.md §6"
    fi
  fi

  local amd_boost_file="/sys/devices/system/cpu/cpufreq/boost"
  if [[ -f "$amd_boost_file" && ! -f "$turbo_file" ]]; then
    local amd_boost
    amd_boost=$(cat "$amd_boost_file" 2>/dev/null || echo "unknown")
    if [[ "$amd_boost" == "0" ]]; then
      _pass "AMD Boost: 비활성 (boost=0 — 측정으로 고른 값이어야 한다)"
    else
      _pass "AMD Boost: 활성 (기본값 — 열 쓰로틀링 jitter 가 보이면 boost=0 과 비교)"
      _fix "비교: echo 0 | sudo tee ${amd_boost_file}  (재부팅 시 원복) — docs/rt-optimization.md §6"
    fi
  fi
}

# ══════════════════════════════════════════════════════════════════════════════
# [10/N] ros2_tracing — lttng-tools + DKMS kernel module + tracing group
#                       + tracetools-launch (launch action provider)
# ══════════════════════════════════════════════════════════════════════════════
check_tracing_setup() {
  _section "10" "Tracing"
  _category_start "tracing_setup"

  local lttng_ok=0 kmod_ok=0 group_ok=0 launch_ok=0
  local ros_pkg="ros-${ROS_DISTRO:-jazzy}"
  # kmod=0 의 *사유*. kmod 자체는 0|1 계약을 유지한다 — 이 필드는 추가이지 교체가
  # 아니다 (docs/tracing.md 가 kmod=0|1 을 문서화한 유일한 소비자다).
  local kmod_block="none"
  if command -v lttng >/dev/null 2>&1; then
    lttng_ok=1
    _pass "lttng-tools: $(lttng --version 2>&1 | head -1)"
  else
    _warn "lttng-tools 미설치"
    _fix "./install.sh --tracing  # apt: lttng-tools + lttng-modules-dkms + ${ros_pkg}-ros2trace"
    _category_update "tracing_setup" "WARN"
  fi

  # lttng-modules-dkms: kernel tracing의 핵심. DKMS 빌드만 보면 부족 — Secure Boot
  # 호스트에선 .ko 가 디스크에 있어도 MOK 미서명 시 load 거부 (modinfo PASS / modprobe FAIL).
  # 우선순위: lsmod (이미 load) → modprobe --dry-run (서명 검증 포함) → modinfo (file 존재만).
  if lsmod 2>/dev/null | grep -q '^lttng_tracer '; then
    kmod_ok=1
    _pass "lttng-tracer kernel module: loaded ($(modinfo -F version lttng-tracer 2>/dev/null | head -1 || echo '?'))"
  elif modprobe --dry-run lttng-tracer >/dev/null 2>&1; then
    kmod_ok=1
    _pass "lttng-tracer kernel module: loadable ($(modinfo -F version lttng-tracer 2>/dev/null | head -1 || echo '?'))"
  elif modinfo lttng-tracer >/dev/null 2>&1; then
    # file 은 있는데 load 불가 — Secure Boot MOK 미서명 가능성 가장 큼.
    kmod_block="unsigned"
    _warn "lttng-tracer kernel module: .ko 존재하나 load 불가 (Secure Boot MOK 미서명 의심)"
    if command -v mokutil >/dev/null 2>&1 && mokutil --sb-state 2>/dev/null | grep -qi enabled; then
      _fix "./repo_scripts/scripts/enroll_lttng_mok.sh  # Secure Boot 서명 enrollment"
    else
      _fix "sudo modprobe lttng-tracer  # 실패 메시지 확인 후 ./install.sh --tracing 재실행"
    fi
    _category_update "tracing_setup" "WARN"
  else
    # 미빌드의 사유는 하나가 아니다. "./install.sh --tracing" 는 **설치하면 되는**
    # 경우에만 성립하는 처방이고, 커널이 배포판 후보와 tracepoint 프로토타입에서
    # 어긋나면 그 명령은 몇 번을 돌려도 같은 자리에서 죽는다 (issue #190) —
    # 센서가 성립 불가능한 처방을 내는 것은 그 자체로 결함이다.
    local _v _kv _rq _cand
    _cand=$(apt-cache policy lttng-modules-dkms 2>/dev/null \
              | awk '/Candidate:/ {print $2; exit}')
    read -r _v _kv _rq < <(lttng_modules_compat_verdict "$(uname -r)" "${_cand:-0}")
    if [[ "$_v" == "incompatible" ]]; then
      kmod_block="kernel_incompat"
      _warn "lttng-tracer kernel module 미빌드 — 커널 ${_kv} 에는 lttng-modules >= ${_rq} 필요 (배포판 후보 ${_cand:-없음})"
      _fix "trace_events_kernel:=none 으로 UST-only 사용 (kernel timeline 은 이 커널에서 불가)"
      _fix "커널 타임라인이 필요하면 docs/tracing.md §Kernel timeline 가용성 의 upstream DKMS 절차"
    else
      kmod_block="not_built"
      _warn "lttng-tracer kernel module 미빌드 (kernel tracing 불가)"
      _fix "./install.sh --tracing  # 또는 sudo dkms status lttng-modules 로 빌드 상태 확인"
    fi
    _category_update "tracing_setup" "WARN"
  fi

  # tracing group 멤버십: kernel session을 non-root 로 띄울 수 있는 조건.
  if id -nG "$(id -un)" | tr ' ' '\n' | grep -qx tracing; then
    group_ok=1
    _pass "user '$(id -un)' in 'tracing' group (non-root kernel tracing OK)"
  elif getent group tracing >/dev/null 2>&1; then
    _warn "user '$(id -un)' not in 'tracing' group (kernel tracing requires sudo)"
    _fix "./install.sh --tracing  # 또는 sudo usermod -a -G tracing \$USER && relogin"
    _category_update "tracing_setup" "WARN"
  else
    _warn "'tracing' group not found — lttng-tools install incomplete?"
    _fix "sudo apt install lttng-tools"
    _category_update "tracing_setup" "WARN"
  fi

  # tracetools_launch: tracetools_launch.action.Trace 제공. enable_tracing:=true 의 전제.
  if dpkg -s "${ros_pkg}-tracetools-launch" >/dev/null 2>&1; then
    launch_ok=1
    _pass "${ros_pkg}-tracetools-launch installed (enable_tracing:=true OK)"
  else
    _warn "${ros_pkg}-tracetools-launch 미설치 — enable_tracing:=true 동작 불가"
    _fix "./install.sh --tracing"
    _category_update "tracing_setup" "WARN"
  fi

  local _kmod_detail=""
  [[ "$kmod_ok" -eq 0 && "$kmod_block" != "none" ]] && _kmod_detail=" kmod_block=${kmod_block}"
  _category_set_detail "tracing_setup" \
    "lttng=${lttng_ok} kmod=${kmod_ok}${_kmod_detail} group=${group_ok} launch=${launch_ok}"
}

# ══════════════════════════════════════════════════════════════════════════════
# [B] Benchmark — cyclictest RT 지터 실측 (--benchmark 옵션)
# ══════════════════════════════════════════════════════════════════════════════
check_benchmark() {
  _section "Bench" "RT Latency Benchmark (cyclictest)"
  _category_start "benchmark"

  if ! command -v cyclictest &>/dev/null; then
    _fail "cyclictest 미설치"
    _fix "sudo apt install rt-tests"
    _category_update "benchmark" "FAIL"
    _category_set_detail "benchmark" "not installed"
    return
  fi

  if [[ "$EUID" -ne 0 ]]; then
    _skip "cyclictest는 root 권한 필요 (sudo $0 --benchmark)"
    _category_set_detail "benchmark" "needs sudo"
    return
  fi

  local cycles=10000
  if [[ "$OUTPUT_MODE" == "verbose" ]]; then
    echo -e "  ${DIM}cyclictest 실행 중 (${cycles} loops, 1ms interval, SCHED_FIFO 99)...${NC}"
  fi

  local ct_out
  ct_out=$(cyclictest --mlockall --smp --priority=99 --interval=1000 \
           --loops="$cycles" --quiet 2>/dev/null || true)

  if [[ -z "$ct_out" ]]; then
    _warn "cyclictest 출력 없음"
    _category_update "benchmark" "WARN"
    _category_set_detail "benchmark" "no output"
    return
  fi

  local worst_max=0
  while IFS= read -r line; do
    if [[ "$line" =~ T:\ *([0-9]+).*Min:\ *([0-9]+).*Avg:\ *([0-9]+).*Max:\ *([0-9]+) ]]; then
      local core="${BASH_REMATCH[1]}"
      local ct_min="${BASH_REMATCH[2]}"
      local ct_avg="${BASH_REMATCH[3]}"
      local ct_max="${BASH_REMATCH[4]}"

      if [[ "$ct_max" -le 50 ]]; then
        _pass "Core ${core}: Min=${ct_min} Avg=${ct_avg} Max=${ct_max} μs"
      elif [[ "$ct_max" -le 100 ]]; then
        _warn "Core ${core}: Min=${ct_min} Avg=${ct_avg} Max=${ct_max} μs (marginal >50μs)"
        _category_update "benchmark" "WARN"
      else
        _fail "Core ${core}: Min=${ct_min} Avg=${ct_avg} Max=${ct_max} μs (excessive >100μs)"
        _category_update "benchmark" "FAIL"
      fi

      [[ "$ct_max" -gt "$worst_max" ]] && worst_max="$ct_max"
    fi
  done <<< "$ct_out"

  _category_set_detail "benchmark" "max ${worst_max}μs"
}

# ══════════════════════════════════════════════════════════════════════════════
# Summary output
# ══════════════════════════════════════════════════════════════════════════════
# launch 가 sudo 로 부르는 root 소유 cpu_shield 사본의 상태: current | stale | missing.
# 카운터 · 종료 코드에는 영향이 없다.
print_shield_copy_line() {
  local state hint=""
  state=$(shield_copy_state) || true
  [[ "$state" == "current" ]] || hint="  ${DIM}(./install.sh robot --rt)${NC}"
  echo -e "  shield copy: ${state:-unknown}${hint}"
}

print_summary() {
  local categories=("rt_kernel" "cpu_isolation" "hybrid_cpu" "scheduler_memory" "grub_params"
                    "rt_permissions" "irq_affinity" "network_udp" "nvidia" "cpu_frequency"
                    "tracing_setup")
  local labels=("RT Kernel" "CPU Isolation" "Hybrid CPU" "Sched/Memory" "GRUB Params"
                "RT Permissions" "IRQ Affinity" "Network/UDP" "NVIDIA" "CPU Frequency"
                "Tracing")

  if [[ "$BENCHMARK_MODE" -eq 1 ]]; then
    categories+=("benchmark")
    labels+=("Benchmark")
  fi

  if [[ "$OUTPUT_MODE" == "summary" ]]; then
    echo -e "${BOLD}RT Setup Check (${TOTAL_CORES}-core)${NC}"
    for i in "${!categories[@]}"; do
      print_category_row "${categories[$i]}" "${labels[$i]}" 16
    done
    print_shield_copy_line
  fi

  if [[ "$OUTPUT_MODE" != "json" ]]; then
    print_result_line
  fi
}

# ══════════════════════════════════════════════════════════════════════════════
# JSON output
# ══════════════════════════════════════════════════════════════════════════════
print_json() {
  # Must mirror print_summary's category set so exit-2 FAILs (e.g. hybrid_cpu on
  # BIOS-HT-off) always have an explanatory row — else JSON `categories` disagrees
  # with the `summary` counts a CI consumer sees.
  local categories=("rt_kernel" "cpu_isolation" "hybrid_cpu" "scheduler_memory" "grub_params"
                    "rt_permissions" "irq_affinity" "network_udp" "nvidia" "cpu_frequency"
                    "tracing_setup")
  if [[ "$BENCHMARK_MODE" -eq 1 ]]; then
    categories+=("benchmark")
  fi

  echo "{"
  echo "  \"timestamp\": \"$(date -Iseconds)\","
  echo "  \"hostname\": \"$(hostname)\","
  echo "  \"cpu_cores\": ${TOTAL_CORES},"
  echo "  \"categories\": {"
  emit_json_categories "${categories[@]}"
  echo "  },"
  emit_json_summary
  echo "}"
}

# ══════════════════════════════════════════════════════════════════════════════
# Main
# ══════════════════════════════════════════════════════════════════════════════
main() {
  if [[ "$OUTPUT_MODE" == "verbose" ]]; then
    echo ""
    local smt_info=""
    if [[ "$HAS_SMT" -eq 1 ]]; then
      smt_info="  |  SMT: ${LOGICAL_CORES} logical"
    fi
    echo -e "${BOLD}${CYAN}RT Setup Verification (${TOTAL_CORES}-core system${smt_info})${NC}"
    echo -e "${DIM}OS cores: ${OS_CORES_DESC}  |  RT cores: ${RT_CORES_START}-${RT_CORES_END}  |  isolcpus: ${EXPECTED_ISOLATED}  |  IRQ mask: 0x${EXPECTED_IRQ_MASK}${NC}"
  fi

  check_rt_kernel
  check_cpu_isolation
  check_hybrid_cpu
  check_scheduler_memory
  check_grub_params
  check_rt_permissions
  check_irq_affinity
  check_network_udp
  check_nvidia
  check_cpu_frequency
  check_tracing_setup

  if [[ "$BENCHMARK_MODE" -eq 1 ]]; then
    check_benchmark
  fi

  # Phase 5: report MPC core assignment for the current tier. Informational
  # only — check_rt_setup does not yet validate that the MPC thread is
  # actually pinned (that's verify_rt_runtime.sh's job).
  if [[ "$OUTPUT_MODE" == "verbose" ]] && declare -F get_mpc_cores >/dev/null; then
    local mpc_cores_desc
    mpc_cores_desc=$(get_mpc_cores)
    info "MPC cores (tier ${TOTAL_CORES}): ${mpc_cores_desc}"
  fi

  if [[ "$OUTPUT_MODE" == "json" ]]; then
    print_json
  else
    print_summary
  fi

  # Exit code
  if [[ "$FAIL_COUNT" -gt 0 ]]; then
    exit 2
  elif [[ "$WARN_COUNT" -gt 0 ]]; then
    exit 1
  else
    exit 0
  fi
}

# Executed → run. Sourced → define only, so test_rt_common.sh can drive
# check_cpu_isolation() against a stubbed shield_isolation_method and observe the
# category it writes. Same guard, same reason, as verify_rt_runtime.sh (#353): a
# text grep cannot tell a live call from a comment mentioning one, and the
# isolation-detection bug this file just fixed (#386 A) was exactly a wiring
# error — the right helper existed and nothing called it.
if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  main
fi
