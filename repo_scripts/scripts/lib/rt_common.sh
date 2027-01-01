#!/bin/bash
# rt_common.sh — RT 스크립트 공통 함수 라이브러리
#
# 모든 RT 설정 스크립트에서 공유하는 유틸리티 함수를 제공한다.
# 사용법: source "$(dirname "${BASH_SOURCE[0]}")/lib/rt_common.sh"
#
# 제공 함수:
#   get_physical_cores        — 물리 CPU 코어 수 (SMT/HT 제외)
#   detect_physical_nic       — UP 상태의 물리 NIC 자동 감지
#   setup_colors              — 터미널 색상 변수 초기화
#   make_logger PREFIX [STYLE]— 로깅 함수 생성 (bracket 또는 emoji 스타일)
#   compute_cpu_layout        — IRQ affinity mask / OS·RT 코어 범위 계산
#   compute_irq_affinity_mask — SMT-aware IRQ affinity bitmask 계산
#   compute_expected_isolated — isolcpus 기대값 계산
#   is_jetson · has_nvidia_display — 데스크톱 NVIDIA 절차의 대상인지
#   require_root              — root 권한 확인
#   parse_setup_args · usage_error · enter_root_script — setup 스크립트의 인자 검사와 진입점
#   rt_grub_params · rt_grub_params_missing — GRUB RT 파라미터 목록 (SSoT) 과 비교
#   write_file_if_changed     — 멱등 atomic 파일 쓰기 (mktemp + mv, mode 보존)
#   with_temporary_disable    — postinst hook 일시 비활성화 (trap EXIT 복원)
#   auto_release_cpu_shield   — 빌드 전 CPU shield 자동 해제
#   check_workspace_structure — ROS2 워크스페이스 구조 검증
#   ensure_ros2_sourced       — ROS2 환경 자동 탐색 및 소싱
#   get_system_python         — venv base · CMake 가 쓰는 배포판 python (RTC_SYSTEM_PYTHON 로 덮어씀)
#   venv_uses_system_python   — venv base 가 get_system_python (+system-site-packages) 인지
#   append_cmake_python_args  — build.sh: CMake Python 고정 + ament 모듈 사전 확인
#   get_default_build_jobs    — 이 호스트의 기본 make job 수 = min(물리 코어, RAM / 4 GB)
#   resolve_build_makeflags   — export 할 MAKEFLAGS (CLI -j > RTC_BUILD_JOBS > 기존 -j > 기본값)
#   build_mem_scope_prefix    — 메모리 상한이 걸린 systemd user scope 로 빌드를 감쌀 prefix
#   build_mem_scope_end       — scope 가 끝난 뒤: OOM 으로 프로세스를 잃었는지 (BUILD_MEM_SCOPE_OOM)
#   print_build_host_summary  — 이 호스트의 job 수 · 메모리 상한 · ccache 가용성 보고
#   create_oneshot_service    — systemd oneshot 서비스 생성 헬퍼
#   lttng_kernel_build_version      — 커널 헤더 Makefile 에서 V.P.S (uname 아님)
#   lttng_modules_min_version_for_kernel — 그 커널이 요구하는 lttng-modules 최소 버전
#   lttng_modules_compat_verdict    — ok|incompatible|unknown 3-값 판정 (issue #190)

# 이 파일은 직접 실행하지 않는다.
if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  echo "ERROR: This file should be sourced, not executed." >&2
  exit 1
fi

# ── 중복 source 방지 ───────────────────────────────────────────────────────
[[ -n "${_RT_COMMON_LOADED:-}" ]] && return 0
_RT_COMMON_LOADED=1

# ── Generated CPU layout table ──────────────────────────────────────────────
# tier → slot/policy/priority/nice assignment for every role, generated from
# repo_scripts/config/thread_layout.yaml (issue #153 M1). Provides:
#   get_role_spec / get_role_slot / get_role_policy / get_role_priority /
#   get_role_nice / get_mpc_cores / get_rt_cores / get_nrt_cores /
#   get_arm_driver_slot / get_hand_driver_slot / get_os_cores /
#   rtc_expected_threads
# Never edit the generated file: change the manifest and run
#   python3 repo_scripts/scripts/gen_thread_layout.py --write
# It is pure (core count in, slots out) so install.sh can source it before the
# workspace is built.
# shellcheck source=repo_scripts/scripts/lib/thread_layout_generated.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/thread_layout_generated.sh"

# ── Colors ──────────────────────────────────────────────────────────────────
# 호출 스크립트에서 직접 사용할 수 있도록 export하지 않고 전역 변수로 설정.
setup_colors() {
  if [[ -t 1 ]]; then
    GREEN='\033[0;32m'
    YELLOW='\033[1;33m'
    RED='\033[0;31m'
    BLUE='\033[0;34m'
    CYAN='\033[0;36m'
    BOLD='\033[1m'
    DIM='\033[2m'
    NC='\033[0m'
  else
    GREEN='' YELLOW='' RED='' BLUE='' CYAN='' BOLD='' DIM='' NC=''
  fi
}

# 기본 호출: source 시 자동 초기화
setup_colors

# ── Logging helpers ─────────────────────────────────────────────────────────
# make_logger "PREFIX" [STYLE]
#   STYLE: "bracket" (기본) — [PREFIX] 형식
#          "emoji"          — ▶ ✔ ⚠ ✘ 형식 (build.sh / install.sh용)
# 예: make_logger "IRQ"         → [IRQ] info message
#     make_logger "BUILD" emoji  → ▶ info message
_RT_LOG_PREFIX="RT"
_RT_LOG_STYLE="bracket"

make_logger() {
  _RT_LOG_PREFIX="${1:-RT}"
  _RT_LOG_STYLE="${2:-bracket}"
  _define_log_functions
}

_define_log_functions() {
  if [[ "$_RT_LOG_STYLE" == "emoji" ]]; then
    # emoji 스타일: build.sh / install.sh 호환
    eval 'info()    { echo -e "${BLUE}▶ $*${NC}"; }'
    eval 'warn()    { echo -e "${YELLOW}⚠ $*${NC}"; }'
    eval 'error()   { echo -e "${RED}✘ $*${NC}" >&2; exit 1; }'
    eval 'success() { echo -e "${GREEN}✔ $*${NC}"; }'
    eval 'section() { echo -e "${CYAN}── $*${NC}"; }'
  else
    # bracket 스타일: RT 스크립트 기본
    local p="$_RT_LOG_PREFIX"
    eval "info()    { echo -e \"\${GREEN}[${p}]\${NC} \$*\"; }"
    eval "warn()    { echo -e \"\${YELLOW}[${p}]\${NC} \$*\"; }"
    eval "error()   { echo -e \"\${RED}[${p}]\${NC} \$*\" >&2; exit 1; }"
    eval "success() { echo -e \"\${GREEN}[${p}]\${NC} \$*\"; }"
    eval "section() { echo -e \"\${BLUE}[${p}]\${NC} \$*\"; }"
  fi
}

# 초기 기본 로깅 함수 정의
_define_log_functions

# ── fatal(): error + exit 1 ────────────────────────────────────────────────
# error()와 달리 항상 프로세스를 종료한다.
# 개별 스크립트에서 error()를 재정의할 필요 없이 fatal()을 사용하면 된다.
fatal() {
  echo -e "${RED}[${_RT_LOG_PREFIX:-RT}]${NC} $*" >&2
  exit 1
}

# ── Physical-core ranking (every sysfs topology reader goes through this) ──
# One rule for "physical core N", the same as rtc_base cpu_topology.hpp:
#   * the sibling source is chosen ONCE, from the first cpu with a topology
#     directory (cpu0 may be absent): topology/core_cpus_list, else
#     topology/thread_siblings_list, else the pkg:core_id pair;
#   * cpus are grouped by the minimum of their sibling list (for pkg:core_id,
#     by the pair; a missing package id counts as 0);
#   * a physical core's key is its lowest member cpu; physical cores sorted by
#     key ascending: rank N == "physical core N" == slot N.
# core_id is not a usable key on its own: an SoC that reports the same core_id
# on every CPU folds them all into one core, and x86 firmware numbers cores with
# gaps or puts cpu0's core mid-sequence -- a core_id *number* is never a slot.
# Every cpuN directory present is visited (a missing cpu does not end the walk);
# a cpu whose source file is missing or empty is left out.
# Output: one line per physical core, "rank key member,member,..." (members
# ascending, key == first member); nothing when no cpu has topology.
# `lscpu -p=Core` numbers cores the same way, which is why get_physical_cores
# may still ask it first.
# $1 = cpu root (default: ${RTC_SYSFS_ROOT:-/sys}/devices/system/cpu).
_rt_rank_physical_cores() {
  local cpu_root="${1:-${RTC_SYSFS_ROOT:-/sys}/devices/system/cpu}"
  local src=""

  local -A members=() pair_key=()
  local cpu raw key id pkg core pair
  for cpu in $(_rt_enumerate_online_cpus "$cpu_root"); do
    if [[ -z "$src" ]]; then
      [[ -d "$cpu_root/cpu${cpu}/topology" ]] || continue
      src="core_id"
      if [[ -r "$cpu_root/cpu${cpu}/topology/core_cpus_list" ]]; then
        src="core_cpus_list"
      elif [[ -r "$cpu_root/cpu${cpu}/topology/thread_siblings_list" ]]; then
        src="thread_siblings_list"
      fi
    fi
    if [[ "$src" == "core_id" ]]; then
      core=$(_rt_read_trim "$cpu_root/cpu${cpu}/topology/core_id")
      [[ -z "$core" ]] && continue
      pkg=$(_rt_read_trim "$cpu_root/cpu${cpu}/topology/physical_package_id")
      pair="${pkg:-0}:${core}"
      # cpus arrive ascending, so the first cpu of a pair is its lowest.
      [[ -z "${pair_key[$pair]+x}" ]] && pair_key[$pair]="$cpu"
      key="${pair_key[$pair]}"
    else
      raw=$(_rt_read_trim "$cpu_root/cpu${cpu}/topology/${src}")
      key=""
      for id in $(_rt_parse_cpulist "$raw"); do
        [[ "$id" =~ ^[0-9]+$ ]] || continue
        if [[ -z "$key" ]] || (( id < key )); then key="$id"; fi
      done
      [[ -z "$key" ]] && continue
    fi
    members[$key]="${members[$key]:+${members[$key]},}${cpu}"
  done

  # Rank by lowest member (a list may name a cpu that is not present).
  local rank=0 first list
  while read -r first list; do
    echo "${rank} ${first} ${list}"
    rank=$((rank + 1))
  done < <(for key in "${!members[@]}"; do
             echo "${members[$key]%%,*} ${members[$key]}"
           done | sort -n -k1,1)
}

# ── Physical CPU core count (SMT/HT 제외) ──────────────────────────────────
# nproc은 논리 코어(HT 포함)를 반환하므로, 물리 코어만 카운트한다.
# 예: i7-8700 (6C/12T) → nproc=12 이지만 이 함수는 6을 반환.
# thread_config.hpp의 코어 레이아웃은 물리 코어 기준이므로 반드시 물리 코어를 사용해야 한다.
# sysfs 경로는 $RTC_SYSFS_ROOT (default /sys) 를 따른다 — 테스트는 PATH stub 으로
# lscpu 를 빼야 그 경로를 탄다.
get_physical_cores() {
  # 방법 1: lscpu (가장 빠름).
  # `-p=Core,Socket` 는 헤더(`#` 시작) 외에 일반적으로 빈 줄을 emit 하지 않지만,
  # rtc_tools/launch/thread_layout.py 의 Python mirror 와 정확히 동일한 행 필터를
  # 보장하기 위해 빈 줄도 명시적으로 제외한다 (drift 방지).
  if command -v lscpu &>/dev/null; then
    local count
    count=$(lscpu -p=Core,Socket 2>/dev/null | grep -v '^#' | grep -v '^$' | sort -u | wc -l)
    if [[ "$count" -gt 0 ]]; then
      echo "$count"
      return
    fi
  fi
  # 방법 2: sysfs topology — _rt_rank_physical_cores 가 센 물리 코어 수
  local ranked
  ranked=$(_rt_rank_physical_cores)
  if [[ -n "$ranked" ]]; then
    printf '%s\n' "$ranked" | wc -l
    return
  fi
  # 방법 3: 최후 수단 (VM, 컨테이너 등에서 sysfs 미지원 시)
  nproc --all
}

# ── Physical NIC auto-detection ─────────────────────────────────────────────
# 물리 유선 Ethernet: device 링크가 있고 (가상 인터페이스 제외), type 이 1
# (ARPHRD_ETHER — can0 은 280) 이고, 무선이 아니다.
# UP 상태 NIC를 우선 반환, 없으면 첫 번째 것, 하나도 없으면 아무것도 쓰지 않는다.
detect_physical_nic() {
  local dir first=""
  for dir in "${RTC_SYSFS_ROOT:-/sys}"/class/net/*/; do
    [[ -e "${dir}device" && ! -e "${dir}wireless" && ! -e "${dir}phy80211" ]] || continue
    [[ "$(cat "${dir}type" 2>/dev/null)" == 1 ]] || continue
    if [[ "$(cat "${dir}operstate" 2>/dev/null)" == up ]]; then
      basename "$dir"
      return 0
    fi
    [[ -n "$first" ]] || first="$(basename "$dir")"
  done
  [[ -z "$first" ]] || echo "$first"
}

# ── NVIDIA / Jetson 판정 ────────────────────────────────────────────────────
# Jetson 은 lspci 에 NVIDIA PCI bridge 가 보이지만 데스크톱 NVIDIA 절차 (DKMS ·
# GRUB · xorg) 의 대상이 아니다.
is_jetson() {
  [[ -e "${RTC_ETC_ROOT:-}/etc/nv_tegra_release" ]] && return 0
  tr -d '\0' 2>/dev/null < <(cat "${RTC_PROC_ROOT:-/proc}/device-tree/model" 2>/dev/null) | grep -qi 'jetson'
}

# 데스크톱 NVIDIA GPU 가 있는가: display class (VGA · 3D · Display) 인 NVIDIA 장치.
# 오디오 · bridge 같은 NVIDIA 의 다른 PCI 함수는 세지 않는다.
has_nvidia_display() {
  is_jetson && return 1
  lspci 2>/dev/null | grep -Ei '(VGA compatible|3D|Display) controller' | grep -qi 'nvidia'
}

# ── Root privilege check ────────────────────────────────────────────────────
require_root() {
  if [[ "$EUID" -ne 0 ]]; then
    fatal "Root privileges required. Run: sudo $0"
  fi
}

# ── Host-setup script preamble ──────────────────────────────────────────────
# 인자 오류는 64 (EX_USAGE) 다. 단계 실패 (1) 와 구분되고, 아무것도 바꾸기 전에 난다.
usage_error() {
  echo -e "${RED}[${_RT_LOG_PREFIX:-RT}]${NC} $* (--help 로 사용법 확인)" >&2
  exit 64
}

# 옵션이 없는 setup 스크립트의 인자 검사. root 확인보다 먼저 부른다.
#   $1 = 허용하는 위치 인자 수, $2 = 도움말 함수, 나머지 = 스크립트 인자
# 위치 인자는 RT_POSITIONAL 에 남는다.
parse_setup_args() {
  local max="$1" help_fn="$2"; shift 2
  RT_POSITIONAL=()
  while [[ $# -gt 0 ]]; do
    case "$1" in
      -h|--help) "$help_fn"; exit 0 ;;
      -*) usage_error "알 수 없는 옵션: $1" ;;
      *) RT_POSITIONAL+=("$1") ;;
    esac
    shift
  done
  if (( ${#RT_POSITIONAL[@]} > max )); then
    usage_error "알 수 없는 인자: ${RT_POSITIONAL[$max]}"
  fi
}

# root 로 시스템을 바꾸는 스크립트의 진입점. 인자 = 이 스크립트가 쓰는 fake-root 변수
# (RTC_ETC_ROOT · RTC_PROC_ROOT · RTC_SYSFS_ROOT · RTC_BOOT_ROOT).
#   하나도 없으면 실제 시스템이다: root 를 요구하고 PATH 를 고정한다.
#   하나라도 있으면 테스트다: 전부 있어야 한다 — 빠진 쪽은 실제 시스템에 쓰게 된다.
enter_root_script() {
  local v any=0 missing=""
  for v in "$@"; do
    if [[ -n "${!v:-}" ]]; then any=1; else missing+=" $v"; fi
  done
  if (( any == 0 )); then
    require_root
    export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
  elif [[ -n "$missing" ]]; then
    fatal "fake root 가 일부만 설정됐다 — 빠진 변수:${missing}"
  fi
}

# ── GRUB RT 파라미터 (SSoT) ─────────────────────────────────────────────────
# 한 줄에 하나: name=value 또는 flag. setup_grub_rt.sh 가 쓰고, setup_nvidia_rt.sh 와
# check_rt_setup.sh 가 같은 목록으로 확인한다. isolcpus 는 목록에 없다 — 격리는
# cpu_shield.sh 가 런타임에 한다.
# nohz_full · rcu_nocbs 는 SCHED_FIFO 스레드가 도는 코어와 그 SMT 시블링뿐이다
# (nrt · driver 는 CFS 라 제외; 시블링의 tick 은 RT 코어의 캐시를 무효화한다).
#   processor.max_cstate=1          깊은 C-state 의 wake-up latency 제거
#   clocksource=tsc · tsc=reliable  TSC 고정 (HPET fallback 방지)
#   nmi_watchdog=0                  RT 코어의 주기적 NMI 제거
#   threadirqs · nosoftlockup       IRQ 스레드화, RT 스레드 장시간 점유 경고 끔
rt_grub_params() {
  local rt_cores
  rt_cores=$(get_rt_cores_with_siblings)
  printf '%s\n' "nohz_full=${rt_cores}" "rcu_nocbs=${rt_cores}" \
    "processor.max_cstate=1" "clocksource=tsc" "tsc=reliable" "nmi_watchdog=0" \
    "threadirqs" "nosoftlockup"
}

# rt_grub_params 중 커널 명령줄 $1 (문자열) 에 없는 것을 한 줄에 하나씩.
rt_grub_params_missing() {
  local cmdline=" $1 " p
  while IFS= read -r p; do
    [[ "$cmdline" == *" $p "* ]] || echo "$p"
  done < <(rt_grub_params)
}

# ── Idempotent atomic file write ────────────────────────────────────────────
# 파일 내용이 동일하면 skip, 다르면 백업 후 atomic 으로 덮어쓴다.
#
# Atomicity: same-directory mktemp + mv (rename(2)) — mid-write crash 시
# target 파일은 이전 상태 그대로 유지. systemd/sysctl/grub 등 시스템 설정에 필수.
# 같은 디렉토리에 tmp 를 두는 이유는 rename(2) 가 동일 filesystem 내에서만
# atomic 이기 때문 (cross-fs 는 EXDEV).
#
# Mode preservation: 기존 file 의 mode 를 stat 으로 읽어 보존. 없으면 0644 default.
# 호출처가 write 후 chmod 로 mode 를 조정하는 패턴 (executable script 등) 은 그대로 호환.
#
# Usage: write_file_if_changed "/path/to/file" "$CONTENT" [backup=true]
# Returns: 0 if written, 1 if skipped (already identical)
write_file_if_changed() {
  local file="$1"
  local content="$2"
  local do_backup="${3:-true}"

  if [[ -f "$file" ]] && diff -q <(printf '%s\n' "$content") "$file" &>/dev/null; then
    return 1  # 동일 — skip
  fi

  # 기존 file 의 mode 보존 (없으면 0644)
  local mode="0644"
  if [[ -f "$file" ]]; then
    mode=$(stat -c '%a' "$file" 2>/dev/null || echo "0644")
  fi

  if [[ "$do_backup" == "true" && -f "$file" ]]; then
    cp -p "$file" "${file}.bak.$(date +%Y%m%d_%H%M%S)"
  fi

  # Same-directory tmp 로 atomic 보장. parent 디렉토리는 시스템 경로라 항상 존재.
  local dir tmp
  dir=$(dirname "$file")
  tmp=$(mktemp "${dir}/.$(basename "$file").XXXXXX") || fatal "mktemp failed in ${dir}"

  # printf 로 trailing newline 1개 보장 (systemd/sysctl 관례).
  # tmp 쓰기 실패 시 cleanup.
  if ! printf '%s\n' "$content" > "$tmp"; then
    rm -f "$tmp"
    fatal "Failed to write tmp file ${tmp}"
  fi

  chmod "$mode" "$tmp" 2>/dev/null || true
  mv -f "$tmp" "$file"
  return 0  # 기록됨
}

# ── Temporarily disable executable hook, restore on EXIT ────────────────────
# chmod -x <hook> 후 <command> 를 실행하고, set -e / signal / 정상 종료 어느
# 경로로 빠져나가든 trap EXIT 으로 chmod +x 복원한다.
#
# 배경: dpkg -i 가 /etc/kernel/postinst.d/dkms 를 호출하는데 NVIDIA DKMS 가 RT
# 커널에서 실패하면 dpkg 전체가 실패한다. 이를 우회하려고 hook 을 일시 비활성화
# 해야 하나, dpkg 실패 시 hook 이 영구 비활성화되는 위험이 있다 (set -e + 미복원).
# trap EXIT 으로 무조건 복원 보장.
#
# Usage:
#   with_temporary_disable /etc/kernel/postinst.d/dkms -- dpkg -i pkg1.deb pkg2.deb
#
# Returns: 내부 명령의 exit code (성공/실패 모두 caller 로 propagate)
with_temporary_disable() {
  local hook="$1"; shift
  [[ "$1" == "--" ]] || fatal "with_temporary_disable: '--' separator missing"
  shift

  if [[ ! -f "$hook" ]]; then
    # Hook 자체가 없으면 그냥 명령만 실행
    "$@"
    return $?
  fi

  # 원래 실행 가능 여부 기록 (이미 -x 가 없으면 복원도 -x 추가하지 않음)
  local was_executable=0
  [[ -x "$hook" ]] && was_executable=1

  if [[ "$was_executable" -eq 1 ]]; then
    # trap 은 함수 scope 가 아닌 shell scope 라서 RETURN 으로는 깔끔히 못 잡는다.
    # subshell 로 격리하여 EXIT trap 이 해당 subshell 만 cleanup 하도록 한다.
    (
      # shellcheck disable=SC2154  # rc is assigned inside the trap string (rc=$?)
      trap 'rc=$?; set +e; chmod +x "'"$hook"'" 2>/dev/null; exit $rc' EXIT
      chmod -x "$hook" || exit 1
      "$@"
    )
    return $?
  fi

  # 이미 비활성화 상태였으면 그냥 명령 실행
  "$@"
}

# ── CPU layout helpers ──────────────────────────────────────────────────────
# thread_config.hpp의 코어 레이아웃과 일치하는 IRQ affinity mask 및 코어 범위를 계산.
# nproc --all: isolcpus로 격리된 CPU 포함 전체 논리 코어 수 반환
compute_cpu_layout() {
  LOGICAL_CORES=$(nproc --all)
  TOTAL_CORES=$(get_physical_cores)
  HAS_SMT=0
  if [[ "$LOGICAL_CORES" -ne "$TOTAL_CORES" ]]; then
    HAS_SMT=1
  fi

  # Layout v4.1: Core 0 alone is reserved for OS / DDS / IRQ on every tier.
  # The RT cluster (rt_control, rt_callback, mpc_*) starts at Core 1.
  OS_CORES_DESC="0"
  OS_PHYS_START=0
  OS_PHYS_END=0
  RT_CORES_START=1
  RT_CORES_END=$((TOTAL_CORES - 1))

  # SMT-aware IRQ affinity mask (HT 시블링 포함)
  IRQ_AFFINITY_MASK=$(compute_irq_affinity_mask)
}

# ── SMT-aware IRQ affinity mask 계산 ────────────────────────────────────────
# 비-SMT: 물리 코어 기반 단순 mask (0x1 또는 0x3)
# SMT: OS 물리 코어의 HT 시블링까지 포함한 mask
# 예: 8C/16T에서 물리 Core 0,1 → 논리 CPU 0,1,8,9 → mask=0x303
compute_irq_affinity_mask() {
  local logical
  logical=$(nproc --all)
  local physical
  physical=$(get_physical_cores)

  if [[ "$logical" -eq "$physical" ]]; then
    # 비-SMT: Core 0 만 OS / IRQ (layout v4.1) → mask = 0x1
    echo "1"
    return
  fi

  # SMT: Core 0 의 HT 시블링까지 포함한 bitmask (layout v4.1)
  # OS_PHYS_END 는 compute_cpu_layout 이 설정. 단독 호출 시 0 fallback.
  local os_end="${OS_PHYS_END:-0}"

  # 물리 코어 번호는 _rt_rank_physical_cores 의 rank 다 (core_id 값이 아니다).
  # 이 member 순회만 $RTC_SYSFS_ROOT 를 따르고, 위 SMT 판정은 호스트의
  # nproc / get_physical_cores (lscpu 우선) 를 본다 — 테스트는 PATH stub 으로
  # 둘 다 mock 에 맞춘다.
  local mask=0 rank _key members cpu
  while read -r rank _key members; do
    (( rank <= os_end )) || continue
    for cpu in ${members//,/ }; do
      mask=$((mask | (1 << cpu)))
    done
  done < <(_rt_rank_physical_cores)

  printf '%x' "$mask"
}

# ── OS 물리 코어에 속하는 논리 CPU 목록 ────────────────────────────────────
# 물리 코어 (rank, _rt_rank_physical_cores) OS_PHYS_START..OS_PHYS_END 의 논리
# CPU, 공백 구분 오름차순. $RTC_SYSFS_ROOT 를 따른다.
get_os_logical_cpus() {
  local start="${OS_PHYS_START:-0}" end="${OS_PHYS_END:-0}"
  local os_cpus=() rank _key members
  while read -r rank _key members; do
    (( rank >= start && rank <= end )) || continue
    # shellcheck disable=SC2206  # split on the commas of the member list
    os_cpus+=(${members//,/ })
  done < <(_rt_rank_physical_cores)
  echo "${os_cpus[*]}"
}

# ── isolcpus 기대값 계산 (SMT 시블링 포함) ─────────────────────────────────
# 비-SMT: 단순 범위 (예: "2-5")
# SMT: OS 물리 코어의 HT 시블링을 제외한 나머지 (예: "2-5,8-11")
# 비-OS 코어 전체 (RT + nrt + driver) — check_rt_setup.sh 의 cset shield 검증에 쓴다.
# nohz_full / rcu_nocbs 는 이보다 좁은 get_rt_cores_with_siblings() 를 쓴다.
compute_expected_isolated() {
  if [[ "$HAS_SMT" -eq 0 ]]; then
    # Layout v4.1: RT cluster starts at Core 1 on every tier.
    echo "1-$((TOTAL_CORES - 1))"
    return
  fi

  local os_cpus
  os_cpus=$(get_os_logical_cpus)

  local isolated_list=()
  for ((cpu=0; cpu<LOGICAL_CORES; cpu++)); do
    local is_os=0
    for os_cpu in $os_cpus; do
      if [[ "$cpu" -eq "$os_cpu" ]]; then
        is_os=1
        break
      fi
    done
    if [[ "$is_os" -eq 0 ]]; then
      isolated_list+=("$cpu")
    fi
  done

  # 연속된 번호를 범위 표기로 변환 (예: 2 3 4 5 8 9 10 11 → "2-5,8-11")
  _format_cpu_range "${isolated_list[@]}"
}

# ── CPU 번호 배열을 범위 표기 문자열로 변환 ─────────────────────────────────
# 예: _format_cpu_range 2 3 4 5 8 9 10 11 → "2-5,8-11"
_format_cpu_range() {
  local result=""
  local range_start="" range_end=""
  for cpu in "$@"; do
    if [[ -z "$range_start" ]]; then
      range_start=$cpu
      range_end=$cpu
    elif [[ "$cpu" -eq $((range_end + 1)) ]]; then
      range_end=$cpu
    else
      if [[ "$range_start" -eq "$range_end" ]]; then
        result="${result:+${result},}${range_start}"
      else
        result="${result:+${result},}${range_start}-${range_end}"
      fi
      range_start=$cpu
      range_end=$cpu
    fi
  done
  if [[ -n "$range_start" ]]; then
    if [[ "$range_start" -eq "$range_end" ]]; then
      result="${result:+${result},}${range_start}"
    else
      result="${result:+${result},}${range_start}-${range_end}"
    fi
  fi
  echo "$result"
}

# ── CPU shield 자동 관리 (빌드 전) ──────────────────────────────────────────
# cset shield가 활성이면 자동 해제하여 전체 코어로 빌드한다.
# isolcpus(GRUB 고정)는 재부팅 없이 해제 불가 → 경고만 출력.
# $1: cpu_shield.sh 경로 (선택)
auto_release_cpu_shield() {
  local shield_script="${1:-}"
  local isolated
  isolated=$(cat /sys/devices/system/cpu/isolated 2>/dev/null || echo "")

  if [[ -z "$isolated" ]]; then
    return 0  # 격리 없음 → 전체 코어 사용 가능
  fi

  local available total
  available=$(nproc)
  total=$(nproc --all)
  warn "CPU 격리 감지: Core ${isolated} 격리 중 (${available}/${total} 코어 사용 가능)"

  # Case 1: cset shield 활성 → 자동 해제
  if command -v cset &>/dev/null && cset shield -s 2>/dev/null | grep -q "user"; then
    info "cset shield 감지 → 빌드를 위해 자동 해제 중..."
    if [[ -n "$shield_script" && -f "$shield_script" ]]; then
      sudo bash "$shield_script" off 2>/dev/null || sudo cset shield --reset 2>/dev/null || true
    else
      sudo cset shield --reset 2>/dev/null || true
    fi
    success "CPU 격리 해제 완료 — 전체 ${total} 코어로 빌드합니다"
    return 0
  fi

  # Case 2: isolcpus (GRUB 고정) → 해제 불가, 경고만
  if grep -q "isolcpus=" /proc/cmdline 2>/dev/null; then
    warn "isolcpus GRUB 파라미터 감지 — 재부팅 없이 해제 불가"
    warn "빌드에 ${available}/${total} 코어만 사용됩니다"
    warn "권장: isolcpus를 GRUB에서 제거하고 cset shield 방식으로 전환하세요"
    return 0
  fi

  return 0
}

# ── Workspace structure check ───────────────────────────────────────────────
# ROS2 워크스페이스 디렉토리 구조를 검증하고 WORKSPACE 전역 변수를 설정한다.
# $1: 스크립트 디렉토리 (기본: 호출자의 BASH_SOURCE[0] 기준)
check_workspace_structure() {
  local script_dir="${1:-$(cd "$(dirname "${BASH_SOURCE[1]}")" && pwd)}"
  info "Checking workspace directory structure..."
  local src_dir
  src_dir="$(dirname "$script_dir")"
  local detected_ws
  detected_ws="$(dirname "$src_dir")"

  if [[ "$(basename "$src_dir")" != "src" ]]; then
    echo -e "${RED}✘ Invalid directory structure. ROS2 packages must be located inside a 'src' directory.${NC}"
    echo -e "  Expected: ${BOLD}<workspace_dir>/src/<repository_name>${NC}"
    echo -e "  Current:  ${BOLD}${script_dir}${NC}"
    echo -e "  Example:  mkdir -p ~/ros2_ws/ur5e_ws/src && mv ${script_dir} ~/ros2_ws/ur5e_ws/src/"
    exit 1
  fi

  WORKSPACE="$detected_ws"
  success "Workspace correctly configured at: $WORKSPACE"
}

# ── ROS2 auto-source ─────────────────────────────────────────────────────────
# ros2 커맨드가 PATH에 없으면 /opt/ros/ 에서 탐색 후 자동 소싱.
ensure_ros2_sourced() {
  if command -v ros2 &>/dev/null; then
    return 0
  fi

  warn "ros2 command not found in PATH. Searching /opt/ros/ ..."
  if [[ -f /opt/ros/jazzy/setup.bash ]]; then
    info "Found ROS2 jazzy at /opt/ros/jazzy — sourcing setup.bash ..."
    # shellcheck source=/dev/null
    source /opt/ros/jazzy/setup.bash || true
    success "ROS2 jazzy sourced"
    return 0
  fi

  fatal "ROS2 not found. Install ROS2 or source setup.bash before running this script"
}

# ── systemd oneshot 서비스 생성 헬퍼 ────────────────────────────────────────
# Usage: create_oneshot_service "SERVICE_PATH" "DESCRIPTION" "EXEC_START" "AFTER" "WANTED_BY"
# Returns: 0 if created/updated, 1 if already identical
create_oneshot_service() {
  local service_path="$1"
  local description="$2"
  local exec_start="$3"
  local after="${4:-multi-user.target}"
  local wanted_by="${5:-multi-user.target}"

  local content="[Unit]
Description=${description}
After=${after}

[Service]
Type=oneshot
ExecStart=${exec_start}
RemainAfterExit=yes

[Install]
WantedBy=${wanted_by}"

  if write_file_if_changed "$service_path" "$content"; then
    return 0  # 생성/변경됨
  fi
  return 1  # 이미 동일
}

# ── Venv detection helpers ──────────────────────────────────────────────────
# venv 활성 여부 확인
is_venv_active() {
  [[ -n "${VIRTUAL_ENV:-}" ]]
}

# ROS 2 apt 패키지가 기대하는 배포판 python — workspace .venv 의 base 이자 CMake 가
# 쓰는 인터프리터의 단일 출처. apt 가 까는 python 모듈 (catkin_pkg · python3-yaml …)
# 은 /usr/lib/python3/dist-packages 에 있고, 이 경로를 sys.path 에 넣는 것은 Debian
# 이 패치한 인터프리터다 (uv-managed python 은 --system-site-packages 여도 자기
# prefix 의 site-packages 만 본다 — uv 0.11.16 · cpython 3.12.13 실측).
#
# 기본값은 /usr/bin/python3 의 해석 경로 (24.04 → python3.12).
# venv 링크도 PATH 도 따라가지 않는다 — 따라가면 venv 의 base 나 PATH 앞의 python3.X
# (uv python install 이 ~/.local/bin 에 까는 것, 다른 control project 의 python) 가
# 나온다. RTC_SYSTEM_PYTHON 으로 덮어쓸 수 있다.
get_system_python() {
  if [[ -n "${RTC_SYSTEM_PYTHON:-}" ]]; then
    echo "${RTC_SYSTEM_PYTHON}"
  else
    readlink -f /usr/bin/python3
  fi
}

# venv 가 get_system_python 을 base 로, system-site-packages 를 켠 채 만들어졌는지.
# 버전이 맞아도 base 가 uv-managed 면 ROS 의 apt python 모듈을 못 본다. -x 는 링크를
# 따라가므로 base 가 사라진 venv (release upgrade 뒤) 도 무효가 된다 — readlink -f 는
# 없는 경로도 그대로 출력해 문자열 비교만으로는 같아 보인다.
venv_uses_system_python() {
  local venv_dir="$1" sys_py
  sys_py=$(get_system_python)
  [[ -x "${venv_dir}/bin/python" && -x "${sys_py}" ]] || return 1
  grep -qxE 'include-system-site-packages *= *true' "${venv_dir}/pyvenv.cfg" 2>/dev/null || return 1
  [[ "$(readlink -f "${venv_dir}/bin/python")" == "$(readlink -f "${sys_py}")" ]]
}

# build.sh 의 CMake Python 인자를 CMAKE_ARGS 에 붙인다. venv 유무와 무관하게
# get_system_python 으로 고정한다 — 고정하지 않으면 FindPython 이 **PATH 디렉토리
# 순서**로 찾아 (ament 의 unversioned-first 는 한 디렉토리 안의 이름 순서일 뿐이다)
# PATH 앞의 python3.X 를 잡고 catkin_pkg 를 못 본다. ament_cmake 는 모든 package.xml
# 을 이 인터프리터로 파싱하므로 (package_xml_2_cmake.py) 여기서 먼저 확인한다.
# 성공 0, 인터프리터가 catkin_pkg · ament_package 를 못 보면 1 (CMAKE_ARGS 불변).
# CMAKE_PYTHON 에 고른 경로를 남긴다. 활성 venv 의 base 가 틀리면 경고만 한다 —
# 빌드는 영향이 없지만 그 venv 안에서 ROS python 모듈이 import 되지 않는다.
append_cmake_python_args() {
  CMAKE_PYTHON=$(get_system_python)
  "${CMAKE_PYTHON}" -c 'import catkin_pkg, ament_package' >/dev/null 2>&1 || return 1
  if is_venv_active && ! venv_uses_system_python "${VIRTUAL_ENV}"; then
    warn "Active venv ${VIRTUAL_ENV} is not based on ${CMAKE_PYTHON} with system-site-packages —"
    warn "  ROS Python modules (rclpy, yaml, catkin_pkg) will not import inside it."
    warn "  Workspace .venv: re-run ./install.sh (recreates it). Other venvs: uv venv --python ${CMAKE_PYTHON} --system-site-packages <dir>"
  fi
  CMAKE_ARGS+=("-DPython3_EXECUTABLE=${CMAKE_PYTHON}" "-DPython3_FIND_VIRTUALENV=STANDARD")
}

# ── deps.repos 읽기 (build_deps.sh / install_deps.sh 공유) ───────────────────
# deps_repo_field <deps.repos> <이름> <필드> — 없으면 빈 문자열. 이 repo 의 deps.repos
# 형식 (이름 2칸 · 필드 4칸 들여쓰기) 만 읽는다: vcstool · PyYAML 없이 돌아야 한다.
deps_repo_field() {
  awk -v name="$2" -v field="$3" '
    /^  [^ ]/ { hit = ($1 == name ":") }
    hit && /^    / && $1 == field ":" { print $2; exit }
  ' "$1"
}

# deps_stack_problem <deps/stack> <deps.repos> — 이 prefix 로 패키지를 빌드할 수 없는
# 이유. 쓸 수 있으면 아무것도 쓰지 않는다. rtc_deps.cmake 가 configure 에서 하는 판정과 같다.
deps_stack_problem() {
  local stamp="$1/rtc_deps_stamp.cmake" sha
  if [[ ! -f "$stamp" ]]; then
    echo "missing or incomplete (no ${stamp})"
    return
  fi
  sha="$(sha256sum "$2" | cut -d' ' -f1)"
  grep -qF "set(RTC_DEPS_REPOS_SHA256 \"${sha}\")" "$stamp" \
    || echo "built from another deps.repos than this checkout's"
}

# ── 빌드 병렬도 (build.sh / setup_env.sh / build_deps.sh 공유) ───────────────
# colcon 의 병렬도는 두 층이다: 동시에 빌드하는 패키지 수 (--parallel-workers) 와
# 패키지 안의 make job 수. colcon-cmake 는 MAKEFLAGS 에 -j/-l 이 없으면
# `-j<논리 코어> -l<논리 코어>` 를 직접 붙이고, -l 은 loadavg 만 볼 뿐 메모리는
# 보지 않는다. 무거운 TU 하나가 컴파일러 메모리를 3.5 GB 까지 쓰므로 (실측,
# rtc_urdf_bridge/src/rt_model_handle.cpp) 코어가 많고 RAM 이 그만큼 크지 않은
# 호스트는 기본값만으로 OOM 에 닿는다. 그래서 패키지는 한 번에 하나씩 빌드하고
# (.colcon/defaults.yaml) make job 수를 MAKEFLAGS 로 고정한다.

# job 하나에 잡는 메모리. 실측 최악 3.5 GB 가 들어가는 값.
_RTC_BUILD_MEM_PER_JOB_MB=4096

is_positive_int() {
  [[ "${1:-}" =~ ^[1-9][0-9]*$ ]]
}

# MemTotal (kB). $RTC_PROC_MEMINFO 로 테스트에서 덮어쓴다. 못 읽으면 빈 문자열 —
# 실패 코드가 아니다: `x="$(get_mem_total_kb)"` 가 `set -e` 인 caller 를 죽이지 않게.
get_mem_total_kb() {
  awk '/^MemTotal:/ {print $2; exit}' "${RTC_PROC_MEMINFO:-/proc/meminfo}" 2>/dev/null || true
}

# make job 수 = min(물리 코어 $1, RAM $2 kB / 4 GB), 최소 1. 순수 함수.
# SMT 형제는 세지 않는다 — 6C/12T 에서 -j8 은 -j6 보다 8% 빠르고 31% 더 쓴다 (실측).
# MemTotal 은 공칭 용량보다 조금 작으므로 (32 GB → 약 31.3 GiB) 내림이 아니라
# 반올림한다. 메모리를 못 읽으면 ($2 가 양의 정수가 아니면) 코어 수를 믿지 않고
# 2 로 떨어진다 — 느린 빌드는 다시 돌리면 되지만 OOM 은 호스트를 세운다.
build_jobs_for() {
  local cores="${1:-}" mem_kb="${2:-}"
  is_positive_int "$cores" || cores=1
  if ! is_positive_int "$mem_kb"; then
    echo $(( cores < 2 ? cores : 2 ))
    return
  fi
  local by_mem=$(( (mem_kb / 1024 + _RTC_BUILD_MEM_PER_JOB_MB / 2) / _RTC_BUILD_MEM_PER_JOB_MB ))
  (( by_mem < 1 )) && by_mem=1
  echo $(( cores < by_mem ? cores : by_mem ))
}

# 이 호스트의 기본 make job 수.
get_default_build_jobs() {
  build_jobs_for "$(get_physical_cores)" "$(get_mem_total_kb)"
}

# MAKEFLAGS 문자열($1)에 -j / --jobs 가 있으면 0.
makeflags_has_jobs() {
  local w
  local -a words=()
  read -r -a words <<<"${1:-}"
  for w in "${words[@]}"; do
    case "$w" in
      -j|-j[0-9]*|--jobs|--jobs=*) return 0 ;;
    esac
  done
  return 1
}

# MAKEFLAGS 문자열($1)의 -j / --jobs 를 전부 지우고 -j$2 를 붙여 출력한다.
# 다른 플래그 (-k, -l 등) 는 순서대로 보존한다.
makeflags_set_jobs() {
  local n="$2" w skip_count=0
  local -a words=() kept=()
  read -r -a words <<<"${1:-}"
  for w in "${words[@]}"; do
    if (( skip_count )); then
      skip_count=0
      [[ "$w" =~ ^[0-9]+$ ]] && continue
    fi
    case "$w" in
      -j|--jobs) skip_count=1; continue ;;
      -j[0-9]*|--jobs=*) continue ;;
    esac
    kept+=("$w")
  done
  kept+=("-j${n}")
  echo "${kept[*]}"
}

# MAKEFLAGS 문자열($1)의 job 수를 출력한다 (마지막 것이 이긴다). 없거나 숫자 없는
# `-j` (무제한) 면 빈 문자열.
makeflags_get_jobs() {
  local w prev="" jobs=""
  local -a words=()
  read -r -a words <<<"${1:-}"
  for w in "${words[@]}"; do
    case "$w" in
      -j|--jobs) jobs="" ;;
      -j[0-9]*) jobs="${w#-j}" ;;
      --jobs=*) jobs="${w#--jobs=}" ;;
      *) [[ "$prev" == "-j" || "$prev" == "--jobs" ]] && [[ "$w" =~ ^[0-9]+$ ]] && jobs="$w" ;;
    esac
    prev="$w"
  done
  echo "$jobs"
}

# export 할 MAKEFLAGS 를 출력한다. job 수의 우선순위:
#   $1 (CLI -j) > $RTC_BUILD_JOBS > 기존 MAKEFLAGS 의 -j > get_default_build_jobs
# 사용자가 MAKEFLAGS 에 직접 넣은 -j 는 명시적 knob 이 없는 한 건드리지 않는다.
# knob 이 양의 정수가 아니면 아무것도 출력하지 않고 2 를 반환한다.
resolve_build_makeflags() {
  local jobs="${1:-${RTC_BUILD_JOBS:-}}"
  if [[ -z "$jobs" ]]; then
    if makeflags_has_jobs "${MAKEFLAGS:-}"; then
      echo "${MAKEFLAGS}"
      return 0
    fi
    jobs="$(get_default_build_jobs)"
  fi
  is_positive_int "$jobs" || return 2
  makeflags_set_jobs "${MAKEFLAGS:-}" "$jobs"
}

# ── 빌드 메모리 상한 (build.sh / build_deps.sh 공유) ─────────────────────────
# job 수 산정은 평균을 맞추는 장치다 — job 당 4 GB 는 최악 TU 하나가 들어가는
# 값이지 모든 job 이 동시에 최악인 경우의 합이 아니고, 빌드 밖에서 메모리를 쓰는
# 프로그램도 계산에 없다. 그 꼬리는 상한으로 막는다: 빌드를 MemoryMax 가 걸린
# systemd user scope 에서 돌리면 한도를 넘는 순간 그 scope 안의 프로세스가 OOM
# 으로 죽고 호스트는 남는다.
#
# 기본 상한은 두 값 중 작은 쪽이다:
#   - MemTotal 의 75%
#   - 지금 비어 있는 메모리 (MemAvailable) 의 90% — sim · IDE · 브라우저가 이미
#     10 GB 를 쓰는 호스트에서 "RAM 의 75%" 는 빌드에 없는 메모리를 약속한다.
#     scope 한도에 닿기 전에 호스트가 먼저 swap 에 빠진다.
# swap 은 MemTotal 의 25% 까지 허용한다. 0 으로 막으면 RAM 이 작은 호스트의 기본
# 빌드가 성립하지 않는다: 4 GB 호스트는 상한이 3 GB 인데 최악 TU 가 3.5 GB 다.
# RAM 상한 + swap 허용 = MemTotal 이 job 산정식이 가정한 예산 (job × 4 GB) 과
# 맞는다. $RTC_BUILD_MEM_MAX 를 직접 주면 그 값이 전부다 — swap 허용 없이 엄격하다.

# 상한으로 받는 최소값. 이보다 작으면 probe 나 colcon 자체가 OOM 으로 죽어
# "상한을 걸 수 없는 호스트" 로 오진된다.
_RTC_BUILD_MEM_MIN_MB=64

# MemAvailable (kB). 못 읽으면 빈 문자열 (get_mem_total_kb 와 같은 계약).
get_mem_available_kb() {
  awk '/^MemAvailable:/ {print $2; exit}' "${RTC_PROC_MEMINFO:-/proc/meminfo}" 2>/dev/null || true
}

# systemd 크기 표기 ($1) 를 MB 로. 받는 형태는 <N>M · <N>G · <N>T · <1-100>% 뿐이다.
#   - 단위 없는 수는 systemd 에서 **바이트**다 (`24` = 24 바이트) — 거부한다.
#   - K 단위와 100% 초과도 쓸 수 있는 상한이 아니다.
# 형태가 틀리거나 _RTC_BUILD_MEM_MIN_MB 보다 작으면 2. $2 = MemTotal kB (% 환산용).
_build_mem_size_to_mb() {
  local v="$1" total_kb="${2:-}" mb
  if [[ "$v" =~ ^([1-9][0-9]*)([MGT])$ ]]; then
    mb="${BASH_REMATCH[1]}"
    case "${BASH_REMATCH[2]}" in
      G) mb=$(( mb * 1024 )) ;;
      T) mb=$(( mb * 1024 * 1024 )) ;;
    esac
  elif [[ "$v" =~ ^([1-9][0-9]?|100)%$ ]]; then
    local pct="${BASH_REMATCH[1]}"  # is_positive_int 도 =~ 를 써서 BASH_REMATCH 를 덮는다
    is_positive_int "$total_kb" || return 2
    mb=$(( total_kb / 1024 * pct / 100 ))
  else
    return 2
  fi
  (( mb >= _RTC_BUILD_MEM_MIN_MB )) || return 2
  echo "$mb"
}

# RAM 상한을 systemd 크기 표기로 출력한다. $RTC_BUILD_MEM_MAX 로 덮어쓴다:
#   24G · 20000M · 60% (물리 메모리 대비) / 0 · off · none (끔).
# 꺼졌거나 메모리를 못 읽으면 빈 문자열. 표기가 틀리면 2 (위 _build_mem_size_to_mb).
get_build_mem_max() {
  local v="${RTC_BUILD_MEM_MAX:-}" total_kb avail_kb cap_mb avail_mb
  total_kb="$(get_mem_total_kb)"
  case "$v" in
    0|off|none) return 0 ;;
    "")
      is_positive_int "$total_kb" || return 0
      cap_mb=$(( total_kb * 3 / 4 / 1024 ))
      avail_kb="$(get_mem_available_kb)"
      if is_positive_int "$avail_kb"; then
        avail_mb=$(( avail_kb * 9 / 10 / 1024 ))
        (( avail_mb < cap_mb )) && cap_mb="$avail_mb"
      fi
      # 거의 다 찬 호스트에서도 빌드가 시작은 해서 "메모리 부족" 을 말하게 한다.
      (( cap_mb < 256 )) && cap_mb=256
      echo "${cap_mb}M" ;;
    *)
      _build_mem_size_to_mb "$v" "$total_kb" >/dev/null || return 2
      echo "$v" ;;
  esac
}

# 그 상한과 함께 허용할 swap 을 systemd 크기 표기로 출력한다: 기본 상한이면
# MemTotal 의 25%, $RTC_BUILD_MEM_MAX 를 직접 줬으면 0.
get_build_swap_max() {
  local total_kb
  if [[ -n "${RTC_BUILD_MEM_MAX:-}" ]]; then
    echo 0
    return
  fi
  total_kb="$(get_mem_total_kb)"
  if is_positive_int "$total_kb"; then
    echo "$(( total_kb / 4 / 1024 ))M"
  else
    echo 0
  fi
}

# 상한이 걸린 scope 로 명령을 감쌀 prefix 를 BUILD_MEM_SCOPE_PREFIX 배열에 채운다
# (`"${BUILD_MEM_SCOPE_PREFIX[@]}" colcon build …`, 끝난 뒤 build_mem_scope_end).
# 함께 채우는 전역:
#   BUILD_MEM_SCOPE_MAX  — 적용하려던 RAM 상한 (꺼졌으면 빈 문자열)
#   BUILD_MEM_SCOPE_SWAP — 허용하는 swap
#   BUILD_MEM_SCOPE_UNIT — scope unit 이름 (실제로 걸렸을 때만)
#   BUILD_MEM_SCOPE_WHY  — 못 건 이유: no-session (systemd user session 없음 —
#                          컨테이너 · CI · lingering 없는 ssh) / not-enforced (scope 는
#                          만들어지지만 한도가 안 걸림 — cgroup v1/hybrid, memory
#                          controller 미위임)
# 못 걸면 prefix 는 비고 0 을 반환한다 — 빌드는 상한 없이 돈다. $RTC_BUILD_MEM_MAX
# 표기가 틀리면 2.
build_mem_scope_prefix() {
  BUILD_MEM_SCOPE_PREFIX=()
  BUILD_MEM_SCOPE_UNIT=""
  BUILD_MEM_SCOPE_WHY=""
  BUILD_MEM_SCOPE_SWAP=""
  BUILD_MEM_SCOPE_EVENTS=""
  BUILD_MEM_SCOPE_MAX="$(get_build_mem_max)" || return 2
  [[ -n "$BUILD_MEM_SCOPE_MAX" ]] || return 0
  BUILD_MEM_SCOPE_SWAP="$(get_build_swap_max)"
  BUILD_MEM_SCOPE_WHY="no-session"
  command -v systemd-run >/dev/null 2>&1 || return 0
  # --collect: 실패한 probe 가 failed unit 으로 남지 않게.
  systemd-run --user --scope --quiet --collect true >/dev/null 2>&1 || return 0

  # scope 를 만들 수 있어도 한도가 **실제로 걸렸는지**는 읽어 봐야 안다. cgroup
  # v1/hybrid 는 MemoryMax 를 무시하고, memory controller 가 user 에 위임되지
  # 않았으면 scope 의 cgroup 에 memory.max 가 없다. probe 는 scope 안에서 자기
  # cgroup 의 memory.max 를 읽어 숫자인지 본다 ("max" 나 파일 부재면 실패).
  BUILD_MEM_SCOPE_WHY="not-enforced"
  local -a limits=(-p "MemoryMax=${BUILD_MEM_SCOPE_MAX}" -p "MemorySwapMax=${BUILD_MEM_SCOPE_SWAP}")
  # shellcheck disable=SC2016  # $(…) 는 scope 안의 sh 가 펼친다
  systemd-run --user --scope --quiet --collect "${limits[@]}" sh -c \
    '[ "$(cat "/sys/fs/cgroup$(sed -n "s/^0:://p" /proc/self/cgroup)/memory.max" 2>/dev/null)" -gt 0 ]' \
    >/dev/null 2>&1 || return 0

  BUILD_MEM_SCOPE_WHY=""
  BUILD_MEM_SCOPE_UNIT="rtc-build-$$-${RANDOM}"
  BUILD_MEM_SCOPE_EVENTS="${TMPDIR:-/tmp}/${BUILD_MEM_SCOPE_UNIT}.oom"
  # 명령은 얇은 sh 를 거쳐 돈다: 끝난 뒤 scope cgroup 의 OOM kill 수를 $0 (파일) 에
  # 남긴다. systemd 253 미만은 scope 에 OOMPolicy 가 없어 OOM 이 나도 scope 가
  # 정지하지 않고 Result 도 oom-kill 이 되지 않는다 (Ubuntu 22.04 는 249) — 그
  # 호스트에서 OOM 을 아는 길은 이 수뿐이다. $RTC_BUILD_CGROUP_EVENTS 는 테스트 seam.
  local events_src='/sys/fs/cgroup$(sed -n "s/^0:://p" /proc/self/cgroup)/memory.events'
  [[ -n "${RTC_BUILD_CGROUP_EVENTS:-}" ]] && events_src="${RTC_BUILD_CGROUP_EVENTS}"
  local wrapper='"$@"; rc=$?; sed -n "s/^oom_kill //p" "'"${events_src}"'" >"$0" 2>/dev/null; exit "$rc"'
  BUILD_MEM_SCOPE_PREFIX=(systemd-run --user --scope --quiet
    "--unit=${BUILD_MEM_SCOPE_UNIT}" "${limits[@]}" --
    sh -c "$wrapper" "$BUILD_MEM_SCOPE_EVENTS")
}

# scope 안의 명령이 끝난 뒤 (성공이든 실패든) 부른다. scope 가 메모리 상한에 닿아
# 프로세스를 잃었으면 BUILD_MEM_SCOPE_OOM=1, 아니면 0 — 컴파일 에러와 메모리 부족을
# 가른다. 근거는 둘 중 하나다:
#   - unit 의 Result=oom-kill (systemd ≥ 253: OOMPolicy=stop 이 scope 전체를 끝낸다)
#   - wrapper 가 남긴 cgroup memory.events 의 oom_kill > 0 (그 이전 systemd: scope 는
#     계속 돌고 make 가 "Killed signal" 로 실패한다)
# failed 로 남은 unit 과 기록 파일도 여기서 지운다.
build_mem_scope_end() {
  BUILD_MEM_SCOPE_OOM=0
  [[ -n "${BUILD_MEM_SCOPE_UNIT:-}" ]] || return 0
  local result kills=""
  result="$(systemctl --user show "${BUILD_MEM_SCOPE_UNIT}.scope" -p Result --value 2>/dev/null)" || true
  systemctl --user reset-failed "${BUILD_MEM_SCOPE_UNIT}.scope" >/dev/null 2>&1 || true
  if [[ -f "${BUILD_MEM_SCOPE_EVENTS:-}" ]]; then
    kills="$(cat "$BUILD_MEM_SCOPE_EVENTS" 2>/dev/null)" || true
    rm -f "$BUILD_MEM_SCOPE_EVENTS"
  fi
  if [[ "$result" == "oom-kill" ]] || is_positive_int "$kills"; then
    BUILD_MEM_SCOPE_OOM=1
  fi
  return 0
}

# 상한을 한 줄로 — build.sh 와 print_build_host_summary 가 같은 말을 쓰게.
describe_build_mem_scope() {
  if [[ -n "${BUILD_MEM_SCOPE_UNIT:-}" ]]; then
    echo "${BUILD_MEM_SCOPE_MAX} RAM + ${BUILD_MEM_SCOPE_SWAP} swap"
  elif [[ -z "${BUILD_MEM_SCOPE_MAX:-}" ]]; then
    echo "off"
  elif [[ "${BUILD_MEM_SCOPE_WHY:-}" == "not-enforced" ]]; then
    echo "unavailable — this host does not enforce it (needs cgroup v2 with the memory controller delegated to the user)"
  else
    echo "unavailable — no systemd user session here (containers, CI, ssh without lingering)"
  fi
}

# `colcon build --symlink-install` 은 소스에서 지운 파일의 링크를 install 에 남긴다:
# 다시 빌드해도 그대로다. 대상이 없는 링크는 share 를 훑는 테스트를 실패시키고, 이름만
# 보는 조회 (`ros2 launch` 의 파일 찾기) 에는 아직 있는 파일로 보인다.
# $1 (install 의 한 패키지 디렉토리) 에서 **대상이 $2 (소스 루트) 아래였던 끊긴
# 링크**만 지우고, 지운 경로를 한 줄씩 출력한다. 살아 있는 링크와, 다른 곳 (build/ ·
# /opt) 을 가리키는 끊긴 링크는 건드리지 않는다 — 그것은 이 스크립트가 아는 잔재가
# 아니다. 항상 0 을 반환한다.
prune_dangling_install_links() {
  local dir="$1" root="${2%/}" real link target
  [[ -d "$dir" && -n "$root" ]] || return 0
  real="$(cd "$root" 2>/dev/null && pwd -P)" || real="$root"
  while IFS= read -r -d '' link; do
    target="$(readlink -- "$link" 2>/dev/null)" || continue
    [[ "$target" == "$root"/* || "$target" == "$real"/* ]] || continue
    rm -f -- "$link" && echo "$link"
  done < <(find "$dir" -xtype l -print0 2>/dev/null)
  return 0
}

# install_link_into_sources <install/pkg> <dir>... — <dir> 안을 가리키는 링크 하나. 없으면
# 아무것도 쓰지 않는다. --no-symlink 빌드가 링크로 만든 트리 위에 도는 것을 막는 데 쓴다.
install_link_into_sources() {
  local dir="$1" root link target
  shift
  while IFS= read -r -d '' link; do
    target="$(readlink -- "$link")"
    for root in "$@"; do
      if [[ "$target" == "${root%/}"/* || "$target" == "$(readlink -f -- "$root")"/* ]]; then
        echo "$link"
        return 0
      fi
    done
  done < <(find "$dir" -type l -print0 2>/dev/null)
  return 0
}

# 이 호스트에서 빌드가 어떻게 돌지 — job 수 · 메모리 상한 · ccache — 를 한 줄씩
# 알린다. install.sh 가 설치 뒤와 `verify` 모드에서 부른다: 세 가지 모두 없어도
# 빌드는 되므로, 빠진 것은 여기서 말하지 않으면 아무도 모른다. 항상 0 을 반환한다.
print_build_host_summary() {
  local cores mem_kb
  cores="$(get_physical_cores)"
  mem_kb="$(get_mem_total_kb)"
  if is_positive_int "$mem_kb"; then
    info "Build host: ${cores} physical cores, $(( mem_kb / 1024 )) MB RAM → make -j$(get_default_build_jobs) by default (-j N / RTC_BUILD_JOBS)"
  else
    warn "Build host: ${cores} physical cores, RAM unreadable → make -j$(get_default_build_jobs) (conservative fallback)"
  fi

  if ! build_mem_scope_prefix; then
    warn "Memory cap: RTC_BUILD_MEM_MAX='${RTC_BUILD_MEM_MAX:-}' is not a usable size (24G / 20000M / 60%) or 'off' — build.sh will refuse to start"
  elif [[ -n "$BUILD_MEM_SCOPE_UNIT" ]]; then
    success "Memory cap: $(describe_build_mem_scope) (a build that needs more is stopped; the host is not)"
  elif [[ -n "$BUILD_MEM_SCOPE_MAX" ]]; then
    warn "Memory cap: $(describe_build_mem_scope)"
    warn "  Builds are bounded by the job count only. Packages: systemd, libpam-systemd, dbus-user-session."
  else
    info "Memory cap: off (RTC_BUILD_MEM_MAX)"
  fi

  if command -v ccache >/dev/null 2>&1; then
    success "ccache: $(command -v ccache) (build.sh uses it automatically)"
  else
    warn "ccache: not installed — a clean rebuild recompiles everything (sudo apt install ccache)"
  fi
  return 0
}

# on/off 로 받는 knob ($1) 을 정규화해 "on" | "off" 를 출력한다. 대소문자 무시,
# on · 1 · true · yes / off · 0 · false · no. 그 밖은 1 을 반환한다.
normalize_on_off() {
  case "${1,,}" in
    on|1|true|yes) echo on ;;
    off|0|false|no) echo off ;;
    *) return 1 ;;
  esac
}

# ── 공통 argument parsing (build.sh / install.sh 공유) ─────────────────────
# 공통 옵션을 파싱하고 전역 변수에 설정한다.
# 각 스크립트 고유 옵션은 REMAINING_ARGS 배열로 반환된다.
# 사용법:
#   parse_common_args "$@"
#   MODE="$_COMMON_MODE" BUILD_TYPE="$_COMMON_BUILD_TYPE" ...
#   set -- "${REMAINING_ARGS[@]}"  # 나머지 인자로 재설정
_COMMON_MODE="full"
_COMMON_BUILD_TYPE="Release"
_COMMON_CLEAN_BUILD=0
_COMMON_PARALLEL_JOBS=""
_COMMON_MJ_DIR=""
_COMMON_CUSTOM_PACKAGES=()
REMAINING_ARGS=()

parse_common_args() {
  _COMMON_MODE="full"
  _COMMON_BUILD_TYPE="Release"
  _COMMON_CLEAN_BUILD=0
  _COMMON_PARALLEL_JOBS=""
  _COMMON_MJ_DIR=""
  _COMMON_CUSTOM_PACKAGES=()
  REMAINING_ARGS=()

  while [[ $# -gt 0 ]]; do
    case "$1" in
      robot|real|realrobot)
        _COMMON_MODE=robot; shift ;;
      sim|simulation)
        _COMMON_MODE=sim; shift ;;
      full)
        _COMMON_MODE=full; shift ;;
      -d|--debug)
        _COMMON_BUILD_TYPE="Debug"; shift ;;
      -r|--release)
        _COMMON_BUILD_TYPE="Release"; shift ;;
      -c|--clean)
        _COMMON_CLEAN_BUILD=1; shift ;;
      -p|--packages)
        [[ -z "${2:-}" ]] && fatal "--packages requires a comma-separated list"
        IFS=',' read -r -a _COMMON_CUSTOM_PACKAGES <<< "$2"
        shift 2 ;;
      -j|--jobs)
        is_positive_int "${2:-}" || fatal "--jobs requires a positive integer (got '${2:-}')"
        _COMMON_PARALLEL_JOBS="$2"
        shift 2 ;;
      --mujoco)
        [[ -z "${2:-}" ]] && fatal "--mujoco requires a path argument"
        _COMMON_MJ_DIR="$2"
        shift 2 ;;
      *)
        REMAINING_ARGS+=("$1"); shift ;;
    esac
  done
}

# ── MuJoCo 핀 (install.sh 가 설치하고 build.sh · setup_env.sh 가 먼저 찾는다) ──
# 올릴 때: install_deps.sh 의 MUJOCO_SHA256 에 새 버전의 digest 를 더한다.
# setup_env.sh 가 이 줄을 sed 로 읽는다 — 형식을 바꾸지 않는다.
RTC_MUJOCO_VERSION="3.7.0"

# mujoco_dir_ok DIR — 빌드에 쓸 수 있는 설치본인가 (라이브러리와 헤더).
mujoco_dir_ok() {
  [[ -f "$1/lib/libmujoco.so" && -f "$1/include/mujoco/mujoco.h" ]]
}

# ── 공통 패키지 리스트 (build.sh / install.sh 공유) ─────────────────────────
# 이 함수들은 패키지 리스트의 single source of truth를 제공한다.
get_base_packages() {
  echo "rtc_msgs rtc_base rtc_math rtc_communication rtc_controller_interface rtc_urdf_bridge rtc_mpc rtc_tsid rtc_controllers rtc_controller_manager rtc_inference repo_scripts rtc_tools rtc_teleop_input robot_descriptions shape_estimation_msgs shape_estimation"
}

get_robot_packages() {
  echo "udp_hand_driver integrated_bringup ur5e_bt_coordinator"
}

# ── MPC / RT / NRT core layout helpers ──────────────────────────────────────
# get_mpc_cores, get_rt_cores, get_nrt_cores, get_arm_driver_slot,
# get_hand_driver_slot and get_os_cores are GENERATED into
# thread_layout_generated.sh (sourced above) from
# repo_scripts/config/thread_layout.yaml, which is also the source of the C++
# tier constants and the Python launch mirror. Each takes an optional physical
# core count as $1 so callers (print_thread_layout, the unit tests) can render a
# tier this machine does not have. Every value is a *slot index*, not a kernel
# logical CPU id -- run it through slot_to_logical_cpu before comparing against
# a /proc affinity mask.

# get_rt_cores() feeds IRQ affinity and GRUB nohz_full/rcu_nocbs. Order is not
# guaranteed. The hand comm thread lives inside the hand_driver process
# (cpu_core = -1 sentinel) and is deliberately not represented there.
#
# ── CPU shield marker (issue #350) ─────────────────────────────────────────
# cpu_shield.sh writes "<mode> <profile>" here on `on`, and removes it on `off`.
# The path lives here rather than in cpu_shield.sh because verify_rt_runtime.sh
# has to read it too, and sourcing cpu_shield.sh would run its CLI dispatch.
# Root writes it, so it lives in a directory only root can write.
RTC_SHIELD_MARKER_FILE="${RTC_SHIELD_MARKER_FILE:-/run/rtc/cpu_shield_mode}"

# ── Root-owned copy of cpu_shield.sh ────────────────────────────────────────
# The launch runs cpu_shield.sh as root without a password. The file it runs must not be
# writable by the user, so `install.sh --rt` puts a copy here and sudoers names only it.
RTC_SHIELD_COPY_DIR="${RTC_SHIELD_COPY_DIR:-/usr/local/libexec/rtc}"

# "<profile> <cpus>" for every declared profile: what `cpu_shield.sh on` would shield here.
shield_cores_table() {
  local profile cpus
  for profile in $(rtc_layout_profiles); do
    cpus=$(get_cm_shield_cpus "$profile") && [[ -n "$cpus" ]] || return 1
    echo "$profile $cpus"
  done
}

# State of the copy in $1 (default: the installed one). Never fails.
#   missing — there is none
#   stale   — it shields other cores than this checkout would, or a user can write it
#   current — otherwise
# RTC_SHIELD_COPY_UID is a test seam.
shield_copy_state() {
  local dir="${1:-$RTC_SHIELD_COPY_DIR}" path uid mode want have
  [[ -e "$dir/cpu_shield.sh" ]] || { echo missing; return 0; }
  for path in "$dir" "$dir/lib" "$dir/cpu_shield.sh" "$dir/lib/rt_common.sh" \
    "$dir/lib/thread_layout_generated.sh"; do
    read -r uid mode <<<"$(stat -c '%u %a' -- "$path" 2>/dev/null)"
    if [[ "$uid" != "${RTC_SHIELD_COPY_UID:-0}" || -z "$mode" ]] || (( 8#$mode & 8#022 )); then
      echo stale
      return 0
    fi
  done
  want=$(shield_cores_table) || want=""
  have=$("$dir/cpu_shield.sh" cores 2>/dev/null) || have=""
  if [[ -n "$want" && "$want" == "$have" ]]; then echo current; else echo stale; fi
}

# Is a cset shield up? The cpuset mount is asked too, because cset can be missing or fail
# while the shield it built still holds the cores.
shield_is_up() {
  [[ "$(cset shield -s 2>/dev/null)" == *user* ]] && return 0
  local mount
  mount=$(awk '$3 == "cpuset" || ($3 == "cgroup" && $4 ~ /(^|,)cpuset(,|$)/) { print $2; exit }' \
    "${RTC_PROC_ROOT:-/proc}/mounts" 2>/dev/null)
  [[ -n "$mount" && -e "$mount/user" ]]
}

# PIDs inside the shield, one per line, except $1.
shield_member_pids() {
  local dir cpuset
  for dir in "${RTC_PROC_ROOT:-/proc}"/[0-9]*; do
    { read -r cpuset <"$dir/cpuset"; } 2>/dev/null || continue
    [[ "$cpuset" == "/user" && "${dir##*/}" != "${1:-}" ]] && echo "${dir##*/}"
  done
  return 0
}

# Layout profile of the ACTIVE shield, plus WHERE that answer came from:
# echoes "<profile> <source>". Never fails.
#
# The three fallback cases are not equally well-founded and #386 C is about the
# gap between them:
#
#   marker + valid profile  → evidence. The shield was built for this profile.
#   marker, no profile field → still evidence. A pre-#350 marker means a shield
#       IS up and it was built with the full MPC reservation, which is the
#       default profile. Inference, but grounded in an observed shield.
#   no marker at all         → NOT evidence. It means "no shield is up", which
#       says nothing about whether MPC was configured. Folding it into the
#       default silently turned "unknown" into "mpc_on is confirmed", and a box
#       that legitimately runs without MPC got a hard FAIL for a missing
#       mpc_main. The default is kept (a verifier that refuses to run is worse),
#       but the caller now has the string it needs to say so out loud.
#
# An unparseable profile string also falls back rather than failing: this is a
# diagnostic input, and refusing to verify because a marker got corrupted would
# turn a cosmetic problem into "no RT verification at all".
shield_marker_profile_with_source() {
  local raw mode profile
  if [[ -r "$RTC_SHIELD_MARKER_FILE" ]] && raw=$(cat "$RTC_SHIELD_MARKER_FILE" 2>/dev/null); then
    read -r mode profile <<<"$raw"
    if [[ -n "${profile:-}" ]] && rtc_is_layout_profile "$profile"; then
      printf '%s %s\n' "$profile" "shield marker"
      return 0
    fi
    printf '%s %s\n' "$(rtc_default_profile)" "shield marker (pre-#350, profile 필드 없음)"
    return 0
  fi
  printf '%s %s\n' "$(rtc_default_profile)" "default (shield marker 부재 — profile 미확인)"
}

# ── Legacy cpuset filesystem (what `cset` mounts) ───────────────────────────
# `cset` works by `mount -t cpuset`. Linux 6.12 put that filesystem behind
# CONFIG_CPUSETS_V1 (default n), so a kernel can have CONFIG_CPUSETS=y and a
# working cgroup-v2 cpuset controller and still refuse every `cset shield`.
# /proc/filesystems lists the registered type whether or not it is mounted.
#   $1 = filesystems table to read (default /proc/filesystems; tests pass a file)
kernel_has_cpuset_fs() {
  awk '$NF == "cpuset" { found = 1 } END { exit !found }' \
    "${1:-/proc/filesystems}" 2>/dev/null
}

# ── Newest file matching a glob ─────────────────────────────────────────────
# Prints the basename of the most recently modified regular file in dir $1
# whose name matches glob $2 (optionally excluding glob $3); prints nothing
# when there is none. A rebuilt kernel leaves the earlier revision's .deb next
# to the new one, and `find | head -1` picks between them in directory order.
newest_file_matching() {
  local dir="$1" glob="$2" exclude="${3:-}"
  local -a pred=(-maxdepth 1 -type f -name "$glob")
  [[ -n "$exclude" ]] && pred+=(! -name "$exclude")
  # `|| true`: a missing dir is "no match", not a pipefail abort in the caller.
  { find "$dir" "${pred[@]}" -printf '%T@ %f\n' 2>/dev/null || true; } |
    sort -rn | head -n 1 | cut -d' ' -f2-
}

# ── Active-isolation detection (issue #349 D14, moved here by #386) ─────────
#
# Which cores are ACTUALLY held away from the general scheduler, and by which
# mechanism. Two consumers need the same answer and they source different
# files: cpu_shield.sh (stale-shield judgement, do_status) and
# check_rt_setup.sh (the CPU Isolation category). While these lived in
# cpu_shield.sh only the first could reuse them, and the second re-implemented
# the question as "is /sys/devices/system/cpu/isolated non-empty" — which only
# isolcpus ever answers yes to, so a live cset shield read as "no isolation".
# normalise_cpu_set: "2-9,12-13" / "12,13,2-9" / " 2 3 " → canonical sorted
# space-separated ids. Pure string→string, no I/O: this is the part the tests
# drive (test_cpu_shield_mask.sh), because the reader below cannot be tested
# on a box without cset.
#
# Whitespace is folded to commas first because `_rt_parse_cpulist` splits on
# commas only and then *strips* spaces inside each field: " 2 3 " reached it as
# one field and came back as the single id 23. That made this function
# non-idempotent — its own output ("2 3 4 ...") fed back in collapsed to one
# nonexistent cpu id — and made the third example in the line above false. No
# caller passes a space-separated list today; one that did would have compared
# the desired mask against a bogus id, never matched, and reset a shield that
# was already correct on every launch.
normalise_cpu_set() {
  local raw="${1:-}"
  [[ -z "$raw" ]] && { echo ""; return 0; }
  # Collapse any whitespace run to a single comma, then drop the empty fields
  # that leading/trailing whitespace produces.
  raw="${raw//[[:space:]]/,}"
  while [[ "$raw" == *,,* ]]; do raw="${raw//,,/,}"; done
  raw="${raw#,}"
  raw="${raw%,}"
  [[ -z "$raw" ]] && { echo ""; return 0; }
  local ids
  ids=$(_rt_parse_cpulist "$raw") || return 1
  [[ -z "$ids" ]] && { echo ""; return 0; }
  # shellcheck disable=SC2086
  printf '%s\n' $ids | sort -n -u | tr '\n' ' ' | sed 's/ $//'
}

# Best-effort read of the ACTIVE user cpuset. Prints the cpu list on success.
#
# Fails (non-zero, empty output) when cset is absent, no shield is up, or the
# output cannot be parsed. Callers MUST treat that as "unknown", never as
# "matches" — an unreadable mask is exactly the state that produced the stale
# shield in the first place. cset's status format is not stable across
# versions and this repo's dev boxes do not all have cset installed, so the
# cpuset filesystem is tried first: it is the kernel's own record and does not
# depend on how cset chooses to print.
shield_actual_user_cpus() {
  local path
  for path in /sys/fs/cgroup/cpuset/user/cpuset.cpus /sys/fs/cgroup/cpuset/user/cpus \
    /cpusets/user/cpuset.cpus /cpusets/user/cpus; do
    if [[ -r "$path" ]]; then
      local raw
      raw=$(tr -d '[:space:]' <"$path" 2>/dev/null || true)
      [[ -n "$raw" ]] && { normalise_cpu_set "$raw"; return $?; }
    fi
  done

  command -v cset &>/dev/null || return 1
  # Fall back to parsing cset's own status. Accept any line naming the user
  # cpuset and take the first CPUSPEC(...) / cpus: <list> / bare list on it.
  # Capture first and filter in the shell rather than piping through `head`:
  # under `set -o pipefail` a `grep | head -1` pipeline reports 141 when grep
  # is SIGPIPE'd writing the second matching line, which would turn a
  # perfectly readable mask into "cannot tell" and trigger a needless rebuild.
  local status_out line spec
  status_out=$(cset shield -s 2>/dev/null) || return 1
  line=$(grep -i -m1 'user' <<<"$status_out") || return 1
  [[ -z "$line" ]] && return 1
  spec=$(sed -nE 's/.*CPUSPEC\(([0-9,-]+)\).*/\1/p' <<<"$line")
  [[ -z "$spec" ]] && spec=$(sed -nE 's/.*cpus:[[:space:]]*([0-9,-]+).*/\1/p' <<<"$line")
  [[ -z "$spec" ]] && return 1
  normalise_cpu_set "$spec"
}

# Which isolation is ACTUALLY in force. Echoes "cset <cpus>", "isolcpus <cpus>"
# or "none"; never fails.
#
# The cset shield is asked first and independently of
# /sys/devices/system/cpu/isolated, because **only isolcpus writes that file**.
# do_status used to gate its whole method-detection block on it, so on a box
# running a live cset shield it took the else branch and reported "Isolated
# cores: none / All N cores available for general use" while the kernel held
# CPUSPEC(1-3,7-9) — measured on the 6-core dev box once cset was installed.
# The nested `elif ... cset shield -s | grep user` branch could not save it: it
# required `isolated` to be non-empty *and* the cmdline to lack isolcpus, which
# together essentially never happen.
# Cores isolcpus took out at boot, "" when none. A named function so the
# precedence below can be exercised without a real /sys read, and $RTC_SYSFS_ROOT
# so a fixture tree can drive it the way the rest of this file is driven --
# stubbing the function is still what test_cpu_shield_mask.sh does, because the
# *precedence* it fixes needs both axes faked at once, not one real file.
isolcpus_isolated_cpus() {
  cat "${RTC_SYSFS_ROOT:-/sys}/devices/system/cpu/isolated" 2>/dev/null || echo ""
}

# 지금 무엇이 격리를 걸고 있는가: "cset <cpus>" | "isolcpus <cpus>" | "none".
# cset 을 먼저 묻는 순서가 계약이다 (test_cpu_shield_mask.sh 가 "둘 다 활성" 케이스로 고정).
shield_isolation_method() {
  local cset_cpus isolated
  cset_cpus=$(shield_actual_user_cpus 2>/dev/null || true)
  if [[ -n "$cset_cpus" ]]; then
    echo "cset ${cset_cpus}"
    return 0
  fi
  isolated=$(isolcpus_isolated_cpus)
  if [[ -n "$isolated" ]]; then
    echo "isolcpus ${isolated}"
    return 0
  fi
  echo "none"
}

# Print just the main MPC core (first entry of get_mpc_cores). Derived, so it
# stays here rather than in the generated file.
get_mpc_main_core() {
  get_mpc_cores "$@" | cut -d',' -f1
}

# Expand a CSV / range list of physical core ids into a CSV of logical CPU ids
# that includes each core's HT sibling (when SMT is enabled).
#
# Inputs:
#   $1 — physical core id list (ranks of _rt_rank_physical_cores, i.e. slot
#        numbers), accepts CSV ("1,2,3"), range ("1-3"), or mix ("1-3,5").
#        Whitespace is tolerated.
# Outputs (stdout):
#   - non-SMT: same logical id set as input, normalized to range notation
#     (e.g. "1,2,3" → "1-3").
#   - SMT:     input physical ids resolved to their cpuN entries plus the
#     matching HT sibling cpus, sorted and range-collapsed
#     (e.g. on 6C/12T with input "1-2" → "1-2,7-8").
#
# Test hook: honors $RTC_SYSFS_ROOT (default: /sys) when walking the topology
# tree, mirroring detect_hybrid_capability so unit tests can construct fake
# sysfs trees without root.
#
# Used by setup_grub_rt.sh for nohz_full / rcu_nocbs values — RT-only kernel
# features must include every logical cpu that a SCHED_FIFO thread can land
# on, otherwise the HT sibling keeps ticking and invalidates the RT core's
# cache. Distinct from compute_expected_isolated() which returns *all* non-OS
# cores (RT + nrt + driver), suitable for cset shield / isolcpus but too
# broad for nohz_full semantics.
_rt_expand_smt_siblings() {
  local raw="$1"
  local cpu_root="${RTC_SYSFS_ROOT:-/sys}/devices/system/cpu"

  # Parse input → space-separated physical core id list.
  local phys_ids
  phys_ids=$(_rt_parse_cpulist "$raw")
  [[ -z "$phys_ids" ]] && { echo ""; return 0; }

  # Physical core id == rank of _rt_rank_physical_cores (not the core_id value).
  local -A rank_to_cpus=()
  local rank _key members
  while read -r rank _key members; do
    rank_to_cpus[$rank]="${members//,/ }"
  done < <(_rt_rank_physical_cores "$cpu_root")

  # Resolve each requested physical core to its full sibling set.
  local result_cpus=()
  local pid sib
  for pid in $phys_ids; do
    if [[ -n "${rank_to_cpus[$pid]+x}" ]]; then
      for sib in ${rank_to_cpus[$pid]}; do
        result_cpus+=("$sib")
      done
    else
      # Fallback: no topology, or more physical cores asked than exist —
      # pass through input id.
      result_cpus+=("$pid")
    fi
  done

  # Deduplicate + sort ascending, then collapse to range notation.
  local sorted
  sorted=$(printf '%s\n' "${result_cpus[@]}" | sort -nu | tr '\n' ' ')
  # shellcheck disable=SC2086  # word splitting intended
  _format_cpu_range $sorted
}

# Print the RT-thread cpuset for GRUB nohz_full / rcu_nocbs.
# Profile-blind on purpose: $2 is ignored and the widest (default-profile) set is
# returned — nohz_full / rcu_nocbs are boot-static, so following a launch profile
# would need a reboot and break reboot-free profile switching.
# Layout v4.1: base = get_rt_cores() (rt_control 1, rt_callback 2, MPC 3+).
# On SMT systems, each RT physical core's HT sibling is included so that the
# sibling does not keep ticking and invalidate the RT core's L1/L2 cache.
# Output is range-collapsed CSV (e.g. "1-3" or "1-3,7-9").
get_rt_cores_with_siblings() {
  local rt_csv
  rt_csv=$(get_rt_cores)
  _rt_expand_smt_siblings "$rt_csv"
}

# Translate a thread_config *slot index* into the kernel logical CPU id that
# ApplyThreadConfig actually pins. Mirrors C++ rtc::SlotToLogicalCpu():
# PHYSICAL_CORE_SLOTS[slot] is the primary logical cpu of that physical core
# (SMT sibling excluded). Canonical home — verify_rt_runtime.sh consumes this
# too (previously a local duplicate). Empty PHYSICAL_CORE_SLOTS (container /
# no sysfs) or out-of-range slot → identity fallback (legacy behaviour).
# Requires detect_hybrid_capability to have populated PHYSICAL_CORE_SLOTS.
slot_to_logical_cpu() {
  local slot="$1"
  if [[ "$slot" -lt 0 ]]; then
    echo "$slot"
    return 0
  fi
  local -a _slot_arr=()
  read -ra _slot_arr <<<"${PHYSICAL_CORE_SLOTS:-}"
  local count=${#_slot_arr[@]}
  if (( count == 0 || slot >= count )); then
    echo "$slot"
    return 0
  fi
  echo "${_slot_arr[$slot]}"
}

# hex affinity mask → comma-separated CPU list ("none" when empty). Canonical
# home; verify_rt_runtime.sh consumed a local copy until rt_classify_external_rt_threads
# (below) needed the same conversion from a sourceable location.
mask_to_cpus() {
  local mask_hex="$1"
  local mask_dec=$((16#${mask_hex}))
  local cpus=""
  local i=0
  while [[ $((mask_dec >> i)) -gt 0 ]]; do
    if (( mask_dec & (1 << i) )); then
      cpus="${cpus:+${cpus},}${i}"
    fi
    ((i++))
  done
  echo "${cpus:-none}"
}

# Judge whether an *external driver* process has its RT loop where the config
# says it should be. Pure (no /proc, no globals) so it can be fixture-tested;
# verify_rt_runtime.sh collects the records and calls this.
#
#   stdin : one "<tid> <policy> <prio> <mask_hex>" record per thread
#   args  : <expected_prio> <expected_logical_cpu>
#   stdout: "<VERDICT>|<detail>"  — OK / NO_FIFO / WRONG_PRIO / WRONG_CPU
#
# Selection is by scheduling policy, not thread name, and that is forced rather
# than chosen: controller_manager gives its loop thread no pthread name, so every
# non-DDS TID in the process shares the comm "ros2_control_no" (measured, 29
# threads). SCHED_FIFO at the configured priority is the only usable selector.
#
# NO_FIFO is a FAIL condition, not a WARN: the loop thread requests SCHED_FIFO at
# startup and a denied request (missing realtime group / RLIMIT_RTPRIO) leaves it
# on SCHED_OTHER with one warning buried in the launch log, while its affinity
# still applies. Checking affinity alone therefore passes a process whose RT loop
# has silently degraded to a fair-scheduled thread — the sag this verdict exists
# to surface (issue #343).
rt_classify_external_rt_threads() {
  local expected_prio="$1" expected_cpu="$2"
  local expected_mask=$((1 << expected_cpu))

  local total=0 fifo=0 matched=0 off="" prios=""
  local tid policy prio mask_hex mask_dec
  while read -r tid policy prio mask_hex; do
    [[ -z "$tid" ]] && continue
    ((total++)) || true
    [[ "$policy" != "SCHED_FIFO" ]] && continue
    ((fifo++)) || true
    prios="${prios} ${prio}"
    [[ "$prio" != "$expected_prio" ]] && continue
    mask_dec=$((16#${mask_hex}))
    if [[ "$mask_dec" -eq "$expected_mask" ]]; then
      ((matched++)) || true
    else
      off="${off} ${tid}:{$(mask_to_cpus "$mask_hex")}"
    fi
  done

  if [[ "$fifo" -eq 0 ]]; then
    echo "NO_FIFO|${total} threads, none SCHED_FIFO"
  elif [[ "$matched" -eq 0 && -z "$off" ]]; then
    echo "WRONG_PRIO|SCHED_FIFO prio present:${prios} (expected ${expected_prio})"
  elif [[ -n "$off" ]]; then
    echo "WRONG_CPU|prio ${expected_prio} off cpu ${expected_cpu} —${off}"
  else
    echo "OK|${matched}/${fifo} SCHED_FIFO prio ${expected_prio} on cpu ${expected_cpu}"
  fi
}

# Classify an external driver whose threads are NOT uniform (issue #345).
#
# rt_classify_external_rt_threads() above assumes one interesting RT thread and
# an anonymous remainder; the all-threads affinity check assumes every TID shares
# one core. udp_hand_node is neither: after the RT/non-RT split its CommLoop is
# SCHED_FIFO 65 on the hand_driver core, its hand_aux_io lane is SCHED_OTHER on
# the aux core, and everything else (executor, DDS) is SCHED_OTHER on the
# hand_driver core. A single verdict has to cover all three.
#
#   $1  default logical cpu for threads with no named expectation
#   $2  spec: space-separated "comm:cpu:policy:prio" entries. policy is
#       SCHED_FIFO or SCHED_OTHER; prio is compared only for SCHED_FIFO.
#   stdin: one "<tid> <comm> <policy> <prio> <mask_hex>" record per line.
#          comm must not contain spaces (/proc/<pid>/task/<tid>/comm never does
#          for RTC threads — pthread_setname_np names are single tokens).
#
# stdout: "<verdict>|<detail>" with verdict in OK / MISSING / WRONG_SCHED /
# WRONG_CPU / NO_THREADS. Ordering is deliberate: a thread that is absent, or
# running under the wrong scheduler, is a worse finding than one merely on the
# wrong core, and reporting the worst first keeps the message actionable.
#
# Note the tier collapse is not special-cased. On <=5 physical cores the
# hand_driver slot IS the OS slot, so the caller resolves both expectations to
# the same logical cpu and every thread legitimately shares it — the spec then
# passes by construction rather than by an exemption that could rot.
rt_classify_external_thread_layout() {
  local default_cpu="$1" spec="$2"
  local -a spec_comms=() spec_cpus=() spec_policies=() spec_prios=() spec_seen=()
  local entry
  for entry in $spec; do
    IFS=':' read -r _c _cpu _pol _prio <<<"$entry"
    spec_comms+=("$_c")
    spec_cpus+=("$_cpu")
    spec_policies+=("$_pol")
    spec_prios+=("$_prio")
    spec_seen+=(0)
  done

  local total=0 wrong_cpu="" wrong_sched="" i
  local tid comm policy prio mask_hex mask_dec want_cpu want_pol want_prio idx
  while read -r tid comm policy prio mask_hex; do
    [[ -z "$tid" ]] && continue
    ((total++)) || true

    idx=-1
    for i in "${!spec_comms[@]}"; do
      if [[ "$comm" == "${spec_comms[$i]}" ]]; then
        idx=$i
        break
      fi
    done

    if [[ "$idx" -ge 0 ]]; then
      spec_seen[$idx]=1
      want_cpu="${spec_cpus[$idx]}"
      want_pol="${spec_policies[$idx]}"
      want_prio="${spec_prios[$idx]}"
      if [[ "$policy" != "$want_pol" ]]; then
        wrong_sched="${wrong_sched} ${comm}:${policy}(want ${want_pol})"
      elif [[ "$want_pol" == "SCHED_FIFO" && "$prio" != "$want_prio" ]]; then
        wrong_sched="${wrong_sched} ${comm}:prio${prio}(want ${want_prio})"
      fi
    else
      want_cpu="$default_cpu"
    fi

    [[ -z "$mask_hex" ]] && continue
    # A negative expectation is the documented "no pin" sentinel (thread_config.hpp
    # cpu_core = -1; slot_to_logical_cpu passes negatives through unchanged), so
    # the thread is deliberately unconfined and there is no mask to match. Without
    # this guard $((1 << -1)) silently evaluates to -9223372036854775808 and every
    # real mask compares unequal — a false WRONG_CPU for a correct configuration.
    [[ "$want_cpu" -lt 0 ]] && continue
    mask_dec=$((16#${mask_hex}))
    if [[ "$mask_dec" -ne $((1 << want_cpu)) ]]; then
      wrong_cpu="${wrong_cpu} ${comm}(${tid}):{$(mask_to_cpus "$mask_hex")}(want cpu ${want_cpu})"
    fi
  done

  if [[ "$total" -eq 0 ]]; then
    echo "NO_THREADS|스레드 상태를 하나도 읽지 못했다"
    return 0
  fi

  local missing=""
  for i in "${!spec_comms[@]}"; do
    [[ "${spec_seen[$i]}" -eq 0 ]] && missing="${missing} ${spec_comms[$i]}"
  done

  if [[ -n "$missing" ]]; then
    echo "MISSING|기대한 스레드 없음:${missing} (총 ${total} 스레드)"
  elif [[ -n "$wrong_sched" ]]; then
    echo "WRONG_SCHED|스케줄러 불일치:${wrong_sched}"
  elif [[ -n "$wrong_cpu" ]]; then
    echo "WRONG_CPU|코어 불일치:${wrong_cpu}"
  else
    echo "OK|${total} 스레드, 명명된 ${#spec_comms[@]}개 정책·코어 일치, 나머지 cpu ${default_cpu}"
  fi
}

# Expand a CSV/range list of LOGICAL cpu ids to include each one's SMT siblings
# (the other cpus of its physical core, _rt_rank_physical_cores), sorted +
# range-collapsed. Distinct from _rt_expand_smt_siblings(), which takes
# *physical core ids* (ranks); this takes already-resolved logical cpus. Honors
# $RTC_SYSFS_ROOT for unit tests.
_rt_expand_logical_siblings() {
  local raw="$1"
  local cpu_root="${RTC_SYSFS_ROOT:-/sys}/devices/system/cpu"
  local ids
  ids=$(_rt_parse_cpulist "$raw")
  [[ -z "$ids" ]] && { echo ""; return 0; }

  # logical cpu → its physical core's members, from _rt_rank_physical_cores.
  local -A cpu_to_sibs=()
  local _rank _key members cpu
  while read -r _rank _key members; do
    for cpu in ${members//,/ }; do
      cpu_to_sibs[$cpu]="${members//,/ }"
    done
  done < <(_rt_rank_physical_cores "$cpu_root")

  # Resolve each logical cpu to its full sibling set.
  local result_cpus=()
  local lg sib
  for lg in $ids; do
    if [[ -n "${cpu_to_sibs[$lg]+x}" ]]; then
      for sib in ${cpu_to_sibs[$lg]}; do
        result_cpus+=("$sib")
      done
    elif [[ -d "$cpu_root/cpu${lg}" ]]; then
      # cpuN 디렉토리는 있으나 topology 만 없음 — 그대로 통과.
      result_cpus+=("$lg")
    fi
    # cpuN 디렉토리 자체가 없으면 존재하지 않는 코어(저코어 머신에서 degraded
    # layout 이 만든 phantom, 예: 2코어에서 core 2·3) → shield 대상에서 제외한다.
    # cset/taskset 에 없는 코어를 넘겨 실패하는 것을 막는다.
  done

  local sorted
  sorted=$(printf '%s\n' "${result_cpus[@]}" | sort -nu | tr '\n' ' ')
  # shellcheck disable=SC2086  # word splitting intended
  _format_cpu_range $sorted
}

# The LOGICAL CPU set that cset/cgroup must isolate for RT threads.
# get_rt_cores() returns *slot indices* (== C++ ThreadConfig::cpu_core), NOT
# logical cpu ids. On SMT/hybrid systems the two differ (e.g. slot 1 → logical
# cpu 2 on a P-core-HT NUC), so shielding the raw slots would leave the real RT
# logical CPUs unprotected and shield the wrong siblings. This translates each
# RT slot → logical cpu (slot_to_logical_cpu) and adds HT siblings, matching
# where ApplyThreadConfig pins and keeping the shared L1/L2 free of other work.
# Range-collapsed CSV (e.g. "1-3" non-SMT, "2-7" interleaved SMT, "1-3,7-9"
# primaries-first SMT).
#
# NOTE: get_rt_cores_with_siblings() (GRUB nohz_full/rcu_nocbs) expands physical
# core ranks, not slot→logical. On non-hybrid machines rank N is slot N, so the
# two agree; they can still diverge on a hybrid whose E-cores are numbered below
# some P-cores (slots go P → E, ranks go by logical id) and on phantom slots
# (passed through here, dropped there). Unifying GRUB onto this logical basis is
# tracked as a follow-up (needs its own real-hardware validation).
#
# $1 = launch profile (issue #350), default `rtc_default_profile`. A profile
# that drops MPC narrows this to the rt_control + rt_callback span.
get_rt_shield_cpus() {
  local profile="${1:-$(rtc_default_profile)}"
  if ! rtc_is_layout_profile "$profile"; then
    echo "get_rt_shield_cpus: unknown layout profile '${profile}' (declared: $(rtc_layout_profiles))" >&2
    return 1
  fi
  detect_hybrid_capability >/dev/null 2>&1 || true
  # Build a CSV of logical cpus (_rt_expand_logical_siblings / _rt_parse_cpulist
  # split on commas, not whitespace — a space-joined list would collapse to one
  # token, e.g. "1 2 3" → "123").
  local slot logicals="" lg
  for slot in $(_rt_parse_cpulist "$(get_rt_cores "" "$profile")"); do
    lg=$(slot_to_logical_cpu "$slot")
    logicals="${logicals:+$logicals,}$lg"
  done
  _rt_expand_logical_siblings "$logicals"
}

# The LOGICAL CPU set that a cset "user" cpuset must allow so the WHOLE
# integrated_rt_controller process fits inside it. Distinct from
# get_rt_shield_cpus(), which returns only the RT threads' cores: the CM
# process also hosts nrt_logging / nrt_callback / nrt_publish, and cset moves a
# *process* (all its threads) into one cpuset. If the cpuset omitted a core an
# nrt thread self-pins to, that self-pin would hit the same EINVAL RT threads
# hit when the CM is trapped in "system" (thread_utils.hpp returns before
# SCHED_FIFO on affinity failure). So the cpuset the CM is moved into
# (cpu_shield.sh) must be the union of RT + nrt cores. Issue #151.
#
# Union = get_rt_cores() ∪ get_nrt_cores(), minus OS slots (get_os_cores):
# on the degraded (<6-core) tier nrt shares Core 0 with the OS, and Core 0 must
# never be shielded — dropping the OS slot collapses this to the RT-only span
# there. Each surviving slot → logical cpu (slot_to_logical_cpu) + HT siblings.
# Range-collapsed CSV (e.g. "2-7" NUC13, "1-3" non-SMT — every tier since #380).
#
# v5 (#349) narrowed the result on every tier: the nrt lanes now sit on the
# rt_callback slot, so the union no longer widens past the RT span and the
# NUC13 shield went "2-9,12-13" -> "2-9", handing logical 12,13 back to the
# system cpuset; #380 then reclaimed the mpc_worker slots, taking it to "2-7". The union is deliberately NOT collapsed into
# get_rt_shield_cpus() — keeping it is what makes a future tier that splits an
# nrt lane back out widen the cpuset automatically instead of silently leaving
# that thread outside the shield. Issue #151's condition is dormant, not gone.
#
# NOTE: arm_driver / hand_driver are *separate processes* pinned by launch
# taskset (slots 4,5 since v6/#383 -> logical 8,9 on NUC13, both in "system");
# they are not CM threads and are deliberately excluded from this cpuset. That
# exclusion is why #383 could move them without touching this function: a full
# tier x profile sweep of the result was byte-identical before and after.
#
# $1 = launch profile (issue #350), default `rtc_default_profile`. Only the RT
# half narrows: get_nrt_cores() is profile-blind, so the three CFS lanes stay in
# the cpuset no matter which profile is active and never lose their self-pin
# target (the #151 EINVAL). On NUC13 tier 12 this is "2-7" under mpc_on and
# "2-5" under mpc_off — the P3 pair (logical 6,7) goes back to "system". The
# "2-9" once written here was the pre-#380 value, from when the mpc_worker
# slots still widened the union; both numbers are pinned by
# test_get_cm_shield_cpus_nuc13_hybrid so prose that drifts off them is
# detectable rather than merely wrong (#379).
get_cm_shield_cpus() {
  local profile="${1:-$(rtc_default_profile)}"
  if ! rtc_is_layout_profile "$profile"; then
    echo "get_cm_shield_cpus: unknown layout profile '${profile}' (declared: $(rtc_layout_profiles))" >&2
    return 1
  fi
  detect_hybrid_capability >/dev/null 2>&1 || true
  local os_slots
  os_slots=" $(_rt_parse_cpulist "$(get_os_cores)") "
  # Comma-join RT + nrt so _rt_parse_cpulist (splits on commas) sees one flat
  # slot list — a space-join would fuse the boundary tokens ("5" + "8" → "5 8"
  # → "58" after whitespace strip).
  local combined
  combined="$(get_rt_cores "" "$profile"),$(get_nrt_cores)"
  local slot logicals="" lg
  for slot in $(_rt_parse_cpulist "$combined"); do
    # Never shield the OS core, even if a degraded-tier nrt slot lands on it.
    case "$os_slots" in *" $slot "*) continue ;; esac
    lg=$(slot_to_logical_cpu "$slot")
    logicals="${logicals:+$logicals,}$lg"
  done
  _rt_expand_logical_siblings "$logicals"
}

# ── Canonical thread layout printout ───────────────────────────────────────
# Operator-facing view of the same table the C++ constants and the launch
# mirror use. Callers (cpu_shield.sh::do_status, setup_irq_affinity.sh) used to
# keep their own copies; consolidating it here removed that drift risk.
#
# Every number below comes from the generated helpers -- no core id is written
# out by hand. #353 was the expensive lesson: a re-typed tier table turns the
# *verifier* into a liar (it reports PASS against a stale expectation), and the
# same applies to a diagram operators read to decide whether a box is healthy.
# The prose annotations (which lane is degraded, which shares a core) stay hand
# written; only the placement is derived.
#
# Usage:
#   print_thread_layout                  # auto-detect physical core count
#   print_thread_layout 12               # explicit core count
#
# Each line is indented with two spaces and uses `info`-style coloring so
# the output blends with the surrounding [PREFIX] log lines.
print_thread_layout() {
  local ncpu="${1:-$(get_physical_cores)}"
  echo -e "  ${BOLD}Thread layout (${ncpu}-core, layout ${RTC_THREAD_LAYOUT_VERSION})${NC}"

  local os_slot rt_ctl rt_cb mpc_main arm hand nrt_log nrt_cb nrt_pub
  os_slot=$(get_os_cores)
  rt_ctl=$(get_role_slot rt_control "$ncpu")
  rt_cb=$(get_role_slot rt_callback "$ncpu")
  mpc_main=$(get_role_slot mpc_main "$ncpu")
  arm=$(get_arm_driver_slot "$ncpu")
  hand=$(get_hand_driver_slot "$ncpu")
  nrt_log=$(get_role_slot nrt_logging "$ncpu")
  nrt_cb=$(get_role_slot nrt_callback "$ncpu")
  # nrt_publish is its own thread with its own comm name (#349 D15), not part
  # of nrt_callback. Omitting it here showed the operator one thread on a core
  # where verify_rt_runtime.sh now expects two -- the same class of drift the
  # header warns about, one layer up from the numbers.
  nrt_pub=$(get_role_slot nrt_publish "$ncpu")

  # MPC lane: a single thread on every tier (#380 removed the worker slots).
  local mpc_cores mpc_last mpc_label mpc_sched mpc_policy prios
  mpc_cores=$(get_mpc_cores "$ncpu")
  mpc_last="${mpc_cores##*,}"
  prios=$(get_role_priority mpc_main "$ncpu")
  mpc_label="mpc_main"
  mpc_policy=$(get_role_policy mpc_main "$ncpu")
  if [[ "$mpc_policy" == "SCHED_OTHER" ]]; then
    mpc_sched="CFS, degraded"
  else
    mpc_sched="${mpc_policy} ${prios}"
  fi

  if [[ "$ncpu" -le 5 ]]; then
    # Degraded: everything that is not RT collapses onto the OS slot.
    _ptl_row "Core ${os_slot}" "OS / DDS / NIC IRQ + nrt_logging + nrt_callback + nrt_publish + arm/hand_driver (slot ${arm}/${hand}) + hand_aux_io (degraded)"
    _ptl_row "Core ${rt_ctl}" "rt_control   ($(_ptl_sched rt_control "$ncpu"))"
    _ptl_row "Core ${rt_cb}" "rt_callback  ($(_ptl_sched rt_callback "$ncpu"); DDS recv co-pin, degraded)"
    _ptl_row "$(_ptl_span "$mpc_main" "$mpc_last")" "${mpc_label}     (${mpc_sched})"
    return 0
  fi

  # v5 (#349): the three CFS nrt lanes fold onto the rt_callback slot, which is
  # then the "aux slot". Build that row's tail here so a co-resident lane is
  # listed on the core it actually runs on instead of getting a second row for
  # the same core. Derived per-role, not hardcoded to slot 2 -- a tier that
  # splits a lane back out still gets its own row from the block below.
  local aux_tail="" role
  for role in nrt_logging nrt_callback nrt_publish; do
    if [[ "$(get_role_slot "$role" "$ncpu")" == "$rt_cb" ]]; then
      aux_tail="${aux_tail} + ${role} ($(_ptl_sched "$role" "$ncpu"))"
    fi
  done

  _ptl_row "Core ${os_slot}" "OS / DDS / NIC IRQ + hand_aux_io (CFS; hand aux lane, issue #345)"
  _ptl_row "Core ${rt_ctl}" "rt_control   ($(_ptl_sched rt_control "$ncpu"))"
  _ptl_row "Core ${rt_cb}" "rt_callback  ($(_ptl_sched rt_callback "$ncpu"); DDS recv co-pin via taskset, CFS)${aux_tail:+${aux_tail} [aux slot]}"
  _ptl_row "$(_ptl_span "$mpc_main" "$mpc_last")" "${mpc_label} (${mpc_sched})"
  if [[ "$arm" == "$hand" ]]; then
    _ptl_row "Core ${arm}" "arm_driver + hand_driver (shared, degraded; hand_comm FIFO 65)"
  else
    _ptl_row "Core ${arm}" "arm_driver   (CFS, taskset pin)"
    _ptl_row "Core ${hand}" "hand_driver  (CFS, in-process self-pin; hand_comm FIFO 65)"
  fi
  # Any nrt lane that did NOT fold onto the aux slot gets its own row, grouped
  # by slot so two lanes on one core print once instead of twice. Under v5 every
  # tier >= 6 folds all three, so this block emits nothing; it stays because it
  # is what makes a tier that splits a lane back out show it rather than hide it.
  #
  # The old "shared (degraded)" label lived here and keyed off nrt_logging ==
  # nrt_callback. v5 makes that condition true on EVERY tier, which would have
  # printed the primary 12-core target as degraded -- the co-residency is the
  # design now, so the label is gone. Genuine degradation is still labelled on
  # the arm/hand row above and in the tier notes.
  local slot seen_slots="" label
  for slot in "$nrt_log" "$nrt_cb" "$nrt_pub"; do
    [[ "$slot" == "$rt_cb" ]] && continue
    case " ${seen_slots} " in *" ${slot} "*) continue ;; esac
    seen_slots="${seen_slots} ${slot}"
    label=""
    for role in nrt_logging nrt_callback nrt_publish; do
      if [[ "$(get_role_slot "$role" "$ncpu")" == "$slot" ]]; then
        label="${label:+${label} + }${role} ($(_ptl_sched "$role" "$ncpu"))"
      fi
    done
    _ptl_row "Core ${slot}" "${label}"
  done

  # Slots past the highest claimed one are spare. Derived, so a tier that grows
  # a role automatically shrinks the spare span instead of overstating it.
  local highest spare_lo last
  highest=$(printf '%s\n' "$rt_ctl" "$rt_cb" "$mpc_last" "$arm" "$hand" "$nrt_log" "$nrt_cb" "$nrt_pub" |
    sort -n | tail -1)
  spare_lo=$((highest + 1))
  last=$((ncpu - 1))
  if [[ "$spare_lo" -le "$last" ]]; then
    _ptl_row "$(_ptl_span "$spare_lo" "$last")" "spare / user shield"
  fi
}

# Scheduler label for one role: "SCHED_FIFO 90" for an RT policy, "CFS -5" for
# SCHED_OTHER. Derived rather than written out, so a manifest policy change
# cannot leave this diagram telling the operator a policy the layout dropped
# (the numbers were already generated; the policy words were not).
_ptl_sched() {
  local role="$1" ncpu="$2" policy
  policy=$(get_role_policy "$role" "$ncpu") || return 1
  if [[ "$policy" == "SCHED_OTHER" ]]; then
    echo "CFS $(get_role_nice "$role" "$ncpu")"
  else
    echo "${policy} $(get_role_priority "$role" "$ncpu")"
  fi
}

# "Core 3:" / "Core 3-5:" padded to a common column so the lanes line up.
_ptl_row() {
  printf '    %-9s %s\n' "$1:" "$2"
}

_ptl_span() {
  if [[ "$1" == "$2" ]]; then echo "Core $1"; else echo "Core $1-$2"; fi
}

# ── Intel hybrid CPU detection (Stage A) ────────────────────────────────────
# C++ 측 rtc::DetectCpuTopology() (cpu_topology.hpp)와 동일한 감지 로직을
# shell에서 재현한다. 두 구현은 같은 입력(sysfs + /proc/cpuinfo)을 소비하므로
# 결과가 일치해야 한다 — 테스트(test_rt_common.sh)가 이를 강제한다.
#
# Stage A에서는 tier 선택이나 IRQ affinity에 영향을 주지 않는다. 감지 결과는
# check_rt_setup.sh의 사용자 표시와 BIOS HT off FAIL 판정에만 사용된다.
#
# 테스트 훅: $RTC_SYSFS_ROOT (default: /sys), $RTC_PROC_CPUINFO (default: /proc/cpuinfo)
#           $RTC_SYSFS_ROOT 가 /sys 가 아니면 CPUID fallback 은 건너뛴다 (호스트의 답이다).
# 환경변수: $RTC_FORCE_HYBRID_GENERATION — 세대 enum만 override (§1.3 결정).
#           id 리스트는 생성하지 않으며 sysfs 감지 결과를 유지한다.

# Expand a sysfs cpulist ("0-7,12-15" or "0,2,4") to space-separated ids.
_rt_parse_cpulist() {
  local raw="$1"
  [[ -z "$raw" ]] && return 0
  local out=""
  local part
  IFS=',' read -ra parts <<<"$raw"
  for part in "${parts[@]}"; do
    part="${part// /}"
    [[ -z "$part" ]] && continue
    if [[ "$part" == *-* ]]; then
      local a="${part%-*}"
      local b="${part#*-}"
      local i
      for ((i=a; i<=b; i++)); do out="${out} ${i}"; done
    else
      out="${out} ${part}"
    fi
  done
  # Trim leading space
  echo "${out# }"
}

# Read first non-empty line of a file, trimmed. Echoes nothing on failure.
_rt_read_trim() {
  local p="$1"
  [[ -r "$p" ]] || return 0
  local v
  v=$(head -n1 -- "$p" 2>/dev/null)
  # strip CR/whitespace
  v="${v//$'\r'/}"
  v="${v// /}"
  v="${v//	/}"
  echo "$v"
}

# Try <dir>/cpus, then <dir>/cpulist. Different kernels expose different names.
_rt_read_cpulist_file() {
  local dir="$1"
  local raw
  raw=$(_rt_read_trim "$dir/cpus")
  if [[ -z "$raw" ]]; then
    raw=$(_rt_read_trim "$dir/cpulist")
  fi
  _rt_parse_cpulist "$raw"
}

# Check whether /proc/cpuinfo (or $RTC_PROC_CPUINFO) exposes the "hybrid" flag.
_rt_cpuinfo_has_hybrid() {
  local p="${RTC_PROC_CPUINFO:-/proc/cpuinfo}"
  [[ -r "$p" ]] || return 1
  # Match the flag at a word boundary in a "flags" line.
  awk '/^flags/ {
    for (i=1; i<=NF; ++i) if ($i == "hybrid") { exit 0 }
    exit 1
  }' "$p"
}

# Read vendor_id / cpu family / model from /proc/cpuinfo. Only the first
# processor block is parsed — all logical CPUs share family/model. Sets:
#   _RT_CPU_VENDOR  — "GenuineIntel" / "AuthenticAMD" / "" (unknown)
#   _RT_CPU_FAMILY  — integer (0 if unknown or non-numeric)
#   _RT_CPU_MODEL   — integer (0 if unknown or non-numeric)
# Tolerant: missing fields stay at defaults so existing mocks (which omit
# family/model lines) continue to round-trip.
_rt_read_cpu_vendor_family_model() {
  _RT_CPU_VENDOR=""
  _RT_CPU_FAMILY=0
  _RT_CPU_MODEL=0
  local p="${RTC_PROC_CPUINFO:-/proc/cpuinfo}"
  [[ -r "$p" ]] || return 0
  local vendor family model
  vendor=$(awk -F':' '/^vendor_id[ \t]*:/ {
    gsub(/^[ \t]+|[ \t]+$/, "", $2); print $2; exit
  }' "$p")
  family=$(awk -F':' '/^cpu family[ \t]*:/ {
    gsub(/^[ \t]+|[ \t]+$/, "", $2); print $2; exit
  }' "$p")
  # "model" line — distinguish from "model name" by requiring optional
  # whitespace then ":" immediately after "model".
  model=$(awk -F':' '/^model[ \t]*:/ {
    gsub(/^[ \t]+|[ \t]+$/, "", $2); print $2; exit
  }' "$p")
  _RT_CPU_VENDOR="${vendor:-}"
  # Use `if` blocks (not `[[ ]] && cmd`) so a missing field doesn't make the
  # function return non-zero under `set -e` in callers.
  if [[ "$family" =~ ^[0-9]+$ ]]; then _RT_CPU_FAMILY="$family"; fi
  if [[ "$model"  =~ ^[0-9]+$ ]]; then _RT_CPU_MODEL="$model"; fi
  return 0
}

# Lookup human-friendly platform label and "no-HT-by-design" flag from
# Intel CPUID family.model. Maps modern Intel hybrid silicon to its
# silicon family + form factor, so callers can distinguish e.g.
# Raptor Lake-S desktop (i9-13900K, model 0xBF) from Raptor Lake-P mobile
# (NUC 13 Pro, model 0xBA) — they share the (P-HT, no LP-E) topology
# fingerprint and would otherwise be indistinguishable.
#
# SSOT: Linux kernel arch/x86/include/asm/intel-family.h
#   https://github.com/torvalds/linux/blob/master/arch/x86/include/asm/intel-family.h
#
# Inputs:  $1 = cpu family (int), $2 = cpu model (int)
# Outputs (globals):
#   _RT_PLATFORM_LABEL           — human-friendly string, "" if unknown
#   _RT_PLATFORM_NO_HT_BY_DESIGN — 1 if silicon design lacks Hyper-Threading
#                                  (Lion Cove / Cougar Cove P-cores:
#                                  Arrow / Lunar / Panther Lake);
#                                  0 otherwise. Used by check_rt_setup.sh to
#                                  distinguish "BIOS disabled HT" (FAIL) from
#                                  "silicon has no HT to begin with" (PASS).
_rt_lookup_platform_label() {
  _RT_PLATFORM_LABEL=""
  _RT_PLATFORM_NO_HT_BY_DESIGN=0
  local family="$1" model="$2"
  [[ "$family" == "6" ]] || return 0
  case "$model" in
    151) _RT_PLATFORM_LABEL="Alder Lake-S desktop" ;;        # 0x97
    154) _RT_PLATFORM_LABEL="Alder Lake-P mobile" ;;         # 0x9A
    190) _RT_PLATFORM_LABEL="Alder Lake-N (Atom-only)" ;;    # 0xBE
    183) _RT_PLATFORM_LABEL="Raptor Lake" ;;                 # 0xB7 (base alias)
    186) _RT_PLATFORM_LABEL="Raptor Lake-P mobile" ;;        # 0xBA (NUC 13 Pro)
    191) _RT_PLATFORM_LABEL="Raptor Lake-S desktop" ;;       # 0xBF (i9-13900K)
    170) _RT_PLATFORM_LABEL="Meteor Lake-L mobile" ;;        # 0xAA (NUC 14 Pro)
    172) _RT_PLATFORM_LABEL="Meteor Lake-M mobile" ;;        # 0xAC
    189) _RT_PLATFORM_LABEL="Lunar Lake mobile"
         _RT_PLATFORM_NO_HT_BY_DESIGN=1 ;;                   # 0xBD
    198) _RT_PLATFORM_LABEL="Arrow Lake-S desktop"
         _RT_PLATFORM_NO_HT_BY_DESIGN=1 ;;                   # 0xC6
    197) _RT_PLATFORM_LABEL="Arrow Lake-H mobile"
         _RT_PLATFORM_NO_HT_BY_DESIGN=1 ;;                   # 0xC5
    181) _RT_PLATFORM_LABEL="Arrow Lake-U mobile"
         _RT_PLATFORM_NO_HT_BY_DESIGN=1 ;;                   # 0xB5
    204) _RT_PLATFORM_LABEL="Panther Lake mobile"
         _RT_PLATFORM_NO_HT_BY_DESIGN=1 ;;                   # 0xCC (Core Ultra 3xxH)
    *)   _RT_PLATFORM_LABEL="" ;;
  esac
}

# Enumerate online logical CPU ids by scanning cpuN directories under sysfs.
# Output: space-separated ids in numeric order. Empty on failure.
_rt_enumerate_online_cpus() {
  local cpu_root="$1"
  local cpu_dir cpu out=""
  for cpu_dir in "$cpu_root"/cpu[0-9]*; do
    [[ -d "$cpu_dir" ]] || continue
    cpu="${cpu_dir##*/cpu}"
    [[ "$cpu" =~ ^[0-9]+$ ]] || continue
    out="${out} ${cpu}"
  done
  # Numeric sort for determinism.
  echo "$out" | tr ' ' '\n' | sed '/^$/d' | sort -n | tr '\n' ' ' | sed 's/ $//'
}

# ─── Hybrid-detection fallback helpers ──────────────────────────────────────
# When the primary sysfs path (`types/intel_core`, `types/intel_atom` +
# /proc/cpuinfo `hybrid` flag) fails — as happens on older RT kernels and on
# custom builds where the hybrid topology is not exported — these fallbacks
# try to classify P vs E cores from information that is always exposed.
#
#   1. CPUID leaf 0x1A (`cpuid` tool, per-CPU via `taskset`).
#      Most authoritative: reads the Intel "Native Model ID Enumeration"
#      leaf directly. Requires `cpuid` and `taskset` on PATH and leaf 0x1A
#      returning a non-zero EAX.
#      EAX[31:24]: 0x40 = Intel Core (P), 0x20 = Intel Atom (E/LP-E).
#
#   2. Per-CPU value clustering (zero-dependency, sysfs only), on
#      `acpi_cppc/highest_perf` first (Intel only), then `cpuinfo_max_freq`.
#      On every hybrid x86 Intel SoC both differ between P / E / LP-E tiers
#      by a wide margin (20 %–50 %). If spread >= 15 % and we can form
#      non-empty P/E sets, treat as hybrid.
#      `highest_perf` goes first because `cpuinfo_max_freq` is not a fixed
#      property: intel_pstate rewrites it to the non-turbo frequency while
#      `intel_pstate/no_turbo` = 1, and the tiers' base clocks sit too close
#      to split (Panther Lake-H: 1.7 / 1.6 / 1.5 GHz). `highest_perf` is the
#      firmware's capability and ignores no_turbo (same chip: 52 / 37 / 33).
#      It also separates the tiers further than frequency does: intel_pstate
#      scales a hybrid P-core's perf unit at ~78.7 MHz and an E-core's at
#      100 MHz, so E/P in highest_perf is ~0.79 × the turbo-frequency ratio —
#      under the 85 % P threshold whenever E turbo <= P turbo. ITMT favoured
#      cores on non-hybrid parts differ by one or two bins (< 5 %), inside it.
#      Intel only: AMD reports preferred-core rankings there — the same
#      homogeneous cores at 166–186 on a Ryzen 5600X, close enough to the
#      15 % guard to cross it on other parts.
#
# All helpers return the tentative `p_cpus` / `e_cpus` cpulists via the
# globals `_RT_FB_P_CPUS` / `_RT_FB_E_CPUS`. The shared population step
# (`_rt_populate_hybrid_from_cpus`) then derives SMT siblings and E / LP-E
# split by reusing the sysfs topology and cpufreq files that *are* present.

# Fallback 1: CPUID leaf 0x1A.
# Returns 0 on success, sets _RT_FB_P_CPUS / _RT_FB_E_CPUS.
# Returns 1 (and leaves globals empty) if cpuid / taskset are missing, the
# leaf is unsupported, the split is homogeneous, or $RTC_SYSFS_ROOT points
# away from /sys.
_rt_detect_hybrid_via_cpuid() {
  _RT_FB_P_CPUS=""
  _RT_FB_E_CPUS=""
  # CPUID is the one input of the cascade with no mock: it answers for the
  # machine this shell runs on. Under a redirected $RTC_SYSFS_ROOT the CPU ids
  # below come from that tree while the core types would come from the host —
  # on a hybrid host with `cpuid` installed every mock topology that reaches
  # this fallback was classified by the host's P/E split.
  [[ "${RTC_SYSFS_ROOT:-/sys}" == "/sys" ]] || return 1
  command -v cpuid   >/dev/null 2>&1 || return 1
  command -v taskset >/dev/null 2>&1 || return 1

  local cpu_root="${RTC_SYSFS_ROOT:-/sys}/devices/system/cpu"
  local cpus
  cpus=$(_rt_enumerate_online_cpus "$cpu_root")
  [[ -z "$cpus" ]] && return 1

  local cpu line eax hex core_type
  local p_list="" e_list=""
  for cpu in $cpus; do
    # Extract leaf 0x1A subleaf 0x00 for this specific CPU. The raw line
    # format is e.g. "   0x0000001a 0x00: eax=0x40000002 ebx=0x00000000 ...".
    # `timeout 1` caps per-CPU wait — observed in field that `cpuid` can block
    # reading `/dev/cpu/N/cpuid` on certain kernel+CPU combinations, freezing
    # the entire fallback. On timeout, $line is empty and we fall through to
    # the freq-clustering path below.
    line=$(timeout 1 taskset -c "$cpu" cpuid -r -1 -l 0x1a 2>/dev/null \
           | awk '/0x0000001a 0x00:/ {print; exit}')
    [[ -z "$line" ]] && return 1
    hex=$(echo "$line" | grep -oE 'eax=0x[0-9a-fA-F]+' | head -1 | cut -d= -f2)
    [[ -z "$hex" ]] && return 1
    # Bash arithmetic can eat the hex directly.
    eax=$(( hex ))
    # Leaf 0x1A returns EAX=0 when the CPU does not support hybrid reporting.
    (( eax == 0 )) && return 1
    core_type=$(( (eax >> 24) & 0xFF ))
    case "$core_type" in
      64)  p_list="${p_list} ${cpu}" ;;   # 0x40 → Intel Core (P)
      32)  e_list="${e_list} ${cpu}" ;;   # 0x20 → Intel Atom (E/LP-E)
      *)   return 1 ;;                    # Unknown vendor-extension value
    esac
  done

  # Only claim hybrid if both tiers are present. Homogeneous P-only or
  # E-only silicon (e.g., Alder-Lake-N) stays "not hybrid".
  [[ -z "$p_list" || -z "$e_list" ]] && return 1

  _RT_FB_P_CPUS="${p_list# }"
  _RT_FB_E_CPUS="${e_list# }"
  return 0
}

# Fallbacks 2 and 3: clustering on a per-CPU sysfs value.
# $1 = path under cpuN/ ("acpi_cppc/highest_perf" or "cpufreq/cpuinfo_max_freq").
# Returns 0 on success, sets _RT_FB_P_CPUS / _RT_FB_E_CPUS.
# Threshold: P-cores are those with a value >= 85 % of the system-wide max.
# Guard: demands >= 15 % spread between min and max — filters out AMD /
# homogeneous Intel whose per-core values are within a percent of each other.
# Mirrors ClusterByPerCpuValue in cpu_topology.hpp.
_rt_detect_hybrid_via_cluster() {
  _RT_FB_P_CPUS=""
  _RT_FB_E_CPUS=""
  local relpath="$1"
  local cpu_root="${RTC_SYSFS_ROOT:-/sys}/devices/system/cpu"
  local cpus
  cpus=$(_rt_enumerate_online_cpus "$cpu_root")
  [[ -z "$cpus" ]] && return 1

  local cpu f max_f=0 min_f=0 missing=0
  local -A freqs=()
  for cpu in $cpus; do
    f=$(_rt_read_trim "$cpu_root/cpu${cpu}/${relpath}")
    if [[ ! "$f" =~ ^[1-9][0-9]*$ ]]; then   # C++ rejects <= 0 too
      missing=1
      break
    fi
    freqs[$cpu]=$f
    (( f > max_f )) && max_f=$f
    if (( min_f == 0 )) || (( f < min_f )); then min_f=$f; fi
  done
  (( missing == 1 )) && return 1
  (( max_f == 0 ))   && return 1

  local spread_pct=$(( (max_f - min_f) * 100 / max_f ))
  (( spread_pct < 15 )) && return 1   # Homogeneous silicon.

  local p_threshold=$(( max_f * 85 / 100 ))
  local p_list="" e_list=""
  for cpu in $cpus; do
    f=${freqs[$cpu]}
    if (( f >= p_threshold )); then
      p_list="${p_list} ${cpu}"
    else
      e_list="${e_list} ${cpu}"
    fi
  done

  [[ -z "$p_list" || -z "$e_list" ]] && return 1
  _RT_FB_P_CPUS="${p_list# }"
  _RT_FB_E_CPUS="${e_list# }"
  return 0
}

# Derive NUM_*, P_CORE_*, E_CORE_IDS, LPE_CORE_IDS, HAS_LP_E_CORES,
# P_CORE_HAS_SMT from a (p_cpus, e_cpus) split. Extracted from the original
# body of detect_hybrid_capability so all three detection paths can share it.
_rt_populate_hybrid_from_cpus() {
  local cpu_root="$1"
  local p_cpus="$2"
  local e_cpus="$3"

  NUM_P_PHYSICAL=0
  NUM_P_LOGICAL=0
  NUM_E_CORES=0
  NUM_LPE_CORES=0
  P_CORE_PHYSICAL_IDS=""
  P_CORE_SIBLING_IDS=""
  E_CORE_IDS=""
  LPE_CORE_IDS=""
  P_CORE_HAS_SMT=0
  HAS_LP_E_CORES=0

  [[ -z "$p_cpus" ]] && return 0

  # Group P-cores by physical core (_rt_rank_physical_cores key); within each
  # group, the lowest logical id is the "physical" representative and the
  # second is the SMT sibling.
  local -A cpu_key=() core_to_cpus=()
  local cpu cid _rank members
  while read -r _rank cid members; do
    for cpu in ${members//,/ }; do cpu_key[$cpu]="$cid"; done
  done < <(_rt_rank_physical_cores "$cpu_root")
  for cpu in $p_cpus; do
    [[ -z "${cpu_key[$cpu]+x}" ]] && continue
    cid="${cpu_key[$cpu]}"
    if [[ -z "${core_to_cpus[$cid]+x}" ]]; then
      core_to_cpus[$cid]="$cpu"
    else
      core_to_cpus[$cid]="${core_to_cpus[$cid]} $cpu"
    fi
  done

  # Build (physical, sibling) pairs from each group, then emit the list sorted
  # by *physical logical id ascending* (associative-array order is arbitrary).
  # Firmware that puts cpu 0's core mid-sequence (e.g. some NUC 14 Pro Meteor
  # Lake firmware: cpu 0 shares a core with cpu 5) would otherwise give a
  # P-physical list like [1, 3, 0, 6, 8, 10] — and the v4.1 layout assumption
  # "slot 0 == lowest logical cpu == OS" breaks. Sorting by physical restores
  # the invariant on every enumeration order, while keeping each (physical,
  # sibling) pair contiguous.
  local pairs="" cpus sorted_cpus first second
  for cid in "${!core_to_cpus[@]}"; do
    cpus="${core_to_cpus[$cid]}"
    sorted_cpus=$(printf '%s\n' $cpus | sort -n | tr '\n' ' ')
    read -r first second _ <<<"$sorted_cpus"
    pairs+="${first} ${second:--1}"$'\n'
    NUM_P_PHYSICAL=$((NUM_P_PHYSICAL + 1))
  done
  local sorted_pairs
  sorted_pairs=$(printf '%s' "$pairs" | sort -n -k1,1)
  while IFS= read -r line; do
    [[ -z "$line" ]] && continue
    read -r first second _ <<<"$line"
    P_CORE_PHYSICAL_IDS="${P_CORE_PHYSICAL_IDS} ${first}"
    if [[ -n "$second" && "$second" != "-1" ]]; then
      P_CORE_SIBLING_IDS="${P_CORE_SIBLING_IDS} ${second}"
    fi
  done <<<"$sorted_pairs"
  P_CORE_PHYSICAL_IDS="${P_CORE_PHYSICAL_IDS# }"
  P_CORE_SIBLING_IDS="${P_CORE_SIBLING_IDS# }"

  NUM_P_LOGICAL=$(echo "$p_cpus" | wc -w)
  local num_siblings
  num_siblings=$(echo "$P_CORE_SIBLING_IDS" | wc -w)
  if (( NUM_P_LOGICAL > NUM_P_PHYSICAL && num_siblings == NUM_P_PHYSICAL )); then
    P_CORE_HAS_SMT=1
  fi

  # E-core vs LP-E-core split via cpuinfo_max_freq 70 % rule.
  if [[ -n "$e_cpus" ]]; then
    local max_freq=0
    local -A e_freq=()
    local f
    for cpu in $e_cpus; do
      f=$(_rt_read_trim "$cpu_root/cpu${cpu}/cpufreq/cpuinfo_max_freq")
      [[ -z "$f" ]] && f=0
      e_freq[$cpu]=$f
      if (( f > max_freq )); then max_freq=$f; fi
    done
    local threshold=0
    if (( max_freq > 0 )); then
      threshold=$(( max_freq * 70 / 100 ))
    fi
    for cpu in $e_cpus; do
      f=${e_freq[$cpu]:-0}
      if (( threshold > 0 && f > 0 && f < threshold )); then
        LPE_CORE_IDS="${LPE_CORE_IDS} ${cpu}"
      else
        E_CORE_IDS="${E_CORE_IDS} ${cpu}"
      fi
    done
    # Sort ascending — non-standard BIOS enumerations may emit e_cpus in
    # non-monotonic order. Logical-id ascending gives a stable mapping
    # consumers (PHYSICAL_CORE_SLOTS, check_rt_setup display) can rely on.
    E_CORE_IDS=$(printf '%s\n' $E_CORE_IDS | sort -n | tr '\n' ' ')
    LPE_CORE_IDS=$(printf '%s\n' $LPE_CORE_IDS | sort -n | tr '\n' ' ')
    E_CORE_IDS="${E_CORE_IDS% }"
    LPE_CORE_IDS="${LPE_CORE_IDS% }"
    NUM_E_CORES=$(echo "$E_CORE_IDS" | wc -w)
    NUM_LPE_CORES=$(echo "$LPE_CORE_IDS" | wc -w)
    if (( NUM_LPE_CORES > 0 )); then HAS_LP_E_CORES=1; fi
  fi
}

# Populate PHYSICAL_CORE_SLOTS — ordered first-logical-id of every unique
# physical core. Mirrors CpuTopology::physical_core_slots (cpu_topology.hpp).
# Sequence:
#   hybrid     → P-physical → E-core → LP-E (already split by sysfs/freq path)
#   non-hybrid → lowest logical of each physical core, in rank order
#                (_rt_rank_physical_cores: sibling list, else pkg:core_id)
# Consumed by RT thread-affinity translation (ApplyThreadConfig in C++).
# Excludes SMT siblings so RT thread pinning by slot index never lands on a
# P-core's hyperthread.
_rt_populate_physical_core_slots() {
  PHYSICAL_CORE_SLOTS=""
  local cpu_root="$1"

  if (( IS_HYBRID == 1 )); then
    local slots=""
    [[ -n "$P_CORE_PHYSICAL_IDS" ]] && slots="${P_CORE_PHYSICAL_IDS}"
    [[ -n "$E_CORE_IDS" ]]         && slots="${slots:+$slots }${E_CORE_IDS}"
    [[ -n "$LPE_CORE_IDS" ]]       && slots="${slots:+$slots }${LPE_CORE_IDS}"
    PHYSICAL_CORE_SLOTS="$slots"
    return 0
  fi

  # Non-hybrid (AMD SMT, SMT-off Intel, ARM SoC, container). Slot N is the
  # key (lowest member cpu) of physical core rank N — the "primary" of that
  # core; a sibling, if any, has a higher logical id and is skipped.
  local _rank key _members
  while read -r _rank key _members; do
    PHYSICAL_CORE_SLOTS="${PHYSICAL_CORE_SLOTS:+$PHYSICAL_CORE_SLOTS }${key}"
  done < <(_rt_rank_physical_cores "$cpu_root")
  return 0
}

# Sanity hook: when enabled (RTC_HYBRID_SANITY=1), cross-check the primary
# detection result against the freq-clustering fallback. Emits a single
# stderr warning if they disagree on the P/E split. Does not alter globals
# — this is diagnostic only. Intended for CI / staging; off by default so
# production boots stay quiet.
_rt_hybrid_sanity_check() {
  local source="$1" p_primary="$2" e_primary="$3"
  local p_fb e_fb
  # Save the freq-fallback outputs so we can re-run without clobbering the
  # canonical _RT_FB_* globals (the primary path may have filled them).
  _RT_FB_P_CPUS=""; _RT_FB_E_CPUS=""
  if ! _rt_detect_hybrid_via_cluster "cpufreq/cpuinfo_max_freq"; then
    return 0   # Freq-clustering cannot form an opinion — nothing to check.
  fi
  p_fb="$_RT_FB_P_CPUS"
  e_fb="$_RT_FB_E_CPUS"

  local p_sorted_primary p_sorted_fb
  p_sorted_primary=$(echo "$p_primary" | tr ' ' '\n' | sort -n | tr '\n' ' ')
  p_sorted_fb=$(echo "$p_fb" | tr ' ' '\n' | sort -n | tr '\n' ' ')
  if [[ "$p_sorted_primary" != "$p_sorted_fb" ]]; then
    {
      echo "[rt_common] hybrid sanity: P-core sets disagree"
      echo "[rt_common]   primary(${source}):   ${p_sorted_primary% }"
      echo "[rt_common]   freq_cluster:         ${p_sorted_fb% }"
      echo "[rt_common]   set RTC_HYBRID_SANITY=0 to silence"
    } >&2
  fi
}

# Populate IS_HYBRID, NUM_*, NUC_GENERATION, id lists. Idempotent — callers may
# re-invoke; later calls overwrite globals. Uses $RTC_SYSFS_ROOT (default /sys).
#
# Detection priority (cpu_topology.hpp has the same order minus CPUID):
#   1. sysfs `types/intel_core` + `types/intel_atom` (+ optional cpuinfo
#      `hybrid` flag). Requires kernel topology exposure that some custom
#      RT kernel builds strip out.
#   2. CPUID leaf 0x1A via the `cpuid` tool.
#   3. acpi_cppc/highest_perf clustering (Intel only, >= 15 % spread).
#   4. cpuinfo_max_freq clustering (>= 15 % spread).
# First match wins. HYBRID_DETECT_SOURCE records which path populated the
# globals ("sysfs_types" / "cpuid_0x1a" / "cppc_cluster" / "cpufreq_cluster"
# / "none").
detect_hybrid_capability() {
  local root="${RTC_SYSFS_ROOT:-/sys}"
  local cpu_root="$root/devices/system/cpu"

  IS_HYBRID=0
  P_CORE_HAS_SMT=0
  HAS_LP_E_CORES=0
  NUM_P_PHYSICAL=0
  NUM_P_LOGICAL=0
  NUM_E_CORES=0
  NUM_LPE_CORES=0
  P_CORE_PHYSICAL_IDS=""
  P_CORE_SIBLING_IDS=""
  E_CORE_IDS=""
  LPE_CORE_IDS=""
  PHYSICAL_CORE_SLOTS=""
  NUC_GENERATION="none"
  HYBRID_DETECT_SOURCE="none"

  # ── CPU identity (vendor / family / model + platform label) ──────────────
  # Populated independently of hybrid detection: even non-hybrid Intel and
  # AMD chips get vendor + family + model exposed so callers can render a
  # meaningful identifier. PLATFORM_LABEL stays "" on unknown silicon.
  _rt_read_cpu_vendor_family_model
  CPU_VENDOR="$_RT_CPU_VENDOR"
  CPU_FAMILY="$_RT_CPU_FAMILY"
  CPU_MODEL="$_RT_CPU_MODEL"
  _rt_lookup_platform_label "$CPU_FAMILY" "$CPU_MODEL"
  PLATFORM_LABEL="$_RT_PLATFORM_LABEL"
  PLATFORM_NO_HT_BY_DESIGN="$_RT_PLATFORM_NO_HT_BY_DESIGN"

  local p_cpus="" e_cpus=""

  # ── Primary: sysfs types + cpuinfo hybrid flag ───────────────────────────
  local sysfs_p sysfs_e
  sysfs_p=$(_rt_read_cpulist_file "$cpu_root/types/intel_core")
  sysfs_e=$(_rt_read_cpulist_file "$cpu_root/types/intel_atom")
  local cpuinfo_hybrid=0
  if _rt_cpuinfo_has_hybrid; then cpuinfo_hybrid=1; fi
  local types_present=0
  [[ -n "$sysfs_p" || -n "$sysfs_e" ]] && types_present=1

  if [[ -n "$sysfs_p" && -n "$sysfs_e" ]] \
     || (( types_present == 1 && cpuinfo_hybrid == 1 )); then
    IS_HYBRID=1
    p_cpus="$sysfs_p"
    e_cpus="$sysfs_e"
    HYBRID_DETECT_SOURCE="sysfs_types"
  fi

  # ── Fallback 1: CPUID leaf 0x1A ──────────────────────────────────────────
  if (( IS_HYBRID == 0 )); then
    if _rt_detect_hybrid_via_cpuid; then
      IS_HYBRID=1
      p_cpus="$_RT_FB_P_CPUS"
      e_cpus="$_RT_FB_E_CPUS"
      HYBRID_DETECT_SOURCE="cpuid_0x1a"
    fi
  fi

  # ── Fallback 2: ACPI CPPC highest_perf clustering (Intel only) ──────────
  # Holds where the next one does not: with turbo off (no_turbo=1) and the
  # shell inside a cset shield (CPUID's taskset cannot reach the shielded
  # CPUs), this is the only path left that sees the tiers.
  if (( IS_HYBRID == 0 )) && [[ "$CPU_VENDOR" == "GenuineIntel" ]]; then
    if _rt_detect_hybrid_via_cluster "acpi_cppc/highest_perf"; then
      IS_HYBRID=1
      p_cpus="$_RT_FB_P_CPUS"
      e_cpus="$_RT_FB_E_CPUS"
      HYBRID_DETECT_SOURCE="cppc_cluster"
    fi
  fi

  # ── Fallback 3: cpuinfo_max_freq clustering ──────────────────────────────
  if (( IS_HYBRID == 0 )); then
    if _rt_detect_hybrid_via_cluster "cpufreq/cpuinfo_max_freq"; then
      IS_HYBRID=1
      p_cpus="$_RT_FB_P_CPUS"
      e_cpus="$_RT_FB_E_CPUS"
      HYBRID_DETECT_SOURCE="cpufreq_cluster"
    fi
  fi

  # ── Derive detailed fields from whichever (p_cpus, e_cpus) split won ────
  if (( IS_HYBRID == 1 )); then
    _rt_populate_hybrid_from_cpus "$cpu_root" "$p_cpus" "$e_cpus"
  fi

  # ── Optional cross-check when RTC_HYBRID_SANITY=1 ───────────────────────
  # Compares the primary split to the freq-clustering split. Diagnostic
  # only — used by CI/staging; off by default.
  if (( IS_HYBRID == 1 )) && [[ "${RTC_HYBRID_SANITY:-0}" == "1" ]]; then
    _rt_hybrid_sanity_check "$HYBRID_DETECT_SOURCE" "$p_cpus" "$e_cpus"
  fi

  # Classify generation from (is_hybrid, p_core_has_smt, has_lp_e_cores).
  if (( IS_HYBRID == 0 )); then
    NUC_GENERATION="none"
  elif (( P_CORE_HAS_SMT == 0 && HAS_LP_E_CORES == 1 )); then
    NUC_GENERATION="arrow_lake_h"
  elif (( P_CORE_HAS_SMT == 1 && HAS_LP_E_CORES == 1 )); then
    NUC_GENERATION="meteor_lake"
  elif (( P_CORE_HAS_SMT == 1 && HAS_LP_E_CORES == 0 )); then
    NUC_GENERATION="raptor_lake_p"
  else
    NUC_GENERATION="raptor_lake_p_ht_off"
  fi

  # Env-var hint override — generation enum only; id lists untouched.
  case "${RTC_FORCE_HYBRID_GENERATION:-}" in
    raptor_lake_p|meteor_lake|arrow_lake_h|raptor_lake_p_ht_off|none)
      NUC_GENERATION="$RTC_FORCE_HYBRID_GENERATION"
      ;;
  esac

  # Populate slot-index→logical-id mapping for RT thread placement.
  _rt_populate_physical_core_slots "$cpu_root"
}

# Thin accessors — call detect_hybrid_capability once first, or rely on
# existing globals (these helpers do not re-detect to keep callers fast).
get_nuc_generation()      { echo "${NUC_GENERATION:-none}"; }
get_cpu_vendor()          { echo "${CPU_VENDOR:-}"; }
get_platform_label()      { echo "${PLATFORM_LABEL:-}"; }

# ── LTTng kernel module ↔ kernel 호환 판정 (issue #190) ─────────────────────
#
# lttng-modules 는 커널 tracepoint 프로토타입을 자기 헤더에 재선언하므로, 커널이
# 그 프로토타입을 바꾸면 **결정론적 컴파일 실패**가 난다 (재시도·재부팅 무효).
# 실측: `hrtimer_start` 가 3번째 인자 `bool was_armed` 를 얻은 커널에서
# lttng-modules 2.14.0 의 `probes/lttng-probe-timer.o` 가
# `conflicting types for 'trace_hrtimer_start'` 로 죽는다. 대응 가드는
# upstream v2.14.6 (2026-06-19) 에서 들어왔다.
#
# 이 함수들이 표로 갖는 것은 **upstream `include/instrumentation/events/timer.h`
# 의 가드 그 자체**이지 "이 커널은 나쁘다" 가 아니다 — 그래야 커널 타임라인을
# 되살리는 쪽(upstream DKMS 등록)이 같은 표를 "그럼 어느 버전이 필요한가" 로
# 읽는다. 소비 지점이 둘이지 판정이 둘이 아니다.
#
# **판정은 3-값이고 두 개는 "시도한다" 다.** 막는 것(incompatible)은 표의 규칙에
# *양성으로* 걸릴 때뿐이다 — 표는 외부 사실의 사본이라 반드시 stale 해지는데,
# 그때 나는 오류가 "되는 조합을 막는 것"(사용자가 커널 트레이싱을 잃고, 게다가
# 안내까지 틀림)이면 지금보다 나빠지고, "안 되는 조합을 시도하는 것"(600초 낭비)
# 이면 지금과 같기 때문이다. 편향을 후자로 둔다.
#
# 표 밖의 한계 — 미래 커널이 *다른* tracepoint 로 깨지면 이 표는 모른다. 그리고
# `>= 7.1.0` 행이 요구하는 2.14.6 은 **하한이지 보증이 아니다** (7.1 이 또 다른
# 가드를 요구할 수 있다). 하한을 과소평가해도 C 경로의 skip 판정은 옳고 (2.14.0
# < 2.14.6 은 여전히 참), 틀리는 것은 upstream 등록 시의 태그 힌트뿐이다.
#
# 표 갱신 시: upstream 태그의 timer.h `hrtimer_start` 가드를 그대로 옮긴다.
#   https://github.com/lttng/lttng-modules/blob/v2.14.6/include/instrumentation/events/timer.h

# `hrtimer_start` 3-인자 가드 (upstream v2.14.6 기준).
# 각 행: "<min> <max_exclusive|-> <필요한 lttng-modules 최소 버전>"
LTTNG_KERNEL_GUARD_TABLE=(
  "7.1.0    -        2.14.6"
  "7.0.10   7.1.0    2.14.6"
  "6.18.33  6.19.0   2.14.6"
  "6.12.91  6.13.0   2.14.6"
  "6.6.141  6.7.0    2.14.6"
  "6.1.175  6.2.0    2.14.6"
)

# lttng_kernel_build_version <kernel_release> [headers_root]
#
# 판정에 쓸 커널 버전을 **헤더 Makefile** 에서 읽는다. `uname -r` 을 쓰면 안 된다 —
# 이 박스가 정확히 그 함정이다: `uname -r` 은 `7.0.0-28-generic` 인데 헤더의
# 실제 값은 `VERSION=7 PATCHLEVEL=0 SUBLEVEL=12` (= 7.0.12) 다. 가드가 보는 것은
# `LINUX_VERSION_CODE`, 즉 헤더 쪽이므로 `uname -r` 로 판정하면 7.0.0 이
# `[7.0.10, 7.1.0)` 에 안 들어가 **비호환을 호환으로 오판**한다.
#
# stdout: "V.P.S" (읽었을 때) 또는 빈 문자열 (헤더 없음 → 판정 불가).
lttng_kernel_build_version() {
  local release="$1" root="${2:-/lib/modules}"
  local makefile="${root}/${release}/build/Makefile"
  [[ -r "$makefile" ]] || return 0

  local v p s
  v=$(sed -n 's/^VERSION[[:space:]]*=[[:space:]]*\([0-9]\+\).*/\1/p'    "$makefile" | head -1)
  p=$(sed -n 's/^PATCHLEVEL[[:space:]]*=[[:space:]]*\([0-9]\+\).*/\1/p' "$makefile" | head -1)
  s=$(sed -n 's/^SUBLEVEL[[:space:]]*=[[:space:]]*\([0-9]\+\).*/\1/p'   "$makefile" | head -1)
  [[ -n "$v" && -n "$p" ]] || return 0
  echo "${v}.${p}.${s:-0}"
}

# lttng_modules_min_version_for_kernel <kernel_version>
#
# stdout: 그 커널이 요구하는 lttng-modules 최소 버전, 제약이 없으면 빈 문자열.
# 이것이 **upstream DKMS 등록 경로가 소비할 함수**다 ("어느 태그를 가져오나").
lttng_modules_min_version_for_kernel() {
  local kver="$1" row min max req
  [[ "$kver" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || return 0

  for row in "${LTTNG_KERNEL_GUARD_TABLE[@]}"; do
    read -r min max req <<<"$row"
    dpkg --compare-versions "$kver" ge "$min" || continue
    if [[ "$max" != "-" ]]; then
      dpkg --compare-versions "$kver" lt "$max" || continue
    fi
    echo "$req"
    return 0
  done
}

# lttng_modules_compat_verdict <kernel_release> <candidate_version> [headers_root]
#
# stdout 한 줄: "<verdict> <kernel_version> <required>"
#   ok           — 알려진 제약 없음, 또는 candidate 가 이미 충족 (→ 설치 시도)
#   incompatible — 표에 양성으로 걸리고 candidate 가 미달        (→ 시도 금지)
#   unknown      — 커널 버전을 못 읽음                            (→ 설치 시도)
# `<kernel_version>`/`<required>` 는 해당 없으면 "-".
#
# candidate 는 apt 후보 문자열 그대로 받아도 된다 — Debian revision
# (`2.14.0-1ubuntu1.1~24.04.1` 의 `-1ubuntu...`) 은 upstream 버전이 아니므로
# 잘라내고 비교한다.
#
# 탈출구: `RTC_LTTNG_SKIP_COMPAT_GATE=1` 이면 항상 unknown 을 내 시도로 되돌린다.
# 배포판이 upstream 버전을 안 올린 채 수정을 backport 하면 (예:
# `2.14.0-1ubuntu1.2` 가 가드를 포함) 버전 비교로는 그것을 알 수 없고, 그때
# 게이트가 되는 조합을 막는 유일한 경우가 되기 때문이다.
lttng_modules_compat_verdict() {
  local release="$1" candidate="$2" root="${3:-/lib/modules}"

  if [[ "${RTC_LTTNG_SKIP_COMPAT_GATE:-0}" == "1" ]]; then
    echo "unknown - -"
    return 0
  fi

  local kver
  kver=$(lttng_kernel_build_version "$release" "$root")
  if [[ -z "$kver" ]]; then
    echo "unknown - -"
    return 0
  fi

  local req
  req=$(lttng_modules_min_version_for_kernel "$kver")
  if [[ -z "$req" ]]; then
    echo "ok ${kver} -"
    return 0
  fi

  # upstream 버전만 남긴다: "2.14.0-1ubuntu1.1~24.04.1" → "2.14.0"
  local upstream="${candidate%%-*}"
  if [[ -n "$upstream" ]] && dpkg --compare-versions "$upstream" ge "$req"; then
    echo "ok ${kver} ${req}"
  else
    echo "incompatible ${kver} ${req}"
  fi
}

# ─── power-profiles-daemon vs the performance governor ──────────────────────
# Print the PPD unit state ("enabled" / "disabled" / …) and return 0 when PPD
# will overwrite the governor: power-profiles-daemon 0.21 writes "powersave" to
# every policy's scaling_governor each time it starts (probe_epp in its
# intel_pstate and amd_pstate drivers), but only while that pstate driver runs
# in active mode. Returns 1 (prints nothing) when PPD is absent or masked, or
# no pstate driver is active. "disabled" still counts — D-Bus activation
# starts it. Consumers: setup_cpu_governor.sh (masks it), check_rt_setup.sh
# (WARNs). Uses $RTC_SYSFS_ROOT (default /sys) for the pstate status files.
ppd_resets_governor() {
  local cpu_root="${RTC_SYSFS_ROOT:-/sys}/devices/system/cpu"
  local state active=0 drv
  for drv in intel_pstate amd_pstate; do
    [[ "$(_rt_read_trim "$cpu_root/$drv/status")" == "active" ]] && active=1
  done
  (( active == 1 )) || return 1
  state=$(systemctl is-enabled power-profiles-daemon.service 2>/dev/null || true)
  case "$state" in
    "" | not-found | masked | masked-runtime) return 1 ;;
  esac
  echo "$state"
}
