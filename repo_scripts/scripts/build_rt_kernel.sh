#!/bin/bash
# build_rt_kernel.sh — PREEMPT_RT 커널 빌드 및 설치
#
# Ubuntu 24.04 에서 mainline PREEMPT_RT 커널 (6.12+) 을 소스 빌드한다.
# Option B (최대 성능) — docs/rt-optimization.md 참조.
#
# PREEMPT_RT 는 Linux 6.12 에서 mainline 병합 (x86_64/arm64/riscv) — 6.12+ 는 외부
# RT 패치 없이 CONFIG_PREEMPT_RT=y 만으로 RT 활성. 본 스크립트는 vanilla 커널을
# 받아 (GPG 서명 검증 후) CPU profile 별 config 를 적용해 빌드한다.
#
# Profile: --profile auto|desktop|nuc (기본 auto — CPU 감지). config 는 실효
# profile 로 분기한다 (desktop 은 vendor 로 다시 갈린다) —
#   desktop-amd   : AMD Ryzen (amd_pstate)
#   desktop-intel : 일반 Intel (intel_pstate, non-hybrid)
#   nuc           : Intel hybrid NUC 13/14/15 (SCHED_MC_PRIO / HFI / cluster)
#
# 이전 실행에서 완료된 단계는 자동으로 감지하여 건너뛴다.
#
# 계약:
#   - 서명이 확인되지 않은 tarball 로는 압축 해제 · 설정 · 빌드 · 설치를 하지 않는다
#     (fail-closed, 키 목록: lib/kernel_verify.sh). 우회는 --skip-verify 하나다.
#   - exit 0 = 요청한 단계가 전부 끝났다. 커널을 기본 부팅 항목으로 만들지 못하면
#     non-zero 이고 GRUB 설정은 이전 그대로다. Secure Boot 가 켜져 있어 일부러
#     기본 항목으로 만들지 않은 경우는 실패가 아니다.
#   - Jetson 은 지원하지 않는다 (부트로더가 GRUB 이 아니고 커널은 BSP 가 제공한다).
#
# Usage:
#   sudo ./build_rt_kernel.sh                  # 대화형 (완료 단계 자동 스킵)
#   sudo ./build_rt_kernel.sh --batch          # 비대화형 (menuconfig 건너뜀)
#   sudo ./build_rt_kernel.sh --profile nuc --batch   # Intel NUC hybrid config 강제
#   sudo ./build_rt_kernel.sh --kernel-version 6.12.91  # 커널 버전 지정 (6.12+)
#   sudo ./build_rt_kernel.sh --dry-run        # 다운로드·검증·압축해제·설정까지만
#   sudo ./build_rt_kernel.sh --status         # 진행 상태만 확인 (실행 안 함)
#   sudo ./build_rt_kernel.sh --force-step 5   # 5단계부터 강제 재실행
#   sudo ./build_rt_kernel.sh --force-step 7   # GRUB 등록만 재실행
#   sudo ./build_rt_kernel.sh --clean          # 빌드 소스 정리 후 처음부터
#   sudo ./build_rt_kernel.sh --help
#
# 실행 시점: 최초 1회 (커널 빌드 → 설치 → 재부팅)
# 소요 시간: 30분 ~ 2시간 (CPU 성능에 따라 다름)
#
# 검증:
#   uname -v | grep PREEMPT_RT   # 재부팅 후
#
# 테스트 훅: RTC_ETC_ROOT (/etc 앞) · RTC_BOOT_ROOT (/boot 앞) · RTC_PROC_ROOT
# (/proc 대신) 를 셋 다 주면 root 없이 돈다. 하나만 주면 거부한다.

set -euo pipefail

# ── 공통 라이브러리 로드 ────────────────────────────────────────────────────
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/rt_common.sh
source "${SCRIPT_DIR}/lib/rt_common.sh"
# shellcheck source=lib/kernel_verify.sh
source "${SCRIPT_DIR}/lib/kernel_verify.sh"
make_logger "RT-KERNEL"

# get_physical_cores() — rt_common.sh에서 제공

# ── Argument parsing ─────────────────────────────────────────────────────────
BATCH_MODE=0
DRY_RUN=0
STATUS_ONLY=0
FORCE_STEP=0
CLEAN_BUILD=0
BUILD_DIR="${HOME}/rt_kernel_build"
# PREEMPT_RT 는 Linux 6.12 에서 mainline 병합 (x86_64/arm64/riscv) — 6.12+ 는 외부 패치
# 없이 CONFIG_PREEMPT_RT=y 만으로 RT 활성. 두 머신(데스크탑/NUC) 재현성을 위해 pin 한다.
# Bump 시 kernel.org v6.x 에서 최신 6.12.x longterm 을 확인해 갱신.
KERNEL_VERSION_DEFAULT="6.12.91"
KERNEL_VERSION_OVERRIDE=""
PROFILE="auto"          # auto | desktop | nuc
SKIP_VERIFY=0           # 서명 검증 우회
KERNEL_KEYRING="${SCRIPT_DIR}/lib/kernel_release_keys.gpg"
GRUB_FILE="${RTC_ETC_ROOT:-}/etc/default/grub"
BOOT_DIR="${RTC_BOOT_ROOT:-}/boot"
GRUB_CFG="${BOOT_DIR}/grub/grub.cfg"

show_help() {
  echo ""
  echo -e "${BOLD}build_rt_kernel.sh — PREEMPT_RT 커널 빌드${NC}"
  echo ""
  echo "Usage: sudo $0 [OPTIONS]"
  echo ""
  echo "Options:"
  echo "  --batch              비대화형 모드 (menuconfig 건너뜀)"
  echo "  --dry-run            다운로드·검증·압축 해제·설정까지만 실행 (빌드 안 함)"
  echo "  --status             진행 상태 · Secure Boot 확인 (실행하지 않음)"
  echo "  --force-step N       N단계부터 강제 재실행 (1-7)"
  echo "  --clean              빌드 소스 정리 후 처음부터 (다운로드 파일은 보존)"
  echo "  --build-dir DIR      빌드 디렉토리 지정 (기본: ~/rt_kernel_build)"
  echo "  --kernel-version V   빌드할 커널 버전 (기본: ${KERNEL_VERSION_DEFAULT}, 6.12+ 필수)"
  echo "  --profile P          auto|desktop|nuc — config 분기 (기본: auto, CPU 자동 감지)"
  echo "  --skip-verify        커널 tarball 서명 검증을 우회 (기본: 검증 실패 시 중단)"
  echo "  --help               이 도움말 표시"
  echo ""
  echo "단계 구성:"
  echo "  [1/7] 필수 빌드 패키지 설치"
  echo "  [2/7] 커널 소스 다운로드 + GPG 서명 검증"
  echo "  [3/7] 압축 해제"
  echo "  [4/7] 커널 설정 (PREEMPT_RT + profile별 config)"
  echo "  [5/7] 커널 빌드 (make bindeb-pkg)"
  echo "  [6/7] .deb 패키지 설치"
  echo "  [7/7] GRUB 등록 확인 및 기본 부팅 설정"
  echo ""
  echo "PREEMPT_RT 는 Linux 6.12 에서 mainline 병합 — 6.12+ 는 외부 패치 불요."
  echo "이전 실행에서 완료된 단계는 자동으로 건너뜁니다."
  echo "NVIDIA 드라이버는 setup_nvidia_rt.sh 가 다룹니다."
  echo ""
  echo "Examples:"
  echo "  sudo ./build_rt_kernel.sh --batch                  # 전체 자동 (완료 단계 스킵)"
  echo "  sudo ./build_rt_kernel.sh --profile nuc --batch    # Intel NUC hybrid config 강제"
  echo "  sudo ./build_rt_kernel.sh --status                 # 상태 요약 확인"
  echo "  sudo ./build_rt_kernel.sh --force-step 5           # 빌드부터 강제 재실행"
  echo "  sudo ./build_rt_kernel.sh --clean --batch          # 정리 후 처음부터"
  echo ""
  exit 0
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --batch)     BATCH_MODE=1; shift ;;
    --dry-run)   DRY_RUN=1; shift ;;
    --status)    STATUS_ONLY=1; shift ;;
    --force-step)
      [[ $# -ge 2 ]] || error "--force-step requires a step number (1-7)"
      FORCE_STEP="$2"
      if [[ ! "$FORCE_STEP" =~ ^[1-7]$ ]]; then
        error "--force-step must be 1-7 (given: ${FORCE_STEP})"
      fi
      shift 2 ;;
    --clean)     CLEAN_BUILD=1; shift ;;
    --build-dir)
      [[ $# -ge 2 ]] || error "--build-dir requires a value"
      BUILD_DIR="$(realpath -m -- "$2")"; shift 2 ;;
    --kernel-version)
      [[ $# -ge 2 ]] || error "--kernel-version requires a value (e.g. 6.12.91)"
      KERNEL_VERSION_OVERRIDE="$2"; shift 2 ;;
    --profile)
      [[ $# -ge 2 ]] || error "--profile requires a value (auto|desktop|nuc)"
      PROFILE="$2"
      case "$PROFILE" in
        auto|desktop|nuc) ;;
        *) error "--profile must be auto|desktop|nuc (given: ${PROFILE})" ;;
      esac
      shift 2 ;;
    --skip-verify)  SKIP_VERIFY=1; shift ;;
    -h|--help)   show_help ;;
    *)           error "Unknown option: '$1'  (run $0 --help)" ;;
  esac
done

if is_jetson; then
  error "Jetson 은 지원하지 않습니다 — L4T BSP 가 제공하는 RT 커널을 쓰세요"
fi

# ── Root check ───────────────────────────────────────────────────────────────
if [[ -n "${RTC_ETC_ROOT:-}${RTC_BOOT_ROOT:-}${RTC_PROC_ROOT:-}" ]]; then
  [[ -n "${RTC_ETC_ROOT:-}" && -n "${RTC_BOOT_ROOT:-}" && -n "${RTC_PROC_ROOT:-}" ]] \
    || error "RTC_ETC_ROOT · RTC_BOOT_ROOT · RTC_PROC_ROOT 는 함께 지정해야 합니다"
elif [[ "$EUID" -ne 0 ]]; then
  error "Root privileges required. Run: sudo $0"
fi

# ── Banner ───────────────────────────────────────────────────────────────────
echo ""
echo -e "${BOLD}${BLUE}╔══════════════════════════════════════════════════════╗${NC}"
echo -e "${BOLD}${BLUE}║     PREEMPT_RT Kernel Build Script                   ║${NC}"
echo -e "${BOLD}${BLUE}╚══════════════════════════════════════════════════════╝${NC}"
echo ""

# ── OS 버전 확인 + 커널 버전 결정 ──────────────────────────────────────────────
# PREEMPT_RT 가 6.12 에서 mainline 병합되어 외부 패치가 불요하므로, 커널 버전을
# Ubuntu 버전으로 분기하지 않는다 (6.12 는 OS-독립).
if ! command -v lsb_release &>/dev/null; then
  error "lsb_release not found. Install with: sudo apt-get install -y lsb-release"
fi
UBUNTU_VER=$(lsb_release -rs 2>/dev/null)
if [[ "$UBUNTU_VER" != "24.04" ]]; then
  error "지원하지 않는 Ubuntu 버전입니다: ${UBUNTU_VER} (24.04 필요)"
fi

KERNEL_MAJOR=6
KERNEL_VERSION="${KERNEL_VERSION_OVERRIDE:-$KERNEL_VERSION_DEFAULT}"

# 형식 검증 (X.Y 또는 X.Y.Z) + 6.12+ 강제 (no-patch 모드 전제: RT mainline since 6.12)
if [[ ! "$KERNEL_VERSION" =~ ^[0-9]+\.[0-9]+(\.[0-9]+)?$ ]]; then
  error "잘못된 커널 버전 형식: '${KERNEL_VERSION}' (예: 6.12.91)"
fi
_kv_major="${KERNEL_VERSION%%.*}"
_kv_minor="${KERNEL_VERSION#*.}"; _kv_minor="${_kv_minor%%.*}"
if [[ "$_kv_major" -lt 6 || ( "$_kv_major" -eq 6 && "$_kv_minor" -lt 12 ) ]]; then
  error "no-patch 모드는 커널 6.12+ 가 필요합니다 (PREEMPT_RT mainline 병합: 6.12). \
구버전 RT 는 외부 패치가 필요 — docs/rt-optimization.md §구버전 커널은 외부 RT 패치가 필요 참조 (given: ${KERNEL_VERSION})"
fi

KERNEL_URL="https://mirrors.edge.kernel.org/pub/linux/kernel/v${KERNEL_MAJOR}.x/linux-${KERNEL_VERSION}.tar.xz"
SIGN_URL="https://mirrors.edge.kernel.org/pub/linux/kernel/v${KERNEL_MAJOR}.x/linux-${KERNEL_VERSION}.tar.sign"

# make kernelrelease 와 같아야 한다: X.Y 릴리스의 release 는 X.Y.0 이고, 뒤에
# LOCALVERSION 이 붙는다. 5 · 6 · 7단계는 이 문자열과 정확히 일치하는 것만 본다.
RT_LOCALVERSION="-rt-custom"
RT_KERNEL_FULL="${KERNEL_VERSION}"
[[ "$RT_KERNEL_FULL" == *.*.* ]] || RT_KERNEL_FULL+=".0"
RT_KERNEL_FULL+="$RT_LOCALVERSION"

# ── CPU 벤더 / hybrid 감지 → effective profile 결정 ────────────────────────────
# rt_common.sh 의 기존 감지 로직을 재사용 (재구현 금지). detect_hybrid_capability 가
# CPU_VENDOR / NUC_GENERATION / PLATFORM_LABEL 전역을 채운다.
detect_hybrid_capability >/dev/null 2>&1 || true
CPU_VENDOR=$(get_cpu_vendor)              # GenuineIntel | AuthenticAMD | ""
NUC_GEN=$(get_nuc_generation)             # raptor_lake_p | meteor_lake | ... | none
PLATFORM_LABEL=$(get_platform_label)
# rt_common 은 알려진 Intel 플랫폼만 라벨링 — AMD/일반 Intel 은 lscpu 모델명으로 fallback.
[[ -z "$PLATFORM_LABEL" ]] && PLATFORM_LABEL=$(lscpu 2>/dev/null \
  | awk -F: '/^Model name/{gsub(/^[ \t]+/,"",$2); print $2; exit}')
[[ -z "$PLATFORM_LABEL" ]] && PLATFORM_LABEL="(unknown CPU)"

# --profile auto: hybrid Intel → nuc, AMD → desktop-amd, 그 외 Intel → desktop-intel
case "$PROFILE" in
  auto)
    if [[ "$NUC_GEN" != "none" && "$NUC_GEN" != "" ]]; then
      EFFECTIVE_PROFILE="nuc"
    elif [[ "$CPU_VENDOR" == "AuthenticAMD" ]]; then
      EFFECTIVE_PROFILE="desktop-amd"
    else
      EFFECTIVE_PROFILE="desktop-intel"
    fi ;;
  nuc)       EFFECTIVE_PROFILE="nuc" ;;
  desktop)
    if [[ "$CPU_VENDOR" == "AuthenticAMD" ]]; then
      EFFECTIVE_PROFILE="desktop-amd"
    else
      EFFECTIVE_PROFILE="desktop-intel"
    fi ;;
esac

# NVIDIA GPU 감지
HAS_NVIDIA="no"
if has_nvidia_display; then
  HAS_NVIDIA="yes"
fi

# CPU 정보
# nproc --all: isolcpus로 격리된 CPU 포함 전체 논리 코어 수 반환
LOGICAL_CORES=$(nproc --all)
PHYSICAL_CORES=$(get_physical_cores)
BUILD_THREADS="${LOGICAL_CORES}"

KERNEL_SRC_DIR="${BUILD_DIR}/linux-${KERNEL_VERSION}"
KERNEL_TARBALL="${BUILD_DIR}/linux-${KERNEL_VERSION}.tar.xz"

# gawk: 6.12 의 modules.builtin.ranges 생성이 gawk 를 부른다 — Ubuntu 기본은
# mawk 뿐이라 없으면 vmlinux 링크 직후 Error 127 로 bindeb-pkg 가 죽는다.
# gpgv · xz-utils: 서명 검증.
BUILD_PKGS=(build-essential bc curl wget gawk libncurses-dev libssl-dev libelf-dev
            flex bison debhelper cpio python3 gpgv xz-utils)

# ══════════════════════════════════════════════════════════════════════════════
# Step completion detection functions
# ══════════════════════════════════════════════════════════════════════════════

# [1/7] 패키지 설치 완료 여부
# 실제 설치 목록과 일치시켜 (Step1 install 블록) 일부만 깔린 상태를 done 으로 오판하지 않는다.
is_step1_done() {
  local pkg
  for pkg in "${BUILD_PKGS[@]}"; do
    dpkg -s "$pkg" &>/dev/null || return 1
  done
}

# [2/7] 다운로드 + 검증 완료 여부. 커널이 이미 설치돼 있으면 tarball 을 쓸 일이
# 없으므로 검증을 요구하지 않는다 (오프라인 재실행).
is_step2_done() {
  [[ -f "$KERNEL_TARBALL" ]] || return 1
  [[ "$SKIP_VERIFY" -eq 1 ]] && return 0
  kernel_tarball_is_verified "$KERNEL_TARBALL" || is_step6_done
}

# [3/7] 압축 해제 완료 여부
is_step3_done() {
  [[ -f "${KERNEL_SRC_DIR}/.rt_extracted" ]]
}

# [4/7] 커널 설정 완료 여부
is_step4_done() {
  kernel_config_is_rt "${KERNEL_SRC_DIR}/.config"
}

# RT 이고 release 이름이 우리 것인 .config 인가. 둘 중 하나라도 어긋나면
# "-rt-custom 인데 RT 가 아닌 커널" 이나 6 · 7단계가 찾지 못하는 커널이 된다.
kernel_config_is_rt() {
  grep -qx 'CONFIG_PREEMPT_RT=y' "$1" 2>/dev/null &&
    grep -qxF "CONFIG_LOCALVERSION=\"${RT_LOCALVERSION}\"" "$1"
}

# 이번 release 의 .deb 중 가장 최근 것. $1 = image | headers. 재빌드
# (--force-step 4/5) 는 이전 revision 의 .deb 를 옆에 남긴다.
rt_deb() {
  newest_file_matching "$BUILD_DIR" "linux-$1-${RT_KERNEL_FULL}_*.deb"
}

# [5/7] 빌드 완료 여부 (image · headers .deb). 소스를 다시 풀었으면 그보다 오래된
# .deb 는 다른 소스에서 나온 것이다.
is_step5_done() {
  local image extracted="${KERNEL_SRC_DIR}/.rt_extracted"
  image=$(rt_deb image)
  [[ -n "$image" && -n "$(rt_deb headers)" ]] || return 1
  [[ ! -d "$KERNEL_SRC_DIR" ]] && return 0
  [[ -f "$extracted" && ! "$extracted" -nt "${BUILD_DIR}/${image}" ]]
}

# [6/7] 설치 완료 여부: image 와 headers (DKMS · IXXAT 빌드에 필요) 가 ii 이고
# 부팅할 이미지가 있다.
is_step6_done() {
  local pkg
  for pkg in image headers; do
    dpkg -l "linux-${pkg}-${RT_KERNEL_FULL}" 2>/dev/null | grep -q '^ii' || return 1
  done
  [[ -f "${BOOT_DIR}/vmlinuz-${RT_KERNEL_FULL}" ]]
}

# 미서명 커널은 Secure Boot 가 켜져 있으면 부팅되지 않는다.
secure_boot_active() {
  command -v mokutil &>/dev/null && mokutil --sb-state 2>/dev/null | grep -qi 'enabled'
}

# grub.cfg 에서 이 release 의 부팅 항목을 GRUB_DEFAULT 에 쓸 형태
# ("<submenu>><entry>") 로 출력한다. 없으면 아무것도 출력하지 않는다.
rt_grub_entry() {
  [[ -f "$GRUB_CFG" ]] || return 0
  awk -v rel="$RT_KERNEL_FULL" '
    function title(line) { sub(/^[^\047]*\047/, "", line); sub(/\047.*/, "", line); return line }
    # release 가 더 긴 버전 이름의 일부로 걸리지 않게 앞뒤 글자를 본다.
    function names_release(t,   i, b, a) {
      i = index(t, rel); if (!i) return 0
      b = i > 1 ? substr(t, i - 1, 1) : ""
      a = substr(t, i + length(rel), 1)
      return b !~ /[0-9A-Za-z.+_-]/ && a !~ /[0-9A-Za-z.+_-]/
    }
    /^submenu /              { submenu = title($0); next }
    /^[ \t]*menuentry / && !/recovery/ {
      t = title($0)
      if (names_release(t)) { print (/^[ \t]/ ? submenu ">" : "") t; exit }
    }' "$GRUB_CFG"
}

# grub.cfg 가 실제로 $1 을 기본으로 부팅하는가 (/etc/default/grub.d 의 drop-in 이
# GRUB_DEFAULT 를 덮었으면 아니다).
grub_boots_by_default() {
  grep -qF "set default=\"$1\"" "$GRUB_CFG" 2>/dev/null
}

# [7/7] GRUB 등록 완료 여부
is_step7_done() {
  local entry
  entry=$(rt_grub_entry)
  [[ -n "$entry" ]] || return 1
  grub_boots_by_default "$entry" || secure_boot_active
}

# ── 진행 상태 표시 ────────────────────────────────────────────────────────────
show_status() {
  local labels=(
    "[1/7] 필수 빌드 패키지 설치"
    "[2/7] 커널 소스 다운로드 + GPG 서명 검증"
    "[3/7] 압축 해제"
    "[4/7] 커널 설정 (PREEMPT_RT + profile별 config)"
    "[5/7] 커널 빌드 (make bindeb-pkg)"
    "[6/7] .deb 패키지 설치"
    "[7/7] GRUB 등록 및 기본 부팅 설정"
  )
  local check_fns=("is_step1_done" "is_step2_done" "is_step3_done"
                    "is_step4_done" "is_step5_done" "is_step6_done"
                    "is_step7_done")
  local first_todo=0

  echo -e "${BOLD}━━━ 진행 상태 ━━━${NC}"
  echo ""
  info "Ubuntu: ${UBUNTU_VER}  |  커널: ${KERNEL_VERSION}  |  RT: mainline (6.12+ no patch)"
  info "빌드 디렉토리: ${BUILD_DIR}"
  info "CPU: ${PLATFORM_LABEL} (${CPU_VENDOR:-unknown})  |  profile: ${EFFECTIVE_PROFILE}"
  info "코어: 물리 ${PHYSICAL_CORES} / 논리 ${LOGICAL_CORES}  |  NVIDIA: ${HAS_NVIDIA}  |  Secure Boot: $(secure_boot_active && echo on || echo off/unknown)"
  echo ""

  for i in "${!labels[@]}"; do
    local step=$((i + 1))

    if [[ "$FORCE_STEP" -gt 0 ]]; then
      # --force-step 모드: N 이전은 SKIP, N 이후는 실행 대상
      if [[ "$step" -lt "$FORCE_STEP" ]]; then
        if ${check_fns[$i]}; then
          echo -e "  ${GREEN}[DONE]${NC} ${labels[$i]}"
        else
          echo -e "  ${DIM}[SKIP]${NC} ${labels[$i]}"
        fi
      else
        if [[ "$first_todo" -eq 0 ]]; then
          echo -e "  ${YELLOW}[>>>>]${NC} ${labels[$i]}  ${DIM}← 여기서 재개${NC}"
          first_todo=$step
        else
          echo -e "  ${DIM}[TODO]${NC} ${labels[$i]}"
        fi
      fi
    else
      # 일반 모드: 완료 여부로 판단
      if ${check_fns[$i]}; then
        echo -e "  ${GREEN}[DONE]${NC} ${labels[$i]}"
      else
        if [[ "$first_todo" -eq 0 ]]; then
          echo -e "  ${YELLOW}[>>>>]${NC} ${labels[$i]}  ${DIM}← 여기서 재개${NC}"
          first_todo=$step
        else
          echo -e "  ${DIM}[TODO]${NC} ${labels[$i]}"
        fi
      fi
    fi
  done

  echo ""

  if [[ "$first_todo" -eq 0 ]]; then
    echo -e "  ${GREEN}${BOLD}모든 단계 완료!${NC} 재부팅하여 RT 커널을 사용하세요: sudo reboot"
  else
    echo -e "  ${BOLD}${first_todo}단계부터 실행합니다${NC}"
  fi
  echo ""
}

# ── --clean 처리 ──────────────────────────────────────────────────────────────
if [[ "$CLEAN_BUILD" -eq 1 ]]; then
  info "빌드 소스 정리 중... (다운로드 파일은 보존)"
  if [[ -d "${KERNEL_SRC_DIR}" ]]; then
    rm -rf "${KERNEL_SRC_DIR}"
    success "소스 디렉토리 삭제: ${KERNEL_SRC_DIR}"
  fi
  # .deb 파일도 정리 (재빌드 유도)
  find "${BUILD_DIR}" -maxdepth 1 -name "linux-*.deb" -delete 2>/dev/null || true
  find "${BUILD_DIR}" -maxdepth 1 -name "linux-*.buildinfo" -delete 2>/dev/null || true
  find "${BUILD_DIR}" -maxdepth 1 -name "linux-*.changes" -delete 2>/dev/null || true
  success "빌드 산출물 정리 완료 (tar.xz 는 보존됨)"
  echo ""
fi

# ── --status 처리 ─────────────────────────────────────────────────────────────
show_status

if [[ "$STATUS_ONLY" -eq 1 ]]; then
  exit 0
fi

# ── 단계 스킵 여부 판단 함수 ──────────────────────────────────────────────────
should_skip() {
  local step="$1"
  local check_fn="$2"

  if [[ "$FORCE_STEP" -gt 0 ]]; then
    # --force-step N 이전 단계: 무조건 스킵 (완료 여부 무관)
    if [[ "$step" -lt "$FORCE_STEP" ]]; then
      return 0  # 스킵
    fi
    # --force-step N 이후 단계: 무조건 실행
    return 1    # 스킵하지 않음
  fi

  # --force-step 미지정: 완료 확인 함수로 판단
  if $check_fn; then
    return 0  # 스킵 (완료됨)
  fi
  return 1    # 스킵하지 않음 (미완료 → 실행)
}

# download URL DEST: 끝까지 받은 파일만 DEST 에 나타난다.
download() {
  curl -fL -o "$2.part" "$1" && mv -f "$2.part" "$2"
}

# tarball 의 서명이 확인됐을 때만 돌아온다. 아니면 중단한다.
require_verified_tarball() {
  local sign="${BUILD_DIR}/linux-${KERNEL_VERSION}.tar.sign" rc=0

  if [[ "$SKIP_VERIFY" -eq 1 ]]; then
    warn "커널 서명 검증 건너뜀 (--skip-verify)"
    return 0
  fi
  [[ -f "$KERNEL_TARBALL" ]] || error "커널 tarball 이 없습니다: ${KERNEL_TARBALL} — 먼저: $0 --force-step 2"
  kernel_tarball_is_verified "$KERNEL_TARBALL" && return 0

  info "서명 파일 다운로드: ${SIGN_URL}"
  download "$SIGN_URL" "$sign" \
    || error "서명 파일을 받지 못해 커널을 검증할 수 없습니다: ${SIGN_URL} (우회: --skip-verify)"
  verify_kernel_tarball "$KERNEL_TARBALL" "$sign" "$KERNEL_KEYRING" || rc=$?
  case "$rc" in
    0) ;;
    1) # 다음 실행이 새로 받고, 이 tarball 에서 푼 소스도 다시 풀게 한다.
      mv -f "$KERNEL_TARBALL" "${KERNEL_TARBALL}.rejected"
      rm -f "${KERNEL_SRC_DIR}/.rt_extracted"
      error "커널 서명 검증 실패 (위변조 · 손상 · 모르는 키) — ${KERNEL_TARBALL}.rejected 로 옮겼습니다. 다시 실행하면 새로 받습니다" ;;
    *) error "커널 서명을 검증할 수 없습니다 — gpgv · xz · ${KERNEL_KEYRING} 를 확인하세요 (우회: --skip-verify)" ;;
  esac
  mark_kernel_tarball_verified "$KERNEL_TARBALL" || error "검증 마커 기록 실패: ${KERNEL_TARBALL}.verified"
  success "커널 서명 검증 성공 (linux-${KERNEL_VERSION})"
}

# ══════════════════════════════════════════════════════════════════════════════
# [1/7] 필수 빌드 패키지 설치
# ══════════════════════════════════════════════════════════════════════════════
echo ""
info "━━━ [1/7] 필수 빌드 패키지 설치 ━━━"

if should_skip 1 is_step1_done; then
  success "필수 패키지가 이미 설치되어 있습니다 — 건너뜀"
else
  # 이전 실행에서 dpkg가 broken 상태일 수 있으므로 먼저 복구
  if dpkg --audit 2>&1 | grep -q .; then
    warn "dpkg broken 상태 감지 — 복구 중..."
    dpkg --configure -a 2>/dev/null || true
    apt-get install -f -y > /dev/null 2>&1 || true
  fi

  apt-get update -qq
  apt-get install -y "${BUILD_PKGS[@]}" > /dev/null
  success "필수 패키지 설치 완료"
fi

# ══════════════════════════════════════════════════════════════════════════════
# [2/7] 커널 소스 다운로드 + GPG 서명 검증
# ══════════════════════════════════════════════════════════════════════════════
echo ""
info "━━━ [2/7] 커널 소스 다운로드 + GPG 서명 검증 ━━━"

if should_skip 2 is_step2_done; then
  success "커널 소스가 이미 다운로드되어 있습니다 — 건너뜀"
else
  mkdir -p "${BUILD_DIR}"

  if [[ ! -f "$KERNEL_TARBALL" ]]; then
    info "커널 소스 다운로드: ${KERNEL_URL}"
    download "$KERNEL_URL" "$KERNEL_TARBALL" \
      || error "커널 소스 다운로드 실패: ${KERNEL_URL} (버전 확인: --kernel-version)"
  else
    info "커널 소스 이미 존재: ${KERNEL_TARBALL}"
  fi
  require_verified_tarball
  success "다운로드 완료"
fi

# ── 검증 게이트 ──────────────────────────────────────────────────────────────
# 3-6단계 중 하나라도 실행될 때만 본다. --force-step 은 2단계를 건너뛰므로 여기서
# 다시 막아야 한다.
for _step in 3 4 5 6; do
  if ! should_skip "$_step" "is_step${_step}_done"; then
    require_verified_tarball
    break
  fi
done
# 건너뛴 앞 단계의 산출물이 없으면 (검증 실패로 무효가 된 소스 포함) 이어갈 수 없다.
case "$FORCE_STEP" in
  4|5) is_step3_done || error "압축 해제된 소스가 없습니다 — 먼저: $0 --force-step 3" ;;
  6)   is_step5_done || error "이 소스로 빌드한 .deb (image · headers) 가 없습니다 — 먼저: $0 --force-step 5" ;;
esac

# ══════════════════════════════════════════════════════════════════════════════
# [3/7] 압축 해제
# ══════════════════════════════════════════════════════════════════════════════
echo ""
info "━━━ [3/7] 압축 해제 ━━━"

if should_skip 3 is_step3_done; then
  success "커널 소스가 이미 압축 해제되어 있습니다 — 건너뜀"
else
  cd "${BUILD_DIR}"

  if [[ -d "${KERNEL_SRC_DIR}" ]]; then
    warn "기존 소스 디렉토리 제거: ${KERNEL_SRC_DIR}"
    rm -rf "${KERNEL_SRC_DIR}"
  fi

  info "커널 소스 압축 해제 중..."
  tar -xf "$KERNEL_TARBALL"

  # 마커 파일 생성 (재실행 시 스킵하기 위함)
  touch "${KERNEL_SRC_DIR}/.rt_extracted"
  success "압축 해제 완료"
fi

# ══════════════════════════════════════════════════════════════════════════════
# [4/7] 커널 설정 (PREEMPT_RT + profile별 config)
# ══════════════════════════════════════════════════════════════════════════════
echo ""
info "━━━ [4/7] 커널 설정 (PREEMPT_RT + profile: ${EFFECTIVE_PROFILE}) ━━━"

if should_skip 4 is_step4_done; then
  success "커널 설정이 이미 완료되어 있습니다 (CONFIG_PREEMPT_RT=y) — 건너뜀"
else
  cd "${KERNEL_SRC_DIR}"

  # 현재 실행 중인 커널 설정을 기반으로 시작
  RUNNING_CONFIG="${BOOT_DIR}/config-$(uname -r)"
  if [[ -f "$RUNNING_CONFIG" ]]; then
    cp "$RUNNING_CONFIG" .config
    info "기존 설정 복사: ${RUNNING_CONFIG}"
  else
    warn "${RUNNING_CONFIG} 없음 — make defconfig 사용"
    make defconfig
  fi

  # ── 공통 (모든 profile) ─────────────────────────────────────────────────────
  # 서명 키 비활성화 (빌드 오류 방지)
  scripts/config --set-str SYSTEM_TRUSTED_KEYS ""
  scripts/config --set-str SYSTEM_REVOCATION_KEYS ""

  # PREEMPT_RT 활성화 (6.12+ mainline — 외부 패치 불요)
  # CONFIG_PREEMPT_RT 는 CONFIG_EXPERT 에 의존한다. /boot/config fallback 대신
  # `make defconfig` 로 시작한 경우 EXPERT 가 꺼져 있어 olddefconfig 가 PREEMPT_RT 를
  # silent drop → -rt-custom 라벨의 비-RT 커널이 빌드된다. 먼저 EXPERT 를 활성화한다.
  scripts/config --enable CONFIG_EXPERT
  scripts/config --disable CONFIG_PREEMPT_NONE
  scripts/config --disable CONFIG_PREEMPT_VOLUNTARY
  scripts/config --enable CONFIG_PREEMPT_RT

  # 디버그 정보 제외 (빌드 시간 및 deb 크기 절감)
  scripts/config --disable CONFIG_DEBUG_INFO
  scripts/config --disable CONFIG_DEBUG_INFO_BTF

  # /proc/config.gz 노출 — CI/진단에서 커널 .config 재현 가능하게 함
  scripts/config --enable CONFIG_IKCONFIG
  scripts/config --enable CONFIG_IKCONFIG_PROC

  # legacy cpuset 파일시스템 — cpu_shield.sh 의 cset 은 `mount -t cpuset` 으로
  # 동작한다. 6.12 가 이를 CONFIG_CPUSETS_V1 (default n) 로 분리했고, 6.12 미만
  # 배포판 config 에는 이 심볼이 없어 olddefconfig 가 조용히 n 으로 둔다 → 부팅은
  # 되지만 `cset shield` 가 "mount of cpuset filesystem failed" 로 죽는다.
  scripts/config --enable CONFIG_CPUSETS
  scripts/config --enable CONFIG_CPUSETS_V1

  # multi-core scheduler (모든 x86 SMP 에 유효)
  scripts/config --enable CONFIG_SCHED_MC

  # ── Profile별 CPU 토폴로지 / pstate ─────────────────────────────────────────
  case "$EFFECTIVE_PROFILE" in
    nuc|desktop-intel)
      # Intel pstate / idle 드라이버
      scripts/config --enable CONFIG_INTEL_IDLE
      scripts/config --enable CONFIG_X86_INTEL_PSTATE
      if [[ "$EFFECTIVE_PROFILE" == "nuc" ]]; then
        # Intel hybrid CPU topology 노출 (NUC 13/14/15 Pro class).
        # 아래가 모두 켜져 있어야 /sys/devices/system/cpu/types/intel_{core,atom}
        # 와 /proc/cpuinfo "hybrid" flag 가 올라옴 — rt_common.sh / cpu_topology.hpp
        # 의 P-core primary 감지 경로가 이에 의존한다.
        scripts/config --enable CONFIG_SCHED_MC_PRIO     # ITMT (P-core preference)
        scripts/config --enable CONFIG_SCHED_CLUSTER     # LP E-core cluster 인식
        scripts/config --enable CONFIG_INTEL_HFI_THERMAL # HFI / Thread Director
      fi
      ;;
    desktop-amd)
      # AMD pstate (Zen) — EPP active 모드. amd_pstate 가 acpi-cpufreq 보다 정밀.
      scripts/config --enable CONFIG_X86_AMD_PSTATE
      scripts/config --disable CONFIG_X86_AMD_PSTATE_UT  # in-kernel unit test 불요
      # Zen 은 CCX/L3 단위 cluster — SCHED_CLUSTER 가 cache-aware 배치에 도움.
      scripts/config --enable CONFIG_SCHED_CLUSTER
      ;;
  esac

  # RT 커널 식별을 위한 LOCALVERSION 설정
  scripts/config --set-str LOCALVERSION "$RT_LOCALVERSION"

  # 새 옵션에 대한 기본값 적용
  make olddefconfig

  if [[ "$BATCH_MODE" -eq 0 ]]; then
    echo ""
    info "menuconfig를 실행합니다."
    info "'General setup' → 'Preemption Model'이 'Fully Preemptible Kernel (Real-Time)'인지 확인하세요."
    echo ""
    make menuconfig
  else
    info "배치 모드: menuconfig 건너뜀 (scripts/config으로 설정 완료)"
  fi

  # menuconfig 가 끝난 *최종* .config 를 본다. RT 와 release 이름은 절대 조건이다 —
  # 어긋난 채 진행하면 "-rt-custom" 라벨의 비-RT 커널이 설치되거나 6 · 7단계가
  # 설치된 커널을 찾지 못한다. 다른 profile 옵션은 성능 fallback 이라 경고만 한다.
  if ! kernel_config_is_rt .config; then
    error "최종 .config 에 CONFIG_PREEMPT_RT=y 와 CONFIG_LOCALVERSION=\"${RT_LOCALVERSION}\" 가 모두 있어야 합니다 (olddefconfig 가 드롭했거나 menuconfig 에서 바뀜). 'General setup → Preemption Model → Fully Preemptible Kernel (Real-Time)' 를 확인하세요."
  fi

  # Post-verify: profile별 필수 옵션이 실제로 = y 인지 점검 (olddefconfig 가
  # 의존성 불만족으로 드롭시킬 수 있음 — 그 경우 사용자에게 알림, fail-soft).
  _required_keys=("CONFIG_IKCONFIG_PROC" "CONFIG_CPUSETS_V1")
  case "$EFFECTIVE_PROFILE" in
    nuc)           _required_keys+=("CONFIG_SCHED_MC_PRIO" "CONFIG_SCHED_CLUSTER" "CONFIG_INTEL_HFI_THERMAL" "CONFIG_X86_INTEL_PSTATE") ;;
    desktop-intel) _required_keys+=("CONFIG_X86_INTEL_PSTATE") ;;
    desktop-amd)   _required_keys+=("CONFIG_X86_AMD_PSTATE" "CONFIG_SCHED_CLUSTER") ;;
  esac
  _missing_cfg=""
  _k=""
  for _k in "${_required_keys[@]}"; do
    if ! grep -q "^${_k}=y$" .config 2>/dev/null; then
      _missing_cfg="${_missing_cfg} ${_k}"
    fi
  done
  if [[ -n "$_missing_cfg" ]]; then
    warn "다음 옵션이 .config 에 =y 로 반영되지 않았습니다 (profile ${EFFECTIVE_PROFILE}):${_missing_cfg}"
    warn "해당 HW/커널에서 미지원이거나 의존성 불만족일 수 있습니다 (감지/성능 fallback)."
    warn "menuconfig 에서 수동 활성화하거나 다른 --profile 을 검토하세요."
  fi

  success "커널 설정 완료"
fi

# ── Dry-run 종료점 ───────────────────────────────────────────────────────────
if [[ "$DRY_RUN" -eq 1 ]]; then
  echo ""
  success "Dry-run 완료. 소스 + .config (profile: ${EFFECTIVE_PROFILE}) 준비됨: ${KERNEL_SRC_DIR}"
  info "빌드하려면: cd ${KERNEL_SRC_DIR} && make -j${BUILD_THREADS} bindeb-pkg"
  exit 0
fi

# ══════════════════════════════════════════════════════════════════════════════
# [5/7] 커널 빌드
# ══════════════════════════════════════════════════════════════════════════════
echo ""
info "━━━ [5/7] 커널 빌드 ━━━"

if should_skip 5 is_step5_done; then
  success "커널이 이미 빌드되어 있습니다 (.deb 존재) — 건너뜀"
  info "기존 빌드: $(rt_deb image)"
else
  cd "${KERNEL_SRC_DIR}"
  if [[ "$LOGICAL_CORES" -ne "$PHYSICAL_CORES" ]]; then
    info "CPU: 물리 ${PHYSICAL_CORES}코어 / 논리 ${LOGICAL_CORES}코어 (SMT/HT)"
  fi
  info "빌드 스레드: ${BUILD_THREADS} (논리 코어 수)  |  시작: $(date '+%H:%M:%S')"
  make -j"${BUILD_THREADS}" bindeb-pkg
  is_step5_done || error "빌드는 끝났지만 ${RT_KERNEL_FULL} 의 image · headers .deb 가 ${BUILD_DIR} 에 없습니다"
  success "커널 빌드 완료  |  종료: $(date '+%H:%M:%S')"
fi

# ══════════════════════════════════════════════════════════════════════════════
# [6/7] .deb 패키지 설치
# ══════════════════════════════════════════════════════════════════════════════
echo ""
info "━━━ [6/7] .deb 패키지 설치 ━━━"

if should_skip 6 is_step6_done; then
  success "RT 커널이 이미 설치되어 있습니다 (${RT_KERNEL_FULL}) — 건너뜀"
else
  cd "${BUILD_DIR}"

  # 가장 최근에 빌드된 .deb 만 설치한다 — 이전 revision 을 집으면 방금 고친
  # config 가 빠진 커널이 "설치 완료" 로 다시 깔린다.
  DEB_IMAGE=$(rt_deb image)
  DEB_HEADERS=$(rt_deb headers)
  if [[ -z "$DEB_IMAGE" || -z "$DEB_HEADERS" ]]; then
    error "${RT_KERNEL_FULL} 의 image · headers .deb 를 찾을 수 없습니다. 빌드를 먼저 실행하세요: $0 --force-step 5"
  fi

  info "설치할 패키지:"
  info "  Image:   ${DEB_IMAGE}"
  info "  Headers: ${DEB_HEADERS}"

  # NVIDIA DKMS는 커스텀 RT 커널 헤더 이름을 인식하지 못해 빌드 실패할 수 있음.
  # dpkg post-install 트리거에서 DKMS autoinstall이 실패하면 dpkg 전체가 실패하므로,
  # 커널 설치 중 DKMS autoinstall 훅을 일시 비활성화한 뒤 복원한다.
  # with_temporary_disable 가 trap EXIT 으로 dpkg 실패 시에도 hook 복원을 보장한다.
  DKMS_POSTINST="${RTC_ETC_ROOT:-}/etc/kernel/postinst.d/dkms"
  [[ -f "$DKMS_POSTINST" ]] && info "DKMS autoinstall 훅 일시 비활성화 (자동 복원)..."

  # headers를 먼저 설치하여 이후 DKMS 빌드 시 헤더가 존재하도록 함
  with_temporary_disable "$DKMS_POSTINST" -- dpkg -i "$DEB_HEADERS" "$DEB_IMAGE"
  [[ -f "$DKMS_POSTINST" ]] && info "DKMS autoinstall 훅 복원 완료"
  is_step6_done || error "dpkg 는 끝났지만 ${RT_KERNEL_FULL} 의 image · headers · vmlinuz 가 모두 설치되지 않았습니다"

  # 훅이 꺼져 있던 동안 빠진 DKMS 모듈을 여기서 채운다. 실패해도 커널은 쓸 수 있다.
  if command -v dkms &>/dev/null; then
    info "DKMS 모듈 빌드 (커널: ${RT_KERNEL_FULL})..."
    dkms autoinstall -k "$RT_KERNEL_FULL" \
      || warn "일부 DKMS 모듈을 빌드하지 못했습니다 — 확인: dkms status -k ${RT_KERNEL_FULL} (NVIDIA 는 setup_nvidia_rt.sh)"
  fi

  success "커널 패키지 설치 완료"
fi

# ══════════════════════════════════════════════════════════════════════════════
# [7/7] GRUB 등록 확인 및 기본 부팅 설정
# ══════════════════════════════════════════════════════════════════════════════
echo ""
info "━━━ [7/7] GRUB 등록 확인 및 기본 부팅 설정 ━━━"

if should_skip 7 is_step7_done; then
  success "RT 커널이 이미 GRUB 에 등록되어 있습니다 — 건너뜀"
  info "항목: $(rt_grub_entry)"
  secure_boot_active && warn "Secure Boot 활성 — 미서명 RT 커널은 부팅이 차단될 수 있습니다"

  # 현재 부팅 중인 커널이 RT인지 확인
  if uname -v 2>/dev/null | grep -q PREEMPT_RT; then
    success "현재 실행 중인 커널: $(uname -r) (PREEMPT_RT 활성)"
  else
    info "현재 실행 중인 커널: $(uname -r) (비-RT — 재부팅 필요)"
  fi
else
  info "RT 커널 버전: ${RT_KERNEL_FULL}"

  # initrd 가 없는 커널을 기본으로 만들면 다음 부팅이 멈춘다.
  for _boot_file in "vmlinuz-${RT_KERNEL_FULL}" "initrd.img-${RT_KERNEL_FULL}"; do
    [[ -s "${BOOT_DIR}/${_boot_file}" ]] \
      || error "${BOOT_DIR}/${_boot_file} 가 없습니다 — GRUB 을 바꾸지 않았습니다. 커널 재설치: $0 --force-step 6"
  done
  [[ -f "$GRUB_FILE" ]] || error "${GRUB_FILE} 이 없습니다 — GRUB 이 설치돼 있는지 확인하세요"

  info "GRUB 설정 갱신 중..."
  update-grub || error "update-grub 실패 — 기본 부팅 항목을 바꾸지 않았습니다"

  GRUB_ENTRY=$(rt_grub_entry)
  [[ -n "$GRUB_ENTRY" ]] \
    || error "${GRUB_CFG} 에 ${RT_KERNEL_FULL} 항목이 없습니다 — 기본 부팅 항목을 바꾸지 않았습니다"
  info "GRUB 메뉴 항목: ${GRUB_ENTRY}"

  if secure_boot_active; then
    # shim 이 미서명 커널을 거부하면 기본 부팅 자체가 실패한다 (원격 복구가 어렵다).
    # 부팅되는 커널을 기본으로 남겨 둔다.
    warn "Secure Boot 활성 — 미서명 RT 커널은 부팅이 차단될 수 있어 기본 부팅으로 설정하지 않습니다."
    warn "  대응: BIOS 에서 Secure Boot 를 끄고 다시 실행: sudo $0 --force-step 7"
  else
    GRUB_BACKUP="${GRUB_FILE}.bak.rt.$(date +%Y%m%d%H%M%S)"
    cp -p "$GRUB_FILE" "$GRUB_BACKUP"

    if grep -q '^GRUB_DEFAULT=' "$GRUB_FILE"; then
      sed -i "s|^GRUB_DEFAULT=.*|GRUB_DEFAULT=\"${GRUB_ENTRY}\"|" "$GRUB_FILE"
    else
      echo "GRUB_DEFAULT=\"${GRUB_ENTRY}\"" >> "$GRUB_FILE"
    fi

    if ! update-grub || ! grub_boots_by_default "$GRUB_ENTRY"; then
      cp -p "$GRUB_BACKUP" "$GRUB_FILE"
      update-grub || warn "되돌린 설정으로도 update-grub 이 실패했습니다 — 재부팅 전에 확인하세요: sudo update-grub"
      error "RT 커널을 기본 부팅으로 설정하지 못해 ${GRUB_FILE} 을 되돌렸습니다 (/etc/default/grub.d 의 GRUB_DEFAULT 도 확인)"
    fi
    success "GRUB 기본 부팅이 RT 커널(${RT_KERNEL_FULL})로 설정되었습니다"
  fi
fi

# ── 완료 ─────────────────────────────────────────────────────────────────────
echo ""
echo -e "${BOLD}${GREEN}╔══════════════════════════════════════════════════════╗${NC}"
echo -e "${BOLD}${GREEN}║            PREEMPT_RT 커널 설치 완료!                ║${NC}"
echo -e "${BOLD}${GREEN}╚══════════════════════════════════════════════════════╝${NC}"
echo ""

# 최종 상태 표시
show_status

info "다음 단계:"
info "  1. sudo reboot"
info "  2. uname -v | grep PREEMPT_RT   (PREEMPT_RT 확인)"
info "  3. uname -r                      (커널 버전 확인)"
echo ""
info "문제 해결:"
info "  재부팅 후 RT 커널이 아닌 경우:"
info "    1. 재부팅 시 GRUB 메뉴에서 'Advanced options' → RT 커널 선택"
info "    2. 또는: sudo grep menuentry /boot/grub/grub.cfg  (RT 항목 확인)"
info "    3. sudo $0 --force-step 7"
echo ""
info "RT 최적화 가이드: docs/rt-optimization.md"
info "IRQ affinity:     sudo ./setup_irq_affinity.sh"
info "UDP 최적화:       sudo ./setup_udp_optimization.sh"
info "IXXAT CAN FD:     재부팅 후 ./install_ixxat_socketcan.sh build, sudo ./install_ixxat_socketcan.sh install (DKMS 가 아니라 커널마다 다시)"
[[ "$HAS_NVIDIA" == "yes" ]] && info "NVIDIA:           sudo ./setup_nvidia_rt.sh"
echo ""
