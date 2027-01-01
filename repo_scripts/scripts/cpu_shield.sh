#!/bin/bash
# cpu_shield.sh — 동적 CPU 격리 관리 (모드별 tiered isolation)
#
# cset shield를 사용하여 런타임에 CPU 격리를 on/off 할 수 있다.
# isolcpus GRUB 파라미터 없이도 RT 코어를 동적으로 보호한다.
#
# Usage:
#   sudo cpu_shield.sh on [--robot|--sim] [--profile <id>]  # 격리 활성화
#   sudo cpu_shield.sh off                 # 격리 해제
#   cpu_shield.sh status                   # 상태 확인 (sudo 불필요)
#
# Shield model (slots from repo_scripts/config/thread_layout.yaml; mask from
# get_cm_shield_cpus in rt_common.sh):
#   shielded = RT cores (rt_control, rt_callback, mpc_main) ∪ nrt_* cores,
#              OS slot excluded, SMT siblings added. The nrt lanes share the
#              rt_callback slot, so this is "1-3" on a non-SMT box of any tier;
#              a launch profile without MPC (mpc_off) drops the mpc_main core,
#              and a worker profile (mpc_par, mpc_par_sim) adds the MPC OpenMP
#              worker slots so the pool's self-pins land inside the cpuset.
#   released = OS/DDS (Core 0), arm_driver, hand_driver,
#              sim_thread/viewer (cpu_core=-1, no pin), spare
#
# Modes:
#   --robot (default): same shield range as --sim. driver processes sit on their
#                      own cores outside the shield and run on SCHED_OTHER — they
#                      do not need cset protection. (The UR driver's internal
#                      control loop is FIFO 50 and is pinned by controller_manager
#                      parameters, not taskset — issue #343; it is an accepted
#                      degraded exception that its core is not cset-isolated.)
#   --sim:             identical shield. MuJoCo physics + viewer roam over the
#                      released cores under CFS (cpu_core=-1 on every tier).
#
# 실행 시점:
#   - 런치: integrated_bringup 의 launch 파일 10개가 rtc_tools.launch.cpu_shield 를 통해
#           자동 호출 (robot_ur5e_p1a/p1b · robot_p2 · sim_ur5e_p1a/p1b · sim_iiwa7_leap ·
#           sim_g1_p1b · sim_g1_loco · sim_b7_loco · sim_p2).
#           rtc_mujoco_sim/launch/mujoco_sim.launch.py 는 agnostic 단독 launch 라 호출하지
#           않는다 (design-principles P1).
#           핀을 거는 액션은 전부 이 프로세스의 OnProcessExit 에 걸려 있어 무장이
#           먼저 끝난다 (issue #405) — cpuset attach 가 affinity 를 mask 로 덮으므로
#           나란히 시작하면 먼저 핀된 arm_driver 가 그 핀을 잃는다.
#   - 빌드 전:   build.sh / install.sh에서 자동 해제

set -euo pipefail

# ── 공통 라이브러리 로드 ────────────────────────────────────────────────────
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib/rt_common.sh
source "${SCRIPT_DIR}/lib/rt_common.sh"
make_logger "SHIELD"

# Test seam: the effective user. Faking root grants nothing — cset and sysctl
# still need the real one, and sudo drops the variable.
RTC_EUID="${RTC_EUID:-$EUID}"

# ── Compute shield cores based on mode and core count ─────────────────────
#
# The "user" cpuset shields the RT controller threads (rt_control,
# rt_callback) plus mpc_main, and the nrt cores of the same process (below) —
# slots per thread_layout.yaml, no MPC worker slots.
# Process-level driver cores (arm_driver, hand_driver) are *not* shielded —
# the driver processes themselves run there under SCHED_OTHER, so isolating
# them from "user" tasks gains nothing and wastes a core. The one RT thread on
# those cores (the UR driver's FIFO 50 control loop, and the hand CommLoop's
# FIFO 65) therefore gets affinity + priority but no cpuset isolation — an
# accepted degraded exception, gated on measurement (issue #343). sim_thread /
# viewer cores are -1 (no pin) on every tier; MuJoCo roams over the released
# cores under CFS.
#
# Both modes shield the same range now (RT + MPC only). The legacy "Tier 1
# vs Tier 1+2" distinction is gone — driver/IO cores are SCHED_OTHER and do
# not need cset protection. The function signature keeps the mode argument
# for forward compatibility and so callers (`on --sim`, `on --robot`) need
# no further changes.
#
# SSoT: get_cm_shield_cpus() in rt_common.sh. get_rt_cores() alone returns slot
# indices, NOT logical CPU ids — on SMT/hybrid the RT threads pin to logical
# cpus that differ from the slot numbers (slot→logical via PHYSICAL_CORE_SLOTS,
# same map C++ ApplyThreadConfig uses), and their HT siblings must be shielded
# too.
#
# The cpuset must fit the WHOLE integrated_rt_controller process, because
# do_on moves that process into the "user" cpuset (issue #151) and cset moves a
# *process* — all its threads. The CM hosts nrt_logging / nrt_callback /
# nrt_publish too. get_cm_shield_cpus() = get_rt_shield_cpus() ∪ nrt cores (OS
# slot dropped) so an nrt self-pin does not EINVAL against a too-narrow cpuset.
# Compact range notation (e.g. "1-3" non-SMT any tier, "2-7" NUC13 hybrid 12c).
#
# Layout v5 (#349) folded the nrt lanes onto the rt_callback slot, so that union
# no longer widens past the RT span — the NUC13 shield narrowed from
# "2-9,12-13" to "2-9", and #380 took it to "2-7" by reclaiming the two
# mpc_worker slots. NOTE for upgrades: cpu_shield.sh returns early when a
# "user" cpuset already exists without comparing the desired mask, so a box
# still holding a v4.1 shield keeps 12,13 after a plain relaunch. Tear the
# shield down (`cpu_shield.sh off`) and re-arm it to actually reclaim them.
#
# $3 (launch profile, issue #350) is the axis that actually narrows the mask:
# under a profile that drops MPC the reserved MPC cores go back to "system".
# $1 (mode) and $2 (phys_cores) are still accepted for legacy callers — both
# modes share the same range, and get_cm_shield_cpus auto-detects core count +
# topology via rt_common.sh.
compute_shield_cores() {
  get_cm_shield_cpus "${3:-$(rtc_default_profile)}"
}

# ── Status marker file ───────────────────────────────────────────────────────
# Holds "<mode> <profile>". Files written before #350 carry the bare mode, which
# reads back as the default profile — exactly right, since that is the layout
# they were built with.
# Path owned by rt_common.sh — verify_rt_runtime.sh reads the same marker and
# cannot source this file (its CLI dispatch would run).
SHIELD_MODE_FILE="$RTC_SHIELD_MARKER_FILE"

# Older versions kept the marker in /tmp, where any user could replace it.
OLD_SHIELD_MODE_FILE="/tmp/cpu_shield_mode"

shield_marker_write() {
  # World-readable whatever root's umask is: the checkers read it without root.
  (umask 022 && mkdir -p "$(dirname "$SHIELD_MODE_FILE")" &&
    printf '%s %s\n' "$1" "$2" >"$SHIELD_MODE_FILE")
}

# Echo "<mode> <profile>" for the active marker, or "" when there is none.
shield_marker_read() {
  [[ -f "$SHIELD_MODE_FILE" ]] || return 1
  local raw mode profile
  raw=$(cat "$SHIELD_MODE_FILE" 2>/dev/null) || return 1
  read -r mode profile <<<"$raw"
  [[ -n "$mode" ]] || return 1
  printf '%s %s\n' "$mode" "${profile:-$(rtc_default_profile)}"
}

# ── Stale-shield detection (issue #349 D14) ──────────────────────────────────
#
# The reason this exists: `do_on` used to treat "a user cpuset exists" as "the
# shield is correct" and return early, comparing only the MODE string in
# SHIELD_MODE_FILE. It computed the desired core list, never compared it, and
# then printed it — so after a layout change a re-launch logged the new,
# narrower core list while the kernel still held the old wide one. The shield
# does not shrink and the log actively claims it did.
#
# The primitives this judgement is built from — normalise_cpu_set,
# shield_actual_user_cpus, isolcpus_isolated_cpus, shield_isolation_method —
# now live in lib/rt_common.sh (issue #386 A). They stayed here while cpu_shield
# was their only caller; check_rt_setup.sh sources rt_common.sh and NOT this
# file, so it could not reuse them and re-derived isolation from
# /sys/devices/system/cpu/isolated alone — a file cset never writes.

# Exit 0 when the active shield already matches `desired` for `mode`.
#
# Exit 2 is the narrow middle case: the cores are exactly right and only the
# mode marker disagrees (missing file after a /tmp cleanup, or a previous run
# in the other mode). It is separated from exit 1 because the remedy differs —
# rewriting a marker costs nothing, whereas `cset shield --reset` evicts every
# process already adopted into the user cpuset. Both modes currently compute
# the same core range, so a mode-only mismatch never implies a wrong mask.
#
# Exit 1 for everything else — no shield, unreadable mask, different cores —
# so the caller reconfigures.
shield_matches_desired() {
  local mode="${1:-robot}" desired="${2:-}" profile="${3:-$(rtc_default_profile)}"
  local want have
  want=$(normalise_cpu_set "$desired") || return 1
  [[ -z "$want" ]] && return 1
  have=$(shield_actual_user_cpus) || return 1
  [[ -z "$have" ]] && return 1
  [[ "$want" == "$have" ]] || return 1

  # Cores agree; the marker still decides, because --sim and --robot may diverge
  # again later and a stale marker would misreport `status`. The profile rides
  # the same marker: two profiles can shield the same cores (a worker profile on
  # a tier where it declares no workers matches the default exactly), and the
  # mask comparison above cannot tell them apart — without this `status` would
  # report the wrong one.
  local current
  current=$(shield_marker_read) || return 2
  [[ "$current" == "$mode $profile" ]] || return 2
}

# ── Command: on ──────────────────────────────────────────────────────────────
do_on() {
  local mode="${1:-robot}" profile="${2:-$(rtc_default_profile)}"

  if [[ "$RTC_EUID" -ne 0 ]]; then
    fatal "Root privileges required. Run: sudo $0 on --${mode}"
  fi
  rm -f "$OLD_SHIELD_MODE_FILE" 2>/dev/null || true

  local phys_cores
  phys_cores=$(get_physical_cores)
  if [[ "$phys_cores" -lt 6 ]]; then
    warn "물리 코어 ${phys_cores}개 (<6) — degraded layout: RT 결정성이 보장되지 않는다 (RTC 권장 ≥6코어)."
  fi
  local shield_cores
  shield_cores=$(compute_shield_cores "$mode" "$phys_cores" "$profile") || exit 1

  # Already shielded with exactly these cores, in this mode? Then nothing to
  # do. Any other state — including "a shield exists but we cannot read its
  # mask" — falls through to a reset + re-apply (issue #349 D14). The old
  # version compared only the mode string, so a layout change left the wide
  # shield in place while logging the narrow one.
  if command -v cset &>/dev/null; then
    local match_rc=0
    shield_matches_desired "$mode" "$shield_cores" "$profile" || match_rc=$?
    if [[ "$match_rc" -eq 0 ]]; then
      info "Shield already active and current (mode: ${mode}, profile: ${profile}, cores: ${shield_cores})"
      return 0
    fi
    if [[ "$match_rc" -eq 2 ]]; then
      # Cores are already exactly right; only the marker is stale or gone.
      # Tearing the shield down here would evict every adopted process to fix
      # a text file, and the old message said the shield "differs" while
      # printing the identical core list twice.
      info "Shield cores already correct (${shield_cores}); refreshing marker → ${mode} ${profile}"
      shield_marker_write "$mode" "$profile"
      return 0
    fi
    # A reset would throw a running controller's RT threads out of their cores.
    local members
    members=$(shield_member_pids | xargs)
    if [[ -n "$members" ]]; then
      fatal "The active shield has other cores than ${shield_cores} (profile ${profile}) and PID ${members} is running inside it. Stop that process first."
    fi
    local actual
    actual=$(shield_actual_user_cpus || true)
    if [[ -n "$actual" ]]; then
      info "Existing shield differs (active: ${actual} / desired: ${shield_cores}) — reconfiguring..."
      cset shield --reset 2>/dev/null || true
    elif cset shield -s 2>/dev/null | grep -qi 'user'; then
      # A shield is up but its mask is unreadable. Rebuild rather than assume.
      warn "Existing shield present but its cpu mask could not be read — reconfiguring to be sure."
      cset shield --reset 2>/dev/null || true
    fi
  fi

  info "Activating CPU shield (mode: ${mode}, profile: ${profile}, cores: ${shield_cores}, ${phys_cores}-core system)"

  # Disable RT throttling (sched_rt_runtime_us=-1) so RT threads can use 100% CPU
  local current_rt_runtime
  current_rt_runtime=$(sysctl -n kernel.sched_rt_runtime_us 2>/dev/null || echo "unknown")
  if [[ "$current_rt_runtime" != "-1" ]]; then
    sysctl -w kernel.sched_rt_runtime_us=-1 >/dev/null 2>&1 || true
    info "sched_rt_runtime_us: ${current_rt_runtime} → -1 (RT throttling disabled)"
  fi

  # Try cset shield first
  if command -v cset &>/dev/null; then
    local cset_err
    if cset_err=$(cset shield --cpu="${shield_cores}" --kthread=on 2>&1 >/dev/null); then
      shield_marker_write "$mode" "$profile"
      success "cset shield activated: Core ${shield_cores} isolated"
      success "Mode: ${mode} / profile: ${profile} (${phys_cores}-core system)"
      return 0
    fi
    # cset is installed but refused. Say why, instead of falling through to the
    # "not installed" message below — that one sends the operator to apt for a
    # package they already have.
    local hint=""
    if ! kernel_has_cpuset_fs; then
      hint=" 이 커널에는 legacy cpuset 파일시스템이 없다 (6.12+ 는 CONFIG_CPUSETS_V1=y 필요 — 확인: grep CPUSETS_V1 /boot/config-\$(uname -r)). 커널을 다시 빌드한다: sudo build_rt_kernel.sh --batch --force-step 4 후 재부팅."
    fi
    fatal "cset shield 실패 (cset 은 설치돼 있다) — CPU shield 를 적용할 수 없다.${hint} cset 출력: ${cset_err:-<없음>} (RT 코어 격리 없이 제어 루프 실행 시 RT-HOST-3 격리 보장이 깨진다)"
  fi

  # cset 없이는 실질 격리 불가 — 허상 success 금지 (P1-2).
  # 이전 cgroup fallback 은 rt_shield cpuset 에 cpuset.cpus 만 세팅하고 (a) 어떤
  # 태스크도 그 안으로 옮기지 않았으며 (b) RT 코어에서 다른 태스크를 밀어내는
  # complement(housekeeping) cpuset 도 만들지 않아 격리 효과가 0 이면서 success
  # 를 보고했다. RT-HOST-3 를 못 지키면서 성공으로 위장하지 않도록 명확히 실패한다.
  # (올바른 cgroup 격리 = 전 태스크 housekeeping cpuset 이주 + cpu_exclusive; 실기
  # 검증이 필요한 별도 작업.)
  fatal "cset 미설치 — CPU shield 를 적용할 수 없다. cgroup fallback 은 실질 격리를 제공하지 못해 비활성화됨. 설치: sudo apt-get install -y cpuset (RT 코어 격리 없이 제어 루프 실행 시 RT-HOST-3 격리 보장이 깨진다)"
}

# ── Command: adopt <pid> ─────────────────────────────────────────────────────
# Move an already-running process (+ all its threads) INTO the shield's "user"
# cpuset. `cset shield --cpu` only *creates* the isolated set and sweeps
# existing tasks into "system"; a process launched afterwards (the RT
# controller) inherits "system" and is barred from the RT logical CPUs, so its
# pthread_setaffinity_np(logical 2/4/…) returns EINVAL — and thread_utils.hpp
# aborts the whole thread config (losing SCHED_FIFO too) on that failure.
# The launch calls this on the RT controller's OnProcessStart, *before* the
# controller activates and spawns its RT threads, so those threads inherit the
# "user" cpuset and pin successfully. Idempotent, and a no-op-with-warning when
# no shield is active (fake-hw / no-sudo / cset-absent runs). Issue #151.
do_adopt() {
  local pid="${1:-}"

  if [[ -z "$pid" || ! "$pid" =~ ^[0-9]+$ ]]; then
    fatal "adopt requires a numeric PID. Usage: sudo $0 adopt <pid>"
  fi
  if [[ "$RTC_EUID" -ne 0 ]]; then
    fatal "Root privileges required. Run: sudo $0 adopt ${pid}"
  fi
  if [[ ! -d "${RTC_PROC_ROOT:-/proc}/${pid}" ]]; then
    warn "PID ${pid} 없음 — adopt skip (프로세스가 이미 종료?)"
    return 0
  fi
  # Shield must be active (a "user" cpuset must exist) to adopt into it.
  if ! shield_is_up; then
    warn "활성 shield 없음 — PID ${pid} adopt skip (shield off 상태에서는 CM 이 full affinity 로 self-pin)"
    return 0
  fi
  if ! command -v cset &>/dev/null; then
    warn "shield 가 떠 있는데 cset 이 없다 — PID ${pid} 를 옮길 수 없다"
    return 1
  fi
  # Two controllers on the same RT cores starve each other under SCHED_FIFO.
  local members
  members=$(shield_member_pids "$pid" | xargs)
  if [[ -n "$members" ]]; then
    warn "shield 안에 이미 다른 프로세스가 있다 (PID ${members}) — PID ${pid} 를 넣지 않는다. 먼저 그것을 끝낸다"
    return 1
  fi

  # Diagnostic + guard: report what we are about to move. The caller resolves
  # the PID via `pgrep -f`, which historically matched the launch's own wrapper
  # bash instead of the RT node (issue #151). If comm is a shell, the wrong PID
  # was handed in — moving it is a no-op that leaves the node in "system", so
  # warn loudly rather than silently reporting success.
  local pcomm
  pcomm=$(cat "${RTC_PROC_ROOT:-/proc}/${pid}/comm" 2>/dev/null || echo "?")
  info "adopt target PID ${pid}: comm='${pcomm}'"
  if [[ "$pcomm" == "bash" || "$pcomm" == "sh" || "$pcomm" == "cpu_shield.sh" ]]; then
    warn "adopt target comm='${pcomm}' 는 launch wrapper 로 보인다 — RT 노드가 아님. PID 해석 오류(pgrep self-match?) 로 실제 노드는 system 에 남아 EINVAL 가능. 이동은 진행하되 검증 필요."
  fi

  # --threads moves every thread of the process; future threads inherit the
  # cpuset cgroup. `--shield --pid` moves INTO the "user" set (opposite of the
  # default sweep to "system").
  if cset shield --shield --pid "$pid" --threads >/dev/null 2>&1; then
    success "PID ${pid} (comm='${pcomm}', +threads) moved into user cpuset — RT self-pin will land in-set"
    return 0
  fi
  # 여기까지 왔다 = shield 가 활성인데 이동에 실패했다. 위의 return 0 들과 달리
  # 이건 양성 no-op 이 아니다 — 호출자가 그대로 activate 하면 RT 스레드가 affinity
  # 와 SCHED_FIFO 를 함께 잃은 채 (setaffinity EINVAL → ApplyThreadConfig 가
  # SCHED_FIFO 설정 전에 return) 500 Hz 로 돈다. non-zero 로 알린다 (issue #344).
  # warn (error 아님): rt_common.sh 의 error() 는 exit 1 이라 함수의 return 계약을
  # 깬다. 심각도는 반환 코드가 나르고, 호출자(런치)가 ERROR 로 표면화한다.
  warn "PID ${pid} adopt 실패 (cset shield --shield) — RT pin 이 EINVAL 난다. 호출자는 activate 를 거부해야 한다"
  return 1
}

# ── Command: off ─────────────────────────────────────────────────────────────
do_off() {
  if [[ "$RTC_EUID" -ne 0 ]]; then
    fatal "Root privileges required. Run: sudo $0 off"
  fi
  rm -f "$OLD_SHIELD_MODE_FILE" 2>/dev/null || true

  # Restore default RT throttling (950000µs per 1000000µs period = 95%)
  local current_rt_runtime
  current_rt_runtime=$(sysctl -n kernel.sched_rt_runtime_us 2>/dev/null || echo "unknown")
  if [[ "$current_rt_runtime" == "-1" ]]; then
    sysctl -w kernel.sched_rt_runtime_us=950000 >/dev/null 2>&1 || true
    info "sched_rt_runtime_us: -1 → 950000 (RT throttling restored)"
  fi

  # Judge by the cpuset, not by cset's exit code: a shield that stays up keeps
  # every other process off those cores.
  if command -v cset &>/dev/null; then
    local reset_rc=0 left
    cset shield --reset >/dev/null 2>&1 || reset_rc=$?
    if left=$(shield_actual_user_cpus) && [[ -n "$left" ]]; then
      warn "Shield is still up on cores ${left} — stop the processes inside it, then run off again"
      return 1
    fi
    if [[ "$reset_rc" -eq 0 ]]; then
      rm -f "$SHIELD_MODE_FILE"
      success "cset shield deactivated — all cores available"
      return 0
    fi
  fi

  # Check if isolcpus is in effect
  if grep -q "isolcpus=" /proc/cmdline 2>/dev/null; then
    warn "isolcpus GRUB parameter active — cannot disable without reboot"
    warn "Remove isolcpus from GRUB and switch to cset shield (recommended)"
    return 1
  fi

  info "No active shield found"
  rm -f "$SHIELD_MODE_FILE"
  return 0
}

# ── Command: status ──────────────────────────────────────────────────────────
do_status() {
  local phys_cores
  phys_cores=$(get_physical_cores)
  local logical_cores
  logical_cores=$(nproc --all)
  local available_cores
  available_cores=$(nproc)
  local method cpus isolcpus_now
  read -r method cpus <<<"$(shield_isolation_method)"
  isolcpus_now=$(isolcpus_isolated_cpus)

  echo ""
  info "CPU Shield Status"
  info "  Physical cores: ${phys_cores}"
  info "  Logical cores:  ${logical_cores}"
  info "  Available cores: ${available_cores}"

  case "$method" in
    cset)
      # shellcheck disable=SC2086  # word splitting intended: normalised id list
      info "  Isolated cores: $(_format_cpu_range $cpus)"
      local shield_marker shield_mode="unknown" shield_profile="unknown"
      if shield_marker=$(shield_marker_read); then
        read -r shield_mode shield_profile <<<"$shield_marker"
      fi
      info "  Method: cset shield (dynamic)"
      info "  Mode: ${shield_mode}"
      info "  Layout profile: ${shield_profile}"
      # Both can be in force at once; the shield is the one that just moved.
      [[ -n "$isolcpus_now" ]] && info "  Also isolcpus (GRUB): ${isolcpus_now}"
      ;;
    isolcpus)
      info "  Isolated cores: ${cpus}"
      if grep -q "isolcpus=" /proc/cmdline 2>/dev/null; then
        info "  Method: isolcpus (GRUB — static, reboot required to change)"
        warn "  Recommendation: switch to cset shield for dynamic isolation"
      else
        info "  Method: unknown (cpuset or other)"
      fi
      ;;
    *)
      info "  Isolated cores: none"
      info "  All ${available_cores} cores available for general use"
      ;;
  esac

  # Show expected layout for this core count (SSoT: rt_common::print_thread_layout)
  echo ""
  print_thread_layout "$phys_cores"
  echo ""
}

# ── Usage ────────────────────────────────────────────────────────────────────
usage() {
  echo ""
  echo "Usage: cpu_shield.sh <command> [options]"
  echo ""
  echo "Commands:"
  echo "  on [--robot|--sim]  Activate CPU isolation (default: --robot)"
  echo "    --robot           Shield RT + MPC cores (driver cores released)"
  echo "    --sim             Same shield as --robot; sim_thread runs outside"
  echo "  check [--robot|--sim]  Exit 0 if the active shield already matches this mode"
  echo "                      (no root needed; non-zero also means \"cannot tell\")"
  echo "  adopt <pid>         Move a running process (+threads) into the user cpuset"
  echo "  off                 Deactivate CPU isolation (exit 1 if a shield is still up)"
  echo "  status              Show current isolation status"
  echo "  cores               \"<profile> <cpus>\" for every layout profile on this host"
  echo "  copy-state          State (current|stale|missing) and path of the root-owned copy"
  echo "                      that the launch files run (installed by ./install.sh robot --rt)"
  echo ""
  echo "on refuses to change the cores, and adopt refuses to add a process, while another"
  echo "process is running inside the shield."
  echo ""
  echo "Examples:"
  echo "  sudo cpu_shield.sh on --robot    # Full RT isolation"
  echo "  sudo cpu_shield.sh on --sim      # Lightweight simulation isolation"
  echo "  sudo cpu_shield.sh on --sim --profile mpc_off  # MPC cores stay in 'system' (#350)"
  echo "  sudo cpu_shield.sh adopt 12345   # Put RT controller PID under the shield"
  echo "  sudo cpu_shield.sh off           # Release all isolation"
  echo "  cpu_shield.sh status             # Check current state"
  echo ""
  exit 1
}

# ── Main ─────────────────────────────────────────────────────────────────────
COMMAND="${1:-}"
shift || true

case "$COMMAND" in
  on)
    MODE="robot"
    PROFILE="$(rtc_default_profile)"
    while [[ $# -gt 0 ]]; do
      case "$1" in
        --robot) MODE="robot"; shift ;;
        --sim)   MODE="sim"; shift ;;
        --profile) [[ $# -ge 2 ]] || fatal "--profile needs a value"; PROFILE="$2"; shift 2 ;;
        --profile=*) PROFILE="${1#--profile=}"; shift ;;
        *)       error "Unknown option: $1"; usage ;;
      esac
    done
    rtc_is_layout_profile "$PROFILE" ||
      error "Unknown layout profile: '${PROFILE}' (declared: $(rtc_layout_profiles))"
    # A sim-only profile hands the driver slots to the MPC worker pool. On a
    # robot the driver processes are pinned there, so the shield would pull
    # their cores into the CM cpuset (their own pin then fails with EINVAL) or
    # put them beside a FIFO worker.
    if [[ "$MODE" == "robot" ]] && rtc_layout_profile_sim_only "$PROFILE"; then
      error "Layout profile '${PROFILE}' is simulation-only (it takes the driver slots); use --sim, or a robot profile"
    fi
    do_on "$MODE" "$PROFILE"
    ;;
  check)
    # Root-free query: does the ACTIVE shield already match what `on <mode>`
    # would build? Exit 0 = yes (caller can skip sudo), non-zero = no / unknown.
    # Exists so the launch helper has exactly one implementation of the mask
    # comparison to consult instead of a second copy of the logic (#349 D14).
    MODE="robot"
    PROFILE="$(rtc_default_profile)"
    while [[ $# -gt 0 ]]; do
      case "$1" in
        --robot) MODE="robot"; shift ;;
        --sim)   MODE="sim"; shift ;;
        --profile) [[ $# -ge 2 ]] || fatal "--profile needs a value"; PROFILE="$2"; shift 2 ;;
        --profile=*) PROFILE="${1#--profile=}"; shift ;;
        *)       error "Unknown option: $1"; usage ;;
      esac
    done
    rtc_is_layout_profile "$PROFILE" ||
      error "Unknown layout profile: '${PROFILE}' (declared: $(rtc_layout_profiles))"
    shield_matches_desired "$MODE" \
      "$(compute_shield_cores "$MODE" "$(get_physical_cores)" "$PROFILE")" "$PROFILE"
    ;;
  adopt)
    do_adopt "${1:-}"
    ;;
  off)
    do_off
    ;;
  status)
    do_status
    ;;
  cores)
    shield_cores_table
    ;;
  copy-state)
    echo "$(shield_copy_state) ${RTC_SHIELD_COPY_DIR}/cpu_shield.sh"
    ;;
  -h|--help|help)
    usage
    ;;
  *)
    error "Unknown command: ${COMMAND:-<none>}"
    usage
    ;;
esac
