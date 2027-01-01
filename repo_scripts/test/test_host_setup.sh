#!/bin/bash
# test_host_setup.sh — 호스트 설정 스크립트의 계약 (각 스크립트 헤더의 "계약").
#
# 대상: setup_grub_rt · setup_irq_affinity · setup_udp_optimization · setup_cpu_governor ·
# setup_display_rt · setup_nvidia_rt · enroll_lttng_mok.
#
# 잡는 회귀: 오타 난 옵션으로 시스템을 바꾼다 / update-grub 이 실패했는데 성공으로 끝나거나
# 부팅 설정을 고친 채로 둔다 / drop-in 이 사용자의 커널 파라미터를 지우거나 grub-mkconfig 를
# 죽인다 / 단계 실패가 exit 0 에 묻힌다 / 터미널 없이 재부팅을 묻는다.
#
# 격리: RTC_ETC_ROOT · RTC_BOOT_ROOT · RTC_PROC_ROOT · RTC_SYSFS_ROOT 를 임시 디렉토리로
# 돌린다 (root 불필요). 시스템을 바꾸는 명령은 모두 stub 이다. 실제 GRUB · systemd ·
# 드라이버가 이 파일들을 받아들이는지는 이 테스트가 보지 못한다 — 실기가 본다.
#
# 실행: ./test_host_setup.sh   (exit 0 = PASS)
set -eu -o pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SCRIPTS="${RTC_TEST_SCRIPTS:-${SCRIPT_DIR}/../scripts}"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/assert.sh"

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
BIN="$TMP/bin" LOG="$TMP/cmd.log" R="$TMP/root"
mkdir -p "$BIN"
KERNEL="6.8.2-rt11-rt-custom"

# ── stubs ────────────────────────────────────────────────────────────────────
# 모든 stub 은 받은 명령을 LOG 에 쓴다. FAIL_CMDS (공백 구분) 에 있는 이름은 1 로 끝난다.
stub() {
  # stub NAME [BODY]
  printf '#!/bin/bash\necho "%s $*" >>"$LOG"\ncase " ${FAIL_CMDS:-} " in *" %s "*) exit 1 ;; esac\n%s\n' \
    "$1" "$1" "${2:-}" >"$BIN/$1"
  chmod +x "$BIN/$1"
}
for c in sysctl ethtool modprobe update-initramfs renice reboot sudo openssl; do stub "$c"; done
stub mokutil 'echo "SecureBoot disabled"'
stub nvidia-smi 'exit 1'
# 서비스는 꺼져 있고 unit 은 없다.
stub systemctl 'case "$1" in is-active | is-enabled) exit 1 ;; esac'
# 진짜 update-grub 처럼 설정을 sh -e 로 읽어 grub.cfg 를 쓴다. 실패할 때도 반쯤 쓴 뒤 죽는다.
cat >"$BIN/update-grub" <<'STUB'
#!/bin/bash
echo "update-grub $*" >>"$LOG"
case " ${FAIL_CMDS:-} " in *" update-grub "*) echo broken >"$RTC_BOOT_ROOT/boot/grub/grub.cfg"; exit 1 ;; esac
sh -ec '. "$RTC_ETC_ROOT/etc/default/grub"
  for f in "$RTC_ETC_ROOT"/etc/default/grub.d/*.cfg; do [ -e "$f" ] && . "$f"; done
  printf "menuentry x {\n\tlinux\t/boot/vmlinuz-%s root=/dev/sda1 ro %s %s\n}\n" \
    "${GRUB_KERNEL:-$KERNEL}" "$GRUB_CMDLINE_LINUX" "$GRUB_CMDLINE_LINUX_DEFAULT"' \
  >"$RTC_BOOT_ROOT/boot/grub/grub.cfg"
STUB
printf '#!/bin/bash\necho "%s"\n' "$KERNEL" >"$BIN/uname"
printf '#!/bin/bash\n[[ -z "${NVIDIA:-}" ]] || echo "01:00.0 VGA compatible controller: NVIDIA Corporation X"\n' >"$BIN/lspci"
printf '#!/bin/bash\nexit 1\n' >"$BIN/pgrep"
# 코어 수는 host_reset 의 8 코어다. lscpu · nproc 은 RTC_SYSFS_ROOT 를 보지 않고 호스트를 답한다.
printf '#!/bin/bash\nprintf "%%s,0\\n" 0 1 2 3 4 5 6 7\n' >"$BIN/lscpu"
printf '#!/bin/bash\necho "${NPROC:-8}"\n' >"$BIN/nproc"
# dkms 는 install 이 성공한 뒤에만 installed 를 답한다.
stub dkms 'case "$1" in install) touch "$RTC_ETC_ROOT/dkms-done" ;; status) [[ ! -e "$RTC_ETC_ROOT/dkms-done" ]] || echo "nvidia/550.1: installed" ;; esac'
chmod +x "$BIN"/*

# 8 코어, SMT 없음.
host_reset() {
  rm -rf "$R"
  mkdir -p "$R"/{etc/default/grub.d,etc/sysctl.d,etc/modprobe.d,boot/grub,proc/irq,sys/class/net} \
    "$R/var/lib/dkms/nvidia/550.1" "$R/lib/modules/$KERNEL/build"
  echo 'GRUB_CMDLINE_LINUX_DEFAULT="quiet splash"' >"$R/etc/default/grub"
  echo 'GRUB_CMDLINE_LINUX="foo=a*b nohz_full=9 mitigations=off"' >>"$R/etc/default/grub"
  echo original >"$R/boot/grub/grub.cfg"
  echo "root=/dev/sda1 ro" >"$R/proc/cmdline"
  : >"$R/proc/interrupts"
  : >"$R/proc/modules"
  echo ff >"$R/proc/irq/default_smp_affinity"
  local i
  for i in 0 1 2 3 4 5 6 7; do
    mkdir -p "$R/sys/devices/system/cpu/cpu$i"/{cpufreq,topology}
    echo powersave >"$R/sys/devices/system/cpu/cpu$i/cpufreq/scaling_governor"
    echo "$i" >"$R/sys/devices/system/cpu/cpu$i/topology/core_id"
    echo 0 >"$R/sys/devices/system/cpu/cpu$i/topology/physical_package_id"
    echo "$i" >"$R/sys/devices/system/cpu/cpu$i/topology/thread_siblings_list"
  done
}
add_irq() { mkdir -p "$R/proc/irq/$1"; echo ff >"$R/proc/irq/$1/smp_affinity"; echo 0 >"$R/proc/irq/$1/smp_affinity_list"; }
add_nic() { mkdir -p "$R/sys/class/net/$1/device"; echo 1 >"$R/sys/class/net/$1/type"; echo up >"$R/sys/class/net/$1/operstate"; }
run() {
  # run SCRIPT [args...] → OUT, RC. stdin 은 터미널이 아니고 "y" 를 준다 (묻는 회귀를 드러낸다).
  : >"$LOG"
  set +e
  OUT="$(env PATH="$BIN:$PATH" LOG="$LOG" KERNEL="$KERNEL" RTC_ETC_ROOT="$R" RTC_BOOT_ROOT="$R" \
    RTC_PROC_ROOT="$R/proc" RTC_SYSFS_ROOT="$R/sys" bash "$SCRIPTS/$1" "${@:2}" 2>&1 <<<y)"
  RC=$?
  set -e
}
logged() { grep -c -- "$1" "$LOG" || true; }
nonzero() { if [[ "$RC" -ne 0 ]]; then pass; else fail "[$1] exit 0, expected a failure"; fi; }
tree() { (cd "$R" && find . -type f -print0 | sort -z | xargs -0 sha256sum); }

# ── 1. 잘못된 인자: 64, 아무것도 실행 · 기록하지 않는다 ──────────────────────
for s in setup_grub_rt setup_irq_affinity setup_udp_optimization setup_cpu_governor \
  setup_display_rt setup_nvidia_rt enroll_lttng_mok; do
  host_reset
  before="$(tree)"
  NVIDIA=1 run "$s.sh" --no-such-option
  expect_eq "$s typo: exit code" 64 "$RC"
  expect_eq "$s typo: no command ran" "" "$(cat "$LOG")"
  expect_eq "$s typo: no file changed" "$before" "$(tree)"
  # 대조: 같은 환경에서 올바른 호출은 명령까지 간다.
  NVIDIA=1 run "$s.sh"
  expect_eq "$s control: exit code" 0 "$RC"
  if [[ -s "$LOG" ]]; then pass; else fail "[$s control] no command ran: $OUT"; fi
done

# ── 2. GRUB ──────────────────────────────────────────────────────────────────
DROPIN="$R/etc/default/grub.d/zz-rtc-rt.cfg"
host_reset
FAIL_CMDS=update-grub run setup_grub_rt.sh
nonzero "update-grub failed"
expect_eq "update-grub failed: drop-in removed" no "$([[ -e "$DROPIN" ]] && echo yes || echo no)"
expect_eq "update-grub failed: grub.cfg restored" original "$(cat "$R/boot/grub/grub.cfg")"
run setup_grub_rt.sh
expect_eq "rerun after a failure: exit code" 0 "$RC"
expect_eq "rerun after a failure: update-grub ran" 1 "$(logged '^update-grub')"

# 지난 drop-in 이 있으면 그것으로 되돌린다.
echo '# older' >"$DROPIN"
FAIL_CMDS=update-grub run setup_grub_rt.sh
nonzero "update-grub failed over an older drop-in"
expect_eq "older drop-in restored" '# older' "$(cat "$DROPIN")"

# 지금 커널의 부팅 항목이 생기지 않으면 실패다.
host_reset
GRUB_KERNEL=6.8.0-generic run setup_grub_rt.sh
nonzero "no boot entry for the running kernel"
expect_eq "no boot entry: grub.cfg restored" original "$(cat "$R/boot/grub/grub.cfg")"

# drop-in 을 grub-mkconfig 처럼 읽는다: 남의 파라미터는 남고, 우리 이름은 한 번만 있고,
# glob 은 켜져 있다.
host_reset
run setup_grub_rt.sh
run setup_grub_rt.sh
expect_eq "second run: exit code" 0 "$RC"
set +e
EFFECTIVE="$(cd "$R/etc/default" && sh -ec '. ./grub; . ./grub.d/zz-rtc-rt.cfg
  echo "$GRUB_CMDLINE_LINUX $GRUB_CMDLINE_LINUX_DEFAULT"; echo gru*')"
RC=$?
set -e
expect_eq "drop-in under sh -e" 0 "$RC"
CMDLINE=" ${EFFECTIVE%%$'\n'*} "
for token in quiet splash 'foo=a*b' mitigations=off; do
  if [[ "$CMDLINE" == *" $token "* ]]; then pass; else fail "[foreign parameter] $token lost: $CMDLINE"; fi
done
for name in nohz_full rcu_nocbs threadirqs; do
  expect_eq "managed $name appears once" 1 "$(tr ' ' '\n' <<<"$CMDLINE" | grep -cE "^$name(=|\$)")"
done
expect_eq "globbing still on" "grub grub.d" "${EFFECTIVE##*$'\n'}"
expect_eq "/etc/default/grub untouched" 2 "$(grep -c . "$R/etc/default/grub")"

# GRUB 이 없는 호스트
host_reset
rm "$R/etc/default/grub"
run setup_grub_rt.sh
nonzero "desktop without GRUB"
echo "# R36" >"$R/etc/nv_tegra_release"
run setup_grub_rt.sh
expect_eq "Jetson without GRUB" 0 "$RC"

# ── 3. IRQ ───────────────────────────────────────────────────────────────────
host_reset
add_irq 0; add_irq 24; add_irq 25
run setup_irq_affinity.sh
GEN="$R/usr/local/bin/rtc-irq-affinity.sh"
MASK="$(sed -n 's/^MASK=//p' "$GEN")"
NCPU="$(sed -n 's/^NCPU=//p' "$GEN")"
expect_eq "service restarted" 1 "$(logged 'systemctl restart rtc-irq-affinity.service')"
run_gen() {
  set +e
  NPROC="$1" PATH="$BIN:$PATH" RTC_PROC_ROOT="$R/proc" bash "$GEN" >/dev/null 2>&1
  RC=$?
  set -e
}
run_gen $((NCPU + 1))
nonzero "boot script on a changed CPU count"
expect_eq "changed CPU count: nothing written" ff "$(cat "$R/proc/irq/24/smp_affinity")"
rm "$R/proc/irq/25/smp_affinity"; mkdir "$R/proc/irq/25/smp_affinity" # cannot be written
run_gen "$NCPU"
expect_eq "boot script with a kernel-fixed IRQ" 0 "$RC"
expect_eq "future IRQs" "$MASK" "$(cat "$R/proc/irq/default_smp_affinity")"
expect_eq "existing IRQ" "$MASK" "$(cat "$R/proc/irq/24/smp_affinity")"
expect_eq "timer IRQ left alone" ff "$(cat "$R/proc/irq/0/smp_affinity")"

for s in setup_irq_affinity setup_udp_optimization; do
  host_reset
  add_nic enp3s0
  before="$(tree)"
  run "$s.sh" enp3s9
  nonzero "$s: mistyped NIC"
  expect_eq "$s: mistyped NIC changes nothing" "$before" "$(tree)"
  run "$s.sh" enp3s0
  expect_eq "$s: NIC control" 0 "$RC"
done

# ── 4. UDP · governor: 지원하지 않는 기능은 경고, 남지 않는 설정은 실패 ───────
host_reset
add_nic enp3s0
FAIL_CMDS=ethtool run setup_udp_optimization.sh
expect_eq "unsupported NIC feature" 0 "$RC"
FAIL_CMDS=sysctl run setup_udp_optimization.sh
nonzero "sysctl not applied"
FAIL_CMDS=systemctl run setup_udp_optimization.sh
nonzero "UDP service not registered"
# 무선 · CAN 은 유선 NIC 가 아니다.
host_reset
add_nic wlan0; mkdir "$R/sys/class/net/wlan0/wireless"
add_nic can0; echo 280 >"$R/sys/class/net/can0/type"
run setup_udp_optimization.sh
expect_eq "no wired NIC: exit code" 0 "$RC"
expect_eq "no wired NIC: ethtool not called" 0 "$(logged '^ethtool')"

host_reset
run setup_cpu_governor.sh
expect_eq "governor written" performance "$(cat "$R/sys/devices/system/cpu/cpu5/cpufreq/scaling_governor")"
# 쓰기를 거부하는 파일 (root 로 돌려도 거부한다).
GOV5="$R/sys/devices/system/cpu/cpu5/cpufreq/scaling_governor"
ln -sf /proc/version "$GOV5"
run setup_cpu_governor.sh
nonzero "one governor refused"

# ── 5. NVIDIA: 단계 실패가 끝까지 전달된다 ────────────────────────────────────
host_reset
NVIDIA=1 run setup_nvidia_rt.sh
expect_eq "every NVIDIA step passes: exit code" 0 "$RC"
expect_eq "module built for the RT kernel" 1 "$(logged "^dkms install .*-k $KERNEL\$")"
expect_eq "reboot is never automatic" 0 "$(logged '^reboot')"
host_reset
NVIDIA=1 FAIL_CMDS=update-grub run setup_nvidia_rt.sh
nonzero "GRUB sub-script failed"
expect_eq "later sub-script still ran" performance \
  "$(cat "$R/sys/devices/system/cpu/cpu5/cpufreq/scaling_governor")"
host_reset
rm -r "$R/var/lib/dkms/nvidia"
NVIDIA=1 run setup_nvidia_rt.sh
nonzero "NVIDIA DKMS source missing"
host_reset
before="$(tree)"
run setup_nvidia_rt.sh
nonzero "no NVIDIA GPU"
expect_eq "no NVIDIA GPU: no file changed" "$before" "$(tree)"

# 화면 설정은 같은 파일에 없는 xorg section 을 참조하지 않는다.
host_reset
NVIDIA=1 run setup_display_rt.sh
XORG="$R/etc/X11/xorg.conf.d/20-nvidia-antitear.conf"
if [[ -s "$XORG" ]] && ! grep -qE '^[[:space:]]*(Device|Monitor)[[:space:]]' "$XORG"; then
  pass
else
  fail "[xorg] the snippet is missing or refers to an undefined section"
fi

summary_and_exit "test_host_setup"
