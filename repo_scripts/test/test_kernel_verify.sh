#!/bin/bash
# test_kernel_verify.sh — build_rt_kernel.sh 와 lib/kernel_verify.sh 의 계약.
#
# 계약 (두 파일의 헤더): 서명이 확인되지 않은 tarball 로는 압축 해제 · 빌드 · 설치를
# 하지 않는다 (fail-closed). exit 0 은 요청한 단계가 전부 끝났다는 뜻이고, 커널을
# 기본 부팅 항목으로 만들지 못하면 non-zero 이며 GRUB 설정은 이전 그대로다.
#
# 잡는 버그: 키나 서명 파일이 없을 때 경고만 하고 빌드하던 것, --force-step 이 검증을
# 건너뛰던 것, menuconfig 뒤의 비-RT config 로 빌드하던 것, initrd 없는 커널을 기본
# 부팅으로 만들거나 update-grub 이 실패해도 성공으로 끝나던 것.
#
# 격리 방식: 스크립트를 임시 디렉토리에 복사하고 keyring 만 이 테스트가 만든 일회용
# 키로 바꾼다. RTC_*_ROOT 로 /etc · /boot · /proc 을 돌리고 apt-get · dpkg · make ·
# curl · update-grub 등은 stub 이다. 실제 kernel.org 키와 서명은 이 파일이 보지 않는다.
#
# 실행: ./test_kernel_verify.sh   (exit 0 = PASS, root · ROS · 네트워크 불필요)
set -eu -o pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SCRIPTS="${SCRIPT_DIR}/../scripts"

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/assert.sh"
# shellcheck disable=SC1091
source "${SCRIPTS}/lib/kernel_verify.sh"

TMP="$(mktemp -d /tmp/rtc-kv.XXXXXX)"   # 짧은 경로: gpg-agent 소켓 이름 한계
export GNUPGHOME="$TMP/gnupg"
trap 'gpgconf --kill all >/dev/null 2>&1 || true; rm -rf "${TMP:?}"' EXIT
mkdir -m 700 "$GNUPGHOME"

V=6.12.7
REL="${V}-rt-custom"
SERVER="$TMP/server"      # curl stub 이 내주는 파일
mkdir -p "$SERVER"

# ── 일회용 키와 가짜 커널 소스 ───────────────────────────────────────────────
gpg_q() { gpg --batch --quiet --no-tty --pinentry-mode loopback --passphrase '' "$@" 2>/dev/null; }
# new_key NAME [expiry] [faked time]
new_key() {
  gpg_q ${3:+--faked-system-time "$3"} --quick-gen-key "$1 <$1@test.invalid>" ed25519 sign "${2:-never}"
  gpg_q --export "$1@test.invalid" >"$TMP/$1.gpg"
}
# sign_tar NAME OUT [faked time]
sign_tar() {
  xz -cd "$SERVER/linux-${V}.tar.xz" |
    gpg_q ${3:+--faked-system-time "$3"} -u "$1@test.invalid" --detach-sign >"$2"
}

SRC="$TMP/src/linux-${V}"
mkdir -p "$SRC/scripts"
cat >"$SRC/scripts/config" <<'STUB'
#!/bin/bash
# 커널의 scripts/config 처럼 cwd 의 .config 를 고친다.
set_line() { sed -i "/^$1=/d" .config; [[ -z "$2" ]] || echo "$1=$2" >>.config; }
case "$1" in
  --enable) set_line "$2" y ;;
  --disable) set_line "$2" "" ;;
  --set-str) set_line "CONFIG_$2" "\"$3\"" ;;
esac
STUB
chmod +x "$SRC/scripts/config"
tar -C "$TMP/src" -cJf "$SERVER/linux-${V}.tar.xz" "linux-${V}"

OLD_TIME=20200101T000000
new_key release
new_key stranger
new_key expired 1d "$OLD_TIME"
new_key revoked
sign_tar release "$SERVER/linux-${V}.tar.sign"
sign_tar stranger "$TMP/stranger.sign"
sign_tar expired "$TMP/expired.sign" "$OLD_TIME"
sign_tar revoked "$TMP/revoked.sign"
for cert in "$GNUPGHOME"/openpgp-revocs.d/*.rev; do
  grep -q 'revoked@test.invalid' "$cert" || continue
  sed 's/^:-----BEGIN/-----BEGIN/' "$cert" | gpg_q --import
done
gpg_q --export revoked@test.invalid >"$TMP/revoked.gpg"

# ═════════════════════════════════════════════════════════════════════════════
# verify_kernel_tarball
# ═════════════════════════════════════════════════════════════════════════════
verdict() { # tarball sign keyring → ok | refused
  if verify_kernel_tarball "$@"; then echo ok; else echo refused; fi
}
TAR="$SERVER/linux-${V}.tar.xz"
cp -r "$TMP/src" "$TMP/evil"
echo tampered >"$TMP/evil/linux-${V}/Makefile"
tar -C "$TMP/evil" -cJf "$TMP/tampered.tar.xz" "linux-${V}"
head -c "$(($(stat -c %s "$TAR") - 20))" "$TAR" >"$TMP/truncated.tar.xz"

expect_eq "verify: good signature" ok "$(verdict "$TAR" "$SERVER/linux-${V}.tar.sign" "$TMP/release.gpg")"
expect_eq "verify: key not in keyring" refused "$(verdict "$TAR" "$TMP/stranger.sign" "$TMP/release.gpg")"
expect_eq "verify: that key is otherwise good" ok "$(verdict "$TAR" "$TMP/stranger.sign" "$TMP/stranger.gpg")"
expect_eq "verify: tampered tarball" refused "$(verdict "$TMP/tampered.tar.xz" "$SERVER/linux-${V}.tar.sign" "$TMP/release.gpg")"
expect_eq "verify: truncated tarball" refused "$(verdict "$TMP/truncated.tar.xz" "$SERVER/linux-${V}.tar.sign" "$TMP/release.gpg")"
expect_eq "verify: no signature" refused "$(verdict "$TAR" "$TMP/absent.sign" "$TMP/release.gpg")"
expect_eq "verify: no keyring" refused "$(verdict "$TAR" "$SERVER/linux-${V}.tar.sign" "$TMP/absent.gpg")"
expect_eq "verify: revoked key" refused "$(verdict "$TAR" "$TMP/revoked.sign" "$TMP/revoked.gpg")"
expect_eq "verify: expired key" refused "$(verdict "$TAR" "$TMP/expired.sign" "$TMP/expired.gpg")"

# ═════════════════════════════════════════════════════════════════════════════
# build_rt_kernel.sh
# ═════════════════════════════════════════════════════════════════════════════
INST="$TMP/inst"
mkdir -p "$INST/lib"
cp "$SCRIPTS/build_rt_kernel.sh" "$INST/"
cp "$SCRIPTS"/lib/{rt_common,thread_layout_generated,kernel_verify}.sh "$INST/lib/"
cp "$TMP/release.gpg" "$INST/lib/kernel_release_keys.gpg"

# 호스트에 dkms · mokutil 이 있는지는 stub 만 정한다.
STUB_BIN="$TMP/bin" HOST_BIN="$TMP/hostbin"
mkdir -p "$STUB_BIN" "$HOST_BIN"
for tool in /usr/bin/* /bin/*; do
  name="${tool##*/}"
  case "$name" in dkms | mokutil) continue ;; esac
  [[ -x "$tool" && ! -d "$tool" && ! -e "$HOST_BIN/$name" ]] && ln -s "$tool" "$HOST_BIN/$name"
done

stub() { { echo '#!/bin/bash'; cat; } >"$STUB_BIN/$1"; chmod +x "$STUB_BIN/$1"; }
echo 'echo 24.04' | stub lsb_release
echo ':' | stub lspci
echo ':' | stub apt-get
echo 'echo "dkms $*" >>"$CMD_LOG"; exit "${DKMS_RC:-0}"' | stub dkms
echo 'echo "SecureBoot ${SECURE_BOOT:-disabled}"' | stub mokutil
stub curl <<'STUB'
# curl -fL -o DEST URL
[[ -f "$SERVER/${4##*/}" ]] || exit 22
cp "$SERVER/${4##*/}" "$3"
STUB
stub dpkg <<'STUB'
case "$1" in
  -l) [[ -f "$RTC_BOOT_ROOT/installed/$2" ]] && echo "ii  $2" ;;
  -i)
    echo "dpkg $*" >>"$CMD_LOG"
    shift
    for deb in "$@"; do
      name="${deb%%_*}"
      touch "$RTC_BOOT_ROOT/installed/$name"
      [[ "$name" == linux-image-* ]] || continue
      echo k >"$RTC_BOOT_ROOT/boot/vmlinuz-${name#linux-image-}"
      [[ -n "${NO_INITRD:-}" ]] || echo i >"$RTC_BOOT_ROOT/boot/initrd.img-${name#linux-image-}"
    done ;;
esac
exit 0
STUB
stub make <<'STUB'
echo "make $*" >>"$CMD_LOG"
case "$*" in
  defconfig) : >.config ;;
  menuconfig) [[ -z "${MENU_DROPS:-}" ]] || sed -i "/^$MENU_DROPS=/d" .config ;;
  *bindeb-pkg*)
    release=$(basename "$PWD"); release="${release#linux-}-rt-custom"
    for kind in headers image; do echo deb >"../linux-${kind}-${release}_${release%%-*}-1_amd64.deb"; done ;;
esac
STUB
stub update-grub <<'STUB'
# UPDATE_GRUB_FAIL_ON=N: N 번째 호출이 실패한다.
echo update-grub >>"$CMD_LOG"
[[ "$(grep -c '^update-grub' "$CMD_LOG")" != "${UPDATE_GRUB_FAIL_ON:-0}" ]] || exit 1
default=$(sed -n 's/^GRUB_DEFAULT="\{0,1\}\([^"]*\)"\{0,1\}$/\1/p' "$RTC_ETC_ROOT/etc/default/grub")
{
  echo "set default=\"${GRUB_D_DEFAULT:-$default}\""
  echo "menuentry 'Ubuntu' --class ubuntu {"
  echo "submenu 'Advanced options for Ubuntu' {"
  for image in "$RTC_BOOT_ROOT"/boot/vmlinuz-*; do
    rel="${image##*/vmlinuz-}"
    printf "\tmenuentry 'Ubuntu, with Linux %s' --id 'gnulinux-%s-advanced' {\n" "$rel" "$rel"
    printf "\tmenuentry 'Ubuntu, with Linux %s (recovery mode)' --id 'gnulinux-%s-recovery' {\n" "$rel" "$rel"
  done
} >"$RTC_BOOT_ROOT/boot/grub/grub.cfg"
STUB

GRUB_BEFORE='GRUB_DEFAULT=0
GRUB_TIMEOUT=5'
ENTRY="Advanced options for Ubuntu>Ubuntu, with Linux ${REL}"
CMD_LOG="$TMP/cmd.log"

# 새 호스트: 배포판 커널과, 우리 release 이름을 포함하는 다른 커널이 먼저 나온다.
host_reset() {
  rm -rf "${TMP:?}/root" "${TMP:?}/build"
  mkdir -p "$TMP/root/etc/default" "$TMP/root/boot/grub" "$TMP/root/installed" "$TMP/root/proc" "$TMP/build"
  echo "$GRUB_BEFORE" >"$TMP/root/etc/default/grub"
  echo k >"$TMP/root/boot/vmlinuz-6.1.0-generic"
  echo k >"$TMP/root/boot/vmlinuz-1${REL}"
}
# run [VAR=value ...] -- args... → $OUT, $RC
run() {
  local -a vars=()
  while [[ "$1" != "--" ]]; do vars+=("$1"); shift; done
  shift
  : >"$CMD_LOG"
  set +e
  OUT="$(env -i PATH="$STUB_BIN:$HOST_BIN" HOME="$TMP" CMD_LOG="$CMD_LOG" SERVER="$SERVER" \
    RTC_ETC_ROOT="$TMP/root" RTC_BOOT_ROOT="$TMP/root" RTC_PROC_ROOT="$TMP/root/proc" \
    "${vars[@]}" bash "$INST/build_rt_kernel.sh" \
    --kernel-version "$V" --build-dir "$TMP/build" "$@" 2>&1)"
  RC=$?
  set -e
}
ran() { grep -c -- "$1" "$CMD_LOG" || true; }
outcome() { if [[ "$RC" -eq 0 ]]; then echo ok; else echo failed; fi; }
grub_default() { sed -n 's/^GRUB_DEFAULT=//p' "$TMP/root/etc/default/grub" | tr -d '"'; }
grub_untouched() { expect_eq "$1: GRUB config unchanged" "$GRUB_BEFORE" "$(<"$TMP/root/etc/default/grub")"; }

# 1. 대조군: 서명이 맞으면 끝까지 가고 이 release 가 기본 부팅이 된다
host_reset
run -- --batch
expect_eq "good: exit" ok "$(outcome)"
[[ "$RC" -eq 0 ]] || echo "$OUT" | tail -20
expect_eq "good: both packages of this release" 1 "$(ran "dpkg -i linux-headers-${REL}_.* linux-image-${REL}_")"
expect_eq "good: DKMS modules for this release" 1 "$(ran "^dkms autoinstall -k ${REL}$")"
expect_eq "good: default boot entry" "$ENTRY" "$(grub_default)"
run -- --batch
expect_eq "rerun: exit" ok "$(outcome)"
expect_eq "rerun: nothing built or installed" 0 "$(ran '^make\|^dpkg -i\|^update-grub')"

# 2. DKMS 실패는 커널 설치를 실패로 만들지 않는다
host_reset
run DKMS_RC=1 -- --batch
expect_eq "dkms failure: exit" ok "$(outcome)"

# 3. 서명 불일치 · 서명 파일 없음 → 풀지도 빌드하지도 않는다. --skip-verify 만 우회한다
GOOD_SERVER="$SERVER"
SERVER="$TMP/server-bad"; mkdir "$SERVER"
cp "$TMP/tampered.tar.xz" "$SERVER/linux-${V}.tar.xz"
cp "$GOOD_SERVER/linux-${V}.tar.sign" "$SERVER/"
host_reset
run -- --batch
expect_eq "bad signature: exit" failed "$(outcome)"
expect_eq "bad signature: not extracted" no "$([[ -e "$TMP/build/linux-${V}" ]] && echo yes || echo no)"
expect_eq "bad signature: not built" 0 "$(ran '^make')"
run -- --batch --skip-verify
expect_eq "skip-verify: exit" ok "$(outcome)"

rm "$SERVER/linux-${V}.tar.sign"
host_reset
run -- --batch
expect_eq "no signature file: exit" failed "$(outcome)"
expect_eq "no signature file: not built" 0 "$(ran '^make')"
SERVER="$GOOD_SERVER"

# 4. --force-step 은 검증을 건너뛰지 못한다
host_reset
run -- --batch --dry-run
run -- --batch --force-step 5
expect_eq "force-step, verified source: exit" ok "$(outcome)"
host_reset
run -- --batch --dry-run
cp "$TMP/tampered.tar.xz" "$TMP/build/linux-${V}.tar.xz"
run -- --batch --force-step 5
expect_eq "force-step, replaced tarball: exit" failed "$(outcome)"
expect_eq "force-step, replaced tarball: not built" 0 "$(ran bindeb-pkg)"

# 5. 검증에 실패한 tarball 에서 나온 .deb 는 다음 실행이 설치하지 않고 다시 빌드한다
host_reset
run -- --batch --skip-verify --dry-run
for kind in headers image; do echo old >"$TMP/build/linux-${kind}-${REL}_${V}-1_amd64.deb"; done
cp "$TMP/tampered.tar.xz" "$TMP/build/linux-${V}.tar.xz"
run -- --batch
expect_eq "packages of a rejected source: exit" failed "$(outcome)"
run -- --batch
expect_eq "then a rerun downloads and rebuilds" "ok 1" "$(outcome) $(ran bindeb-pkg)"

# 6. 커널이 이미 설치돼 있으면 검증할 것이 없다 (서버 없이도 끝난다)
host_reset
run -- --batch
rm "$TMP/build/linux-${V}.tar.xz.verified" "$TMP/build/linux-${V}.tar.sign"
SERVER="$TMP/offline"
run -- --batch
expect_eq "installed, offline: exit" ok "$(outcome)"
SERVER="$GOOD_SERVER"

# 7. menuconfig 가 끝난 뒤의 config 가 기준이다
for key in CONFIG_PREEMPT_RT CONFIG_LOCALVERSION; do
  host_reset
  run MENU_DROPS="$key" --
  expect_eq "menuconfig drops ${key}: exit" failed "$(outcome)"
  expect_eq "menuconfig drops ${key}: not built" 0 "$(ran bindeb-pkg)"
done
host_reset
run --
expect_eq "menuconfig keeps both: exit" ok "$(outcome)"

# 8. 기본 부팅으로 만들지 못하면 non-zero, GRUB 설정은 그대로
host_reset
run NO_INITRD=1 -- --batch
expect_eq "no initrd: exit" failed "$(outcome)"
grub_untouched "no initrd"
host_reset
run UPDATE_GRUB_FAIL_ON=1 -- --batch
expect_eq "first update-grub fails: exit" failed "$(outcome)"
grub_untouched "first update-grub fails"
host_reset
run UPDATE_GRUB_FAIL_ON=2 -- --batch
expect_eq "second update-grub fails: exit" failed "$(outcome)"
grub_untouched "second update-grub fails"
run -- --batch
expect_eq "then a rerun sets the default" "ok $ENTRY" "$(outcome) $(grub_default)"
host_reset
run GRUB_D_DEFAULT=saved -- --batch
expect_eq "drop-in overrides the default: exit" failed "$(outcome)"
grub_untouched "drop-in overrides the default"

# 9. Secure Boot: 기본 항목으로 만들지 않지만 실패도 아니다
host_reset
run SECURE_BOOT=enabled -- --batch
expect_eq "secure boot: exit" ok "$(outcome)"
grub_untouched "secure boot"
# grub.cfg 에 지난 실행의 항목이 남아 있어도 갱신 실패는 실패다
run SECURE_BOOT=enabled UPDATE_GRUB_FAIL_ON=1 -- --batch --force-step 7
expect_eq "stale grub.cfg, update-grub fails: exit" failed "$(outcome)"

# 10. Jetson 은 아무것도 하기 전에 거부한다
host_reset
touch "$TMP/root/etc/nv_tegra_release"
run -- --batch
expect_eq "jetson: exit" failed "$(outcome)"
expect_eq "jetson: nothing downloaded" 0 "$(find "$TMP/build" -type f | wc -l)"
expect_eq "jetson: nothing run" 0 "$(wc -l <"$CMD_LOG")"

summary_and_exit "test_kernel_verify"
