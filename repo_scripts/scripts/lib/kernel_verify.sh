#!/bin/bash
# kernel_verify.sh — 커널 tarball 의 kernel.org 서명 검증 (build_rt_kernel.sh 가 source)
#
# 계약 (fail-closed): 서명을 확인하지 못한 tarball 은 "검증됨" 이 아니다. 키가
# 없다, 서명 파일이 없다, 도구가 없다도 전부 실패다.
#
# 신뢰 기준은 옆의 kernel_release_keys.gpg 하나다 — 사용자 keyring 도 네트워크도
# 보지 않는다. 담긴 키 (대조: https://www.kernel.org/signature.html,
# 목록: gpg --show-keys kernel_release_keys.gpg):
#   647F 2865 4894 E3BD 4571  99BE 38DB BDC8 6092 693E  Greg Kroah-Hartman
#   ABAF 11C6 5A29 70B1 30AB  E3C4 79BE 3E43 0041 1886  Linus Torvalds
#   E27E 5D8A 3403 A2EF 6687  3BBC DEA6 6FF7 9777 2CDC  Sasha Levin

# verify_kernel_tarball TAR_XZ SIGN KEYRING
# kernel.org 은 *압축을 푼* .tar 에 서명하므로 xz 를 풀어 넘긴다.
# Returns: 0 = KEYRING 의 키가 만든 유효한 서명
#          1 = 서명이 맞지 않거나 쓸 수 없는 키 (위변조 · 손상 · 폐기 · 만료 · 모르는 키)
#          2 = 판정하지 못함 (파일이나 도구 없음)
verify_kernel_tarball() {
  local tarball="$1" sign="$2" keyring="$3"
  local file status

  command -v gpgv >/dev/null && command -v xz >/dev/null || return 2
  for file in "$tarball" "$sign" "$keyring"; do
    [[ -s "$file" ]] || return 2
  done
  # '/' 가 없는 이름은 gpgv 가 ~/.gnupg 에서 찾는다.
  [[ "$keyring" == */* ]] || keyring="./${keyring}"

  status=$(
    set -o pipefail
    xz -cd -- "$tarball" 2>/dev/null |
      gpgv --status-fd 1 --keyring "$keyring" -- "$sign" - 2>/dev/null
  ) || return 1

  # 종료 코드만으로는 부족하다: 폐기 · 만료된 키의 서명도 수학적으로는 맞다.
  if grep -qE '^\[GNUPG:\] (BADSIG|ERRSIG|REVKEYSIG|EXPKEYSIG|EXPSIG) ' <<<"$status"; then
    return 1
  fi
  grep -q '^\[GNUPG:\] VALIDSIG ' <<<"$status" || return 1
}

# 검증 마커: <tarball>.verified 에 검증한 내용의 sha256 을 적는다. tarball 이
# 바뀌면 마커는 저절로 무효다.
mark_kernel_tarball_verified() {
  local sum
  sum=$(sha256sum -- "$1") || return 1
  echo "${sum%% *}" >"$1.verified"
}

kernel_tarball_is_verified() {
  local sum
  [[ -f "$1" && -f "$1.verified" ]] || return 1
  sum=$(sha256sum -- "$1") || return 1
  [[ "$(<"$1.verified")" == "${sum%% *}" ]]
}
