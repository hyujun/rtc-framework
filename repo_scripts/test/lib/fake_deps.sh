#!/bin/bash
# fake_deps.sh — build_deps.sh 를 네트워크 없이 돌리기 위한 deps.repos 와 로컬 git 원격.
# Sourced by test/test_*.sh.

# git 은 $HOME 의 설정만 본다 — 호스트의 이름 · 서명 · hook 설정에 걸리지 않게.
fake_git() { env -i PATH=/usr/bin:/bin HOME="$FAKE_GIT_HOME" git "$@"; }

# fake_dep_release <원격 dir> <이름> <tag>: 새 내용의 commit 하나와 그 tag.
fake_dep_release() {
  local dir="$1/$2"
  if [[ ! -d "$dir/.git" ]]; then fake_git init -q "$dir"; fi
  echo "$2 $3" >"$dir/VERSION"
  fake_git -C "$dir" add -A
  fake_git -C "$dir" commit -q -m "$3"
  fake_git -C "$dir" tag "$3"
}

# make_fake_deps <HOME> <원격 dir> <deps.repos 경로>: 다섯 dep 의 v1 을 만든다. coal 에는
# 실물처럼 `cmake` 와, 받으면 안 되는 다른 submodule 하나 (원격 없음) 가 있다.
make_fake_deps() {
  FAKE_GIT_HOME="$1"
  local remotes="$2" repos="$3" name
  mkdir -p "$FAKE_GIT_HOME" "$remotes"
  fake_git config --global user.name test
  fake_git config --global user.email test@example.invalid
  fake_git config --global protocol.file.allow always
  fake_dep_release "$remotes" jrl v1
  fake_git init -q "$remotes/coal"
  fake_git -C "$remotes/coal" submodule --quiet add "file://$remotes/jrl" cmake
  printf '[submodule "models"]\n\tpath = models\n\turl = file:///nonexistent\n' \
    >>"$remotes/coal/.gitmodules"
  echo "repositories:" >"$repos"
  for name in fmt mimalloc coal pinocchio aligator; do
    fake_dep_release "$remotes" "$name" v1
    printf '  %s:\n    type: git\n    url: file://%s\n    version: v1\n' \
      "$name" "$remotes/$name" >>"$repos"
  done
}
