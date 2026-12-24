# 작업 마무리 절차

[AGENTS.md](../../AGENTS.md) §11 의 두 단계를 실행하는 방법이다. 규범 (무엇을 보고하고 언제 지워도 되는가) 은 §11 이 갖는다.

## PR 전

- [Inferential review 트리거](../modification-guide.md#inferential-review-트리거-llm-as-judge-수동-trigger) 표에서 이번 변경이 어느 review 에 걸리는지 보고 사용자에게 권한다
- 최종 HEAD 에서 [AGENTS.md](../../AGENTS.md) §4 "커밋 전에 직접 돌려야 하는 것" 을 돌렸는지, 그 뒤에 고친 것이 없는지 확인한다
- `git fetch` 로 base 가 움직였는지 본 뒤 push 한다

## 1 단계 — 마무리 보고 (스스로 실행, 아무것도 지우지 않는다)

1. **완료 보고**를 쓴다: 변경 · 영향 범위 / 실행한 검증 (명령과 결과) / 생략한 검증과 이유 / 남은 위험 · 후속 · 사용자 판단 사항. 돌리지 않은 검증을 "통과" 로 적지 않는다
2. **대응 issue 를 다시 읽는다** (본문 + 코멘트 전부) — 완료 조건을 기억으로 판정하지 않는다
3. issue 의 본문 · 코멘트를 갱신한다 (닫지 않는다 — `gh issue close` · closing keyword · project Status 를 Done 으로 바꾸기 모두 하지 않는다)
4. **조건별 충족 표**를 보고한다: 조건 / 충족 · 남음 / 근거 (commit · 테스트 · 로그). 실기처럼 확인할 수 없는 조건은 "남음" 이다. 전부 충족이면 close 를 권고하고, 아니면 남은 것을 열거한다

## 2 단계 — 정리 (PR 머지를 조회로 확인한 뒤에만)

1. `gh pr view <번호> --json state,mergedAt` 로 **머지 상태를 직접 조회**한다. 조회할 수 없거나 `MERGED` 가 아니면 멈추고 "정리는 머지 뒤로 남김" 을 보고한다 — 사용자의 "머지했다" 는 말만으로 진행하지 않는다
2. **지울 대상 목록을 먼저 보인다**: 완료된 private plan · scratch 파일 / repo 안에 잘못 생긴 `build/` · `install/` · `log/` / python 캐시 / 이 작업이 만든 `logging_data` 세션 폴더 / `main` 에 merge 된 로컬 branch
3. 목록대로 지운다. merge 된 로컬 branch 는 `git branch -d <branch>`, stale remote-tracking ref 는 `git fetch --prune` (남은 것: `git branch -r --merged origin/main`). 미merge branch · `main` · workspace root 의 colcon 트리 · 다른 세션의 `logging_data` 는 건드리지 않는다
4. 도구별 memory · harness 정리는 그 도구의 문서를 따른다

## 전체 정리 (ROS 2 산출물 포함)

위 2 단계의 정리를 workspace 밖 산출물까지 넓힐 때의 범위다. 다른 세션이 빌드 · 테스트 중이면 `/tmp` 와 `~/.ros/log` 는 `find -mmin +30` 으로 최근 것을 남긴다.

| 지운다 | 주의 |
|---|---|
| workspace root `log/` 의 colcon run 디렉토리 | `log/latest*` 심링크 **전부** 의 대상은 남긴다. `find log -mindepth 1 -maxdepth 1 -type d` 로 돌린다 (`for d in log/*/` 는 심링크를 따라가 남길 run 의 내용을 지운다). `log/` 직속 파일 (`COLCON_IGNORE`) 은 둔다 |
| `~/.ros/log/*`, `ros2 daemon stop` 뒤 `fastdds shm clean` | `fastdds shm clean` 이 남긴 `/dev/shm/fastrtps_*` 는 살아 있는 것이므로 둔다 |
| repo 안 python · ruff 캐시, `MUJOCO_LOG.TXT`, ignored `*.orig` | `*.orig` 는 HEAD 와 diff 해 미저장 작업이 아님을 확인한 뒤 |
| 테스트 · launch 가 `/tmp` 에 남긴 것 — `rtc_*_test*` · `rtc_topo_test_*` · `rtc_log_set_*` · `rtc_session_*` · `rtc_*.yaml` · `rub_*.yaml` · `udp_hand_node_lifecycle_*` · `launch_params_*` · `replay_log_runs` · `pytest-of-$USER` · `tmp.*` (topology test 의 cpuinfo 사본, verify run 의 test 출력) | `tmp.*` 는 내용을 확인한 뒤. 출처를 모르는 파일은 둔다 |

지우지 않는 것: workspace root `build/` · `install/` (src 에 없는 패키지의 디렉토리만 크기와 함께 보고하고 결정을 받는다 — 대조는 디렉토리 이름이 아니라 `package.xml` 의 `<name>` 으로 한다) 와 `logging_data/` (평가 증거).
