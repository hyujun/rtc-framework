@AGENTS.md

## Claude Code

[AGENTS.md](AGENTS.md) 가 헌법 전문이며 위 import 로 매 세션 로드된다 (규칙은 거기에만 산다). 이 절은 Claude Code 에만 있는 메커니즘에서 **해야 할 행동**만 둔다 — hook 의 범위·예외·상태는 각 hook 헤더 주석이 갖는다.

- **Enforcement (AGENTS.md §4)** — `.claude/hooks/`
  - `format-code.sh` 는 Edit/Write 한 파일만 포맷한다 — Bash 로 쓴 파일은 직접 포맷한다
  - `verify-changes.sh` (Stop) 는 AGENTS.md §4 "커밋 전에 직접 돌려야 하는 것" 중 기계 판정 가능한 부분만 확인하고 실패하면 turn 을 차단한다 — 여집합은 modification-guide.md §Completion Checklist 로 직접 확인한다
    - 빌드·테스트의 verdict 는 turn 안에서 `.claude/hooks/verify-changes.sh --run` 으로 만든다 — `colcon test` 를 따로 돌리지 않는다. 그 뒤에 패키지를 고쳤거나 **다른 내용으로 빌드했으면** (임시 패치 · 되돌린 변경 — 소스가 원래대로여도) 다시 돌린다
    - `--run` 이 길면 백그라운드로 띄우고 foreground `tail --pid=<pid> -f /dev/null` 로 **끝날 때까지 기다린 뒤** turn 을 끝낸다 (pid 는 `.git/rtc-verify-run.lock` 의 첫 칸). 다른 빌드나 이 workspace 의 sim 이 돌면 `--run` 은 빌드하지 않는다 — 그 메시지를 따른다
    - unit 마다 sim 을 새로 띄우는 평가의 드라이버는 `repo_scripts/scripts/with_verify_hold.sh <드라이버>` 로 띄운다
    - **체크아웃은 동시 세션이 공유한다** — hook 이 말하는 변경 패키지가 내 변경인지 `git status` 로 먼저 가른다. 남의 변경은 포맷·`--run` 하지 않고 누구 것인지 보고한다
- **sim 기동** — sim·launch 를 띄우기 전에 `logging_data` 의 세션 수를 세어 `max_log_sessions` 를 그보다 크게 준다 (기본 cap 이 옛 세션을 지운다). sim batch 가 도는 동안 무거운 계산이나 계산하는 subagent 를 띄우지 않는다 (MPC 시간 측정이 오염된다)
- **Rules (AGENTS.md §3)** — `.claude/rules/` 의 rule 은 매칭 파일을 **읽거나 Edit/Write 할 때** 로드된다 (조건: frontmatter glob). `sed`·스크립트로 고치면 로드되지 않으므로 대상 파일을 먼저 Read 한다. 새 rule 은 `paths:` 를 반드시 달고 (unscoped rule 은 상시 비용이다), 쓰거나 glob 을 고쳤으면 `validate_claude_rules.py` 를 돌린 뒤 **다음 세션에서** 매칭 파일을 열어 `.claude/instructions-loaded.log` 로 발화를 확인한다 (읽는 법: `log-instructions-loaded.sh` 헤더) — 안 뜨는 rule 의 증상은 "규칙이 조용히 없는 것" 뿐이다
- **Skills (AGENTS.md §4)** — 추가 작업은 `adding-component`, 작업 마무리는 `wrapping-up` skill 이 진입점이다. skill 은 절차만 갖는다
- **Inferential review (AGENTS.md §5.5)** — code review → `/code-review` (PR 준비는 `/code-review ultra`) · security review → `/security-review` · 재사용·단순화 → `/simplify`
- **Plan mode · spec (AGENTS.md §6.5 · AGENTS.md §6.6)** — Sprint Contract 대상 작업은 편집 전에 plan mode 로 탐색·계획하고 확정 내용을 `~/.claude/plans/<task-slug>.md` 의 `## Spec` 에 옮긴다 (`## Progress` / `## Handoff` 도 같은 파일). 구현을 요청받은 작업에서만 plan mode 승인을 착수 지시로 본다 — 계획만 요청받았으면 승인 대화상자를 띄우지 않는다
- **코드 탐색** — public header · 공용 심볼을 바꾸기 전에 LSP 도구 (`findReferences`, clangd) 로 모든 참조를 확인한다
- **Context handoff (AGENTS.md §6.6)** — 능동 제안 트리거와 `/clear` · `/compact` · subagent 선택은 user-level CLAUDE.md `# Context handoff policy` 가 갖는다. 같은 문제의 교정이 반복되면 먼저 진단을 정리해 보고하고 (handoff.md 의 3회 규칙), `/clear` 는 그 뒤다
- **Housekeeping (AGENTS.md §11)** — memory save / prune / Harness pruning 신호 보고는 user-level CLAUDE.md `# Post-task housekeeping` 을 따른다 (RTC 신호: grep false-positive, hook 오차단, agent_docs 간 규칙 중복)
