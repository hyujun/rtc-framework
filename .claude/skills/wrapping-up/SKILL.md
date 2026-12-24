---
name: wrapping-up
description: Finish a task in this repo — write the completion report and the issue status briefing once the commit or PR is ready, and (only after the PR is confirmed merged) clean up plans, branches and stray build output. Use when work is done and a commit or PR is ready, when the user says a task is finished or a PR was merged, or asks for cleanup or prune.
---

# 작업 마무리

절차의 원본은 [agent_docs/procedures/wrap-up.md](../../../agent_docs/procedures/wrap-up.md), 규범은 [AGENTS.md](../../../AGENTS.md) §11 이다. 이 skill 은 그 문서를 **열어 순서대로 실행**하게 하는 진입점이고 절차를 복제하지 않는다.

1. wrap-up.md 를 읽는다
2. **1 단계 (마무리 보고)** 는 commit · PR 이 준비되면 묻지 않고 실행한다 — 완료 보고, issue 갱신, 조건별 충족 표. 아무것도 지우지 않고 issue 를 닫지 않는다
3. **2 단계 (정리)** 는 PR 이 머지 상태임을 **직접 조회해 확인한 뒤에만** 시작하고, 지울 목록을 먼저 보인다. 조회할 수 없거나 머지 전이면 "정리는 머지 뒤로 남김" 을 보고하고 끝낸다
4. Claude Code 의 memory save · prune · harness pruning 신호 보고는 [CLAUDE.md](../../../CLAUDE.md) Housekeeping 항목을 따른다
