---
paths:
  - "**/test/**/*.cpp"
  - "**/test/**/*.hpp"
  - "**/test/**/*.py"
  - "*/test/*.cpp"
  - "*/test/*.hpp"
  - "*/test/*.py"
  - "*/test/**/*.cpp"
  - "*/test/**/*.hpp"
  - "*/test/**/*.py"
---

# 테스트 작성 정책 — 테스트 파일 편집 시

이 파일이 갖는 것은 **판정**이다. 정책 전문은 [testing-debug.md](../../agent_docs/testing-debug.md) §테스트 작성 정책 이고, 테스트를 새로 쓰거나 단언을 고치기 전에 그 절을 읽는다. frontmatter 의 glob 형태는 줄이지 않는다 — 이유는 `repo_scripts/scripts/validate_claude_rules.py` 헤더.

단언을 더하기 전에 차례로 묻는다:

1. 이 테스트가 잡는 버그를 한 문장으로 말할 수 있는가 — 없으면 쓰지 않는다.
2. 추적하는 계약이 문서에 있는가 (public header Doxygen · invariants.md 의 규칙 ID · controllers.md) — 없으면 고정하지 말고 빠진 계약을 보고하거나 묻는다.
3. 타입 · `static_assert` · 경계의 런타임 계약 · sanitizer 로 걸 수 있는가 — 있으면 그쪽이 먼저다.
4. 기대값이 spec · 닫힌 식 · 독립 reference 에서 왔는가 — 코드를 돌린 출력이면 단언이 아니다.
5. 동작을 보존하는 refactor 에 깨지는가 (기본값 · 상수 · struct layout · 문자열 · 내부 호출 순서 · 중간값) — 깨지면 구조를 고정한 것이므로 쓰지 않는다. 값이나 layout 이 곧 계약이면 예외다.

기존 단언을 고치거나 지워야 할 것 같으면 PROC-6 이다 — 착수 전에 [AGENTS.md](../../AGENTS.md) §6 의 E-6 으로 보고한다.
