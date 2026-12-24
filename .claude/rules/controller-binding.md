---
paths:
  - "integrated_bringup/include/integrated_bringup/controllers/**/*.hpp"
  - "integrated_bringup/src/controllers/**/*.cpp"
  - "integrated_bringup/config/*/controllers/**/*.yaml"
  - "**/integrated_bringup/include/integrated_bringup/controllers/**/*.hpp"
  - "**/integrated_bringup/src/controllers/**/*.cpp"
  - "**/integrated_bringup/config/*/controllers/**/*.yaml"
---

# Controller 바인딩 · controller YAML

원본은 [controllers.md](../../agent_docs/controllers.md) 와 [design-principles.md](../../agent_docs/design-principles.md) 다 — 이 파일은 그 투영이다.

- **고치기 전에 그 컨트롤러의 계약을 읽는다** — controllers.md §컨트롤러별 계약 과 public 헤더의 계약 절 (Doxygen `@note` · "Contract") 은 구속 규범이고, 대부분 **깨면 조용히 틀리는** 것이다
- **바인딩은 법칙을 갖지 않는다** — 제어 법칙 · 수치 커널은 `rtc_controllers` 코어에 두고 바인딩은 호출만 한다 (design-principles.md §3계층 배치). 코어 대응물이 있는데 인라인으로 다시 쓰지 않는다
- **파생량은 컨트롤러가, raw 는 backend 가 계산한다.** 출력은 position · velocity · effort 까지다 — 전류는 내지 않는다
- **`topics:` 의 토픽은 controller-owned** 다 (`/<config_key>/<topic>`). 노드 접근은 `CreateOwnedTopics` 경로로만 쓰고, 새 `PublishRole` · 메시지는 E-11 이다
- `Name()` 과 `config_key` 는 한 네임스페이스이고 전역 유일이다
- **E-STOP 훅 · hold · SAFE_STOP 래치 · lifecycle 콜백**을 고치면 착수 전 E-8, 끝나면 security review 를 권한다
- **YAML 키 · 기본값은 public 표면**이다 — 바꾸면 `[SPRINT]` (AGENTS.md §6.5) 이고, 같은 키를 가진 다른 robot 의 YAML · 로더 default · README 를 함께 맞춘다. 게인 하한 · 유한성은 [numerics.md](numerics.md) (NUM)

`Compute()` 이하는 RT 경로다 — [rt-path.md](rt-path.md).
