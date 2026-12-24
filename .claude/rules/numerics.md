---
paths:
  - "rtc_controllers/include/**/*.hpp"
  - "rtc_controllers/src/**/*.cpp"
  - "rtc_tsid/include/**/*.hpp"
  - "rtc_tsid/src/**/*.cpp"
  - "rtc_mpc/include/**/*.hpp"
  - "rtc_mpc/src/**/*.cpp"
  - "**/rtc_controllers/include/**/*.hpp"
  - "**/rtc_controllers/src/**/*.cpp"
  - "**/rtc_tsid/include/**/*.hpp"
  - "**/rtc_tsid/src/**/*.cpp"
  - "**/rtc_mpc/include/**/*.hpp"
  - "**/rtc_mpc/src/**/*.cpp"
---

# 수치 규칙 (NUM) — solver · 제어 법칙 · 궤적 코드

원본은 [invariants.md](../../agent_docs/invariants.md) 의 NUM 표다 — 이 파일은 그 투영이고, 문구가 다르면 원본이 맞다. 위반이 필요하면 착수 전 `[CONCERN]` (AGENTS.md §6).

- **NUM-1** 특이점 근처는 damped pseudoinverse 다. 램프의 양 끝단 (λ_max · σ₀) 이 **로더와 값을 쓰는 지점 양쪽**에서 하한을 받는다
- **NUM-2** 모든 trajectory generator 는 `dt` near-zero 를 가드한다
- **NUM-3** quaternion 은 매 곱 뒤 정규화한다
- **NUM-4** 속도 파라미터는 비유한 값이면 **거부**하고 유한 값만 하한한다 — YAML 과 `ros2 param` 양쪽
- **NUM-5** 폐쇄 체인 사영은 seed 증분을 제한하고, residual 로 조립 분기를 판정하지 않는다
- **NUM-6 · 6a · 6b** 음이 아닌 게인은 `rtc::FloorNonNegativeGain` 을 로더 (키 유무 무관, `if (!cfg)` 경로 포함) 와 사용 지점에서 받는다. 파생 가드는 floor **뒤**, configure 에만 둔다
- **NUM-7** 크기 비교 (`x <= 0`) 와 분해 · solver 의 성공 상태는 유한성 판정이 아니다 — 분해 전 입력과 **발행 직전 값**에 `allFinite()` 를 걸고, 실패는 그 경로가 이미 가진 invalid / hold-last 로 돌린다

같이 걸리는 것 ([conventions.md](../../agent_docs/conventions.md) §Code Conventions): RT 경로의 `-(A*B)` 는 heap 임시를 만든다. `acos` · `sqrt` · 나눗셈은 정의역을 가드한다. 수식 변수는 paper notation 이고 그 수식을 소유한 헤더가 기호를 정의한다.

RT 경로 여부와 금지 목록은 [rt-path.md](rt-path.md) 가 따로 구속한다.
