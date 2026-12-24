# Conventions — 근거

> **이 문서는 헌법이 아니다.** 스타일·도메인·커밋 규약의 **규범** 은 [agent_docs/conventions.md](../../agent_docs/conventions.md) 가 갖고, 여기는 그 규약의 근거만 둔다. 둘이 어긋나면 agent_docs 쪽이 옳다.

## Code Conventions

규범: [conventions.md](../../agent_docs/conventions.md) §Code Conventions

- **Method split 을 consumer 이름으로 하는 근거** — stage 명은 method 가 왜 존재하는지를 감춘다. 공유 helper 로 빼지 않는 것은 공유 추출이 ordering drift 를 부르고 그 비용이 중복 write 보다 크기 때문이다. 실례: `demo_joint_controller.hpp` 의 `WriteJointCommand` 주석.
- **Tier 0 예외의 근거** — executor 에 넘길 callback group 은 on_cleanup→on_configure 사이클에서 같은 객체여야 한다. 사례: `UdpHandNode` (#345).
- **uncrustify 금지의 근거** — 그 스타일이 clang-format Google base 와 영구 충돌한다. `set(ament_cmake_uncrustify_FOUND TRUE)` 스킵 트릭은 작동하지 않는다 — 대응은 `rtc_controller_interface/CMakeLists.txt` 의 NOTE 주석. 떼낸 직후에는 `build/<pkg>/test_results` 에 옛 uncrustify 결과가 남을 수 있다.
- **Include grouping** — `#ifdef ... #endif` 사이에 낀 include 는 clang-format 이 grouping 하지 못한다.

## Controller-owned CSV logging (`logs:` schema)

규범: [conventions.md](../../agent_docs/conventions.md) §Controller-owned CSV logging

- **`topic` (옵션, 현재 unused)** — 향후 `rtc_msgs/*Log` 를 DDS 로 publish 하는 옵션을 위해 예약. Q-MSG-1(a) lock 으로 현재는 schema-only POD→SPSC→CSV.
- **Push site 를 `Compute()` 로 제한하는 근거 (Q-ACTIVITY-GATING)** — inactive controller 의 CSV 에 row 가 쌓이는 것을 막는다.

## Documentation Requirements

규범: [conventions.md](../../agent_docs/conventions.md) §Documentation Requirements

- **서비스·메시지 계약 축 분리의 근거** — 한 서비스는 최대 네 곳 (`.srv`/`.msg` · 구현 `.cpp` 헤더 주석 · `rtc_msgs/README.md` · 소비 패키지 README) 에서 설명될 수 있고, 실제로 같은 산술이 네 곳에 복제됐다 (#288).

## Commit Message Conventions

규범: [conventions.md](../../agent_docs/conventions.md) §Commit Message Conventions

- **subject 의 50 자는 `type(scope): ` 뒤부터 센다** — `main` 의 관행이 그렇다.
- **issue 참조에 closing keyword 를 쓰지 않는다** — 이 저장소의 이슈는 merge 뒤 정리 · 결과 코멘트까지 Done 기준에 넣는 경우가 많아, keyword 가 merge 순간 이슈를 닫으면 남은 일이 추적에서 빠진다. 줄을 넘겨 이어진 keyword 도, project item 을 Done 으로 옮기는 것도 이슈를 닫는다 (#716, #822, #791).
- **Merge method** — no-ff merge commit 은 PR 단위와 브랜치 커밋 본문 (PROC-6 근거 같은 감사 기록) 을 `main` 에 남긴다. squash 는 커밋 본문을 PR 본문으로 덮어쓴다.
