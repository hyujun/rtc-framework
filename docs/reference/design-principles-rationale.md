# Design Principles — 근거 · 판정 사례

> **이 문서는 헌법이 아니다.** 설계 원칙의 **규범** 은 [agent_docs/design-principles.md](../../agent_docs/design-principles.md) 가 갖는다 (P1~P5 의 정의도 거기다). 여기는 각 원칙의 근거와 판정의 결론만 둔다. 둘이 어긋나면 agent_docs 쪽이 옳다. 본문의 클래스명·파일 위치는 기록 시점의 것이다.

## Boundary Rules (`rtc_*` vs integration packages)

규범: [design-principles.md](../../agent_docs/design-principles.md) §Boundary Rules

**ARCH-7 hook 의 근거 (#213)** — 문서의 "금지" 만으로는 `add_executable` 타깃이 아무 신호 없이 축적됐다.

## Controller-YAML Topics Are Controller-Owned (Phase 4 → issue #138)

규범: [design-principles.md](../../agent_docs/design-principles.md) §Controller-YAML Topics Are Controller-Owned

- **controller-owned 인 근거** — These carry external GUI / BT / planner traffic whose schema or QoS may differ per controller.

## `rtc_controllers` Controllers Are Pure Control Algorithms

규범: [design-principles.md](../../agent_docs/design-principles.md) §`rtc_controllers` Controllers Are Pure Control Algorithms

### 금지되지 않는 것

- **`rtc_base` 의존을 허용한 결정** — 코어의 **인자**는 프레임워크-중립 타입이지만, `rtc_base` 까지 끊는 "강" 안은 채택하지 않았다 (issue #236 D-A).

### 코어의 형태

- **법칙이 궤적 생성기를 소유하지 않는 근거** — 바인딩마다 한 법칙에 붙이는 궤적 수가 달라, 궤적을 멤버로 든 법칙은 그 구성을 표현할 수 없다.
- **게인 위치 판정의 사례** — CLIK 은 게인을 사영 *뒤에* 곱하고 나머지는 *앞에* 곱한다. 대수적으로 같지만 비트는 다르다 (probe 실측) — 같은 코어에 넣는 것은 비-inert 변경이다.
- **Params 중첩 판정의 사례** — `ik_kp_*` 의 기본은 의도적으로 `TaskVelParams` 와 달라 중첩하지 않는다 (D-S5b). 태스크 어드미턴스의 속도항은 CLIK 과 같은 법칙이라 `task/task_vel_law.hpp` 를 재사용한다 (`test_admittance_task_vel_reuse.cpp`).

### 부가 입력은 인자로 받는다

**setter 로 주입하는 근거** — 전송 계층(누가 센서를 읽어 넣어주는가)은 컨트롤러 밖의 관심사다.

### 완료 상태의 검증 기준

**완료형을 바인딩 계층에 한정하는 근거** — `rtc_tsid` task 들은 속도 오차 정의부터 달라 (Jlog6 정확 미분 대 `ν_d − ν`) `ComputeTaskAcceleration` 으로의 수렴이 inert 리팩터가 아니다. 수렴의 결정 로그는 issue #236 과 각 법칙 헤더의 "Extraction note" 에 있다.

**순수 알고리즘 규칙의 근거**: (a) 단위 테스트가 ROS 컨텍스트 없이 성립하고, (b) 같은 법칙을 sim / 실기 / 오프라인 재생이 배선만 갈아 재사용하며, (c) 배선 결정이 robot bringup 한 곳에 모인다. 상속 금지는 (d) 프레임워크 글루가 컨트롤러마다 복제되고 그 복제본의 검증 공백에서 결함이 반복됐기 때문이다 (#206).

## Backend / Controller Layering

규범: [design-principles.md](../../agent_docs/design-principles.md) §Backend / Controller Layering

- **Backend 가 모든 stride slot 을 zero-fill 하는 근거** — logging / digital_twin / replay tools see a single SSoT for HW state and a backend swap does not silently change consumer semantics.
- **Controller 출력이 actuation quantity 에서 멈추는 근거** — 컨트롤러가 모터별 전기 모델을 갖지 않아야 같은 컨트롤러가 토크 모드 sim 과 전류 모드 실기를 그대로 구동한다.

## 게이트에 접을 것인가 — fold 는 방향이 두 개다

규범: [design-principles.md](../../agent_docs/design-principles.md) §게이트에 접을 것인가 — fold 는 방향이 두 개다

hole 항은 `IsDeviceReadable` 에 접었고 (#284), q̇ 구멍은 q 만 읽는 다수에게 과잉거부라 접지 않았다 (#446).

## 배치를 정하는 것이 예산이 아니라 좌표계일 수 있다

규범: [design-principles.md](../../agent_docs/design-principles.md) §배치를 정하는 것이 예산이 아니라 좌표계일 수 있다

**좌표계가 배치를 정한 사례** — momentum observer: `ReducedDynamicsProvider` 에 Coriolis 축약 경로가 없어, 폐쇄 체인 위에서는 축약 M·g 와 open-chain C 가 섞인다.
