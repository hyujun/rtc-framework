# Invariants — 근거·실측·이력

> **이 문서는 헌법이 아니다.** 규범은 [agent_docs/invariants.md](../../agent_docs/invariants.md) 가 갖고, 여기는 그 규칙이 *왜* 생겼는지와 실측의 결론만 둔다. 둘이 어긋나면 invariants.md 가 옳다. 수치는 **기록 시점의 것**이다.

## 문서 구조가 지금 모양인 이유

- **ARCH 탐지 패턴은 hook 이 SSoT** — 문서에 둔 패턴 사본은 hook 보다 낡은 스코프로 조용히 썩었다 (#213).
- **RT 탐지는 hook 이 구현하지 않는다** — hook 은 파일 단위로만 보므로 blocking gate 로 만들면 `on_configure` 의 정당한 `push_back` 을 막는다.
- **detect 패턴은 표 셀이 아니라 fenced 블록에** — 표 셀의 `\|` 는 ERE 에서 리터럴 파이프라 무출력이 "위반 없음" 과 구분되지 않는다 (#213).
- **빈 alternation 금지** — 에이전트 샌드박스의 `grep` 은 ugrep 이고 거기서는 hard error 다.
- **Escalation 표의 SSoT 는 한 곳** — 인라인 복제 구조는 실제 drift 를 냈다.
- **RT-7 은퇴** — assertion 무결성은 timing-safety 가 아니라 process 규칙이다 (PROC-6).

## RT Path

### RT-3 · RT-9 · RT-10 의 이유

- **RT-3** — rosout / network 의 blocking I/O 가 tick 주파수만큼 반복돼 큰 지터가 된다.
- **RT-9** — `get_lifecycle_state()` 는 내부 state machine 동기화를 타며, ros2_control jazzy 문서가 real-time safe 가 아니라고 명시한다.
- **RT-10** — `notify_one/all` 은 내부 mutex 를 잡고 thread 를 깨우고 (우선순위 역전 + 비결정 latency), `wait` 은 mutex lock 을 보유한다 (RT-4).

### RT pub/sub primitive 선택의 근거

- `RealtimeBuffer` / `RealtimeThreadSafeBox` 는 ctor heap alloc 이 있어 `SeqLock<T>` 보다 못하고, `std::atomic<std::shared_ptr<T>>` 는 내부 spinlock 이라 wait-free 가 아니다.
- 기존 SPSC + publish_thread 를 교체하지 않는 이유: drain 분리 · offload · session log 통합 이점을 잃는다.

### 알려진 RT-1 위반의 실측

- **1 — actuator lane 의 DDS publish (#222).** 할당은 DDS 구현 안에서 일어나고 QoS 와 무관해 백엔드가 피할 수 없다. 비-RT 레인으로 옮기면 작은 할당 대신 밀리초급 스케줄링 지연을 얻으므로 수용했다. 기존 alloc 게이트는 C 라이브러리의 `malloc` 을 원리적으로 못 본다 (측정 방법: #222).
- **2 — ONNX Runtime `Run()` (조건부 수용).** CPU EP 에는 할당 없는 Run 이 없다 (IoBinding 무관). heap 정책 (`rt_heap.hpp`) 의 대가는 RSS 가 최대치에 머무는 것이다. 센서 `test_demo_inference_real_model` 은 정책 파일이 없으면 skip = 미검증이고, `udp_hand_driver` 경로의 조건 2·3 은 미측정이다.
- **3 — MPC thread 의 cross-mode swap.** DemoWbc 가 light·rich factory YAML 을 둘 다 넘기므로 production 에서 도달한다. 해소 방향은 두 handler 를 configure 에서 만들어 포인터만 바꾸는 것이고, Aligator solve 자체의 할당은 미측정이다.

### Clock 예외의 승인 이력

이 예외 (E-1 승인) 는 deadline 판정을 stamp 에서 파생시키므로 wall clock 점프가 그대로 판정 오차가 된다 — 조건 ③ 은 실기에서 다시 확인한다.

## RT Host / Runtime Preconditions

SCHED_FIFO layout 의 하한은 `mpc_main` 의 60 이다 — 외부 thread 를 아래에 끼우려면 이 하한부터 확인한다 (#380).

## Architecture

- **ARCH-6 ToF snapshot 예외** — subscriber 가 매 샘플을 누적하므로 depth 1 이면 executor 가 밀릴 때 스냅샷이 유실된다 (depth 값: `ARCH-6-exempt` grep). depth 는 pub/sub 매칭과 무관해 일반 규칙은 안전하다.
- **ARCH-7 sensor 가 타깃 이름을 보는 이유** — 줄 단위로 보면 CMake 재들여쓰기가 신규 exec 로 읽힌다. 규칙 자체는 agnostic 패키지의 exec 가 exec ↔ 노드 ↔ pgrep ↔ logger 정렬을 깨기 때문이다.
- **ARCH-5** — build-dep 은 효과가 0 인데 colcon 토폴로지 엣지를 만들어 "이 디렉토리를 어디 두든 share 만 있으면 동작" 모델을 깬다 (사용자 정책).
- **`<test_depend>` 허용** — 없으면 병렬 빌드에서 설치 순서가 보장되지 않아 런타임 lookup 테스트가 flaky 해진다. data-only 라 빌드 비용은 사실상 0 이다.

## Process

| # | 이유 |
|---|------|
| PROC-5 | launch (Python) 가 노드 (C++) 보다 먼저 세션 디렉토리를 만들어 한쪽 누락이 런타임에 표면화한다 |
| PROC-6 | 회귀 은폐 방지. squash 단서가 있는 이유: squash 하면 분리한 commit 이 `main` 에서 사라진다 (#422, #423) |
| PROC-7 | publish thread 가 SeqLock 을 다시 Load 하므로 Store 생략은 stale body + fresh stamp 재발행이다 — E-STOP 중에 살아 있어 보인다 (#234) |
| PROC-8 | 같은 executor 를 두 곳에서 구동하는 것은 rclcpp 가 금지하고, 검사 대상 lane 까지 서비스되면 assertion 이 아무것도 증명하지 못한다 (#356) |
| PROC-9 | repo 를 다른 PC 로 옮겨도 평가 폴더 없이 똑같이 구동돼야 한다 (사용자 결정, #821) |

## Numerical

### 이유

- **NUM-1** — 증폭이 무한해진다. σ₀ ≤ 0 은 `AdaptiveDampingSquared` 가 λ²=0 을 상시 반환하게 만들고, 하한을 `LoadConfig` 에만 두면 `set_gains()` / ctor default 가 우회한다.
- **NUM-6** — 음의 게인은 발산 · 에너지 주입인데 영공간 사영이 task 에서 가려 fault 없이 자세가 밀린다. 게이트가 `!= 0.0` 이라 법칙에만 걸면 게이트는 열린 채 값만 0 이 된다.
- **NUM-6a** — floor 앞이면 음수 `K_pⁿ` 가 감쇠 보정을 건너뛰고 `== 0.0` 가드를 통과한다. tick 에 두면 `get_gains()` 와 `Compute()` 가 갈린다. 런타임 등가물은 출하 코드에서 도달 불가한 spec 이다 (#322).
- **NUM-6b** — 밴드 안에서는 부호가 자세 게인과 반대로 작동한다 (출하 config 에선 `d_lim` 이 유일한 방어선, #280). δ 는 clamp 로 못 고친다: NaN 은 반발항을 fault 없이 끄고, 0 clamp 는 오설정을 정상 config 로 만든다.

### NUM-7 의 실측

NaN 가드의 실패는 모두 **유한해 보이거나 `valid=true` 인 출력**으로 나타났다 (#316): `<= 0` 비교는 NaN 가중치를 통과시키고 (`ComputeVirtualTcp`), `std::max`/`std::min` 박스 조립은 비유한 관절 한계를 `v_limit` 로 세탁해 출구의 `allFinite()` 도 못 잡는다 (`ClikReferenceGenerator::Init`). 반대로 게이트가 과대 엄격해 잠긴 joint (`q_min == q_max`) 를 거부하면 로봇이 아예 안 뜬다.

### NUM floor 규약의 근거

- **손수 `std::max` 금지** — 세탁된 값은 σ₀ 셸을 전 자세에서 끄고, 기존 `nan_inf` SAFE_STOP 을 지운다.
- **법칙 안에 floor 를 넣지 않는 이유** — λ² ≤ λ_max² 성질이 하한 아래에서 거짓이 된다 (감지기: `TaskDynamics.AdaptiveDampingDoesNotFloorItsOwnArgument`, #301).

### NUM-5 의 실측 (issue #248, PR #249 리뷰)

- 점 구속 loop 의 분기는 residual 이 아니라 seed 에서 해까지의 경로가 정한다. 5-loop hand (proto_1b) 의 이탈 임계는 seed 증분 0.087~0.12 rad 였다.
- **`acceptable` 술어 (#250)** — URDF 좌표 불일치의 residual floor (≤1 µm) 는 strict 를 통과할 수 없어, strict 로 판정하면 continuation 이 첫 sub-step 에서 끊긴다. 분기 간 거리는 rad 단위라 µm floor 는 안전하다.
- **완화를 미발동 tick 에도 태우면** 재구성 왕복의 1 ulp 때문에 serial 등가 (구속 없는 모델 = 개방 체인 FK) 가 근사로 격하된다.
- λ 상향은 band-aid 다 — λ=1e-2 는 이탈을 막지만 λ=0.1 은 과감쇠로 오답을 내 마진이 좁다.

## False-positive 처리

차단형 sensor 에 "false-positive 이니 코드는 그대로" 가 통하지 않는 이유: 차단하는 gate 는 통과 watermark 를 전진시키지 않아 같은 줄에 다음 turn 도 막힌다.
