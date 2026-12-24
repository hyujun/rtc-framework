# Controllers — 결정의 근거

> **이 문서는 헌법이 아니다.** 규범은 [agent_docs/controllers.md](../../agent_docs/controllers.md) 가 갖고, 사용법은 [docs/controllers.md](../controllers.md) 가 갖는다. 여기는 컨트롤러 구조가 *왜* 지금 모양인지만 둔다. 둘이 어긋나면 agent_docs 가 옳다. 수치·이름은 **기록 시점의 것**이라 인용 전에 다시 잰다.

## 알고리즘 코어 추출의 결정 (#236)

- **D-Q1 P 컨트롤러 은퇴** — 관절 PD 를 `kd = 0` 으로 쓰면 같다.
- **D-Q2 Λ/τ/Nᵀ 흡수** — λ 규약을 compliance-conventions.md §6.5 로 통일하려고 비-bit-identical 이관을 받아들였다 (허용 오차는 `differential_ik.hpp` 헤더).
- **게인 단위가 법칙마다 다르다** — CLIK 은 속도형 `[1/s]`, OSC 는 가속도형 `[1/s²]`, impedance 는 힘형(Λ 배 차이). 합치지 않는다.

## 바인딩 구조 근거

### 팔 끝 frame 과 재정렬 함정

- `urdf.tip_link` 가 풀리지 않으면 `on_configure` 를 거부한다 — 그대로 돌면 팔 끝이 아닌 pose 가 유효로 표시된다. 이름이 모델 frame 이기만 하면 통과하므로 팔 끝이 아닌 link 는 못 잡는다.
- 재정렬 규칙은 agent_docs/controllers.md §Joint order & submodel selection 이다. `ν = J·q̇` 의 `q̇` 재정렬을 빠뜨리면 fault 없이 감쇠 토크만 틀린다.

### Unified arm kin&dyn

공유 타입은 `integrated_bringup::CombinedModelCache` 다 (#174). WBC 가 `SelectModel` 과 cache Init 을 분리 호출하는 것은 contact frame id 파싱이 선택된 모델을 요구하기 때문이다.

### DemoWbcController 의 Kinematic / Dynamic 분리

- 두 QP 는 같은 reference 를 독립 소비한다 (decision 5).
- deformation guard 는 강체만 다루는 현재 범위라 꺼 둔다.

## DemoComplianceController 근거

사본인 이유와 상속·추출을 기각한 근거는 `demo_compliance_controller.hpp` 배너에 있다.

- **렌치 소스는 hand 레인의 pull 추정치이고 한 tick 뒤에 발행된다** — 추정기가 같은 tick 의 grasp 판정을 필요로 한다. lag 는 필터 시상수 대비 무시할 만하고 어떤 토픽 소스보다 신선하다.
- **X_d 재시드는 x̃ 도 함께 붕괴** (D-A15) — 남기면 두 번 더해져 pose 계단이 된다. 프레임 종류가 바뀌면 wrench 샘플도 버린다 — apply point 가 다른 프레임의 것이라 레버암 오차가 생기고 `K_p^a_rot=0` 이라 안 돌아온다.
- **램프 재무장 트리거는 "쓸 수 있는 wrench 가 생긴 rising edge"** (#497) 다. BIAS_CALIBRATING 재진입 트리거는 `bias_calibration_samples: 0` (D-A5) 에서 도달 불가였고, 죽은 소스에서는 fault 없이 램프를 0 에 묶었다.

## DemoInferenceController 근거

계약은 agent_docs/controllers.md §컨트롤러별 계약 이다. 아래는 계약에 없는 이유만 남긴다.

- **pose 기준 frame** — ur5e_p1b 에서 정책 root 는 `base` 이고 sim world 가 곧 그 frame 이다. `base_link` 는 z 로 반바퀴 떨어져 있어, 그걸로 주면 pose 가 멀쩡해 보인 채 정책이 물체를 **반추종**한다.
- **`decimation`** — sim 이 lock-step 이라 `control_rate` 를 낮추는 대안보다 낫다 (후자는 `ControllerState::dt` 를 실제 sim-time 과 어긋나게 만든다).
- **활성화 경계** — 물체 lane 의 나이는 tick `dt` 로만 누적돼 비활성 구간이 안 실리므로 나이를 기준으로 삼을 수 없다.

## GraspController 근거

### 모드와 capability 의 두 축 (B-3, B-4b)

컨트롤러 스위칭이 re-configure 를 하지 않으므로 빌드가 모드를 보면 one-way door 가 된다. 계약은 agent_docs/controllers.md §GraspController 다.

### 런타임 전환은 quiet 일 때만

- 대안 "항상 허용 + 자동 safing" 은 RT tick 코드를 더 건드리고 재-seed 누락이 hazard 가 되어 기각했다.
- **gate 는 RT 를 멈출 수 없다** — 판정이 한 tick 뒤처진다. race closure 가 없으면 전환 첫 tick 에 명령이 접촉 전 goal 로 튄다.
- **non-force_pi tick 은 FSM 을 Reset** 한다 — 조건부면 phase 미러가 non-Idle 로 얼어 전환도 RELEASE 도 거부되는 복구 불가 상태가 된다. `grasp_command` 를 Inactive 에서 거부하는 것은 다음 활성화 첫 tick 에 발화하지 않게 하기 위해서다.

### 힘 피드백 필터

- 필터가 상류에 있어야 하는 이유는 `grasp_controller.hpp` `Update()` 주석이 갖는다.
- **가드는 공유, cutoff 는 독립** — contact_stop 은 지연이 곧 손 이동 거리인 래치이고 force_pi 는 tick 당 미분으로 slip 을 보는 서보라 대역 요구가 반대다. 가드가 없으면 2-tick 배선 스파이크만으로 접촉 판정과 grip tightening 이 발화한다 (실측).

### FSM 규칙의 이유

- **Approaching 은 스스로 실패하지 않는다** (#432) — 접촉은 시간 제한이 아니라 사건이고 힘은 늦게 들어올 수 있다. kApproaching 이 RELEASE 를 소비하지 않으면 FSM 이 영구히 남는다.
- **ForceControl → Holding 승급은 램프 완료를 요구한다** — Holding 에는 램프가 없어 일찍 승급하면 기준값이 목표 미달에서 언다 (실측). 힘이 모자라는 무른 물체는 거짓 Holding 대신 BT `grasp_timeout_ms` 로 실패한다.
- **grip tightening 은 rate** 다 — 슬립 판정이 사건이 아니라 상태라 per-tick 비율이면 grip force 가 `control_rate` 의 함수가 된다. 이 분기에서 integrator 동결을 풀면 `ApplyDeformationGuard` 와 매 tick 교착한다 (실측).
