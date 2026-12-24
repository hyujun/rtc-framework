# Anti-Patterns — 사례집

> **이 문서는 헌법이 아니다.** 재발 패턴의 **규범**은 [agent_docs/invariants.md](../../agent_docs/invariants.md) 가 갖고 (invariant 행 또는 §Anti-pattern 규범 표), 둘이 어긋나면 invariants.md 가 옳다. 여기는 증상과 탐지 단서만 둔다. **AP ID 의 정의는 이 문서의 헤더와 아래 흡수 표의 행**이며 (validate_docs.py D11), ID 는 재사용하지 않는다.

## 흡수 · 결번

본문이 규범 행과 같아 남길 사례가 없는 ID 는 그 행으로 흡수했다 (ID 는 이력 참조용으로 유지).

| ID | 흡수처 |
|---|---|
| AP-RT-2 | invariants.md RT-6 행 (quaternion 선형 보간) |
| AP-RT-3 | invariants.md RT-5 행 (Eigen expression 의 타입 추론) |
| AP-RT-4 | invariants.md RT-4 행 (RT 경로의 mutex) |
| AP-RT-5 | AP-RT-1 · invariants.md RT-3 세부 스펙 (throttle 없이 tick 마다 반복되는 로그) |
| AP-ARCH-1 | invariants.md ARCH-1 행 — 탐지와 오탐 제외 이유는 verify-changes.sh Phase 0 주석 |
| AP-ARCH-2 | invariants.md ARCH-3 행 (interface 없는 두 번째 구현) |
| AP-ARCH-3 | invariants.md ARCH-4 행 — 대상 integration 패키지 집합 도출은 verify-changes.sh Phase 0 |
| AP-ARCH-5 | invariants.md ARCH-6 행과 ARCH-6 세부 스펙 (QoS depth 1) |
| AP-PROC-2 | invariants.md PROC-1 행 (코드 변경 시 YAML · README · CMake 동기화) |
| AP-PROC-3 | AP-DOC-1 (숫자 하드코딩 후 drift) |
| AP-PROC-4 | invariants.md PROC-6 행 (test assertion 약화) |
| AP-CTRL-3 | invariants.md NUM-4 행 (trajectory speed 0 클램프) — 1/v 가 INF 가 되어 crash 가 아니라 trajectory hang 으로 나타난다 |

> **결번**: AP-RTT-3 · AP-RTT-4 · AP-CTRL-2 · AP-CTRL-4 (은퇴 사유 미기록) · **AP-PROC-10** (은퇴 — 판독 대상이던 C++ 빌드·테스트 CI 가 제거됐다). AP-RTT-5 는 AP-THREAD-1 로 재분류됐다.

## RT Safety

### AP-RT-1: 정기 tick에서 `RCLCPP_*` 직접 호출 ([invariants.md](../../agent_docs/invariants.md) RT-3 위반)

- 규칙 · 탐지: invariants.md RT-3 행 · RT-3 세부 스펙 · `detect id=RT-3`
- 증상: rosout queue 가 차면 RT overrun → E-STOP. rate 가 높을수록 빨리 폭주한다 (throttle 없는 반복 = 구 AP-RT-5)

### AP-RT-6: torn-read snapshot

- 규범: invariants.md §Anti-pattern 규범 AP-RT-6 행
- 증상: 두 세대의 필드가 섞인 값 (보호 없는 multi-field `memcpy` 중 writer 개입)

### AP-RT-7: RT path 에서 `std::condition_variable` notify/wait ([invariants.md](../../agent_docs/invariants.md) RT-10 위반)

- 규범 · 대안: invariants.md RT-10 행. 탐지: `detect id=RT-10`
- 증상: 우선순위 역전 + 비결정 wake latency
- 대안의 in-tree 예: `nrt_publish_eventfd_` (eventfd), `UdpHandController` 의 `event_pending_` (self-clocked flag)

### AP-RT-8: RT tick 에서 `std::string` 을 값으로 반환하는 접근자 호출 ([invariants.md](../../agent_docs/invariants.md) §Anti-pattern 규범 AP-RT-8 — RT-1 의 할당이 SSO 뒤에 숨는 형태)

- 증상: 없다 — 이름이 SSO 임계 (libstdc++ 15 자) 를 넘는 날 RT tick 이 할당하기 시작하고, 바뀐 것은 YAML 의 device group 이름뿐이다
- 탐지: RT tick 본문의 `Get*DeviceName()` grep (`std::string` 값 반환 접근자 일반)

### AP-RTT-1: `realtime_tools` primitive 도입 시 예방 규칙 (dedicated thread / ctor heap / drop 추적)

- 규범: invariants.md §Anti-pattern 규범 AP-RTT-1 행 (선택 기준: §RT pub/sub primitive catalog)
- 탐지: `RealtimePublisher` 는 instance 당 thread 하나를 만든다 — `ps -eLf` 의 thread 수가 `SystemThreadConfigs` 를 넘는지

### AP-RTT-2: 외부 라이브러리 thread 의 priority / affinity 가 thread_config.hpp 와 불일치

- 규범: invariants.md §RT Host / Runtime Preconditions 의 외부 라이브러리 thread 불릿 (RT-HOST-2/3). 실제 소비자는 DDS thread (#163/#164)
- 탐지: `verify_rt_runtime.sh` 에서 `SCHED_OTHER` thread 가 RT core 에 매핑돼 보인다

### AP-THREAD-1: `ThreadConfig::cpu_core` 를 kernel logical CPU id 로 가정

- 규범: invariants.md §Anti-pattern 규범 AP-THREAD-1 행
- 증상: SMT-on 시스템에서 RT thread 들이 같은 P-core 의 두 hyperthread 에 핀돼 우선순위 우위가 무력화된다
- 탐지: `detect id=AP-THREAD-slot-mapping`. 이 detect id 는 validate_docs.py D7 이 검증하므로 이름을 바꾸지 않는다 (GRUB 쪽 같은 축: #152)

## Design / Architecture

### AP-ARCH-4: Device boundary 누설 (대응 invariant 없음 — device group 경계는 표로 규정되지 않았다)

- 규범: invariants.md §Anti-pattern 규범 AP-ARCH-4 행
- 증상: Hand/ToF state 와 arm state 가 서로 새어 GUI 혼선 · digital twin 오표시
- 탐지: device group 별 publisher 분리와 `SetDeviceTarget(device_idx)` 호출자의 인덱스 정합

## Process / Drift

### AP-PROC-1: "✅ complete" 주장 후 실제 미완료

- 규범: invariants.md §Anti-pattern 규범 AP-PROC-1 행
- 증상: 문서는 complete 인데 코드는 일부만 마이그레이션됐다

### AP-PROC-5: ROS 2 Jazzy 파라미터 타입·launch 호환

- 규범: invariants.md §Anti-pattern 규범 AP-PROC-5 행
- 증상: `ParameterUninitializedException`, CycloneDDS domain 실패

### AP-PROC-11: launch 의 LifecycleNode namespace

- 규범: invariants.md §Anti-pattern 규범 AP-PROC-10 행
- 증상: Jazzy 가 `namespace='/'` 를 거부한다

### AP-PROC-6: BT coordinator 등록 누락

- 규범: invariants.md §Anti-pattern 규범 AP-PROC-6 행
- 증상: 런타임 BT 노드 not found · validation fail
- 탐지: 프로덕션 코드의 `registerNodeType` 호출이 `bt_node_registration.cpp` 밖에 있는지

### AP-PROC-7: **추가** 변경에서 "회귀 0 fail" 을 커버리지로 읽기

- 규범: invariants.md §Anti-pattern 규범 AP-PROC-7 행
- 증상: 추가한 것을 아무 테스트도 실행하지 않아 전부 green — per-X 스위트가 대상 목록을 손으로 나열한다 (#469)
- 탐지: 추가한 이름으로 `grep -rn`
- 형제와의 등가성 테스트는 신규가 형제의 사본인 동안만 성립한다 — 갈라지는 시점을 테스트 안에 적는다

### AP-PROC-8: 컨트롤러 픽스처가 `on_activate` 없이 target 을 넣는다

- 규범: invariants.md §Anti-pattern 규범 AP-PROC-8 행
- 증상: target 을 넣어도 팔이 안 움직이는데 green — 두 컨트롤러 비교 테스트는 둘 다 정지한 채 같다. Inactive 중의 target 은 활성 세대 게이트가 버린다 (#196, #469)
- 탐지: 픽스처 bring-up 에 `on_activate` 가 있는지
- `on_activate` 를 넣은 뒤 mutation 으로 target 경로가 실제로 살아났는지 확인한다

### AP-PROC-9: configure-time 검증을 그 값이 아직 없는 pass 에 둔다

- 규범: invariants.md §Anti-pattern 규범 AP-PROC-9 행
- 증상: 잘못된 config 가 통과하고 테스트는 green — device 파생 밴드가 없는 Pass 1 에서는 loader 의 ±2π placeholder 만 검사한다. 반대로 Pass 2 의 throw 는 CM 의 try/catch 밖이라 lifecycle FAILURE 가 아니라 configure 경로를 탈출한다 (#473, #483)
- 탐지: CM 순서대로 태워 `on_configure` 의 거부를 단언하는 테스트가 있는지. 예: `ComplianceMarginGate`
- 거부를 정상 config 와 쌍으로 단언하는 이유: 같은 try 블록의 다른 실패도 똑같이 FAILURE 다
- 검증을 옮긴 뒤 게이트를 무력화하면 red 가 나는지 mutation 으로 확인한다

## Controller-Specific

### AP-CTRL-1: Mid-tick gains branch 불일치

- 규범: invariants.md §Anti-pattern 규범 AP-CTRL-1 행
- 증상: parameter callback 이 `Compute()` 중간에 끼어들어 절반만 갱신된 게인 · flag 로 분기한다. 표준형: `gains_lock_.Load()` 한 번

### AP-CTRL-5: Joint reorder / device index off-by-one

- 규범: invariants.md §Anti-pattern 규범 AP-CTRL-5 행
- 증상: 잘못된 joint 에 명령, wrist_3_joint zero command, hand→arm state leak (URDF 순서 ≠ ros2_control 순서, `TopicConfig::groups` 삽입 순서 가정)
- 탐지: reorder map 초기화의 identity fallback, `device_states_` 인덱싱의 순서 기준

### AP-NUM-1: residual 로 폐쇄 체인 조립 분기를 판정 ([invariants.md](../../agent_docs/invariants.md) NUM-5 위반)

- 규범: invariants.md NUM-5 세부 스펙. 실측: [invariants-rationale.md](invariants-rationale.md) §NUM-5 의 실측
- 증상: passive joint 가 ~180° 뒤집히거나 여러 바퀴 감겼는데 `converged=true`, `‖φ‖≈1e-8` (#248)
- 발동 경로: 한 호출에서 seed 가 크게 움직일 때 — cold start, 빠른 동작, 메시지 유실
- 탐지: 미세 continuation 기준해와 형상을 대조한다. `grep -rn "ProjectPassiveToConstraint" --include=*.cpp` 로 continuation 없는 직접 호출을 찾는다

## 문서 drift

### AP-DOC-1: 패키지 수·테스트 수·상수값·commit SHA·시점 의존 status 박제

- 규범: invariants.md §Anti-pattern 규범 AP-DOC-1 행
- 증상: 코드가 바뀌면 문서가 거짓이 된다 — "현 baseline 0건", "Phase X ✅ 완료", "상수 45개", commit SHA 근거
- 값이 아닌 사본도 같이 썩는다: 규칙 목록 사본에서 RT · ARCH 규칙이 빠졌고 (#229), hook 동작 서술 사본은 SSoT 지목이 순환했다 (#527). "hook 이 이 목록과 같은 것을 한다" 는 등가 주장은 게이트의 공백을 가린다

### AP-DOC-2: 판단의 *근거*를 두 번째 위치에 복사한다 (주석 포함)

- 규범: invariants.md §Anti-pattern 규범 AP-DOC-2 행
- 증상: 근거의 사본이 틀릴 때 같이 틀리고, 근거에는 검증기가 없어 조용히 남는다 — 세 곳이 똑같이 틀린 근거를 적었고 (#469), 규칙 하나가 바뀌자 다섯 곳을 고쳤다 (#742)
- 탐지: 판단의 핵심 명사로 repo 를 grep 한다
- wire 계약에 같은 처방을 편 것: [conventions.md](../../agent_docs/conventions.md#documentation-requirements) 의 서비스·메시지 계약의 소유자
