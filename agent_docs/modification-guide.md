# Modification Guide

수정·추가 작업의 **게이트** 다 — 어떤 게이트를 지나고 무엇이 성립해야 완료인가. 단계별 절차는 [agent_docs/procedures/modification.md](procedures/modification.md) 가 같은 절 이름으로 갖는다.

## 검증과 실패 대응

단계와 "커밋 전에 직접 돌려야 하는 것" 은 [AGENTS.md](../AGENTS.md) §4 가 갖는다. 여기에는 판정만 둔다.

- **`--tests` 없이 빌드한 패키지의 `colcon test` 는 테스트 0개를 통과로 보고한다** — 통과로 읽지 않는다.
- **빌드가 실패하면 에러 메시지를 먼저 기록한다.** 원인을 파악하기 전에 재시도하지 않는다.
- **테스트가 실패하면 새 코드를 고친다.** assertion 쪽을 손대야 할 것 같으면 착수 전 PROC-6 을 편다.
- Claude Code 의 Stop hook 은 기계 판정 가능한 부분만 차단한다 (범위: hook 헤더). **차단은 리포트 대응으로만 푼다** — 대응 없이 다시 끝낸 turn 은 통과돼도 미검증이며 보고에 적는다.

## Sprint Contract & Spec (착수 전 성공 기준)

언제 협상하고 무엇이 면제인지는 [AGENTS.md](../AGENTS.md) §6.5 가, 포맷은 여기가 갖는다:

```
[SPRINT] <task 한 줄 요약>
Done when:
  - <검증 가능 기준 1>
  - <검증 가능 기준 2>
Out of scope: <명시적으로 하지 않을 것 — drift 방지>
```

- 기준은 **객관 검증 가능** 해야 한다 ("test_X 통과", "grep 0건"). "깔끔하다" · "잘 작동한다" 는 기준이 아니다. task 종료 보고 ([AGENTS.md](../AGENTS.md) §11) 에서 항목별 충족 여부를 체크한다.
- **Spec-driven** (AGENTS.md §6.5 가 정한 신규 구성요소 추가): Sprint Contract = spec. 구현 전 private plan 파일에 *왜 필요한가 · API surface · 검토한 alternatives* 를 적는다. 같은 파일이 progress 와 handoff 도 누적하므로 `## Spec` / `## Progress` / `## Handoff` 로 구분한다 (저장 위치는 각 도구의 문서, [handoff.md](handoff.md) §5).

## Adding a New Controller

새 컨트롤러는 **코어 (법칙) + 바인딩 (프레임워크 계약)** 둘로 나눠 쓰며, 한 클래스로 쓰지 않는다 ([design-principles.md](design-principles.md) §`rtc_controllers` Controllers Are Pure Control Algorithms). 옛 커밋의 상속 어댑터를 템플릿으로 삼지 않는다 — 복사할 출발점은 integration 패키지의 바인딩이다.

- **코어** — `rtc_controllers/include/rtc_controllers/<family>/` 에 법칙만, 그 옆에 `Params` POD + `ParseXxxParams` (design-principles.md §코어의 형태).
- **바인딩** — integration 패키지에서 `RTControllerInterface` 를 상속하고 코어를 멤버로 소유한다. `Compute()` · `SetDeviceTarget()` · `Name()` 은 `noexcept`. 무엇을 읽고 무엇을 스스로 계산하는지는 design-principles.md §Backend / Controller Layering.
- **`Name()` 은 전역 유일해야 한다** — `Name()` 과 `config_key` 는 하나의 lookup 네임스페이스라 겹치면 bring-up 전체가 거부된다. 한 클래스를 두 `config_key` 로 등록할 수 없다.
- **Runtime gains** — 바인딩의 LifecycleNode parameter 로 노출한다 (`DeclareGainParameters()` + on-set callback). one-shot 이벤트는 srv 를 상대 이름으로 advertise 한다. 코어는 파라미터 채널을 갖지 않는다 ([controllers.md](controllers.md) §Gains).
- **Gains struct 는 trivially copyable** 이어야 한다 (`rtc::SeqLock<Gains>`). RT path 는 method entry 에서 한 번 `Load()` 한다.
- **게인 하한은 로더와 tick 양쪽에 건다** — 바인딩 `Compute()` 가 코어 파서와 같은 floor helper 를 한 번 더 부른다 ([invariants.md](invariants.md) §NUM floor 규약). 그 패키지 테스트에 "tick 에서 floor 된다" 케이스를 넣되, σ₀ 는 랭크 결손 자세에서 판정한다 (잘 조건화된 자세에서는 공허하다).
- **YAML** — production 은 바인딩과 같은 패키지의 `config/<robot>/controllers/` 다 (`rtc_controllers/examples/` 에 추가하지 않는다). `topics:` 섹션을 반드시 포함한다. 유효한 `role:` 문자열은 [rtc_controller_interface/README.md](../rtc_controller_interface/README.md) §구독 역할 · §퍼블리시 역할 이 SSoT 다 — 추측하지 말고 표를 본다 (없는 문자열은 configure 실패).
- **토픽을 소유하는 바인딩** 은 lifecycle 훅과 `PublishNonRtSnapshot` 을 override 하고 `owned_topics` 헬퍼에 위임한다. **`on_activate` override 는 base 를 반드시 호출한다** (base 가 activation generation 증분과 target 초기화 reset 을 한다 — 누락하면 stale target 이 재활성화 첫 tick 에 적용된다; 호출 순서는 [rtc_controller_interface README](../rtc_controller_interface/README.md#lifecycle-훅-ros2_control-정렬-기본-구현-제공)). target-init latch reset 은 `ResetTargetInitialization()` override 에 둔다.
- **등록** — `RTC_REGISTER_CONTROLLER()` 의 대상은 항상 바인딩이고 integration 패키지의 `controller_registration.cpp` 에 둔다. `config_key` 는 전역 유일, `config_package` 는 자기 패키지다 (`rtc_*` 이름을 넣으면 ARCH-1). `RTC_REGISTER_CONTROLLER_REQUIRING_CONFIG` 는 그 YAML 을 가진 **모든** profile 에서 configure 를 요구한다 — 하나라도 실패하면 그 profile 의 bring-up 전체가 거부되므로, YAML 을 두는 profile 마다 configure 가 통과하는지 테스트로 본다.

## Adding a New Message Type

- **`PublishRole` 을 늘리기 전에 소유 형태부터 정한다. 기본 답은 추가하지 않는 것이다** — controller-owned non-RT 토픽은 controller 의 `SeqLock<T>` 멤버 + `owned_topics` 의 `Setup*Publisher` 헬퍼로 만든다 ([design-principles.md](design-principles.md) §Controller-YAML Topics Are Controller-Owned).
- 그래도 새 `PublishRole` 이 필요하면 **네 곳을 같은 변경 안에서** 고친다: enum, `PublishRoleToString()`, YAML 파서 매핑, 그리고 **실제 publisher**. 앞의 셋만 하면 에러 없이 죽은 토픽이 생긴다. **E-11 이므로 착수 전 `[CONCERN]`**.
- `rtc_msgs` 에 `.msg` 를 추가하는 것은 E-3 (Critical) 이고 PROC-3 전체 빌드가 따른다.

## Adding a New Device Group

- **`devices.<group>.backend:` is the SSoT** (`{sim,robot}.yaml`) — device-wire 토픽을 controller YAML 에 선언하지 않는다.
- 설정된 모든 device group 은 자동으로 준비 게이트 + 워치독 대상이다 — timeout 목록에 없으면 `device_timeout_default_ms` 가 적용된다.
- 기존 backend 에 설정 키만 필요하면 backend 를 추가하지 않는다 (ARCH-3 의 "두 번째 구현" 이 아니다). **단일 backend 전용 신규 key 는 `rtc_base` 타입 확장이 아니라 그 backend 의 `Configure()` 에서 nested ROS 2 param 으로 읽는다** (`rtc_base` 타입 변경은 PROC-3 전체 빌드를 부른다). 같은 key 가 두 번째 backend 에 필요해지는 순간이 `rtc_base` 승격 트리거다.
- 새 backend type 은 `DeviceBackend` interface 를 구현하고 `RTC_REGISTER_DEVICE_BACKEND` 로 등록한다. `ReadState()` / `WriteCommand()` 는 RT-safe 다. 무엇을 채우는지는 design-principles.md §Backend / Controller Layering.

- **group 이름을 바꾸면** config YAML 밖에 박힌 이름까지 전수 grep 한다 (대상 목록: [절차](procedures/modification.md#renaming-a-device-group)) — `devices:` 만 고치면 조용히 dead topic 이 남는다.

## Adding a New Thread

- **[thread_layout.yaml](../repo_scripts/config/thread_layout.yaml) manifest 가 원본이다** — tier 상수를 손으로 쓰지 않고, 생성 파일은 **직접 편집하지 않는다** (`gen_thread_layout.py --check` 가 차단). 단계: [절차](procedures/modification.md#adding-a-new-thread).
- **각 언어의 리터럴 oracle (손으로 쓴 기대값) 을 함께 갱신한다** — 잘못된 manifest 는 세 언어에서 일치하므로 `--check` 로는 잡히지 않는다.
- layout **값** 변경 (기존 role 의 코어 이동) 은 리팩터가 아니라 thread model 변경이다 — **E-7**.

## Adding a New Package (new colcon directory)

새 `<pkg>/package.xml` 디렉토리를 추가하면 build SSoT ([rt_common.sh](../repo_scripts/scripts/lib/rt_common.sh) 의 `get_base_packages()` 또는 `get_robot_packages()`) 를 갱신한다 — 누락하면 downstream 의 클린 빌드가 `find_package` 에서 실패한다. README 패키지 표와 [architecture.md](architecture.md) dependency graph 는 PROC-1 을 따른다.

C++ 패키지는 `project()` 바로 뒤, 첫 `find_package` 앞에서 `repo_scripts/cmake/rtc_deps.cmake` 를 include 한다 — 빠지면 Eigen 정렬이 다른 코드가 오류 없이 섞인다.

## Updating an Existing Package

코드 변경은 대응 문서·메타데이터 동기화를 포함해야 완료다 (PROC-1). 동기화 대상:

- **Tests** — affected suite 갱신 + 신규 계약의 test 추가 (기존 assertion 을 건드려야 하면 PROC-6 을 먼저 편다)
- **CMakeLists.txt** — source / install / `find_package` / test 등록의 일관성
- **package.xml** — `find_package` 와 1:1 매칭. 예외: rosdep 이 해결할 수 없는 source-install 의존은 CMake 에만 두고 `package.xml` 에 사유를 주석으로 남긴다. `<buildtool_depend>ament_python</buildtool_depend>` 은 넣지 않는다 (`<export><build_type>` 로 충분). test 전용 결합은 `<depend>` 가 아니라 `<test_depend>` 다
- **YAML config** — 추가 / 제거 / 이름변경된 parameter, `topics:` 섹션, valid range · unit 주석. robot-specific 값은 integration 패키지에, 기본값은 agnostic 패키지에
- **Doc** — package README 의 사용자 표면 (conventions.md §README), inline Doxygen, cross-package 면 root README + `docs/*.md`

PROC-3 대상의 변경은 전체 빌드·테스트다. `ControllerOutput` 에 필드를 늘리면 크기 tripwire 가 정상 발화한다 — 필드별 비교 목록을 먼저 늘리고 상수는 PROC-6 commit 쌍으로 다시 고정한다.

## Completion Checklist

Claude Code 의 Stop hook 이 검사하는 범위의 **여집합** 이다 — hook 이 green 이어도 직접 확인한다. hook 이 없는 도구에서는 먼저 [AGENTS.md](../AGENTS.md) §4 의 빌드·테스트·포맷·doc validation 을 수행하고 그 위에 아래를 더한다.

- [ ] `package.xml` 의 **deps 의미 · version** — 선언된 dep 이 실제로 맞는가
- [ ] YAML 의 **default 값 · 유효 범위 · unit 주석**
- [ ] public header 의 **Doxygen**, cross-package doc 일관성
- [ ] **Python lint** (`ruff check`)
- [ ] RT path 변경 시 [invariants.md](invariants.md) §위반 탐지 패턴 의 `detect` 블록으로 자가검사

## Inferential review 트리거 (LLM-as-judge, 수동 trigger)

다음 변경에서는 사용자에게 review 실행을 권한다 (`/code-review` · `/security-review` · `/simplify` 는 Claude Code slash command — 다른 도구에서는 동등한 수동 review):

- `rtc_base` / `rtc_msgs` 변경 → `/code-review`
- Abstract interface 신설 / 두 번째 구현 추가 (ARCH-3) → `/code-review`
- `rtc_*` 에 robot-specific 코드 추가 의심 (ARCH-1) → `/code-review`
- E-STOP 경로 / safety publisher / lifecycle 콜백 수정 → `/security-review` (E-8)
- PR 준비 (브랜치 전체) → `/code-review ultra`
- 100+ 줄 변경 또는 신규 패키지 디렉토리 → `/code-review`
- 다파일 리팩터 / 유사 기능 중복 의심 (P5) / 변경 후 정리 → `/simplify` (버그 탐지가 아니다)

수동 trigger 다 — 모든 변경에 자동 적용하지 않는다.
