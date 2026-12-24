# Architecture — 결정의 근거

> **이 문서는 헌법이 아니다.** 구조에 대한 규범 (무엇이 성립해야 하는가, 어떤 코드가 RT 인가) 은 [agent_docs/architecture.md](../../agent_docs/architecture.md) 가 갖는다. 여기는 코드에서 읽히지 않는 결정의 근거만 둔다. 둘이 어긋나면 architecture.md 가 옳다. priority·core 번호·POD 소유 헤더·파일 위치는 SSoT (`repo_scripts/config/thread_layout.yaml`, `rtc_base/types/types.hpp` 등) 를 직접 본다.

## Core Data Types

Hand 도메인 상수 (`kNumHandMotors`, `kMaxFingertips`) 는 rtc_base 에 두면 ARCH-1 위반이라 `udp_hand_driver` 가 소유한다.

### `efforts` lane 계약의 결정 근거 (#447)

- 소비자 (예: momentum observer) 를 command mode 로 게이팅하는 방향은 sim 결함을 실기 제약으로 굳히므로 반려하고, sim 의 gravcomp 누락을 producer 에서 고쳤다.
- UR 은 모터 전류를 보고하고 전 관절을 덮는 변환 상수가 없어 변환하지 않는다 (#502). momentum observer 를 끄는 축은 sim/실기가 아니라 로봇이다 — 근거는 각 프로필의 `demo_shared.yaml`.

## Threading Model

- **`mpc` role 의 두 tenant (E-7 승인)**: 포구 계획기 스레드 (`CatchingPlannerThread`) 가 `mpc.main` 을 같이 쓴다. 한 코어에서 하나만 돈다는 근거는 `test_catching_mpc_role_switch` 와 sim 실측이다. Aligator 의 OpenMP 워커도 스레드 이름 `mpc_main` 을 물려받아 `verify_rt_runtime.sh` 가 고른 TID 가 유휴 워커일 수 있다.
- **Launch profile (#350)**: 런타임 자동 감지가 불가능하다 — `mpc.enabled` 는 controller YAML 이라 세션 중 controller switch 로 켜질 수 있다. profile 불일치를 첫 side effect 전에 거부하는 것은 controller manager 가 실패한 target 에 `on_deactivate` 를 부르지 않기 때문이다. GRUB `nohz_full`/`rcu_nocbs` 가 profile 을 타지 않는 것은 boot-static 이라 재부팅 없는 profile 전환이 깨지기 때문이다 (결정 D11(a)).

## Dependency Graph — 엣지의 근거

- **`rtc_controllers` → `rtc_tsid`**: catch-pose IK 가 `QPSolverWrapper` 를 쓴다. 대가로 `rtc_controllers` 의 모든 소비자가 ProxSuite 를 끌어온다.
- **`rtc_tools` → `rtc_controllers` exec_depend**: 오프라인 지도 (`catchability_map` · `catch_gate_map`) 와 런타임 계획기가 같은 판정 함수를 써야 한다.

## Controller Manager — E-STOP · command type 근거

사용자가 보는 동작은 [rtc_controller_manager/README.md](../../rtc_controller_manager/README.md) 가, 구현 상세는 `rt_controller_node.hpp` · `device_backend.hpp` Doxygen 이 갖는다. 여기는 그 동작의 이유다.

- **해제 검증 창 = `watchdog_check_divisor_ + 2` tick.** 가장 느린 detector 인 디바이스 워치독이 한 번은 돌아야 검증이 성립한다. 그보다 짧으면 죽은 디바이스가 "복구됨" 으로 보고된다.
- **창 동안에도 hold 를 유지한다 (#588).** 래치를 먼저 내리면 거부될 해제에서도 컨트롤러 출력이 치환 없이 나간다. 검증 토큰을 RT 가 내리는 것은 서비스 timeout 으로 검증 없이 풀리는 경로를 막기 위해서다 (#608).
- **`kRetriggered`.** clear 전파 중의 trigger 는 CAS 실패로 삼켜지므로 `estop_trigger_requests_` 를 CAS 앞에서 세고 값이 달라졌으면 해제를 포기한다 (fail-closed).
- **`/system/estop_status` 는 transient_local (#588), 발행자는 생성 시 현재 값을 한 번 발행 (#607).** 값이 바뀔 때만 발행하므로 volatile writer 로는 latch 뒤에 뜬 구독자가 NORMAL 을 본다.
- **hold 목표는 latch 다 (#588).** 매 tick 측정으로 다시 잡으면 position servo 의 정상상태 오차가 누적돼 팔·손이 흘러내린다 (sim 실측).
- **E-STOP 치환을 CM 이 한다.** actuator 안전이 각 컨트롤러 E-STOP hook 구현의 정확성에 의존해서는 안 된다. in-tree `ComputeEstop` 의 `safe_position_` 후퇴는 컨트롤러 단위 정책이고 CM 은 검증할 모델이 없어 버린다.
- **E-STOP log · status publish 는 defer 한다** — `TriggerGlobalEstop` / `ClearGlobalEstop` 이 RT loop 에서 도달 가능하기 때문이다.
- **`kTorque` hold 는 0 N·m (sag).** CM 은 동역학 모델이 없어 중력 보상 토크를 합성할 수 없다. 노출 창 (`invalid_output_estop_ticks_`, 10-tick floor) 은 compile-time 상수 `kOutputRejectEstopSeconds` 로 정해져 설정으로 줄일 수 없고, 줄이면 래치가 걸리는 시점이 바뀌므로 E-8 결정이다. 그래서 torque 페어링이 허용될 때 configure 가 실측 창을 WARN 으로 고지한다. 진짜 해답은 drive-disable 을 선언하는 backend 의 `WriteSafeCommand()` 다.
- **Backend command type 의 기본값이 position-only 인 이유.** `command_type` 을 무시하는 backend 에서는 torque 모드의 N·m 가 관절 각도로 나가고 CM 의 0 N·m hold 가 팔을 zero configuration 으로 이동시킨다. 그래서 선언하지 않은 backend 는 torque 를 fail-closed 로 거부한다.
- **tick 경로에서도 command type 을 검사한다** — configure 게이트는 컨트롤러가 매 tick 채우는 per-device 타입을 못 본다. `kPosition` · `kPdFeedforward` 는 위치 목표를 싣으므로 fallback 을 허용하고 강등하지 않는다 (강등은 컨트롤러 의도를 rosbag 에서 지운다). `num_channels == 0` device 를 판정하면 침묵한 device 하나가 글로벌 E-STOP 을 만든다.
- **거부 로그가 `RCLCPP_*_THROTTLE` 가 아닌 이유** — THROTTLE 창은 매크로 전개점의 static 이라 한 프로세스의 두 노드가 서로를 침묵시킨다.
- **`WriteSafeCommand()` 는 pure virtual, 인자 없음.** 부르는 시점에는 CM 의 device 관점이 신뢰 불가이고 known-good 값을 든 것은 backend 뿐이다. default 구현이나 zero-length command 는 "하던 것을 계속하라" 는 침묵이 된다.
- **sim tick 은 sim step 마다 한 번 (#566).** device group 마다 joint state 가 따로 오므로 메시지마다 tick 하면 sim 시간보다 빨리 적분한다.
- **`DeviceStateCache` → `DeviceState` 는 필드 열거 복사다.** `ReadDeviceState` 의 한 줄을 빠뜨려도 빌드와 ingress 테스트는 green 이고 컨트롤러만 영구 zero-init 값을 읽는다. 이음매를 건너는 테스트는 `test_rt_loop_pipeline.cpp` 의 `PerSlotFreshnessReachesTheControllerUnclipped` · `PerLaneFreshnessReachesTheControllerUnclipped` · `SensorLaneReceiptReachesTheControllerPerGroup` · `FloatingBaseLaneReachesTheControllerBitExact` · `ImuLaneReachesTheControllerBitExact` · `ImuOrientationReachesTheControllerBitExact` · `JointLaneReceiptReachesTheController` 이며, 새 필드는 같은 모양의 단언을 함께 넣는다 (그룹 1 을 읽고, 세 lane 에 서로 다른 값을 쓴다).
- **rt_callback lane 의 `t_total_us` 는 콜백 본문 시간이다** (executor dispatch 는 밖) — duty 로 환산하면 하한이다.
- **컨트롤러 생성은 3-pass** — `on_configure` 시점에 device 이름이 채워져 있어야 CSV header 폭이 맞다. 컨트롤러 노드는 `use_global_arguments(false)` 가 필수다 — default 면 부모의 CLI remap (`-r __node:=...`) 이 자식 이름을 덮고 launch_ros 가 부모에 spurious ACTIVATE 를 보낸다.
