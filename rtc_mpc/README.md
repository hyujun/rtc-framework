# rtc_mpc

soft-RT MPC thread 와 hard-RT 제어 루프를 잇는 MPC ↔ RT 인터페이스 라이브러리. **유형**: 라이브러리 패키지

## 개요

Robot-agnostic 라이브러리다. soft-RT MPC thread (일반적으로 20 Hz) 와 hard-RT 제어 루프 (`control_rate`, default 500 Hz, 설계 범위 100 Hz–5 kHz) 사이의 배관을 제공한다: lock-free solution 전달, cubic Hermite 궤적 보간, Riccati 피드백, MPC thread skeleton. 구체 solver 통합 (Aligator ProxDDP) 은 `rtc::mpc::MPCThread` + `PhaseManagerBase` 에 꽂는다.

`rtc_tsid` 에는 의존하지 않는다. 소비자인 컨트롤러 (예: `integrated_bringup::DemoWbcController`) 가 MPC reference 를 TSID 태스크에 주입한다. 운영 기본 엔진은 `handler` 다.

## 빠른 시작

빌드·테스트는 [루트 README](../README.md#빠른-시작) 를 따른다. 이 패키지만 빌드하려면 다음과 같다. `fmt` · `aligator` · `mimalloc` 은 `<rtc_ws>/deps/install/` 에 소스 빌드된 것을, `pinocchio` 는 apt 것을 쓴다 ([build_deps.sh](../repo_scripts/scripts/build_deps.sh)).

```bash
./build.sh --tests -p rtc_mpc
```

MPC 를 기동하는 최소 흐름은 `MPCFactory::Create(cfg, model, initial_ctx, &handler)` 로 handler 를 만들고, `PhaseManagerBase` 구현과 함께 `HandlerMPCThread` 에 물려 thread 를 시작하는 것이다. 실제 사용례는 `test/test_mpc_thread_integration.cpp` 와 `integrated_bringup` 의 `DemoWbcController` 를 본다.

## 인터페이스

공개 헤더는 `include/rtc_mpc/<모듈>/` 아래에 있다. 시그니처·계약은 헤더 주석이 SSoT 다.

| 모듈 | 헤더 | 역할 |
|---|---|---|
| `types/` | `mpc_solution_types.hpp` | `MPCSolution` · `MPCStateSnapshot` (trivially copyable, 고정 용량, `SolverStatus` · 잔차 · provenance · 노드 0 의 tick 대비 시차 `horizon_offset_ns` · 노드별 primal 잔차 `node_prim_inf`) |
| `types/` | `wbc_reference.hpp` | `WbcReference` — 하류 whole-body 컨트롤러에 넘기는 tick 당 참조 POD (규약은 헤더) |
| `types/` | `contact_plan_types.hpp` | `ContactFrameInfo` · `ContactPhase` · `ContactPlan` (non-RT, OCP 빌드 경로) |
| `model/` | `robot_model_handler.hpp` | `pinocchio::Model` 래퍼 + YAML frame 해석 (부동 베이스 감지, kinodynamic `nu`) |
| `model/` | `wb_layout.hpp` | 전신 상태 · 입력 layout 한 곳 — free-flyer `[p, q_xyzw]` · LOCAL twist · `[W_1 … W_nc; q̈_j]` · tangent 상태 차 (`StateDifference`) |
| `dynamics/` | `kinodynamic_dynamics.hpp` | 부동 베이스 kinodynamic ODE 와 stage 이산화 (`semi_implicit_euler` · `rk2`) 생성 · stage 안 사본의 접촉 mode 를 제자리 전환 (`OdeOf` · `SetMode`, 할당 0) |
| `phase/` | `phase_manager_base.hpp` | 순수 가상 FSM 경계 (MPC thread 는 snapshot overload 를 부른다). 작업 FSM 은 하위 bringup 패키지가 갖는다 |
| `phase/` | `locomotion_phase_manager.hpp` | gait scheduler + reference builder → `PhaseContext::horizon` (MPC thread, 할당 0) · 명령 slot (SeqLock) · tick 시각을 node grid 로 양자화 (warm start 는 grid index 차만큼 shift) |
| `phase/` | `phase_cost_config.hpp` | cost POD + no-throw YAML factory |
| `phase/` | `phase_context.hpp` | manager → OCP builder 묶음 (dispatch key `ocp_type` · `horizon`) |
| `ocp/` | `ocp_handler_base.hpp` | 추상 OCP builder (`Build` / `UpdateReferences`) · `control_model()` (joint torque / kinodynamic wrench — handler 가 이 값으로 base 를 거부 · `u` 를 pack) · `cold_seed()` |
| `ocp/` | `contact_{kinematics,tracking_residual}.hpp` | 접촉 frame 기구학 · 추종 residual (가속도는 stage ODE, phase 별 가중치) |
| `ocp/` | `contact_constraints.hpp` · `barrier_costs.hpp` | mode 무관 고정 행 마찰 · CoP · joint limit barrier |
| `ocp/` | `capsule_barrier_cost.hpp` | capsule 쌍 묶음 자기충돌 barrier (묶음별 μ · δ · margin · 활성 조건) — 선택 키 `constraints.self_collision` |
| `ocp/` | `kinodynamic_ocp{,_config}.hpp` | kinodynamic OCP · `mpc.kinodynamic:` 로더 (`horizon` 의 mode · 참조를 할당 없이, cold seed 는 노드 `u_ref`) |
| `ocp/` | `cost_factory.hpp` | stage 별 `aligator::CostStack` 생성 (weight-gated, no-throw) |
| `ocp/` | `contact_light_ocp.hpp` | `OCPHandlerBase` 구현, dispatch key `"contact_light"` |
| `ocp/` | `contact_rich_ocp.hpp` | 접촉력 cost + 마찰 원뿔 부등식 추가, key `"contact_rich"` (cold start 는 호출자가 seed) |
| `ocp/` | `grasp_quality_provider.hpp` | grasp-quality residual 확장 seam (구체 provider 는 아직 없다) |
| `comm/` | `triple_buffer.hpp` | lock-free triple buffer, zero-copy consumer |
| `interpolation/` | `trajectory_interpolator.hpp` | OCP 노드 사이 cubic Hermite 보간 |
| `feedback/` | `riccati_feedback.hpp` | `u_fb = gain_scale · K · Δx` (accel-only 모드 선택) · 평탄화된 gain layout 의 writer `PackRiccatiGainRowMajor` ↔ reader `SetGain` |
| `manager/` | `mpc_solution_manager.hpp` | TripleBuffer + Interpolator + Feedback + SeqLock facade — `SampleReference` (→ `WbcReference`) · `ComputeReference` |
| `thread/` | `mpc_thread.hpp` | `PeriodicRtThread` 기반 solve loop (주기 · polling 또는 `solve_trigger_channel.hpp` 의 외부 trigger — 소비자 요청, `consumer_waits` 면 대기). 서브클래스가 `Solve(state, out)` 구현, `MockMPCThread` 는 테스트용 |
| `thread/` | `handler_mpc_thread.hpp` | `PhaseManagerBase` FSM 과 `MPCHandlerBase` solver 를 묶는 구체 thread · publish 규칙 (deadline · 소비 구간 잔차) |
| `handler/` | `mpc_handler_base.hpp` | solve orchestrator (`Init` / `Solve` / `SeedWarmStart`), `MPCSolverConfig` |
| `handler/` | `contact_light_mpc.hpp` · `contact_rich_mpc.hpp` | 각 OCP 를 감싼 구체 handler |
| `handler/` | `mpc_factory.hpp` | `ocp_type` 으로 dispatch 하는 YAML factory (`MPCFactory::Create`) |
| `handler/` | `kinodynamic_mpc.hpp` | `KinodynamicOCP` 의 handler |
| `reference/` | `command_filter.hpp` | 보행 velocity 명령 필터 (non-RT, 고정 주기 — 체인은 헤더) → `FilteredCommand` POD |
| `reference/` | `gait_table.hpp` · `gait_scheduler.hpp` | YAML gait 표 (접촉 비트마스크, 전환 문턱) · 창 tiling 과 전환 정책 (MPC thread, 할당 0) |
| `reference/` | `contact_schedule.hpp` | `ContactSchedule` POD (mode 변화 event · `schedule_id` · `epoch`) + `ModeAt` 등 helper |
| `reference/` | `dcm_step_planner.hpp` · `step_decision.hpp` | 착지 시각 · 위치 제안 (기록만) — YAML `step_planner:` (선택) |
| `reference/` | `swing_trajectory.hpp` | swing 발 z 참조 + impact proximity — YAML `swing:` 로더, `BuildSwing` · `Evaluate` 는 할당 0 |
| `reference/` | `surface_frame.hpp` · `support_level.hpp` | 법선 · 지지 높이 |
| `reference/` | `stage_reference.hpp` | `StageReference` · `HorizonReference` POD — 노드별 q · v (base 3 knot) · 접촉 pose · twist · wrench · impact proximity (padding 없음, 두 slot) |
| `reference/` | `stage_reference_builder.hpp` | `StageReferenceBuilder` (MPC thread, 할당 0) — scheduler 창 + snapshot + 명령 → horizon, 완성 뒤 slot swap · YAML `reference:` (q_default · foothold · heading_hold · stand_anchor) |
| `logging/` | `mpc_timing_logger.hpp` | `<session>/timing/mpc_timing_log.csv` writer (아래 관측성) |

### 설계 약속

- Robot-agnostic: 고정 DoF · 로봇 이름 · frame 문자열 하드코딩이 없다. 토폴로지는 `pinocchio::Model` + YAML 에서만 온다.
- RT 데이터는 trivially copyable 이다: `MPCSolution` · `MPCStateSnapshot` · `WbcReference` 는 SeqLock / TripleBuffer 로 건너가므로 동적 멤버가 없다. `TripleBuffer` 슬롯과 보간기의 사본은 생성 · Init 때 heap 에 한 번 잡고, 매 solve 는 Riccati gain 을 앞 노드 몇 개만 싣는다.
- 보간 커널은 고정 · 부동 베이스에 하나다 (`TrajectoryInterpolator::Sample`): 관절 q 는 Hermite (부동 베이스의 관절 v · a 는 base 행처럼 step 의 것), base slerp, wrench · mode 는 구간마다 유지 (세부는 헤더).
- `RobotModelHandler::Init` 은 throw 하지 않고 `RobotModelInitError` 를 돌려준다.
- `end_effector_frame` (또는 목록 `end_effector_frames`) 과 `base_frame` 이 필수다. `base_frame` 누락은 `kInvalidYamlSchema`, 해석 불가 이름은 `kMissingBaseFrame` 이며 world 기준은 `base_frame: "universe"` 로 명시한다. 부동 베이스 모델은 `universe` 만 받는다 (`kBaseFrameNotUniverseOnFloating`). `PhaseContext::ee_target` 은 `base_frame` 기준이다.

### 관측성

MPC thread 는 RT 컨텍스트라 `HandlerMPCThread::Solve` 는 I/O 를 하지 않는다. 실패 경로는 lock-free atomic (`FailedSolves()` · `TotalSolves()` · `LastSolveErrorCode()` · `LastPhaseId()` · `NullHandlerHit()`; publish 하지 않은 해는 실패와 따로 `DeadlineMissCount()` · `WithheldCount()` · `ColdWithheldCount()` · 같은 관측이라 건너뛴 tick `RepeatedObservationSkips()`, overrun 은 base 의 `OverrunCount()`) 만 올리고,
소유 컨트롤러의 non-RT 1 Hz aux timer 가 증분을 보고한다. 같은 timer 가 `MPCThread::TimingProducer()` 의 per-tick SPSC 를 CSV 로 비운다. 버린 plan · gain 노드 clamp 는 `MPCSolutionManager::*Rejections()` · `GainNodeClamps()` 가 센다.

시도마다의 판정 (결과 · 잔차 · plan id) 은 `SetSolveRecordSink` 로 받은 consumer 의 `TripleBuffer<SolveRecord>` 에 쓴다 — 어느 반환이 기록되는지는 `thread/solve_record.hpp`.

CSV 는 MPC tick 마다 한 행이고 CM RT loop 와 같은 8열 스키마다: `t_wall_ns,tick_count,run_id,t_state_us,t_compute_us,t_publish_us,t_total_us,jitter_us`. `Solve` 가 계속 실패해도 행은 계속 늘어난다 (publish 시간만 0). consumer 가 뒤처지면 `DropCount()` 가 올라간다. cross-mode swap 은 이 thread 에서 할당하는 기록된 알려진 위반이다.

## 설정

[config/mpc_default.yaml](config/mpc_default.yaml) 은 robot-agnostic 참조 템플릿이다. `<...>` placeholder 는 로봇별 설정에서 덮어쓰며, 값은 `PhaseCostConfig::LoadFromYaml` 과 `RobotModelHandler::Init` 이 읽는다. 기본값은 파일이 갖는다. 로봇별 실제 설정은 `integrated_bringup/config/<robot>/controllers/mpc/` 에 있다. `reference/` 로더의 템플릿은 [config/reference_default.yaml](config/reference_default.yaml) 이다 (모든 키 필수).

`mpc.solver:` 키 (iteration 예산 — 모든 solve 에 하나, rollout, LQ backend, thread 수, publish 규칙 `publish_deadline_ms` · `publish_prim_tol` — 0 이면 끔, `require_fresh_state`, step 수락 `step_acceptance`; 모르는 키는 거부) 의 스키마는 `mpc_factory.hpp` 가, 소비자 키 (`max_policy_age_s` · `riccati.*`) 는 `mpc_solution_manager.hpp` 가 갖는다. Gauss-Newton Hessian 은 Aligator 기본값이다.

**병렬 solve** (`num_threads` > 1): stage 병렬만 (serial 과 bit 동일), `linear_solver: parallel` 은 거부. 수락 조건 · pool 고정 · 거부는 `mpc_handler_base.hpp` · `mpc_thread.hpp` 가 갖는다.

## 문제 해결

| 증상 | 원인 | 조치 |
|---|---|---|
| `contact_rich` solve 테스트가 `free(): invalid pointer` 로 죽는다 | pinocchio/aligator ABI 경계에서 mimalloc 이 할당한 것을 glibc 가 해제한다 (Pinocchio 4.x) | `CMakeLists.txt` 가 aligator solve gtest 마다 `LD_PRELOAD` 로 mimalloc 을 건다. 이 설정을 끄거나 gtest 바이너리를 직접 실행하지 않고 `colcon test` 로 돌린다 |
| mimalloc 을 못 찾는다는 configure 경고 | `RTC_DEPS_PREFIX` 또는 `aligator_DIR` 상대 `lib/` 에 없다 | `repo_scripts/scripts/build_deps.sh` 로 deps 를 빌드하고 `setup_env.sh` 를 source 한다 |
| Debug 빌드에서 proxsuite assert | all-zero C assert 가 Debug 에서 표면화 | 이 패키지의 coverage·측정은 Release 로 한다 ([testing-rationale.md](../docs/reference/testing-rationale.md) §Coverage 함정) |

## 더 읽기

- 테스트 명령 · 결과 읽기: [docs/testing.md](../docs/testing.md#결과-읽기)
- MPC thread 의 실행 컨텍스트: [architecture.md](../agent_docs/architecture.md) §Execution Contexts
- RT 규칙: [invariants.md](../agent_docs/invariants.md)
- source-build deps: [루트 README](../README.md#빠른-시작)

## 의존성

[package.xml](package.xml) · MIT. `rtc_base` (SeqLock · threading) · `rtc_urdf_bridge` (free-flyer root 판정 `IsFreeFlyerRoot`, `rtc_tsid` 와 공유 · capsule spec 과 거리 `CapsuleWorkspace`) · Eigen3 · yaml-cpp · Pinocchio 4.x (apt; collision 백엔드 coal 은 pinocchio 가 끌어온다) · fmt ≥ 10 · Aligator 0.19.x (ProxDDP). `fmt` · `aligator` 는 `deps/install/` 에서 `CMAKE_PREFIX_PATH` 로 찾으므로 `*_DIR` 힌트가 필요 없다.
