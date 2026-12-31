# rtc_tsid

TSID (Task-Space Inverse Dynamics) QP 솔버 라이브러리와 velocity-level CLIK reference 생성기. **유형**: 라이브러리 패키지

## 개요

URDF 기반 매니퓰레이터의 전신 제어(Whole-Body Control)용 QP 를 구성하고 푼다. WQP · HQP formulation 을 Strategy 패턴으로 교체할 수 있고, 백엔드는 ProxSuite (ProxQP) 다. compute 경로는 사전 할당 workspace 만 쓰고 동역학은 Pinocchio 공유 캐시 하나로 한다. phase 별 가중치·태스크 활성은 YAML preset 으로 바꾼다.

ROS 2 노드나 `RTControllerInterface` 구현이 아니라 정적 라이브러리다. 소비자는 [rtc_controllers](../rtc_controllers/README.md) 와 [integrated_bringup](../integrated_bringup/README.md) 의 컨트롤러다. `rtc_mpc` 에는 의존하지 않는다 — 둘을 잇는 것은 컨트롤러의 몫이다:

```
rtc_mpc::MPCSolutionManager.ComputeReference(...) -> (q_ref, v_ref, a_ff, u_fb)
        | 컨트롤러 코드가 주입
rtc::tsid::ControlReference.{q_des, v_des, a_des += u_fb}
        |
rtc::tsid::TSIDController::Compute(...)
```

`SE3Task` · `PostureTask` · `ForceTask` 의 `Set*Reference()` 는 RT-safe 라 매 tick 가변 reference (MPC 보간 결과) 로 부를 수 있다.

## 빠른 시작

빌드·테스트는 [루트 README](../README.md#빠른-시작) 를 따른다. 이 패키지만 빌드하려면:

```bash
./build.sh --tests -p rtc_tsid
```

다른 패키지에서 쓰려면:

```cmake
include(<rtc-framework>/repo_scripts/cmake/rtc_deps.cmake)
find_package(rtc_tsid REQUIRED)
ament_target_dependencies(my_target rtc_tsid)
```

호출 순서는 `Init` (non-RT, `on_configure`) → 매 tick `PinocchioCache::Update()` → `Compute` (RT) 이다.

```cpp
rtc::tsid::TSIDController tsid;
tsid.Init(model, robot_info, yaml["tsid"]);               // 태스크·제약·solver 구성
tsid.ApplyPhasePreset("approach");                         // phase 전환
const rtc::tsid::CommandOutput out =
    tsid.Compute(state, ref, cache, contacts);             // out.tau, out.qp_converged
```

## 인터페이스

공개 헤더는 `include/rtc_tsid/` 아래에 있다. 시그니처·계약은 각 헤더의 주석이 SSoT 이고, 아래는 색인이다.

### TSIDController

`controller/tsid_controller.hpp`. `ControllerBase` 를 상속한 `final` 클래스다.

| 메서드 | 설명 |
|---|---|
| `Init(model, robot_info, config)` | Pinocchio 모델 + YAML 로 초기화 (non-RT, 잘못된 설정은 throw) |
| `Compute(state, ref, cache, contacts)` | QP 를 풀어 `CommandOutput` 참조 반환 (`noexcept`) |
| `Reset()` · `Name()` | 내부 상태 초기화 · `"tsid"` |
| `ApplyPhasePreset(name)` | YAML 의 phase preset 적용 (`noexcept`) |
| `ActivateContact(idx)` · `DeactivateContact(idx)` | 접촉점 활성화·비활성화 (`noexcept`) |
| `Formulation()` | 내부 formulation 참조 |

`CommandOutput` 은 `tau` (구동 토크) · `a_opt` · `lambda_opt` (고정 크기, 접촉 없는 slot 은 0) · `qp_converged` · `solve_time_us` · `solve_levels` (WQP 1, HQP N) · `qp_status` · `qp_iterations` · `qp_non_finite` 와 마지막 시도의 `qp_warm_started` · `qp_pri_res` · `qp_dua_res` · `eom_residual_inf` (풀지 않았으면 NaN) 를 갖는다. 입력 타입은 `types/wbc_types.hpp`.

### Formulation

| Formulation | 설명 | solve_levels |
|---|---|---|
| WQP | 모든 태스크를 가중치로 합쳐 단일 QP 로 푼다 | 1 |
| HQP | 우선순위별 cascaded QP — 상위 레벨의 null-space 에서 하위를 최적화한다 | N |

`CreateFormulation()` (`formulation/formulation_factory.hpp`) 이 YAML `formulation_type` (`"wqp"` / `"hqp"`) 으로 고른다. 그 외 값은 throw 한다.

YAML 항목 (`type:`) 으로 태스크·제약을 짓는 dispatch 는 `formulation/task_factory.hpp` (`BuildTasks` · `BuildConstraints`) 다.

### 보행 whole-body QP

- `locomotion/locomotion_formulation.hpp` — `LocomotionFormulationBuilder`: 접촉 목록과 `whole_body_qp` YAML 로 보행 QP 를 짓고, 매 tick 접촉이 풀린 발의 태스크만 켠다
- `locomotion/reference_kinematics.hpp` — `ReferenceKinematics`: 참조 상태의 frame pose · twist · 고전 가속도 (LOCAL_WORLD_ALIGNED)
- builder 의 `Margins()` 는 valid tick 해의 행 slack (`types/wbc_margins.hpp` 의 `WbcMargins` — 마찰 · CoP · yaw · torque · 관절 가속도 box, 각 행 단위), `Health()` 는 `controller/solve_health.hpp` 의 `SolveHealth` (Nominal · Degraded · Fault, YAML `whole_body_qp.health`, 기본 off, 상태표는 헤더) 다. 둘 다 할당 없이 Compute 안에서 갱신된다

### 태스크

`TaskBase` 를 상속하며 `compute_residual()` 이 잔차와 Jacobian 을 낸다. 각 태스크는 `weight` · `priority` 를 갖는다.

선택 행렬 태스크는 `AccumulateCost()` 로 WQP cost 에 바로 더한다 (계약: `task_base.hpp`).

| 태스크 | 설명 | residual_dim |
|---|---|---|
| `PostureTask` | 관절 자세 추종 | nv |
| `SE3Task` | TCP/EE pose 추종 (6D, 축 mask, `log3` 특이점 보호) | mask 활성 축 수 |
| `CoMTask` | CoM 위치 추종, `com_drift` 보상 | 3 |
| `ForceTask` | 접촉력 reference 추종 (active contact 만) | Σ active contact_dim |
| `MomentumTask` | angular momentum 정규화 또는 full momentum 추종 | 3 / 6 |
| `ContactConsistencyTask` | no-slip 접촉 가속도를 soft cost 로 (`ContactManagerConfig` 미주입 시 no-op) | Σ active contact_dim |
| `ObjectWrenchTask` | 접촉 합력 wrench 를 desired 로 | 6 / 0 |
| `InternalForceTask` | Null(G) 안의 squeeze force 를 desired 로 | n_λ / 0 |
| `ObjectSE3Task` | Object SE(3) pose 추종 (kinematic, `ObjectStateProvider` 필요) | mask 활성 축 수 / 0 |

접촉 활성화는 `ContactState::Entry` 의 `activation` ramp 로 부드럽게 전환된다. 비활성 접촉의 row 는 cost 와 제약 양쪽에서 빠진다 (`SetActivationTarget` · `kActivationDeadband`, `types/wbc_types.hpp`). Object 계열 태스크는 `contact/` 의 `ContactManager` · `GraspCache` · `ObjectStateProvider` 위에서 동작한다.

### 제약

| 제약 | 타입 | 설명 |
|---|---|---|
| `EOMConstraint` | 등식 | 운동 방정식 `M q̈ + h = Sᵀτ + J_cᵀλ`. mixed contact 면 `set_contact_manager` 필수 |
| `ContactConstraint` | 등식 | 접촉점 가속도 = 0 |
| `FrictionConeConstraint` | 부등식 | 쿨롱 마찰 원뿔 선형 근사 (point / surface) |
| `TorqueLimitConstraint` | 부등식 | URDF effort limit × YAML `tau_scale` ∈ (0, 1] (범위 위반 시 init throw) |
| `JointLimitConstraint` | 부등식 | 1-tick 가속도 box. margin 띠 안의 역전 행은 속도 bound 로 collapse (`position_margin` < reference margin) |

QP 행은 등록한 제약의 `MaxEqDim`·`MaxIneqDim` 합이다. 넘치면 풀지 않고 `qp_status` −2 를 낸다. 부등식 제약은 `ConstraintBase::MinSlack` 으로 자기 행의 slack 을 종류별로 내고, formulation 의 `AccumulateSlack` 이 마지막 solve 의 행으로 모은다.

### ClikReferenceGenerator

`kinematics/clik_reference.hpp`. TSID 가속도 적분의 대안으로, 측정 상태에 anchor 한 velocity-level CLIK one-step reference `(q_ref, v_ref)` 를 단일 box-constrained QP 로 만든다. Robot-agnostic 이며 arm/hand velocity index 는 컨트롤러가 주입한다. 호출 형태는 단일 SE3 과제 · 위치 + 접근축 과제 · 다중 frame (`MultiFrameInput`) 세 가지다.

옵션 (속도·위치 box, 평활, twist feedforward, 가속 제약, 제동 거리 한계, 상대 과제, 자세 군, 충돌 damper — `Config::collision_damper`, rtc_urdf_bridge 의 capsule 거리 행을 다중 frame 호출에만 더한다), 진단 (`LastSolve()`), frame 규약, 입력 검증의 사양은 **전부 `clik_reference.hpp` 의 머리 주석과 `Config` 필드 주석**이 갖는다. 옵션은 기본 off 다. 보조 헤더는 `kinematics/se3_error.hpp` (kinematics·dynamics 공유 SE(3) 오차) · `kinematics/relative_jacobian.hpp` 다.

### QPSolverWrapper

`solver/qp_solver_wrapper.hpp`. ProxSuite dense QP 래퍼로 `Init()` 에서 한 번 할당하고 `Solve()` 는 `operator new` · Eigen 할당이 없다 (ProxQP 내부의 C 수준 할당은 남는다). 비유한 해는 `converged = false` 로 보고하고 다음 solve 를 cold start 한다. `ResetWarmStart()` · `EqualityDual()` · `InequalityDual()` · `Primal()` 과 opt-in 설정 (`update_preconditioner` · `dense_backend` · `eps_primal_inf` · `warm_start` 외) 의 의미는 헤더 주석을 본다. 테스트는 `WQPFormulation::LastQpForTesting()` · `SolverForTesting()` 로 마지막 QP 와 그 solver 를 본다.

## 설정

YAML 은 소비 패키지가 갖는다 — 실제 사례는 [demo_wbc_controller.yaml](../integrated_bringup/config/ur5e_p1b/controllers/demo_wbc_controller.yaml) 의 `tsid:` 블록이다. 이 패키지는 설정 파일을 두지 않는다. 기본값은 코드가 아니라 그 파일이 갖는다.

### formulation 과 solver

```yaml
tsid:
  formulation_type: "wqp"     # 또는 "hqp"
  wqp:                        # HQP 는 hqp.solver_per_level (레벨마다 같은 키)
    solver:
      max_iter: 20            # 코드 기본값: WQP 20, HQP 10
      max_iter_in: 100        # inner loop 상한 — RT tick 의 무한 루프 방지
      eps_abs: 1.0e-6
      eps_rel: 0.0            # 0 → abs-only
      verbose: false          # per-iteration log (debug 전용)
      update_preconditioner: false   # 매 Solve 에 Ruiz 재평형 (헤더 주석)
      dense_backend: Automatic       # Automatic | PrimalDualLDLT | PrimalLDLT — 부등식 행 > 변수면 명시 (#627)
      eps_primal_inf: 1.0e-4         # ≥ 0; 0 = 정확한 Farkas 증명만
      warm_start: previous_result    # | previous_result_reset_mu — 접촉이 바뀌는 QP 열에서 비최적 SOLVED 방지 (헤더 주석)
      clear_slack_duals: false       # warm start 전 여유가 생긴 행의 옛 z 를 0 으로 — 0 반복 비최적 SOLVED 방지 ; 그 뒤 miss 는 남은 max_iter 로 원래 시작점 재풀이, 다음 풀이는 cold (#1271)
      slack_dual_tol: 1.0e-4         # > 0; 위 여유 문턱 (행 단위)
```

이 키들은 `ParseQPSolverConfig` 가 읽고 (WQP `wqp.solver` · HQP `hqp.solver_per_level`), 누락하면 코드 기본값을 쓴다. 모르는 backend · `warm_start` 이름 · 음수 `eps_primal_inf` · 0 이하 `slack_dual_tol` 은 init 에서 throw.

### 태스크 키

태스크는 `tsid.tasks.<key>` 아래에 둔다. `SE3Task` 는 `name` 이 YAML key 와 같아야 phase preset 과 reference 갱신이 찾는다.

```yaml
se3_tcp:
  frame: "<tip_frame>"         # 제어 대상 frame (URDF frame 이름)
  base_frame: "<base_frame>"   # 필수 — 누락하면 init 이 std::runtime_error. "universe" 면 fast-path
  mask: [1, 1, 1, 1, 1, 1]     # [vx, vy, vz, wx, wy, wz]
  kp: [100, 100, 100, 50, 50, 50]
  kd: [20, 20, 20, 10, 10, 10]
  weight: 100.0
  priority: 0
```

`base_frame` 이 universe 가 아니면 오차 · `v_des` · `a_ff` · Jacobian 행이 모두 **base 축**이다 (base 는 한 tick 안에서 world 에 고정으로 본다). `CoMTask` 는 `kp` · `kd` (각 3) · `weight` · `priority`, `MomentumTask` 는 `mode` (`"angular_regularize"` / `"full_track"`) · `weight` · `priority` 를 받는다.

### 제약 키

```yaml
joint_limit:
  dt: 0.002              # 제어 주기 [s]
  position_margin: 0.05  # [rad]
  velocity_margin: 0.1   # [rad/s]
  acceleration_max: 50.0 # 선택 [rad/s²] scalar 또는 관절별 — 같은 행에 |a| ≤ a_max 를 교차 (collapse 뒤, 상한 밖 box 는 ±a_max 로 절단)
  viability_acceleration: 30.0 # 선택 [rad/s²] (헤더)
torque_limit:
  tau_scale: 1.0         # (0, 1] effort 한계 배율
  rate_max: 1000.0       # 선택 [N·m/s] scalar 또는 관절별 — 같은 행에 τ_prev ± rate·dt (τ_prev 는 tau_valid tick 의 τ, 첫 tick 은 effort 만)
  dt: 0.002              # rate 의 제어 주기 [s]
contact_accel:
  baumgarte: {kp: [..6], kd: [..6]}   # 선택 — a_c* = −Kp⊙e − Kd⊙v_c, anchor 는 접촉 활성화 edge 에 latch (재 latch · 접촉별 Kp 배율: 헤더)
  terrain_height: 0.0    # 선택 [m] — anchor z 를 이 값으로
  inactive_lambda: regularize   # | zero — 비활성 접촉의 예약 행에 I·λ = 0 (warm_start: previous_result_reset_mu 필요)
  soft_axes: [0, 0, 0, 0, 0, 0]  # 선택 (헤더)
```

Free-flyer root 의 6 DoF 는 행이 없다. margin 은 관절별로 clamp 한다. 선택 키는 키가 없으면 행을 더하지 않고 기존 바이트 그대로다; preset 으로 `torque_limit` 을 끄면 rate 도 꺼진다. 접촉 활성화 ramp 시간의 기본값 `tsid.contacts_default_ramp_sec` 은 rtc_tsid 가 아니라 소비 컨트롤러가 읽는다.

## 디렉토리

```
rtc_tsid/
├── include/rtc_tsid/   # 공개 헤더 (하위: core, tasks, ...)
├── src/                # 구현
└── test/               # GTest (urdf/, golden/ fixture)
```

`CMakeLists.txt` 의 `add_tsid_gtest` 등록이 테스트 파일과 바이너리 대응의 SSoT 다. 한 바이너리를 여러 파일이 공유하므로 한 파일만 돌리려면 그 바이너리에 `--gtest_filter` 를 준다. 합성 17-DoF tree (`test/urdf/tree_17dof.urdf`) 는 어떤 로봇의 모델도 아니다.

## 문제 해결

| 증상 | 원인 | 조치 |
|---|---|---|
| `Unknown formulation_type` | `formulation_type` 이 `wqp`/`hqp` 가 아니다 | YAML 값 수정 |
| `SE3Task` init 이 `std::runtime_error` | `base_frame` 누락 (strict) | `base_frame` 을 쓴다. world 기준이면 `"universe"` |
| 태스크가 reference 를 못 받고 identity 를 추종 | `name` 이 YAML key 와 다르다 | `name` 을 key 와 같게 |
| `SE3Task` init 이 locked 로 throw | 캐시의 첫 `Update` 뒤에 지었다 | 첫 `Update` 전에 짓는다 |
| `qp_converged == false` | 해가 비유한이다 (ProxQP 가 SOLVED 여도 그렇게 보고하고, 다음 solve 는 warm start 없이 시작한다) | 입력 (`M` · `h` · `q` · `v` · 목표) 의 유한성 확인 |
| `tau_valid == false` | 그 tick 의 solve 가 비수렴 (`qp_status` 1 · 2 · −2 · −3) 또는 τ 비유한 — `tau` · `a_opt` · `lambda_opt` 는 직전 valid 값 | `qp_status` · `rows_dropped` · `n_eq_used` · `n_ineq_used` 로 분류, 소비자가 fallback |
| 부동 모델 init throw | YAML `floating_base`·`n_actuated` 가 모델과 다름, root 뒤 관절이 1-DoF 아님, posture `kp`/`kd` 목록 길이 | 키를 맞추거나 지운다 |
| 거짓 `PRIMAL_INFEASIBLE` | 전처리기가 placeholder 스케일 | `QPSolverConfig::update_preconditioner` (헤더 주석) |

## 더 읽기

- NUM-7 입력 유한성 가드의 근거·실측: [invariants-rationale.md](../docs/reference/invariants-rationale.md) §NUM-7 의 실측
- 테스트 명령 · 결과 읽기: [docs/testing.md](../docs/testing.md#결과-읽기)
- 규칙: [invariants.md](../agent_docs/invariants.md) (RT · ARCH-1 · ARCH-2)

## 의존성

[package.xml](package.xml) · MIT. `pinocchio` (강체 동역학) · `proxsuite` (dense QP) · `rtc_math` (공유 SE(3) 오차) · `rtc_urdf_bridge` (`ReducedDynamicsProvider` 계약) · `yaml-cpp` · `eigen3_cmake_module`. `rtc_base` 는 test 전용이다 (`malloc_gate.hpp`).
