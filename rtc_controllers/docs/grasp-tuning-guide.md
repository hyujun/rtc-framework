# Force-PI Grasp Controller — 튜닝 가이드

`rtc::grasp::GraspController` 는 손가락별 스칼라 파지 파라미터 `s ∈ [0,1]` 의 미분 `ds` 를
outer-loop PI 출력으로 쓰는 **position-rate 힘 제어기**다. 관절 토크를 지령하지 않으므로 위치
제어 하드웨어에서도 힘 제어가 성립한다. thumb + 접촉한 손가락 하나로 파지 성공을 판정하는 비대칭
FSM 을 돌리고, deformation guard + anomaly-trigger grip tightening 으로 안전 한계를 건다.
핵심 튜닝 축은 (1) `Kp`/`Ki` 의 응답 대 안정성, (2) `delta_s_max` 의 파손 한계,
(3) `f_contact_threshold` 의 false-latch 마진, (4) `settle_*` 의 수렴 판정 엄격도다.

`integrated_bringup` 의 `demo_joint` / `demo_task` 컨트롤러가 `grasp_controller_type: "force_pi"`
로 동작할 때 활성화된다.

- 구현: [grasp_controller.hpp](../include/rtc_controllers/grasp/grasp_controller.hpp), [grasp_controller.cpp](../src/controllers/grasp/grasp_controller.cpp)
- 타입/파라미터: [grasp_types.hpp](../include/rtc_controllers/grasp/grasp_types.hpp)
- YAML: [ur5e_p1a/demo_shared.yaml](../../integrated_bringup/config/ur5e_p1a/controllers/demo_shared.yaml) · [ur5e_p1b/demo_shared.yaml](../../integrated_bringup/config/ur5e_p1b/controllers/demo_shared.yaml) (`force_pi_grasp:` 블록)
- 로더: [demo_shared_config.cpp](../../integrated_bringup/src/support/demo_shared_config.cpp) (`ApplyForcePiBlock`)
- 테스트: [test_grasp_controller.cpp](../test/test_grasp_controller.cpp)

> **문서 구획.** §1–§3 은 컨트롤러 자체 (robot-agnostic — `rtc_controllers` 소유). §4–§8 은 배포
> 종속 (`integrated_bringup` 의 YAML·튜닝·계측 절차). §4 의 파라미터 표는 **코드 default 와 배포값을
> 두 열로 나눠** 싣는다 — 한 열로 합치면 어느 쪽이 실제로 도는 값인지 알 수 없다.

---

## 1. Controller 구조 개요

- **제어 변수**: 손가락별 스칼라 grasp parameter `s ∈ [0, 1]`
  - `q(s) = (1 − s) · q_open + s · q_close` 선형 보간 (`InterpolatePosture`)
  - PI 출력은 관절 토크가 아니라 closing 진행도의 미분 `ds`
- **피드백**: fingertip force sensor → delta-spike 가드 → **축별** Bessel 4차 LPF → norm → `f_measured`.
  **필터는 이 클래스가 갖지 않는다** — 호출자가 필터해서 넘긴다. `‖LPF(F)‖` 는 3축을 봐야 하는데
  `Update()` 는 이미 magnitude 로 접힌 값만 받기 때문이다. norm 이후에 필터를 걸면 zero-mean 축
  노이즈가 양의 DC (3축 가우시안이면 ≈1.6σ) 로 정류돼 `f_contact_threshold` 바로 밑에 영구히 깔린다.
  근거 전문은 `GraspController::Update` 의 선언부 주석이 SSoT
- **호스팅**: RT 루프에서 `Update(f_filtered, dt)` 호출 — [joint/compute.cpp](../../integrated_bringup/src/controllers/joint/compute.cpp) · [task/compute.cpp](../../integrated_bringup/src/controllers/task/compute.cpp) 의 `run_force_pi` 분기.
  먹이는 값은 `fingertip_force_mag_filt_grasp_` (가드+LPF 레인) 이며, raw wire 값인
  `grasp_state_.force_magnitude` 가 **아니다**
- **활성 범위**: `phase() != kIdle` 일 때만 hand trajectory 출력의 finger 관절을 덮어씀
- **명령 인터페이스**: `CommandGrasp(target_force)` / `CommandRelease()` (cross-thread atomic flag),
  `Reset()` (§2.7), `set_params()` / `set_target_force()` (즉시 발효)
- **입력 span 계약**: `f_filtered` 의 부족한 항목은 **0 N 으로 읽고** 초과 항목은 무시한다 — 짧은
  span 에 throw 하지 않는 RT-safe 경로 (`ShortForceSpanIsZeroPadded`)

### 1.1 손가락 구성은 런타임 값이다

손가락 수와 **손가락별 DoF 는 모두 `Init(std::span<const FingerConfig>, …)` 이 정하는 런타임
값**이다. `kMaxGraspFingers` / `kMaxDoFPerFinger` (각 8) 는 per-finger 저장소를 고정 크기로
유지하기 위한 컴파일타임 상한일 뿐, 루프는 언제나 런타임 개수까지만 돈다 (RT no-alloc).
DoF 는 손가락마다 **달라도 된다** — 로더가 각 손가락의 posture 배열 길이에서 추론한다.

배포된 두 구성이 그대로 예시다:

| variant | 손가락 | DoF |
|---|---|---|
| `ur5e_p1a` | thumb, index, middle | 3 / 3 / 3 |
| `ur5e_p1b` | thumb, index, middle, ring | **4 / 3 / 2 / 1** |

`GraspControllerRaggedTest` (`HandlesHeterogeneousFingerDoF`) 가 이 경로를 못박는다.
YAML 에서 이름 목록을 바꾸는 방법은 §7.1.

### 1.2 thumb + 접촉한 손가락 하나로 진행을 판정한다

전이 판정은 **thumb 의 접촉 + 그 밖의 아무 손가락 하나**의 접촉을 요구한다. 어느 슬롯이 thumb
인지는 `finger_names` 에서 `"thumb"` 을 찾아 정하고 (`GraspParams::thumb_finger_index`),
목록에 없으면 슬롯 0 으로 낙하하며 WARN 을 남긴다. 손가락이 2개 미만인 구성에서는 파트너가
존재하지 않으므로 가용한 손가락 **전부**의 접촉을 요구한다. 나머지 손가락은 접촉 여부와
무관하게 진행을 막지 않는다.

설계 의도는 세 가지다.

1. **2-finger pinch grasp 를 1급으로 지원** — 대향 파지가 실제 조작 대부분을 차지.
2. **후행 손가락의 late contact 을 선택적 참여로** — 접촉하면 force control 에 편입, 접촉 못 해도
   grasp 실패로 판정하지 않음.
3. **어느 손가락이 대향인지는 판정 전에 알 수 없다** — thumb 만 고정하고 파트너는 열어 둔다.

그 결과 각 phase 에서 후행 손가락은 "참여자" 또는 "관찰자" 역할을 가변적으로 수행한다 (§2 상세).
`ApproachingTransitionsWithoutMiddleContact` / `ApproachHoldsWhenThumbCannotContact` /
`ApproachingTransitionsOnThumbPlusMiddleWhenIndexNeverContacts` /
`ApproachHoldsWhenOnlyTheThumbContacts` 가 네 방향을 못박는다.

> ⚠ **`finger_names` 재정렬로 판정 쌍을 바꾸려 하지 말 것.**
> `finger_names` 는 **자세 블록(`q_open`/`q_close`) 과 thumb 슬롯만** 고른다. 힘 입력은
> `f_feed[f] = fingertip_force_mag_filt_grasp_[f]` 로 **grasp 손가락 f ↔ 지문 센서 슬롯 f** 가
> 인덱스로 박혀 있고, 구동 관절은 `hand_finger_joint_map[f]` 로 **위치 기반 시퀀스**이며
> `finger_names` 와 무관하게 파싱된다. 따라서 이름만 재정렬하면 **자세 · 센서 · 관절이 3중으로
> 어긋난다** — 컴파일도 되고 기동도 되며 증상은 "왜 이 손가락이 이상하게 움직이지" 뿐이다.
> 애초에 재정렬할 이유도 사라졌다: 판정 쌍은 이제 순서가 아니라 접촉이 정한다.
>
> 셋을 함께 돌리는 것도 일반적으로는 불가능하다: `ur5e_p1b` 의 센서 레인 순서는 tree-model
> `tip_links` 순서에 묶여 있다 (그 YAML 주석의 Stage A-3 — `fingertip_data_[f] ↔
> fingertip_rotations_[f]` 페어링).

> **왜 pull estimator 의 `opposing_mask` 를 주입하지 않는가.** `contact_detected` 는
> `UpdateApproaching` 안에서만 세워지므로, 관측 쌍이 그것을 **대체**하면 파트너가 서보되지 않는
> 파지가 나오고, **대체하지 않으면** 마스크는 부분집합 필터에 그쳐 위 규칙과 같은 tick 에 래치한다.
> 게다가 그 마스크는 `ring` 을 보지 못한다 (`tips.tip_names` 는 WBC 의 `tsid.contacts` 와 같은 link
> 집합이다). 오프라인에서 두 관점을 대조하려면 `grasp_diag.csv` 의 `contact_<finger>` 와
> `pull_estimator.csv` 의 `touch_mask`/`opposing_mask` 를 `tick` 키로 병합한다.

---

## 2. 상태 머신 (`GraspPhase`)

```
                CommandGrasp              thumb + 하나 접촉         contact_settle_time 경과
   Idle ──────────────────────► Approaching ──────────────► Contact ──────────────────────┐
     ▲                             │  ▲                                                   │
     │                             │  └── s=1.0 도달해도 머무름 (접촉 판정 계속, 실패 없음)  │
     │                             │                                                      ▼
     │                             │                                                 ForceControl
     │                             │                                                      │
     │                             │                          램프 완료 & |e_f|≤ε 를 settle_time 유지
     │                             │                                                      ▼
     │        Releasing ◄──────────┴──────────── CommandRelease ─────────────────────► Holding
     │            │                                                                       │
     └────────────┘  모든 s ≤ 0.01                     slip 또는 force drop → f_desired ↑ ─┘
                                                       (grip tightening, 상한 f_max_multiplier)

   Reset() : 어느 phase 에서든 → Idle (플래그 2개 drop + finger state reset)  — §2.7
```

### 2.1 Idle (`UpdateIdle`)
- `grasp_requested_` 플래그 set → finger state 전부 reset 후 `kApproaching` 진입
- 리셋할 필터 tail 은 없다 (상류 뱅크는 contact_stop 과 수명을 공유하며 warm 하게 유지된다) —
  즉 grasp 시작 첫 tick 의 `f_measured` 는 0 에서 램프하지 않고 실측값이다
- 그 외는 현 자세 hold. `release_requested_` 는 무조건 drop (이미 Idle)

### 2.2 Approaching (`UpdateApproaching`)
- 접촉되지 않은 finger 만 `s += approach_speed · dt`, `s ≤ 1.0` clamp
- finger 별 `f_measured > f_contact_threshold` 면 `contact_detected=true` latch,
  `s_at_contact`/`integral_error`/`K_contact_est=1.0` 초기화
- **전이 조건**: 인덱스 0·1 의 `contact_detected` (§1.2) → `kContact`
- **실패 조건 없음**: `s = 1.0` 까지 닫혔는데 미접촉이어도 **이 phase 에 머무르며 접촉 판정을
  계속 돌린다**. 접촉은 시간 제한이 아니라 사건이고 힘은 늦게 들어올 수 있기 때문 (물체가 미끄러져
  들어옴 / 팔이 이동 중 / fingertip lane 의 뒤늦은 복구). 늦은 접촉이 잡히면 `s_at_contact = 1.0`
  이 되고, 이후 force control 은 `s` 상한에 막혀 **여는 방향으로만** 권한을 갖는다 (deformation
  guard 보다 clamp 가 먼저 작용)
- **RELEASE 를 소비한다** — phase 함수 *맨 앞*에서 (`kForceControl`/`kHolding` 은 맨 뒤). 여기에는
  경쟁 전이 (`kContact`) 가 있어 뒤에 두면 접촉 성립 tick 의 early return 이 플래그를 건너뛴다.
  위 "실패 조건 없음" 과 한 세트다 — 접촉 없는 grasp 를 빠져나오는 유일한 길이며, 없으면 phase
  미러가 non-Idle 로 남아 `grasp_controller_type` 전환(quiet gate)과 BT `ForcePIRelease`
  (phase==idle 대기)가 함께 막힌다
- 후행 손가락은 전이 시점의 `s` 값 그대로 freeze 된 채 다음 phase 로 진입

### 2.3 Contact (`UpdateContact`)
- `contact_settle_timer_ ≥ contact_settle_time` 까지 자세 유지
- 만료 시 `f_desired=0`, `integral_error=0`, `integrator_frozen=false` 로 **모든 finger** 재설정 후
  `kForceControl` 진입
- 목적: 충돌 직후 force 신호 transient/ringing 을 (상류) LPF + 시간으로 안정화
- 튜닝 핸들: `contact_settle_time`

### 2.4 ForceControl (`UpdateForceControl`)
- **접촉된 finger 만** 처리 (`if (!fs.contact_detected) continue;`)
  - `f_desired = min(f_desired + f_ramp_rate · dt, active_target_force)` (force reference ramp)
  - `ds = ComputeAdaptivePI(f, dt)` → `ApplyDeformationGuard(f, ds)` → `s += ds · dt`, clamp `[0,1]`
- 접촉된 모든 finger 가 **`f_desired == active_target_force` (램프 완료) 이고**
  `|f_desired − f_measured| ≤ settle_epsilon` → `force_settle_timer_ += dt`
- `force_settle_timer_ ≥ settle_time` → `kHolding` 전이
- 어느 하나라도 미수렴이면 `force_settle_timer_ = 0` 리셋
- 도중 `release_requested_` → `kReleasing` 즉시 전이

> **램프 완료 요구가 이 판정의 핵심이다.** 없으면 판정하는 것이 "목표힘에 수렴했다" 가 아니라
> "램프가 지금 측정힘 근처를 지나간다" 가 된다. 왜 그것이 배포 파라미터에서 상시 발현했는지는
> `GraspParams::settle_epsilon` 선언부 주석과 `UpdateForceControl` 의 수렴 판정 주석이 SSoT이고,
> 운용상의 결론만 §4.5 에 싣는다. 회귀는 `HoldingIsNotEnteredWhileForceIsShortOfTarget` 가 잡는다.

> **주의**: `all_settled` 는 Approaching 에서 접촉이 래치된 손가락 전부를 집계한다 (thumb + 파트너,
> 같은 구간에 닿은 손가락이 더 있으면 그것도). 접촉 못 한 손가락은 settle 검사에서 제외된다 (PI 가
> 돌지 않으므로 의미상 일관).

### 2.5 Holding (`UpdateHolding`)

tick 당 실행 순서가 곧 의미이므로 순서대로 적는다.

1. **감쇠 (무조건)** — `f_desired > active_target_force` 이면
   `f_desired ← max(f_desired − grip_decay_rate · dt, active_target_force)`.
   anomaly 가 해소된 뒤에만 도는 게 아니라 **매 tick 돈다**
2. **PI + deformation guard** 로 `s` 유지 (접촉된 finger 만) — ForceControl 과 동일
3. **이상감지 (per-finger)** — `df/dt < −df_slip_threshold` (슬립 의심) **또는**
   `f_measured < f_slip_fraction · active_target_force` (목표 대비 비율 이하) 중 하나라도 만족하면
   `f_desired ← min(f_desired + grip_tightening_rate · dt, active_target_force · f_max_multiplier)`

1 과 3 이 같은 tick 에 함께 돌 수 있으므로 anomaly 지속 중의 **순 상승률은
`grip_tightening_rate − grip_decay_rate`** 다 (배포값 기준 0.4 N/s).

두 이상감지 조건의 성격이 다르다: `df/dt` 는 **사건**, `f_slip_fraction` 비교는 **상태**(조건이 참인
동안 매 tick 재발화). 그래서 보정량은 반드시 rate 여야 한다 — per-tick 비율이었을 때 grip force 가
`control_rate` 의 함수였다. 근거 전문은 `GraspParams::grip_tightening_rate` 선언부 주석이 SSoT이고,
`GripTighteningIsIndependentOfControlRate` 가 rate-독립성을 못박는다.

**integrator 동결은 건드리지 않는다.** 동결의 유일한 권한은 같은 tick 앞에서 이미 돈
`ApplyDeformationGuard` 이고, 여기서 풀면 guard 가 얼리고 이 분기가 녹이는 교착이 매 tick
반복된다 (`AnomalyDoesNotThawDeformationGuardFreeze`). §3.3·§6.1 참조.

`release_requested_` → `kReleasing`.

### 2.6 Releasing (`UpdateReleasing`)
- **모든 finger** (접촉 여부 무관) `s -= release_speed · dt`, `s ≥ 0` clamp
- 모든 `s ≤ 0.01` 이면 finger state 전체 reset 후 `kIdle`

### 2.7 Reset — 이 컨트롤러가 손을 몰지 않는 tick

`Reset()` 은 phase 를 즉시 `kIdle` 로 되돌리고, GRASP·RELEASE 플래그를 **둘 다** drop 하며, finger
state 를 리셋한다. `Init()` 이 계산한 구성(손가락 배치·파라미터)은 건드리지 않고, `active_target_force`
도 유지한다 (setpoint 이지 state 가 아니며, GRASP 는 언제나 자기 목표를 들고 온다).

**왜 필요한가**: `Update()` 호출을 멈추는 쪽이 FSM 진행도 멈추므로, 제어법 전환이나 deactivate 로
중단된 grasp 는 플래그를 장전한 채 phase 중간에 얼어붙는다. 다음 `Update()` 가 — 그때 손이 무엇을
쥐고 있든 — 조이기를 재개하고, `phase()` 로 게이팅하는 관찰자는 아무도 지울 수 없는 non-Idle 값을
보게 된다. PI 법칙이 손을 몰지 않는 tick 과 활성화 시점에 `Reset()` 을 부르면 *"이 컨트롤러가 돌지
않으면 FSM 은 Idle"* 이 모든 호출 경로에 의존하는 성질이 아니라 **무조건적 성질**이 된다.

호출처는 두 컨트롤러의 lifecycle (`on_activate`) 과 compute 경로 (PI 가 비활성인 tick) 다.
RT-safe: 고정 크기 루프, 무할당, 무로깅. 상류 필터는 공유·warm 유지이므로 **필터 tail 을 버리지
않는다** — 복귀 첫 tick 이 0 에서 램프하지 않고 안정된 힘을 읽는다 (§2.1 과 같은 이유).

---

> **읽기 전에 — 적응 이득 스케줄링은 은퇴했다 (§6.9).** `K_est_max` 가 추정치의 seed 와 같아
> `gain_scale` 은 상수 `1/(1 + β)` = 0.769 이며, 이 pin 은 **최종 처분**이다. 아래 §3.2 · §4.1 ·
> §4.2 · §6.3 · §6.4 의 적응 분석과 시뮬 수치는 **적응이 켜진 상태를 가정한 설계 분석**이지 실기
> 거동이 아니다. 지금 로봇이 도는 값은 §4 의 "배포" 열과 §6.9 를 본다.

## 3. 제어 코어 (`ComputeAdaptivePI`)

```
e_f         = f_desired − f_measured
ΔF/Δs       = (f_measured − f_prev) / (s − s_prev)        # |Δs| > 1e-6 일 때만
K_contact   ← α · K_contact + (1−α) · (ΔF/Δs)             # EMA, α = alpha_ema
                                                          #   단 ΔF/Δs > 0 일 때만 갱신.
                                                          #   ≤0 이면 이전 추정치를 유지한다
                                                          #   (0 쪽으로 끌지 않는다)
gain_scale  = 1 / (1 + β · K_contact)                     # β = beta
Kp_eff      = Kp_base · gain_scale
Ki_eff      = Ki_base · gain_scale
∫e          ← clamp(∫e + e_f · dt, ±integral_clamp)       # frozen 일 땐 누적 안 함
ds          = clamp(Kp_eff · e_f + Ki_eff · ∫e, ±ds_max)
```

### 3.1 단위 분석
- `e_f` [N] · `Kp_base` [1/(N·s)] → `[1/s]` ✓ (`ds` 단위)
- `∫e_f dt` [N·s] · `Ki_base` [1/(N·s²)] → `[1/s]` ✓
- 즉 `Kp_base`/`Ki_base` 는 *force error 를 closing rate (s 진행률) 로 매핑*하는 이득

### 3.2 Gain scheduling — β 는 배율이 아니라 루프이득 상한이다

`K_contact_est` 는 "s 를 1만큼 닫으면 force 가 몇 N 오르는가" 의 접촉 강성 추정치다. 부드러운
물체면 작아 `gain_scale → 1` (full gain), 단단한 물체면 커져 `gain_scale` 이 줄고 진동/오버슈트가
억제된다. 노이즈 없는 시뮬에서 추정치는 참 강성을 **아래에서** 따라간다 (참 강성 10/20/50/100/200 에
대해 9.8/19.8/49.6/99.5/199.4). 이는 플랜트 점성의 계통 편향이다: Kelvin-Voigt 물체에서
`K_inst = K − D/τ` 이므로 절대 편향은 단단한 물체일수록, 상대 편향은 무른 물체일수록 크다.

여기서 `beta` 는 흔히 오해되는 것과 달리 **이득에 곱하는 배율이 아니라 루프이득의 상한**이다.
폐루프 수렴률이

```
λ = K · Kp_base · gain_scale = K · Kp_base / (1 + β·K)
```

이므로 K → ∞ 에서 `λ → Kp_base / β` 로 **포화한다**. 즉 물체가 아무리 단단해도 수렴이 그보다
빨라지지 않고, 최단 시상수는 `τ_min = β / Kp_base` 로 β 혼자 결정한다. β=0.03 · Kp_base=0.02
에서 `τ_min = 1.5 s`. β 를 올리는 것은 "이득을 조금 낮추는" 것이 아니라 **모든 파지의 속도 상한을
낮추는** 행위다 (§6.3).

> **배포는 `β = 0.3` · `K_est_max = 1.0` (pin) 이라 `gain_scale` 이 상수 0.769 이고, 위 λ·τ_min
> 식은 실기 거동을 서술하지 않는다 (§6.9).** 아래에 나오는 `β = 0.03` 은 적응을 켤 때를 가정한
> 분석값이며 배포 YAML 의 값이 아니다. 추정기 자체의 참값 추종과 `alpha_ema` 의 유효성은
> `GraspStiffnessEstimationTest` 가 고정한다.

### 3.3 Anti-windup
- `integrator_frozen` 은 `ApplyDeformationGuard` 가 `remaining ≤ 0` 또는
  `remaining < 10% · delta_s_max` 일 때 set
- **해제 주체는 `ApplyDeformationGuard` 뿐이다** — `remaining ≥ 10% · delta_s_max` 로 여유가
  회복되면 스스로 푼다 (else 분기). 즉 동결은 guard 가 걸고 guard 가 푸는 닫힌 계약이다
- 그 밖에 플래그가 `false` 가 되는 곳은 **상태 자체가 리셋되는 지점**뿐이다: 접촉 latch
  (Approaching), Contact→ForceControl 진입, `ResetFingers()` (Init / `Reset()` / Idle→Approaching /
  Releasing→Idle)
- **Holding 의 slip 보정은 동결을 풀지 않는다** — 풀면 연체에서 영구 교착이 난다
  (§2.5, §6.1). `AnomalyDoesNotThawDeformationGuardFreeze` 가 회귀를 잡는다

---

## 4. 파라미터 레퍼런스 (배포 종속)

**코드 default** 는 [grasp_types.hpp](../include/rtc_controllers/grasp/grasp_types.hpp) 의 `GraspParams`
필드 초기값, **배포값**은 `ur5e_p1a`·`ur5e_p1b` 의 `force_pi_grasp:` 블록이다 (두 variant 는 현재
동일). 두 열이 다른 행이 실제로 도는 값은 **배포값**이며, 굵게 표시했다. YAML 은 키가 있는 항목만
덮어쓰므로 (`ApplyForcePiBlock`), 키를 지우면 코드 default 로 되돌아간다.

### 4.1 PI 게인

| 파라미터 | 코드 default | 배포 | 단위 | 영향 | 너무 크면 | 너무 작으면 |
|---|---|---|---|---|---|---|
| `Kp_base` | 0.02 | 0.02 | 1/(N·s) | 비례 응답 | 진동/오버슈트 | 수렴 느림 |
| `Ki_base` | 0.002 | 0.002 | 1/(N·s²) | 정상상태 오차 제거 | 와인드업, 한계사이클 | steady-state offset 잔존 |
| `integral_clamp` | 0.1 | 0.1 | N·s | `∫e` saturation | wind-up | 큰 외란 회복 느림 |

> 설계 노트: 유효 비례 이득 `Kp_base · gain_scale` 은 고정값이 아니라 강성 추정을 따라 내려간다
> (§3.2). 접촉 직후에는 `K_contact_est` 가 1.0 seed 라 `gain_scale ≈ 0.971` → `Kp_eff ≈ 0.0194`
> 로 거의 full gain 이다. 다만 **이 시점의 힘 오차는 최대가 아니라 음수다** — `UpdateContact` 가
> `kForceControl` 진입 시 `f_desired` 를 0 으로 리셋하고 램프가 거기서 출발하므로, 첫 tick 의
> `e_f ≈ 0 − f_measured ≈ −0.8 N` (배포 `f_contact_threshold`) 이고 `ds ≈ −0.016` 으로 잠깐 **여는**
> 방향이다. 추정이 수렴하면 `gain_scale` 은 K=20 에서 0.628, K=200 에서 0.143 까지 내려간다.
>
> 따라서 **`ds_max` 여유가 가장 좁은 순간은 접촉 직후가 아니라 램프 중반의 무른 물체**다: 오차는
> 램프가 목표에 다가갈수록 커지는데 `gain_scale` 은 무른 물체일수록 덜 깎이기 때문이다 (K=10 에서
> 0.769). `alpha_ema=0.95` 의 추정 시상수는 500 Hz 에서 40 ms 라 그 시점에는 이미 수렴해 있다.
> `Kp_base` 를 올릴 때 확인할 지점은 접촉 순간이 아니라 그 구간이다.

### 4.2 Gain scheduling

| 파라미터 | 코드 default | 배포 | 의미 |
|---|---|---|---|
| `alpha_ema` | 0.95 | 0.95 | stiffness EMA 계수. 클수록 추정이 느리고 매끄럽다 |
| `beta` | 0.3 | 0.3 | 루프이득 상한 — `τ_min = β/Kp_base` (§3.2). pin 상태에서는 이 값 혼자 상수 `gain_scale` 을 정한다 |
| `K_est_max` | 1.0 | 1.0 | `K_contact_est` 상한. seed 와 같으므로 **적응 비활성 — 최종 처분** (§6.9) |

> **세 값 전부 고정이다 (§6.9).** 아래 튜닝 지침은 적응이 켜진 가상 상태를 다루는 설계 기록이며
> 배포에서 움직일 손잡이가 아니다. `K_est_max` 를 올려 적응을 켜지 말고, `β` 도 pin 상태에서
> **모든 파지의 이득을 바꾸는 값**이라 단독으로 움직이면 안 된다.

튜닝 (적응이 켜진 상태 가정):
- **`beta` 는 속도 상한 손잡이다.** 진동하면 ↑, 느리면 ↓ — 다만 올릴 때 잃는 것은 "이득 조금" 이
  아니라 *가장 단단한 물체에서의 도달 시간 전부*다. 0.03 은 `τ_min = 1.5 s` 로, K∈[10,200] 전
  구간이 BT 의 10 s 예산 안에 들어오도록 잡은 값 (§6.3). 0.1 이상으로 올리기 전에 그 예산을
  먼저 확인할 것
- **`alpha_ema` 는 추정기의 시상수**다. 힘 센서 노이즈가 커서 `K_inst = ΔF/Δs` 가 튀면 ↑ (0.98),
  물체 강성이 파지 중에 변해 추종이 늦으면 ↓ (0.9). 추정이 참값에 붙는 데 걸리는 시간과
  노이즈 민감도의 교환이다
- 두 손잡이는 **축이 다르다**: `alpha_ema` 는 추정이 얼마나 빨리 옳아지는가, `beta` 는 옳아진
  추정으로 얼마나 이득을 깎는가. 진동을 잡을 때는 `beta`, 추정이 헛도는 것 같을 때는 `alpha_ema`

> **무엇을 보고 이 둘을 움직이는가.** 추정치는 `<secondary>/grasp_state` 의
> `finger_stiffness_est` 로 나온다 — `alpha_ema` 를 조정할 근거는 이 필드의 시계열이지
> 도달 시간이 아니다. 도달 시간은 `beta` 와 뒤섞여 있어 어느 손잡이가 원인인지 못 가른다.
>
> | 관찰 | 해석 | 손잡이 |
> |---|---|---|
> | 파지 내내 정확히 `1.000` | `K_est_max` pin (현재 배포) — 적응 자체가 꺼져 있다 | 없음. §6.6 |
> | 참값 근처에서 매끄럽게 수렴 | 정상 | 없음 |
> | tick 마다 크게 요동 | 노이즈가 `ΔF/Δs` 를 지배 | `alpha_ema` ↑ (0.98) |
> | 접촉 후에도 seed 부근에 오래 머묾 | 추정이 너무 느리다 | `alpha_ema` ↓ (0.9) |
> | 단조 상승 후 안 내려옴 = 부풀어오름 | §6.6 의 흡수 상태. **튜닝으로 못 고친다** | 없음 — pin 이 막는다 (§6.9) |
> | `0.000` | 이번 tick 에 계산 안 함 (E-STOP). 무른 접촉이 아니다 | — |
>
> `finger_stiffness_est` 는 `finger_filtered_force` 와 **함께** 본다: 후자의 정지 구간
> 표준편차가 §6.6 이 말하는 σ 이고, 요동의 원인이 추정기인지 센서인지를 그 둘의 대조가 가른다.

### 4.3 Force 임계/목표

| 파라미터 | 코드 default | 배포 | 단위 | 의미 |
|---|---|---|---|---|
| `f_contact_threshold` | 0.2 | **0.8** | N | Approaching → `contact_detected` latch 임계값 |
| `f_target` | 2.0 | 2.0 | N | 목표 grip force (YAML 기본 목표) |
| `f_ramp_rate` | 1.0 | **2.0** | N/s | `f_desired` ramp 속도 |
| `f_max_multiplier` | 2.0 | 2.0 | — | Holding 최대 허용 force = `active_target_force · this` |
| `f_slip_fraction` | 0.5 | 0.5 | — | `f_measured < active_target_force · this` 면 grip 상실로 판정 |
| `grip_tightening_rate` | 0.5 | 0.5 | N/s | grip 상실 동안 `f_desired` 상승 속도 |
| `grip_decay_rate` | 0.1 | 0.1 | N/s | `active_target_force` 로 되돌아오는 감쇠 속도 |
| `df_slip_threshold` | 5.0 | 5.0 | N/s | 슬립 판정 `df/dt` 임계 |

> **`f_target` 이 아니라 `active_target_force` 다.** ramp 상한, `f_max_multiplier` 곱셈 기준,
> `f_slip_fraction` 비교 기준, 감쇠 바닥 — 넷 다 `active_target_force` 를 본다. 이 값은
> `CommandGrasp(target_force)` (BT 의 `target_force_N` 포트) 나 `set_target_force()` 로 런타임에
> 바뀌므로, **YAML 의 `f_target` 은 아무도 GRASP 에 목표를 실어 보내지 않을 때의 기본값**일 뿐이다.

`grip_tightening_rate` 와 `grip_decay_rate` 는 같은 축의 짝이고 **둘의 비가 조임/풀림 비대칭**이다
(배포 5:1). anomaly 지속 중 순 상승률은 `tightening − decay` = 0.4 N/s (§2.5).

튜닝 가이드:
- `f_contact_threshold`: 센서 noise floor 의 **5σ** 위로 (false latch 방지). 너무 높으면 가벼운 물체
  인식 실패. 배포가 코드 default 의 4배인 것이 실측 반영 결과다
- `f_target`: 물체 grip-failure 한계의 50% 정도에서 시작
- `f_ramp_rate`: `settle_*` 와 독립이다 (§4.5) — 램프 속도는 도달 시간에만 영향

### 4.4 Rate / saturation

| 파라미터 | 코드 default | 배포 | 단위 | 의미 |
|---|---|---|---|---|
| `ds_max` | 0.05 | 0.05 | 1/s | PI 출력 saturation |
| `delta_s_max` | 0.15 | 0.15 | — | 접촉 후 추가 closing 허용 한계 (변형 가드) |

튜닝:
- `ds_max` 너무 작음 → 응답 느림; 너무 큼 → deformation overshoot
- `delta_s_max` 너무 작음 → stiff object 에서 force 형성 전에 한계 도달 (§6.2); 너무 큼 → 손가락이
  물체 파괴

### 4.5 FSM 타이밍

| 파라미터 | 코드 default | 배포 | 단위 | 의미 |
|---|---|---|---|---|
| `approach_speed` | 0.2 | **0.4** | 1/s | Approaching 의 `ds/dt` (배포 기준 open→close 2.5 s) |
| `release_speed` | 0.3 | 0.3 | 1/s | Releasing 의 `ds/dt` |
| `contact_settle_time` | 0.1 | 0.1 | s | Contact phase dwell |
| `settle_epsilon` | 0.1 | **0.5** | N | 수렴 판정 threshold (배포는 `f_target=2.0` 의 25%) |
| `settle_time` | 0.3 | 0.3 | s | 수렴 유지 시간 |

> **`settle_*` 는 `f_ramp_rate` 와 무관하다.** dwell 은 램프가 목표에 닿은 뒤에만 시작하므로
> (§2.4), 이 둘을 정할 때 램프 속도를 고려할 필요가 없다.

### 4.6 필터

| 파라미터 | 코드 default | 배포 | 단위 | 의미 |
|---|---|---|---|---|
| `lpf_cutoff_hz` | — | 25.0 | Hz | Bessel 4차 LPF cutoff |

**`GraspParams` 에 없다.** YAML 키는 `force_pi_grasp.lpf_cutoff_hz` 그대로지만, 값은
`DemoSharedConfig::force_pi_lpf_cutoff_hz` 를 거쳐 **컨트롤러의 축별 필터 뱅크**로 간다 (§1).
25 Hz 의 group delay ≈ 20 ms 로 force PI 의 outer-loop bandwidth 대비 여유가 충분하다.

이 cutoff 는 contact_stop 의 `fsm.contact_stop_force_lpf_cutoff_hz` (배포 50 Hz) 와 **독립**이다.
둘은 같은 guarded 입력을 받는 별개 뱅크이며, 요구가 반대이기 때문에 합치지 않는다 — contact_stop 은
지연이 곧 손 이동 거리인 래치라 저지연을, force_pi 는 tick 당 미분으로 slip 을 보는 서보라
저노이즈를 원한다. 가드(`fsm.contact_stop_force_guard_*`)는 반대로 **공유**한다: wire 아티팩트
거부는 신호원의 성질이라 소비자별로 다를 이유가 없다.

---

## 5. 권장 튜닝 워크플로 (배포 종속)

단계마다 `<secondary>/grasp_state` 토픽 (`grasp_phase`, `finger_filtered_force`, `finger_s`,
`finger_force_error`, `finger_stiffness_est`, `grasp_target_force`) 을 CSV 로 로깅하여 검증한다.

### Step 1 — 센서 baseline
- 자유공간에서 hand 를 여러 차례 open/close 시키며 `force_magnitude[..]` 의 noise σ 측정
- **설정**: `f_contact_threshold ≥ 5σ`. 배포값 0.8 N 이 그 결과이며, 코드 default 0.2 N 은 실기
  노이즈에 비해 낮다

### Step 2 — Approach 단독 검증
- 테스트 물체 없이 `CommandGrasp()` → `s` 가 1.0 까지 ramp 된 뒤 **kApproaching 에 머무르는지**
  확인 (kIdle 로 abort 되지 않는다). 되돌리려면 `CommandRelease()` — 이 검증이 곧 release 경로 점검
- 이어서 손 안에 물체를 넣어 늦은 접촉이 잡히는지 확인 → `s_at_contact = 1.0` 으로 Contact 전이
- 테스트 물체 있음 → Contact 전이 시점에 thumb 과 파트너 손가락의 `f_measured` 가 노이즈 수준을 충분히
  넘는지 확인
- 충격이 크면 `approach_speed` ↓ (배포 0.4 → 0.2 등)

### Step 3 — Open-loop ramp 검증
- 임시로 `Kp_base=0`, `Ki_base=0` 으로 설정 (또는 테스트 YAML 분리)
- Contact → ForceControl 진입 후 `s` 가 변하지 않아야 함 (PI 출력 0)
- `f_measured` 가 (상류) LPF 통해 안정적으로 관측되는지 확인. 발행되는
  `GraspState.finger_filtered_force` 가 바로 이 값이다
- `f_desired` ramp 동작과 실제 `f_measured` 의 괴리 관찰

### Step 4 — P 이득 튜닝
- `Ki_base = 0` 유지
- `Kp_base` 를 0.005 → 0.04 로 점증하며 step response 관찰
- 진동 시작 직전 값의 **절반** 을 최종 `Kp_base` 로 채택
- 목표: 오버슈트 ≤ 5%, `0.5 s` 이내 접근 (강체 기준 — 무른 물체는 §6.3 의 시상수가 지배한다)

### Step 5 — I 이득 튜닝
- Step 4 에서 결정된 `Kp_base` 유지
- steady-state 잔존 오차를 보고 `Ki_base = Kp_base / τ_i`, `τ_i ≈ 5 · settle_time` 부터 시작
- `integral_clamp ≈ 0.5 · ds_max / Ki_base` 로 설정 (wind-up 방지)

### Step 6 — `beta` 튜닝

> **배포에서는 이 스텝을 돌지 않는다 (§6.9).** `beta` 는 적응이 켜져 있을 때만 손잡이이고,
> pin 상태에서는 상수 `gain_scale = 1/(1+β)` 를 혼자 정하므로 건드리면 물체와 무관하게 모든
> 파지의 이득이 바뀐다. 아래는 적응이 켜진 상태를 가정한 설계 기록이다.

- 강체(금속) + 연체(스펀지) 두 종류 테스트 물체로 교차 검증
- 진동 → `beta ↑` (0.03 → 0.05 → 0.1), 응답 부족 → `beta ↓` (0.03 → 0.02)
- **한 스텝 올릴 때마다 가장 단단한 물체의 도달 시간을 다시 잰다** — `beta` 는 배율이 아니라
  속도 상한이라 `τ_min = β/Kp_base` 가 그만큼 같이 늘어난다 (§3.2). 0.1 이면 `τ_min = 5 s` 로
  BT 의 10 s 예산이 사실상 소진된다 (§6.3)
- 강성 적응이 동작하므로 한 `beta` 로 두 물체군을 덮는 것이 원칙이다. 그래도 안 되면 `beta` 보다
  `alpha_ema` 를 먼저 본다 — 물체군 간 차이가 정상상태 이득이 아니라 추정 수렴 속도에서 오는
  경우가 있다 (§6.4)

### Step 7 — Deformation guard 점검
- 대상 물체 geometry 에서 `s_at_contact` 부터 `delta_s_max` 만큼 닫혔을 때 물체가 안전한지 물리 검증
- 파손 위험 시 `delta_s_max` ↓, 반대로 stiff object 에서 force 형성 부족 시 ↑ (§6.2)

### Step 8 — Anomaly / 장시간 hold 검증
- Holding 중 물체를 살짝 빼내어 slip 유도 → `df_slip_threshold` trigger 여부, `f_desired` 상승 후
  `grip_decay_rate` 로 복귀하는지 확인
- 30 s 이상 hold 에 외란 인가 → `f_desired` 가 `f_max_multiplier` 상한에 붙어 머무르지 않는지 확인

---

## 6. 알려진 이슈 / 주의사항

### 6.1 Deformation guard 의 integrator 동결은 자기 치유한다
`ApplyDeformationGuard` 는 `remaining ≥ 10% · delta_s_max` 로 여유가 회복되면 `integrator_frozen`
을 스스로 해제한다. 동결은 guard 가 걸고 guard 가 푸는 닫힌 계약이며, 다른 어떤 코드도 이 플래그를
건드리지 않는다 — anomaly 분기가 이걸 풀면 연체에서 영구 교착이 난다 (§2.5, §3.3).

### 6.2 물체가 물러서 목표힘에 도달할 수 없는 경우
`delta_s_max` 가 접촉 후 추가 closing 을 제한하므로 도달 가능한 최대 정적 힘은
`f_at_contact + K · delta_s_max` 다 (K = 물체 강성 [N/Δs], `f_at_contact` = latch 시점의 **정적**
힘). 순수 탄성체면 `f_at_contact ≈ f_contact_threshold` 지만, 점성이 있는 물체는 접근 속도가 임계값
통과에 기여하므로 그보다 낮다.

이보다 `settle_epsilon` 이상 모자라면 `all_settled` 가 성립하지 않아 **kForceControl 에 머문다** —
거짓 Holding 대신 정직한 미수렴이다. BT 는 `grasp_timeout_ms` 로 이를 실패로 처리한다.

- 시뮬 (배포 파라미터, `f_target=2.0`, Kelvin-Voigt 점성 포함): K≥10 이면 도달, K≤7 이면 미도달
- 점성 없는 물체라면 경계는 `K ≥ (f_target − settle_epsilon − f_contact_threshold) / delta_s_max`
  ≈ 4.7 로 내려간다. 즉 **경계값은 물체 모델에 따라 2배 이상 움직인다** — 위 K 수치를 다른 물체에
  그대로 옮기지 말 것
- 조정 축은 `delta_s_max` ↑ 또는 `f_target` ↓ 이며, 전자는 물체 파괴 위험과 직접 맞바꾼다

### 6.3 Holding 진입까지의 소요 시간
Holding 진입은 **feedforward 구간 + 폐루프 수렴**의 합이다.

feedforward 하한은 물체와 무관하게 고정이다 — `contact_settle_time` (0.1 s) + 램프
(`f_target / f_ramp_rate` = 1.0 s) + `settle_time` (0.3 s) = **1.4 s**.

폐루프 부분의 시상수는 `τ = 1/λ = (1 + β·K) / (K · Kp_base)` 다 (§3.2). K 에 단조 감소하되
`τ_min = β/Kp_base = 1.5 s` 에서 **포화한다** — 강성 추정이 살아 있으므로 단단한 물체라고 무한히
빨라지지 않는다. 적응을 켠 `β = 0.03` 의 시뮬 결과 (Kelvin-Voigt 물체, D=1.0, 500 Hz, 노이즈 0):

| K [N/Δs] | 200 | 100 | 50 | 20 | 10 | 7 |
|---|---|---|---|---|---|---|
| τ (모델) | 1.75 s | 2.0 s | 2.5 s | 4.0 s | 6.5 s | — |
| Holding 진입 (시뮬) | 3.64 s | 4.03 s | 4.64 s | 6.41 s | 9.34 s | 도달 못 함 |
| `K_contact_est` (시뮬) | 199.4 | 99.5 | 49.6 | 19.8 | 9.8 | 6.4 |

모델 `1.4 s + τ` 는 시뮬 결과의 **하한**으로 읽는다 (0.5–1.4 s 낙관적) — 램프와 폐루프가 겹치는 구간,
그리고 접촉 직후 추정이 아직 seed 근처인 구간을 세지 않기 때문이다. 경향은 정확하다:
무른 물체일수록 폐루프 항이 지배한다.

- BT `grasp_timeout_ms` (예: [pick_and_place_force_pi.xml](../../ur5e_bt_coordinator/trees/pick_and_place_force_pi.xml) 의 10000) 와 함께 봐야 한다 — K=10 의 9.34 s 는 **예산의 93%** 로,
  이보다 무른 물체는 timeout 전에 Holding 에 못 든다. 여유가 필요하면 `beta` 를 내리거나
  `settle_epsilon` 을 완화한다
- **K ≤ 7 의 미도달은 `beta` 와 무관하다.** 그 경계는 §6.2 의 도달 가능 최대 정적 힘
  `f_at_contact + K · delta_s_max` 와 수렴 판정 문턱 `f_target − settle_epsilon` (= 1.5 N) 의
  관계다. 이 rig 의 `f_at_contact` 는 **0.4 N** 이고 (임계값 0.8 N 중 `D · approach_speed` = 0.4 N
  이 점성 몫이라 정적 성분은 그 절반), K=7 이면 `0.4 + 1.05 = 1.45 N` 으로 1.5 N 에 **0.05 N**
  모자란다. 같은 식이 주는 경계는 `K ≥ (1.5 − 0.4)/0.15 = 7.33` 으로, 위 표의 "K=7 미도달 /
  K=10 도달" 과 맞는다. `beta` 를 아무리 내려도 이 경계는 움직이지 않는다.
  > `delta_s_max` 를 키워 이 경계를 내릴 때 모자란 양은 **0.05 N** 이지 `2.0 − K·delta_s_max`
  > 가 아니다 — 후자는 `f_at_contact` 를 빠뜨리고 판정 문턱 대신 목표력을 쓴 값이다. 이 손잡이는
  > 물체 파괴 위험과 맞바꾼다 (§5 Step 7)

### 6.4 `K_contact_est` 초기 transient
접촉 latch 시 `K_contact_est` 는 1.0 으로 reset 되므로, 실제 강성이 200 인 물체를 잡아도 **처음
몇 tick 은 `gain_scale ≈ 0.971` 의 거의 full gain 으로 돈다.** 다만 유효 이득이 가장 높은 이 구간이
힘 오차가 가장 큰 구간은 **아니다** — `f_desired` 가 0 에서 램프를 시작하므로 접촉 직후 오차는
음수이고, `ds` 가 `ds_max` 에 가장 가까워지는 것은 램프 중반의 무른 물체다 (§4.1 설계 노트).
`alpha_ema=0.95` 의 추정 시상수가 500 Hz 에서 40 ms 라 그 시점에는 추정이 이미 붙어 있다.

방어는 두 겹이다 — 첫 update 의 `Δs` 가 극히 작아 `K_inst = ΔF/Δs` 가 발산하는 것은
`kDeltaSEpsilon = 1e-6` 가드가 막고, `K_inst ≤ 0` (힘이 줄거나 s 가 후퇴) 인 표본은 EMA 에
반영하지 않아 추정치를 0 쪽으로 끌지 않는다 (§3).

`alpha_ema = 0.95` 에서 추정이 참값에 붙기까지 수십~수백 tick 이 걸리므로, 단단한 물체에서
오버슈트가 관찰되면 **정상상태 이득이 아니라 이 transient 를 먼저 의심한다**. 완화 순서:
`alpha_ema` ↓ (추정을 빨리 수렴시킨다) → `ds_max` ↓ (transient 의 진폭을 직접 자른다) →
`Kp_base` ↓ (전 구간을 느리게 만드므로 마지막). 이 구간의 실기 거동은 미검증이다 —
저장소 테스트가 쓰는 Kelvin-Voigt 모델은 관성이 없어 구조적으로 오버슈트가 나지 않는다.

이 transient 를 실기에서 보는 방법은 `finger_stiffness_est` 를 접촉 latch 시각 기준으로
정렬해 보는 것이다 — seed 1.0 에서 출발해 언제 참값에 붙는지가 곧 `alpha_ema` 의
유효 시상수다. **단 현재 배포에서는 이 곡선을 볼 수 없다**: `K_est_max` 가 seed 와 같아
추정치가 1.0 을 못 벗어나므로, 이 절을 실기에서 확인하려면 벤치에서 `K_est_max` 를 먼저
올려야 한다 (§6.6 의 표 — `beta` 를 함께 내리지 않으면 예산을 초과한다).

### 6.5 판정 쌍 밖 손가락의 함의
전이가 thumb + 접촉한 손가락 하나로 결정되므로 (§1.2):
- **후행 손가락의 spurious latch 방지가 더 중요해진다**: false latch 는 `s_at_contact = 0` 인 상태로
  deformation guard 에 진입시켜 그 손가락을 즉시 동결시키고, thumb 이 이미 접촉했다면 전이까지
  앞당긴다. `f_contact_threshold` 를 센서 noise floor 대비 충분한 마진으로 (§4.3)
- **후행 손가락의 `s`**: Approaching 이 전이 시점에 freeze 한 값 그대로. 기하학적으로 이상한
  posture 가 나올 수 있으나 제어 로직 자체는 영향 없음
- **비대칭 grasp 시나리오 지원**: 2-finger pinch 가 1급 use case 이므로 적극 활용 가능. 파트너
  손가락은 순서가 아니라 접촉이 정한다

---

### 6.6 추정기는 힘 노이즈에 구조적으로 취약하다 (σ 는 §6.7–6.8)

**이 절의 내용은 배포 전에 반드시 읽어야 한다.** §6.3 의 표는 노이즈가 **정확히 0** 인
플랜트에서 나왔고, 그 조건은 실기에 존재하지 않는다.

`K_inst = ΔF/Δs` 는 tick 단위 차분이다. 배포 파라미터·500 Hz 에서 램프 구간의 tick 당 힘 증분은
**0.4–1.4 mN** 인데, 25 Hz LPF 를 통과한 잔여 센서 노이즈 σ=2 mN 이 같은 차분에 기여하는 양이
**약 1.4 mN** 이다. 즉 **신호와 노이즈가 같은 크기** (SNR ≲ 1) 이고, 이것은 튜닝 문제가 아니라
차분 구조의 문제다.

시뮬 (적응 켬 `β = 0.03`, 참 K=20, 25 Hz LPF 통과 노이즈): σ=2 mN 만으로 `K_contact_est` 가
1075 로 부풀어 Holding 진입이 6.41 s → **51.5 s** 가 되고, 20 mN 에서는 도달하지 못한다. 부풀어 오른 상태는 **자기 회복하지 않는다** — `gain_scale` 이 붕괴하면 `ds` 가 작아지고, `ds` 가
작아지면 `Δs` 가 작아져 교정 표본 자체가 생기지 않는다 (흡수 상태).

**기각한** 완화책 (모두 시뮬에서 확인 — 다시 시도하지 말 것):

- **`Δs` 하한 게이트** — 틀린 축이다. 단단한 물체일수록 작은 변형으로 힘을 내므로, `Δs` 게이트는
  적응이 가장 필요한 물체에서 추정기를 침묵시킨다 (`0.25·ds_max·dt` 에서 참 K=200 이 seed 1.0 에
  고정)
- **`ΔF` 하한 게이트** — 신호와 노이즈가 같은 크기라 둘을 가르는 문턱이 없다. 노이즈를 막는
  값은 무노이즈 추정기도 함께 죽인다 (5 mN 에서 전 구간 seed 고정)
- **차분 윈도우 확대** — 노이즈 면역은 실제로 개선되지만 (0.1 s 윈도우에서 σ=2 mN 이 무노이즈와
  거의 동일) 물체 의존 편향이 생긴다: 고정 윈도우 0.05 s 에서 K=10 은 20.5 로 2 배 과대평가,
  K=200 은 180 으로 과소평가. K∈[10,200] 전 구간을 만족하는 단일 윈도우가 없고, 무노이즈
  K=10 조차 9.34 s → 11.14 s 로 회귀한다

이 때문에 **배포 설정은 적응을 비활성으로 둔다** — `K_est_max = 1.0` 은 `K_contact_est` 의
seed 와 같아 추정치가 오르지 못하고, `gain_scale` 은 상수 `1/(1 + β)` = **0.769** (`β = 0.3`) 가
된다. `β` 와 `K_est_max` 는 얽혀 있어 **어느 쪽도 단독으로 움직일 수 없다**:

| | `K_est_max = 1.0` (pinned) | `K_est_max = 400` (활성) |
|---|---|---|
| **`β = 0.3`** | **← 현재 배포.** `gain_scale` 0.769 | τ_min 15 s — 전 구간 예산 초과 |
| **`β = 0.03`** | `gain_scale` 0.971 — 이득만 26% 상승, 적응 없음 | 실측 강성 상한에서 no-op (§6.9) |

pinned 거동은 시뮬 (K∈{10,20,50,200}, σ∈{0,1,2,20} mN) 에서 도달 시간 3.3–9.8 s 로 **σ 에 거의
무관**하다 — 상수 이득에는 노이즈가 개입할 지점이 없다. `GraspStiffnessEstimationTest.
DeployedTuningIsPinnedAndNoiseImmune` 이 이 두 성질(추정치가 seed 를 안 벗어남 + 예산 준수)을
고정한다.

> **어느 σ 인가.** 이 절의 σ 는 *레벨* 노이즈지만 추정기가 실제로 먹는 것은 **tick 당 차분**
> `Δf` 다. 둘은 다른 양이고 실기에서 크기가 다르다 (§6.8). 예산을 세울 때는 `σ(Δf)` 를 쓴다.

관측 수단: `GraspState.finger_stiffness_est` 가 per-finger 추정치를 싣는다. pin 이 걸린 배포에서
이 필드는 `1.000` 근처에 머물며, 위로 움직이면 pin 이 풀렸다는 뜻이다.

### 6.7 힘 노이즈 σ 는 가정보다 5~6배 크다

- **σ ≈ 9–13 mN** (p1b 실기, 저부하 0.03–0.25 N, 서보가 개입하지 않은 손가락). §6.6 시뮬의 2 mN 의
  5~6배다. 슬립·재조임이나 접촉 이벤트가 섞인 손가락의 표준편차는 노이즈가 아니다 —
  `plot_rtc_log --stats` 의 오염 표시를 본다 (§8).
- **tick 당 순간 추정치 `k_inst_raw` 는 표준편차가 평균보다 크다** — §6.6 의 SNR ≲ 1 은 실기에서도
  성립한다.
- **pin 은 위쪽만 막는다.** `K_inst < 1.0` 인 표본은 EMA 를 아래로 끌 수 있다 (실측 `gain_scale`
  0.7692 → 0.7694, 0.1% 수준이라 무시 가능).

### 6.8 추정기는 물체 강성이 아니라 추종오차의 역수를 잰다

- **센서 노이즈 바닥은 7 mN (무부하) ~ 37 mN (부하, 2 Hz 초과 성분)** 이다. 서보 중인 손가락의 큰
  σ (58–235 mN) 는 대부분 느린 루프 응답이지 센서 노이즈가 아니다.
- **추정기가 먹는 `σ(Δf)` = 3.2–5.6 mN** 은 부하·접촉과 무관하게 평탄한데, 분모 `Δs = Kp_eff·e·dt`
  는 P 법칙 그 자체다. 따라서 **`K_inst = Δf/Δs ∝ 1/e`** — 물체 항이 식에 없고, σ 를 줄이거나
  `alpha_ema`·`K_est_max` 를 조정해서 해결되지 않는다.
- **실측 강성 상한은 `K ≈ 11`** (금속 박스 파지의 ramp 구간 레벨 회귀 `f = K·(s − s₀)`, 단일 런).
  강체를 물고도 이 값인 것은 핑거패드·건·센서의 직렬 컴플라이언스, 즉 **손의 강성**이기 때문이다
  (`1/K_total = 1/K_object + 1/K_hand`).
- **도달 가능한 최대 강성(강체)에서 적응 없이 (`gain_scale` 0.769) 진동이 없었다.** 유지 구간 파워는
  2 Hz 미만에 몰렸고 두 손가락이 동상이었다 — 게인 불안정이 아니라 외부 교란의 느린 추종이다.
- 무부하 σ 판정에서는 **서보가 `s` 를 몰고 있는 손가락을 빼야 한다** — 느린 교란을 따라가는 루프의
  분포는 노이즈처럼 생긴다. `--stats` 의 `[SERVO ACTIVE]` 가 `delta_s` 로 이를 판별한다 (`s` 의
  차분으로 판별하면 유지 구간 사이의 계단이 섞인다).

### 6.9 적응 이득은 은퇴했다

**`K_est_max = 1.0` pin 은 최종 처분이다. `K_est_max` 와 `β` 를 올리지 않는다.** 근거: 이슈 #426.

1. 적응의 존재 이유(단단한 물체의 진동)가 도달 가능한 최대 강성에서 관측되지 않았다 (§6.8).
2. 추정기는 물체를 재지 않는다 (`K_inst ∝ 1/e`) — 상수로 고칠 수 있는 문제가 아니다.
3. 실측 상한 `K ≈ 11` 에서 `β = 0.03` 짝이 고를 수 있는 `gain_scale` 은 0.749–1.000 이라 배포 상수
   0.769 를 품는다. 시뮬의 설계 범위 `K ∈ [10, 200]` 은 이 손에 없다.

**왜 코드를 남겼는가.** 삭제해도 런타임 이득은 0 인데, `GraspState.finger_stiffness_est` 와
`grasp_diag.csv` 의 추정기 컬럼 (`k_est_*` · `k_inst_raw_*` · `delta_s_*` · `delta_f_*` ·
`gain_scale_*` · `est_updated_*`) 이 함께 사라진다. 메시지 ABI 와 CSV 컬럼 변경은 호환성을 깨는
변경이고, `plot_rtc_log` 는 `k_est_` 접두로 로그 종류를 판별하므로 (`io/log_type.py`) 기존 로그도
읽지 못하게 된다.

pin 이 소리 없이 풀리는 것은 세 겹이 막는다: `GraspParams::K_est_max` 의 **코드 default 가 1.0**
이므로 YAML 이 키를 빠뜨려도 켜지지 않고, `DeployedForcePiTuning` 이 배포 YAML 의 `β`·`K_est_max`
쌍을 고정하며, `DeployedTuningIsPinnedAndNoiseImmune` 이 추정치가 seed 를 못 벗어남을 고정한다.

**되살리려면 무엇이 뒤집혀야 하는가** — 근거 1·2·3 중 하나가 아니라 **하드웨어**다: 손의 직렬
컴플라이언스가 한 자릿수 이상 올라가(핑거패드·건·센서 교체) `K_total` 이 O(100) 에 닿고, 그
강성에서 상수 이득이 실제로 진동해야 한다. 그때에도 추정기는 차분이 아니라 **레벨 회귀**
(`f = K(s−s₀)`, 창은 접촉→settle — 유지 구간에서는 외부 교란이 지배해 맞지 않는다) 여야 한다 —
근거 2 는 하드웨어와 무관하기 때문이다.

## 7. 파라미터 변경 절차

1. 해당 variant 의 `demo_shared.yaml` (`config/<variant>/controllers/`) 에서 `force_pi_grasp:`
   블록을 편집
2. `--symlink-install` 빌드(기본값)면 재빌드 불필요. `--no-symlink` 로 빌드했다면 config 가 install
   트리에 복사되므로 **재빌드가 필요하다** (링크로 만든 트리에서 바꿀 때는 `-c` 를 함께 준다)
3. 반영 시점: YAML 은 컨트롤러 `on_configure` 에서 읽는다 → 런타임 반영은 컨트롤러 재로드
   (controller switch). 단 `set_params()` / `set_target_force()` 경로로 들어오는 변경은 **다음
   tick 에 즉시 발효**한다 (`GraspParams` 전 필드)
4. 테스트 실행 — colcon 은 반드시 workspace root 에서 (AGENTS.md §9.1):

```bash
./build.sh --tests -p rtc_controllers
( cd ~/ros2_ws/rtc_ws \
  && source ~/ros2_ws/rtc_ws/src/rtc-framework/repo_scripts/scripts/setup_env.sh >/dev/null 2>&1 \
  && colcon test --packages-select rtc_controllers \
       --ctest-args -R test_grasp_controller --event-handlers console_direct+ )
```

### 7.1 Finger 구성 · 각도 단위

`fingers:` 블록이 손가락 이름 순서·자세·각도 단위를 정한다. 내부 저장은 항상 radian 이다.

```yaml
force_pi_grasp:
  fingers:
    units: "deg"                                    # "deg" | "rad" (default "rad")
    finger_names: ["thumb", "index", "middle", "ring"]   # 생략 시 [thumb, index, middle]
    thumb:
      q_open:  [0.0, 0.0, 0.0, 0.0]                 # 길이가 곧 이 손가락의 DoF
      q_close: [30.0, 60.0, 45.0, 45.0]
    index:
      q_open:  [0.0, 0.0, 0.0]
      q_close: [0.0, 60.0, 45.0]
    middle:
      q_open:  [0.0, 0.0]
      q_close: [60.0, 45.0]
    ring:
      q_open:  [0.0]
      q_close: [45.0]
```

- **`finger_names` 의 순서가 계약**이다 — `f_filtered` span 및 `GraspState` 배열이 같은 순서로
  읽힌다. 목록 안의 `"thumb"` 위치가 전이 판정의 thumb 슬롯이 되고 (§1.2), 그 이름이 없으면
  슬롯 0 + WARN 으로 낙하한다. **판정 쌍을 바꾸려고 재정렬하지 말 것** — §1.2 의 상자 참조
- **DoF 는 `q_open`/`q_close` 배열 길이에서 추론**된다 (둘 중 긴 쪽, `kMaxDoFPerFinger`=8 상한).
  손가락마다 달라도 된다 — 위 예시가 `ur5e_p1b` 의 실제 구성 (4/3/2/1)
- 이름이 `finger_names` 에 있으나 블록이 없으면 그 손가락은 건너뛴다 (DoF 0)
- `units` 생략 또는 `"rad"`/`"radians"` → 스케일 없음. `"deg"`/`"degrees"` → `π/180` 곱해 rad 저장.
  알 수 없는 값 → 경고 후 rad fallback. 단위는 블록 전체 일괄 적용 (손가락별 지정 불가)

### 7.2 제거된 키 — `grip_tightening_ratio`

`grip_tightening_ratio` 는 제거됐고, 남아 있으면 로더가 **`std::runtime_error` 를 던진다**
(`ApplyForcePiBlock`). 조용히 무시하지 않는 이유는 값이 아니라 *단위*가 바뀌었기 때문이다 — 옛
필드는 tick 당 `f_desired *= (1 + ratio)` 로 적용돼 slip 이 만드는 grip force 가 `control_rate` 의
함수였다 (0.15 면 500 Hz 에서 22 ms 만에 상한 도달). 자동 변환이 불가능하므로 실패시키는 것이
유일하게 옳다. **`grip_tightening_rate` [N/s] 로 대체**하되 값은 새로 정해야 한다.

`grip_tightening_rate` 와 `grip_decay_rate` 는 같은 축의 짝이므로 함께 설정한다 (§4.3).

## 8. 실기 계측 runbook — 힘 노이즈 σ 와 추정기 실측

`grasp_diag.csv` 로 **힘 노이즈 σ**, 유지 구간의 진동 유무, 강성 추정기의 거동을 잰다. 적응 여부를
다시 묻는 용도가 아니다 (§6.9) — 손 하드웨어가 바뀌었을 때의 σ·컴플라이언스 재측정에 쓴다.

> ⚠ **`<device>_sensor.csv` 의 `force_filtered_*` 로 σ 를 재지 말 것.** 그것은 contact_stop
> 뱅크(배포 50 Hz)이고, Force-PI 법칙과 추정기가 읽는 것은 **별개 뱅크**(배포 25 Hz)다. 틀린 레인에서
> 잰 σ 는 아무 증상 없이 그럴듯한 숫자를 준다. `grasp_diag.csv` 의 `f_measured_*` 를 쓴다.
> `ros2 topic echo --csv` 도 쓰지 않는다 — 500 Hz 에서 샘플을 떨군다.

**채널 확인.** 기동 시 `[grasp_diag] enabled — grasp_diag.csv, …` 로그가 떠야 한다. `disabled` 면
사유가 같은 줄에 있다.

**파지.** `grasp_controller_type` 이 `force_pi` 여야 한다 — `ur5e_p1b` 는 `none` 으로 배포되므로
`param set` 이 필수다. 모드가 다르면 행은 남되 `valid=0` 이다.

```bash
ros2 param set /demo_joint_controller/demo_joint_controller grasp_controller_type force_pi
ros2 service call /demo_joint_controller/grasp_command \
  rtc_msgs/srv/GraspCommand "{command: 1, target_force: 2.0}"     # command 1 = GRASP
# ... 유지 (σ 를 잴 때는 20 s 이상) ...
ros2 service call /demo_joint_controller/grasp_command \
  rtc_msgs/srv/GraspCommand "{command: 2, target_force: 0.0}"     # command 2 = RELEASE
```

`force_pi_grasp` 블록의 게인·임계는 ROS 파라미터가 아니다 — 바꾸려면 YAML 편집 후 컨트롤러를
재로드한다 (§7).

**긴 세션 전에 짧게 한 번 잡아 접촉 성립부터 확인한다.**

```bash
plot_rtc_log <세션>/controllers/demo_joint_controller/grasp_diag.csv --stats      # 숫자
plot_rtc_log <세션>/controllers/demo_joint_controller/grasp_diag.csv --no-show    # 그림 (세션 plots/)
```

- `Phase occupancy` 에 `holding` 이 없고 `approaching` 에 머물렀다면 접촉 래치 실패다. 손가락별
  `f_measured_*` 최댓값을 `f_contact_threshold` 와 대조한다. thumb 과 파트너 하나가 넘어야 한다
  (§1.2) — thumb 이 못 넘으면 물체 배치를 옮긴다.
- **`f_contact_threshold` 만 낮추지 말 것.** 래치는 되지만 `|f_target − f_measured| ≤ settle_epsilon`
  을 못 채우는 손가락이 있으면 ForceControl 에 갇힌다. 내려야 하면 `f_target` 을 함께 내린다.
- σ 는 `s` 가 1.0 에 포화한 유지 구간에서도 잴 수 있지만, 진동 유무는 `s < 1.0` 에서 목표힘에
  도달해야 판정할 수 있다.

**`--stats` 읽는 법.**

| 출력 | 판정 |
|---|---|
| `Dropped rows (tick gaps): N` | 0 이 아니면 무손실 run 이 아니다. E-STOP tick 은 gap 이 아니라 `valid=0` 행이다 |
| `Phase occupancy` · `Stationary hold: N ticks` | N = 0 이면 σ 는 정의되지 않는다. σ 는 Holding 구간에서만 잰다 |
| `beta` / `alpha_ema` / `K_est_max` | 그 run 의 실효 설정. `CHANGED during run` 이면 구간을 나눠 본다 |
| `sigma= … mN` (손가락별) | 힘 노이즈. 아래 표시가 붙은 손가락의 값은 센서 노이즈 바닥이 아니다 |
| `[SERVO ACTIVE]` · `[REF MOVED]` · `[SPIKE]` · `[STEPPED]` | 서보 개입 · 기준값 이동 · 스파이크 · 계단 |
| `→ noise floor usable from:` | σ 로 인용해도 되는 손가락. 없으면 이 run 에는 노이즈 바닥이 없다 |
| `k_est: … [CONSTANT]` | 배포 pin 의 기대값 (§6.6) |
| `samples accepted by the guards: X%` | 낮으면 추정기가 표본을 거의 못 받고 있다 |
| `k_inst_raw … sigma=` | 원시 표본의 산포. 평균 크기 이상이면 SNR ≲ 1 (§6.6) |

**결과를 옮길 때.** CSV 에는 `target_force` · `beta` · `alpha_ema` · `K_est_max` 만 실린다.
`f_contact_threshold` · `settle_epsilon` · `f_slip_fraction` · `f_max_multiplier` · `Kp_base` ·
`Ki_base` 를 알아야 하므로 그 run 의 `config/<variant>/controllers/` YAML 과 기동 콘솔 로그를 세션과
함께 보관한다. 같은 디렉토리의 `<hand>_sensor.csv` · `pull_estimator.csv` 는 `tick` 컬럼으로 병합된다.
