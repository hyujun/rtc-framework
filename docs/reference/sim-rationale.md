# rtc_mujoco_sim — 결정의 근거

> **이 문서는 헌법이 아니다.** 사용법 (토픽 · 서비스 · 파라미터 · 뷰어) 은 [rtc_mujoco_sim/README.md](../../rtc_mujoco_sim/README.md) 가 갖고, 여기는 코드에서 읽히지 않는 이유와 측정의 결론만 둔다. 둘이 어긋나면 README 와 YAML 이 옳다.

## 동기 루프와 controller tick

- **tick 은 state 메시지가 아니라 sim step 마다 한 번**이다. 메시지마다 tick 하면 group 이 둘인 씬에서 `state.dt` 를 적분하는 법칙이 sim 보다 빨리 흐른다. `control_rate` 와 `physics_timestep` 불일치를 기동 FATAL 로 두는 것도 같은 이유다.
- **MPC 도 lock-step 이 sim 의 기본인 이유** (#1168): MPC thread 가 벽시계로 돌면 plan 의 나이가 호스트 속도와 rtf 의 함수가 되어 sim 이 알고리즘과 PC 를 섞어 판정한다. sim 은 알고리즘만 닫고 solve 시간은 제어 PC 의 soak 이 닫는다. 실기의 시계가 아니므로 출하 YAML 은 free_run 이다.

## 로그 prefix

로그 prefix 는 출력 스레드를 식별한다: `[MuJoCoSimulatorNode]` (executor 콜백), `[MuJoCoSimulator]` (Initialize · VFS resolver), `[SimLoop]`, `[Viewer]`. 새 메시지는 스레드에 맞는 prefix 와 Sentence-case 를 쓴다.

## Constraint solver 설정

코드 fallback (`declare_parameter`) 과 shipped `config/solver_param.yaml` 의 값이 다르므로, 둘을 함께 박제한 표는 drift 한다 — README 가 키를 표로 옮기지 않고 YAML 을 가리키는 이유다.

## 제어 모드와 effort

- 부동 베이스에서는 `body_gravcomp` 가 free joint 행에도 실려 로봇이 그만큼 가벼워진다 (#1289). sim 쪽에서 되돌리는 안은 실기에 없는 보정이라 택하지 않았고, 부동 베이스 profile 은 손을 `pd_feedforward` + 컨트롤러가 계산한 중력으로 hold 한다.
- **effort 정의** (`qfrc_actuator + qfrc_applied + qfrc_gravcomp`): 실기는 command mode 와 무관하게 관절 토크를 보고하므로 sim 도 모드에 따라 의미가 달라지면 안 된다. `qfrc_passive` 전체를 더하지 않는 것은 spring / damper / fluid 가 섞여 있고 그것은 관측기 residual 에 남을 모델의 마찰이기 때문이다.
- MuJoCo 는 `ngravcomp == 0` 이면 런타임에 쓴 `body_gravcomp` 를 무시한다 — `RefreshNgravcomp()` 가 있는 이유다 (`test_gravcomp_scene`).
- `use_yaml_servo_gains: true` (또는 런타임 게인) 일 때 actuator 의 bias 타입을 affine 으로 맞춘다. 설치되는 서보는 actuator 단위 (길이 = gear · q, ctrl 은 `ctrlrange` 로 clamp) 라 `gear` ≠ 1 이거나 `ctrlrange` 를 가진 `<motor>` 는 목표가 1/gear 로 줄고 그 범위로 잘린다. 그래서 게인을 설치할 때 그룹당 한 번 경고하며, 토크용 `<motor>` 는 `gear="1"` + `forcerange` 로 쓴다.

## 외력 주입 (`/sim/set_external_wrench`)

- MuJoCo `xfrc_applied` 는 body 프레임 원점이 아니라 질량중심에 걸리고 (실측으로 확인), 요청을 그대로 넘기면 생기는 가짜 모멘트가 payload 추정기의 노이즈 바닥을 넘는다. 그래서 sim 이 **매 tick** CoM 기준 등가 wrench 를 다시 만든다.
- 없는 body 와 `world` 를 거부하는 것은, 조용히 무시하면 호출자가 부하가 걸렸다고 믿기 때문이다.
- `JointState.effort` 에 이 외력을 넣지 않는 것은 의도다 — 넣으면 관측기 residual 이 0 으로 남는 조용한 실패가 된다.

## Contact wrench lane

- **부호 (link-on-environment)**: `rtc_msgs/FingertipSensor.f` 가 finger-on-object 이고 (proto-1b firmware, 1a ONNX) `rtc::grasp::PullContactConfig::force_sign` 기본값이 `+1` 이므로 sim lane 과 실기 센서 lane 이 같은 부호여야 `demo_shared.yaml` 의 `pull_estimator` 블록이 양쪽에서 그대로 맞는다. MuJoCo `reduce="netforce"` 가 내는 geom1-on-environment 값을 그대로 통과시킨다 (`<contact body1=...>` 의 body 가 손끝). per-tip 반전 (`force_sign: -1.0`) 이 들어가면 파지 중에도 `f_n` 이 전 contact 음수가 되어 all-zero estimate 가 나간다. 두 oracle 이 부호를 고정한다: `test_contact_wrench_known_load` (알려진 외력이 lane 의 world 합으로 되나타나는가) 와 `ShippedPullEstimator` (출하 프로필로 파싱해 in-plane 성분을 뽑는가).
- **`reference_frame`** 의 기본이 `"body"` 인 것은 하위호환이다.
- 뷰어 화살표를 물리 스레드의 스냅샷으로 그리는 것은, 맨 `F` 의 접촉력이 뷰어 전용 `mjData` 에서 다시 푼 값이라 sim 의 값이 아니기 때문이다.

## `initial_qpos`

`reset_keyframe` 이 별도 키인 이유 (#976): freejoint 가 있으면 `qpos0` 는 keyframe 의 base 자세가 아니다. "keyframe 이 있으면 그것으로" 를 기본값으로 두지 않은 것은 고정 베이스 씬의 object pool · 공 park 가 `qpos0` 를 전제하고 기존 bringup 의 리셋이 바뀌기 때문이다 (`test_reset_keyframe`).

## Object Pool

- 후보 전부를 `mj_compile` **이전에** attach 한다 — `mjModel` / `mjData` 가 `Initialize` 이후 불변이라는 클래스 전제를 지키고 viewer 의 렌더 자원을 재생성하지 않기 위해서다.
- reset 이 object 를 재추첨하지 않는 것은, 재추첨하면 "리셋하고 재시도" 가 같은 실험의 반복이 아니기 때문이다.
- 잘못된 설정과 빈 pool 을 Initialize 실패로 두는 것은, 활성인데 빈 pool 이 "무작위화하는 척하며 아무것도 안 하는" 상태이기 때문이다.

## Projectile Ball

### 물성 preset 의 근거

| 물성 | `tennis` | `hard` | `beanbag` |
|---|---|---|---|
| I / (m r²) | 0.55 [Cross 2003] | 0.378 [Brody] | 0.4 (추정 — 충전물이 움직임) |
| 반발계수 (강체 바닥) | 0.75 [ITF 낙하 시험 0.745] | 0.55 [ASTM F1887 0.546 @27 m/s; 저속은 더 높음, 추정] | 0.1 (추정) |
| 미끄럼 마찰 μ | 0.6 [Cross 2003, hard court 0.6–0.75] | 0.5 [Sawicki 2003] | 0.5 (추정) |
| 비틀림 마찰 / r | 0.05 (추정) | 0.02 (추정) | 0.3 (추정) |
| 구름 저항 / r | 0.02 (추정) | 0.005 (추정) | 0.5 (추정 — 거의 안 구름) |
| 항력 Cd | 0.55 [자유비행 0.51 – 풍동 0.65] | 0.5 [Cross, Kensrud: 아임계 Re] | 0.5 (추정) |
| 양력 C_L(S) | S / (0.981 + 2.022 S) [Stepanek 1988] | S / (0.667 + 1.48 S) [Sawicki 2003 bilinear 에 맞춤] | 없음 |

S = r·|ω⊥| / |v|. 던지는 속도 (2–10 m/s, Re ≈ 10⁴–6×10⁴) 는 drag crisis 아래이므로 Cd 는 상수다. 값을 바꾸려면 `src/projectile_ball.cpp` 의 preset 상수와 README 표를 함께 고친다. 비틀림 · 구름 비율은 측정값을 찾지 못한 추정이다. 반발 · 마찰 · 구름은 강체 바닥 기준이다.

### 접촉과 공력

- 접촉 반주기의 substep 수 (`kContactSubsteps`) 는 실측으로 정했다 — 적으면 반발이 목표를 벗어난다. 대가로 접촉이 실제 공보다 부드러워 관통이 생긴다.
- 공력을 직접 쓰는 것은, MuJoCo 내장 fluid 모델이 전역 `density` 를 켜야 해서 로봇 링크까지 끌리기 때문이다.

### stamp — sim 시간축을 wall 에 사상한 값

- 발행 순간의 `now()` 를 찍으면 stepper wake 지터가 stamp 에 실려, stamp 를 capture time 으로 믿는 소비자 (ball_perception `stamp_is_capture_time: true`) 가 초기화에 실패한다는 것을 실측했다.
- **기각한 변형**: stamp 가 wall 을 앞서지 않게 clamp — sim 이 발사 pace 를 앞설 때마다 wake 지터가 돌아온다 (실측).
- anchor 를 loop 시작이 아니라 발사 순간에 두는 것은, 그전에 쌓인 지연이 stamp 에 박히면 컨트롤러의 포구 시각이 그만큼 이르게 틀리기 때문이다.
- **stamp 를 sim 시각 epoch 으로 바꾸지 않는 이유**: ball_perception 이 ground truth 와 카메라 토픽을 stamp 로 짝짓기 때문에 한쪽만 바꾸면 조용히 깨진다. 스택 전체를 옮기는 것 (`/clock` + `use_sim_time`) 은 별개의 결정이다.

## Clock phase lane

`dropped_total` 을 **매 행에** 적는 것은, 링이 넘친 구간이 위상 오차가 가장 컸을 구간이라 언제 넘쳤는지 알아야 하기 때문이다.

## Ball contact truth

기존 contact lane 은 로봇 group 범위라 공을 보지 못해 따로 두었다. 충격량은 substep 루프 **안에서** 적산해야 한다 (`mjData::contact` 는 매 `mj_step` 에 다시 만들어진다).

- 부호는 "공에 가해진 힘" 이다. `mj_contactForce` 는 쌍의 `geom[1]` 에 가해지는 힘을 주는데 공은 씬에 따라 어느 쪽에도 올 수 있다 (공은 spec 에 pool 물체보다 먼저 붙으므로 공↔pool 물체 접촉에서는 `geom[0]`). 뒤집지 않으면 절반의 경우 바닥으로 끌리는 충격량이 그럴듯한 숫자로 나온다.
- 열 정의: `step` (episode 가 끝난 step), `begin/end_sim_time_sec`, `substeps`, `impulse_{x,y,z}` [N·s, world], `peak_force_n` (동시 접촉력 합의 최대 크기), `pos_*` · `vel_*` (첫 접촉 순간 공의 world 위치 · 속도), `first_body`, `distinct_bodies`, `dropped_total`.
