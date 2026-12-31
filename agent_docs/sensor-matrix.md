# Sensor Matrix

변경 위치를 찾아 **필수 + 추가** 를 모두 돌린다 ([AGENTS.md](../AGENTS.md) §5). 기본형은 `colcon test --packages-select <pkg>` 이고 "필수" 는 그 안에서 반드시 봐야 하는 테스트와 추가 명령이다. 각 테스트가 무엇을 판별하는지는 **그 테스트 파일의 머리 주석**이 갖는다 — 여기에 옮기지 않는다.

결과의 판정은 [testing-debug.md](testing-debug.md), 명령은 [docs/testing.md](../docs/testing.md) 와 [procedures/verification.md](procedures/verification.md).

- 새 test 파일은 패키지 `CMakeLists.txt` 에 등록해야 `colcon test` 가 돌린다 (`repo_scripts/scripts/validate_test_registration.py --list`)
- ROS 노드를 만드는 테스트는 패키지당 전용 `ROS_DOMAIN_ID` 가 필요하다 (`validate_test_domains.py --list` 가 현재 배정)
- robot 모델이 필요한 fixture 는 repo 안의 `robot_descriptions/robots/<name>/` 만 참조한다 (`validate_test_fixtures.py --list`)
- skip 은 미검증이다 — skip 된 필수 테스트는 보고에 적는다

| 변경 위치 | 필수 | 추가 |
|---|---|---|
| `rtc_base/` | `rtc_base` 전체 (`test_rt_heap` 은 mallopt 가 프로세스 전역이라 별도 바이너리) | 전체 downstream |
| `rtc_math/` | `rtc_math` 전체 (Pinocchio 가 있으면 `test_se3_module` 교차검증 포함) | `se3_error_compare` 실험 + `plot_se3_compare.py` (선택) |
| `rtc_msgs/` | 위 + `./build.sh --tests full` (msg 생성 전파) | downstream pub/sub 테스트 |
| `rtc_controller_interface/` | 패키지 전체 (registry · interface · mailbox · output-validation) | downstream controller 빌드 |
| `rtc_controllers/` RT path | `test_*_core` + `test_dls_convergence` + `test_contact_inekf_*` · `test_contact_fsm_*` (할당 게이트 무장) + grasp 관련 gtest; 접촉 FSM 은 `rtc_mujoco_sim` 의 `test_contact_fsm_sim` 도 (sim 접촉 truth) | `ps -eLo cls,rtprio` 로 RT scheduling 확인 |
| `rtc_controllers/` gains · config | 위 + controller YAML 로드 smoke · `test_yaml_read` (`params/yaml_read.hpp`) | `ros2 topic echo /rtc_cm/active_controller_name` |
| `rtc_controllers/` catching core | `--ctest-args -R test_catching` | ASan/UBSan 은 별도 build base ([testing-debug.md](testing-debug.md)) |
| `rtc_controller_manager/` | RT loop timing · `test_rt_loop_pipeline` · `test_cm_config_pipeline` · `test_trigger_estop_service` · `test_estop_hold_latch` · `test_on_configure` · teardown — [세부](#rtc_controller_manager) | `cm_timing_log.csv` p99 |
| `rtc_tsid/` · `rtc_mpc/` | QP · task · constraint gtest + MPC gtest (Riccati · SolutionManager 외) — [세부](#rtc_tsid--rtc_mpc) | TSID performance · `mpc_timing_log.csv` p99 회귀 · `RTC_RUN_TIMING_GATES=1` 로 `test_mpc_solution_copy_cost` · `test_policy_sampler_cost` · `test_locomotion_gait` (tick p99 ≤ 500 µs 잠정) (Release, 고정 코어 — payload 복사 · 샘플러 정상 / 설치 tick 비용 판정, 평소엔 출력만) · `test_kinodynamic_receding` 의 4 thread online 시간 (같은 run, structured ≤ 1.10 × dense derivative; serial / 4 thread 비는 출력만) · `RTC_RUN_MPC_SOAK=1` 로 kinodynamic soak (손으로, `--run` 밖 — [런북](../rtc_mpc/docs/kinodynamic-mpc-soak.md); 연산 시간은 제어 PC 에서 판정) |
| `rtc_mujoco_sim/` | 패키지 전체 + `test_motor_servo_gains` · `test_torque_mode_ctrl_range` · `test_contact_fsm_sim` (MuJoCo 없으면 빠짐 — 실행 로그로 확인); 기동 · 리셋 자세는 `test_initial_qpos` (command joint) · `test_reset_keyframe` (`reset_keyframe` — freejoint 포함 qpos 전체 bit-exact + 미설정 대조군) | `ros2 launch integrated_bringup sim_ur5e_p1a.launch.py` smoke |
| `rtc_urdf_bridge/` | 패키지 전체 + `test_frame_jacobian_fd_oracle` · `test_inertial_validation` · `test_real_model_inertial_gate` · `test_g1_sole_frames` · `test_floating_closed_chain` (free-flyer root 의 폐쇄 체인 — fixed 빌드와 동등) | 실제 robot 모델 로드 smoke |
| `rtc_communication/` · `rtc_inference/` · `rtc_digital_twin/` | UDP · CAN (vcan0 없으면 skip) · RS485 PTY · ONNX · pytest | vcan0 설정 후 CAN, 실제 모델 · RViz2 smoke |
| `robot_descriptions/` | `rtc_tools` 의 `test_real_model_pairs.py` (venv 직접) · `test_vendored_manifests.py`, `rtc_urdf_bridge` 의 `test_real_model_inertial_gate` (G1 URDF 는 `test_g1_sole_frames` 도); G1 부동 MJCF 는 `rtc_mujoco_sim` 의 `test_g1_floating_stance` | 그 모델을 여는 launch smoke |
| `rtc_tools/` | pytest. MJCF/URDF 를 고쳤으면 `test_real_model_pairs.py` 가 게이트 (colcon 에서 skip 될 수 있음) | venv 직접 실행 ([명령](../docs/testing.md#test-commands)); `joint_command_gui` 를 고쳤으면 proto2 SIL (`sil_mode:=firmware`) 에서 Enable · 포즈 재생 — 절차는 rtc_tools README joint_command_gui 절 |
| `rtc_teleop_input/` | pytest 전체 (offscreen Qt 테스트는 skip 0 이어야 한다) | 실물 패드 smoke (`input:=pad`, LT+RT 포함, README 의 문제 해결 표) · virtual GUI 의 키 · 포커스 · help |
| `repo_scripts/` · `.claude/hooks/` | `test_rt_common` · `test_install_deps` · `test_install_python` · `test_build_jobs` · `test_build_deps` · `test_can_setup` + shell unit test. hook · `validate_test_*.py` · 그 import 를 고쳤으면 `bash repo_scripts/test/test_verify_changes.sh` (CI 전용 — `colcon test` 도 `--run` 도 돌리지 않는다) | `check_rt_setup.sh --summary` |
| `shape_estimation*/` | ToF + exploration gtest | `/shape/estimate` echo, `/shape/explore` 액션 |
| `integrated_bringup/` demo FSM | demo_wbc · demo_joint · demo_task · grasp_phase_manager · virtual_tcp gtest | BT coordinator 통합 |
| `integrated_bringup/` demo_joint 군 0 · 손 2 군 · dualarm | `test_joint_tree_primary_group` · `test_joint_three_groups` · `test_demo_joint_controller` 의 `JointThreeGroupTest` · `test_demo_dualarm_controller` · `test_demo_dualarm_alloc` | sim_g1_p1b 로 launch 후 GUI 확인 |
| `integrated_bringup/` g1_loco 부동 베이스 profile | `test_g1_loco_configure` · `test_g1_loco_joint_order` · `test_shipped_*` · `test_launch_*` 의 profile 목록 | `sim_g1_loco` 기동 → `run_stance_metrics` 10 s (문턱은 #977) · `/sim/reset` 뒤 재현 |
| `integrated_bringup/` locomotion_controller config (`model.*` · planner 조각의 계약) | `test_humanoid_model_config` · `test_g1_loco_qp_iteration_budget` · `test_original_layout_adapter` · `test_locomotion_reference_config` · `test_loco_profile_fragment_keys` · `test_locomotion_mpc_config` — [세부](#integrated_bringup-locomotion_controller-config) | — |
| `integrated_bringup/` locomotion_controller | locomotion_controller · fault · diag · truth log · alloc · E-STOP 해제 · joy · teleop · sim recover gtest — [세부](#integrated_bringup-locomotion_controller) | `gain_step.py` · `run_arms.py` → `plot_locomotion_diag` · `walk_gate.py` · `estimator_gate.py` — [세부](#integrated_bringup-locomotion_controller) |
| `integrated_bringup/` locomotion 측정 상태 source | `test_measured_state_source` · `test_inekf_state_source` · `test_inekf_state_source_alloc` · `test_locomotion_estimator` — [세부](#integrated_bringup-locomotion-측정-상태-source) | `with_verify_hold.sh tools/standing_eval/run_arms.py --source inekf` (g1_loco 출하 source; 정지 · 짧은 보행의 truth 대비 오차는 보고 항목, 대조군은 `--source truth`) |
| `rtc_tools/` 보행 평가 (`walk_eval` · `binomial_stats` · `model_match` · `perturb_mjcf` · `terrain_mjcf` · `terrain_metrics`) · `integrated_bringup/` `run_arms.py` 의 provenance | `test_walk_eval` · `test_binomial_stats` · `test_permutation_stats` · `test_model_match` · `test_perturb_mjcf` · `test_terrain_mjcf` · `test_terrain_metrics` (mujoco 가 없으면 skip 이라 `.venv` python 으로 돌린다) · `test_standing_eval_run_arms` | — |
| `integrated_bringup/` · `rtc_tools/` 상태 추정기 재생 (`estimator_replay` · `estimator_metrics`) | `test_estimator_replay` · `test_measured_state_source` · `test_inekf_state_source` 의 기록 입력 test · `rtc_tools` `test_estimator_metrics` — [세부](#상태-추정기-재생) | batch 의 각 세션에 `estimator_replay` → `estimator_metrics` (inekf run 은 `--compare-online`) — 수치는 보고 항목이고 ANEES / ANIS 는 K run 의 χ² 구간 |
| `integrated_bringup/` b7_loco 부동 베이스 profile (군 셋, 모델은 비공개 패키지) | `test_shipped_*` · `test_launch_*` · `test_robot_profiles` 의 profile 목록 · `test_loco_profile_fragment_keys` · `test_locomotion_reference_config` (b7_loco 판) · `test_command_input` · `test_teleop_profiles` (configure gtest 는 없다 — in-repo 모델이 없어 fixture 를 둘 수 없다; keyframe lane 은 skip 이 정상) | `sim_b7_loco` 기동 → `run_stance_metrics` 11 s (문턱은 #980) · `/sim/reset` 뒤 재현 · 양손 `joint_goal` 추종 · planner 조각을 고쳤으면 `enable_mpc:=true` 로 configure → 전환 → 첫 plan (`locomotion_status` 의 plan) 까지 — 상태만 기록 (자산은 비공개) |
| `integrated_bringup/` p2 손 단독 profile (`hand_joint_controller`, 모델은 비공개 패키지) | `test_hand_joint_controller` · `test_hand_joint_alloc` + backend · 출하 · launch · profile 테스트, `rtc_controllers` · `rtc_tools` 의 손 테스트 — [세부](#integrated_bringup-p2-손-단독-profile) | `sim_p2` 에서 gravity FF on/off · `mode` 전환 · `continuous_retarget` 확인, 실기 firmware SIL — [세부](#integrated_bringup-p2-손-단독-profile) |
| `integrated_bringup/` demo GUI · profile | `test_demo_gui_dualarm` · `test_robot_profiles` · `test_demo_gui_presets` · `test_demo_gui_preset_speed` · `test_demo_gui_sequence` | `demo_controller_gui --robot g1_p1b` · `--robot g1_loco` · `--robot b7_loco` · `--robot p2` · `--robot p2_left` (Tk 배치는 pytest 가 못 본다; p2 쌍은 `Import Mirrored` 뒤 거울 preset 이 이 손 range 안인지, 다른 손 tag 파일이 `.refused` 로 비켜나는지). preset: `Send Preset` 로그의 `takes >= … s` 와 실제 이동 시간, `ros2 param get` 의 속도 값과 Gains 패널의 그 행 · `Currently Applied` 일치. sequence: `Play once` 가 마지막 자세에서 끝나고 `Play loop` 가 `Stop` 까지 돌며, 재생 중 E-STOP · `Switch Controller` 가 사유와 함께 중단 |
| `integrated_bringup/` demo sequence CLI (`demo_sequence/`) | `test_demo_sequence` · `test_demo_sequence_ros` · `test_demo_gui_sequence` · `test_demo_gui_shipped` | `sim_p2` 에서 `--mode loop` 한 번. `--servo-reset-every` 를 고쳤으면 `robot_p2` 의 `sil_mode:=firmware` 에서 (sim 에는 서비스가 없다) |
| `integrated_bringup/` FK · arm tip · hand sensor_layout | `test_hand_fk_wiring` · `test_arm_tip_resolution` · `test_hand_sensor_layout_gate` | `iiwa7_leap` sim 에서 손 목표 smoke |
| `integrated_bringup/` compliance · catching | `test_compliance_admittance_coupling` · `test_demo_arm_controllers_alloc` (joint · task · compliance · WBC tick 의 RT-1) · `test_demo_catching_controller` · `test_demo_catching_alloc` · `test_catching_search_segment_g1` | sim 외부 렌치 → `compliance_diag.csv`; 17 관절 시간 기록은 `RTC_WHOLEBODY_TIMING=1` 로 단독 실행 |
| `integrated_bringup/` inference · observer | `test_demo_inference_controller` · `test_momentum_observer_wiring` · `test_payload_estimator` | `test_demo_inference_real_model` (로컬) |
| `integrated_bringup/` device backend (state lane) | `test_mujoco_native_backend` · `test_floating_base_conventions` · `test_udp_hand_native_backend` · `test_state_lane_close` · `test_loco_imu_lane_shipped` — [세부](#integrated_bringup-device-backend-state-lane) | sim 에서 `ros2 lifecycle set /integrated_rt_controller cleanup` 뒤 CM 로그에 `#941` ERROR 없음 |
| `udp_hand_driver/` | hand_packets · codec · FT · failure detector gtest + UDP loopback · CAN FD comm · lifecycle · launch config · comm loop · servo reset — [세부](#udp_hand_driver) | `ros2 topic hz` · proto2 SIL (한 손 · 두 손 · robot 손 yaml) · 실기 proto2 timeout · vcan0 동시 실행 금지 — [세부](#udp_hand_driver) |
| `ur5e_bt_coordinator/` | BT gtest | 실제 grasp smoke |
| Launch · YAML config | `--ctest-args -R 'test_launch_'` + 변경한 YAML 의 parse · 범위 | 짧은 sim/실기 smoke |
| Threading (`ApplyThreadConfig`) | `rtc_base` thread-config gtest + RT 권한 | `check_rt_setup.sh --summary` |
| Thread 시작 · 정지 (`Start` 계열 · 스레드를 띄우는 lifecycle 콜백) | 생성 실패 gtest — soft `RLIMIT_NPROC` 를 낮춰 `pthread_create` 를 거부시킨다 (`rtc_base/testing/rlimit_nproc_guard.hpp`; root · `CAP_SYS_RESOURCE` 면 `NOT_EVALUATED` skip = 미검증, `noexcept` 경로는 death test): `PeriodicRtThread.*` · `TransceiverTest.*` · `HandFailureDetectorTest.FailedStart*` · `FakeHandControllerTest.OwnLoopSpawn*` · `UdpHandNodeLifecycleTest.CommLoopSpawn*` · `Lifecycle.SimThreadSpawn*` · `NrtPublishLoopTest.*` · `WbcMpcSpawn.*` | Active 에서 `ros2 lifecycle set <node> shutdown` — deactivate 로그가 cleanup 보다 먼저 |
| RT 회귀 의심 | `mpc_timing_log.csv` · `cm_timing_log.csv` p99 | `enable_tracing:=true` + Perfetto ([tracing.md](../docs/tracing.md)) |
| RT host 환경 | `check_rt_setup.sh --summary` + `verify_rt_runtime.sh` | `cyclictest --mlockall --smp -p 80 -i 200` · `rtla osnoise top` |

## 세부

표에서 길어 옮긴 행의 테스트 목록이다.

### rtc_controller_manager

- 필수: RT loop timing · `test_rt_loop_pipeline` · `test_cm_config_pipeline` · `test_trigger_estop_service` · `test_estop_hold_latch` · `test_on_configure` · teardown (`test_eventfd_teardown_order` · `test_state_lane_teardown`)

### rtc_tsid · rtc_mpc

- QP · task · constraint gtest: `test_floating_wqp_gates` · `test_floating_bounds` · `test_locomotion_formulation` · `test_locomotion_gait` · `test_wbc_health` · `test_tsid_compute_malloc`
- MPC gtest (Riccati · SolutionManager 외): `test_command_filter` · `test_gait_schedule` · `test_gait_schedule_alloc_gate` · `test_swing_trajectory` · `test_swing_trajectory_alloc_gate` · `test_contact_mode_manager` · `test_stage_reference` · `test_stage_reference_alloc_gate` · `test_mpc_handler_core_guards` · `test_kinodynamic_dynamics`
- kinodynamic: `test_kinodynamic_alloc_gate` · `test_kinodynamic_derivatives` · `test_kinodynamic_integrator` · `test_contact_tracking_residual` · `test_contact_tracking_alloc_gate` · `test_contact_constraints` · `test_barrier_costs` · `test_contact_constraints_alloc_gate` · `test_kinodynamic_ocp` · `test_kinodynamic_ocp_alloc_gate` · `test_structured_quadratic_costs` · `test_mpc_factory`
- MPC 런타임: `test_aligator_api` · `test_mpc_handler_core_floating` · `test_kinodynamic_receding` · `test_mpc_solver_pool` · `test_mpc_thread_publish` · `test_mpc_state_epoch_threads` · `test_policy_sampler` · `test_kinodynamic_mpc_soak`

### integrated_bringup locomotion_controller config

- 필수: `test_humanoid_model_config` · `test_g1_loco_qp_iteration_budget` · `test_original_layout_adapter` · `test_locomotion_reference_config` · `test_loco_profile_fragment_keys` · `test_locomotion_mpc_config`

### integrated_bringup locomotion_controller

- 필수: `test_locomotion_controller` · `test_locomotion_mpc` · `test_locomotion_fault` · `test_locomotion_diag_contract` · `test_locomotion_truth_log` · `test_locomotion_controller_alloc` · `test_g1_loco_configure` 의 demo_joint PD 게인 · `test_loco_estop_on_clear`
- 필수 (E-STOP · 입력): `test_estop_on_clear_profiles` · `test_locomotion_diag_names` · `test_locomotion_joy_command` · `test_command_input` · `test_teleop_profiles` · `test_sim_recover` · `test_sim_recover_ros` · `test_launch_description_evaluates` 의 teleop 경우
- 추가: `tools/standing_eval/gain_step.py` · `with_verify_hold.sh tools/standing_eval/run_arms.py` → `terrain_report.py` · `walk_gate.py` · `estimator_gate.py` (인자는 각 도구의 `--help`)

### integrated_bringup locomotion 측정 상태 source

- 필수: `test_measured_state_source` · `test_inekf_state_source` · `test_inekf_state_source_alloc` · `test_locomotion_estimator`

### 상태 추정기 재생

- 필수: `test_estimator_replay` · `test_measured_state_source` · `test_inekf_state_source` 의 기록 입력 test · `rtc_tools` 의 `test_estimator_metrics`

### integrated_bringup p2 손 단독 profile

- 필수: `test_hand_joint_controller` · `test_hand_joint_alloc` · `test_udp_hand_native_backend` 의 command lane · `test_shipped_*` · `test_launch_*` · `test_robot_profiles` 의 profile 목록 · `rtc_controllers` 의 `test_dynamics_feedforward_core` · `test_continuous_retarget` · `rtc_tools` 의 `test_hand_gravity_ff_gate` · `test_plot_joint_ff` · `test_demo_gui_hand_joint`
- 추가: `sim_p2` 확인 절차 전체 (gravity FF on/off · `mode` 전환 · `continuous_retarget` · firmware SIL) — [hand-joint-controller.md](../integrated_bringup/docs/hand-joint-controller.md#sim-확인-절차)

### integrated_bringup device backend (state lane)

- 필수: `test_mujoco_native_backend` · `test_floating_base_conventions` · `test_udp_hand_native_backend` · `test_state_lane_close` · `test_loco_imu_lane_shipped`

### udp_hand_driver

- 필수: hand_packets · codec · FT · failure detector gtest + UDP loopback · CAN FD comm (`test_canfd_hand_comm`, vcan0 없으면 skip — skip 은 미검증) · lifecycle · `test_udp_hand_launch_config` · `test_hand_comm_loop` · CAN FD comm 의 broadcast REQ · servo reset (`test_hand_servo_reset` · `test_udp_hand_node_servo_reset`, 뒤의 것은 vcan0 없으면 skip)
- 추가: `ros2 topic hz /p1a/joint_states` · proto2 SIL (한 손 · 두 손 · robot 손 yaml) 과 실기 proto2 기동 — [canfd-hand-gate.md](../udp_hand_driver/docs/canfd-hand-gate.md#sil-과-실기-기동-확인). **vcan0 에서 proto2 SIL 과 `colcon test` 를 동시에 돌리지 않는다** (같은 노드 id 공간 — fixture 가 SIL 트래픽을 보면 vcan 케이스를 전부 FAIL 시킨다)
