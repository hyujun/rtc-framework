# Testing & Debugging

테스트를 **돌리는 법**과 런타임에서 **살펴보는 곳**을 모은 문서다. 무엇을 반드시 돌리고 결과를 어떻게 판정하는지는 [더 읽기](#더-읽기) 의 문서가 갖는다.

## Test Commands

테스트는 기본으로 빌드되지 않는다. 먼저 `./build.sh --tests [-p <pkg>]` 로 빌드한다 (테스트 없이 빌드한 패키지는 실패가 아니라 "0 tests" 를 보고한다). 직접 `colcon` 을 칠 때는 workspace root 에서 환경을 source 한 서브셸로 실행한다 — repo 안에서 치면 `build/` · `install/` · `log/` 가 그 자리에 생긴다.

```bash
( cd <rtc_ws> && source <repo 절대경로>/repo_scripts/scripts/setup_env.sh >/dev/null 2>&1 && colcon … )
```

```bash
colcon test --event-handlers console_direct+                      # 전체
colcon test-result --verbose
colcon test --packages-select ur5e_bt_coordinator --event-handlers console_direct+   # 패키지 하나
colcon test --packages-select rtc_controllers --ctest-args -R test_grasp_controller  # C++ 테스트 하나
colcon test --packages-select rtc_digital_twin --pytest-args -k test_urdf_parser     # Python 테스트 하나
PYTHONPATH=rtc_tools:$PYTHONPATH <rtc_ws>/.venv/bin/python -m pytest <pkg>/test/<file>.py  # venv 전용 pytest 직접 (repo 루트에서)
```

colcon 의 pytest 는 시스템 python 이라 `.venv` 에만 있는 의존성 (mujoco 등) 의 테스트는 skip 된다 — 그 파일은 마지막 줄로 repo 루트에서 직접 돌린다. `PYTHONPATH` 는 덮어쓰지 말고 이어붙이고, `rtc_tools` 를 앞에 두는 이유는 [testing-rationale.md](reference/testing-rationale.md#venv-격리의-false-green) 에 있다.

`colcon.pkg` 로 패키지 안 병렬 (`ctest-args: ["-j", n]`) 을 켠 패키지는 CLI 의 `-j 1` 로 직렬이 되지 않는다 (`colcon.pkg` 의 `-j` 가 뒤에 붙는다). 직렬로 돌리려면 `COLCON_EXTENSION_BLOCKLIST=colcon_core.package_augmentation.colcon_pkg colcon test …` 로 `colcon.pkg` 를 읽지 않게 한다. `ament_python` 패키지의 병렬 (pytest-xdist) 과 xdist 가 없는 호스트의 처리는 `rtc_tools/colcon.pkg` 주석이 갖는다.

### 결과 읽기

```bash
rm -rf build/<pkg>/test_results                                    # 누적 XML 제거
colcon test --packages-select <pkg> --event-handlers console_direct+ --return-code-on-test-failure
colcon test-result --verbose --test-result-base build/<pkg>       # 패키지 하나 (--packages-select 는 없다)
( cd build/<pkg> && ctest -N )                                     # 등록 확인 — 새 테스트는 재빌드 뒤에 보인다
```

`--return-code-on-test-failure` 없이는 실패해도 종료 코드가 0 이다. timeout · crash 는 gtest XML 에 남지 않으니 `colcon test-result` 로 판정한다.

### 커버리지

C++ 는 `gcovr`, Python 은 `coverage` 를 쓴다. 정규 build/install 트리를 오염시키지 않도록 별도 base 를 쓴다.

```bash
uv pip install gcovr                                             # venv 안, 분석 전용
colcon build --packages-select <pkg> --build-base <scratch>/cov/build --install-base <scratch>/cov/install \
  --cmake-args -DENABLE_COVERAGE=ON -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON
colcon test --packages-select <pkg> --build-base <scratch>/cov/build --install-base <scratch>/cov/install
SRC=src/rtc-framework/<pkg>
gcovr --root "$SRC" --object-directory <scratch>/cov/build/<pkg> --filter "$SRC/src/" --print-summary
# Python: cd <pkg> && python3 -m coverage run --source=<module> -m pytest test/ -q && python3 -m coverage report -m
```

`ENABLE_COVERAGE` 는 패키지별 옵션이다. `rtc_mpc` · `integrated_bringup` 은 Debug 에서 일부 바이너리가 죽으니 [testing-rationale.md](reference/testing-rationale.md) §Coverage 함정 을 먼저 본다.

## Live Debug Topics

런타임 문제 탐지용. `ros2 topic echo` / `ros2 topic hz` / `ros2 bag record` 대상이다.

| Topic | 발행 주체 | 언제 보나 |
|---|---|---|
| `/system/estop_status` | `rtc_controller_manager` | E-STOP 원인 (timeout name / trigger thread) |
| `/rtc_cm/active_controller_name` | 동일 (TRANSIENT_LOCAL) | 컨트롤러 전환 확인. BT · GUI · digital_twin 이 이 토픽으로 다시 연결한다 |
| `/forward_position_controller/commands` | robot 모드 + `ur_driver_native` 전용 | `ros2 topic hz` 로 `control_rate` 확인. **sim 에는 없다** — sim 은 `devices.<group>.backend.command_topic` (예: `/ur5e/joint_command`) 을 본다 |
| `<session>/timing/cm_timing_log.csv` | CM RT loop | tick 별 8열 timing (`run_id`, `t_state_us` … `jitter_us`). p50/p99 는 후처리. `run_id` 로 먼저 묶는다. sim 에서는 `jitter_us` 가 항상 0. **RT 예산 판정은 이 CSV 로 한다** — `plot_rtc_log --stats` 의 `Overruns (> budget µs)` 행. 종료 요약 line 의 `overruns=` 는 sim 에서 센서가 아니다 (sim 동기화 경로가 overrun 판정을 우회해 `n/a(sim)` 으로 찍힌다) |
| `<session>/timing/mpc_timing_log.csv` · `rt_callback_timing_log.csv` | MPC thread · rt_callback thread | 같은 8열. MPC tick 당 1행 · device state 콜백당 1행. `rt_callback` 은 열 의미가 lane 고유다 (`t_state_us` = decode, `t_publish_us` = mailbox hand-off, `t_total_us` = slot 2 duty 분자) — dispatch 간격은 연속 행의 `t_wall_ns` 차분 |
| `/rtc_cm/{group}/joint_states` | CM (그룹별) | 그룹별 건강성 |
| `/sim/status` | `rtc_mujoco_sim` 1 Hz | sim 건강성 |
| `<contact_wrench.topic_prefix>/<target>/contact_wrench` | `rtc_mujoco_sim` | 손끝 접촉 힘/토크 (그룹 YAML `contact_wrench.enabled: true` + MJCF contact sensor 필요) |
| `/p1a/joint_states` 등 | `udp_hand_driver` | hand link 건강성 |
| `/shape/estimate` · `/shape/explore` (action) | `shape_estimation` | 형상 추정 결과 · 탐색 진행. 입력은 `<ns>/tof/snapshot` (`<ns>` = active 컨트롤러 이름) |

timing CSV 는 `ros2 run rtc_tools plot_rtc_log <csv> --stats` 로 읽는다.

## Debugging

| 증상 | 처방 |
|---|---|
| `ApplyThreadConfig()` 경고 | `sudo usermod -aG realtime $USER` 후 재로그인 |
| 시작하자마자 E-STOP | sim 이면 `init_timeout_sec: 0.0` |
| Jitter 큼 (> 200 us) | `check_rt_setup.sh --summary` → `cpu_shield.sh status` (격리는 `isolcpus` 가 아니라 cset shield). 단계별 점검은 [rt-optimization.md](rt-optimization.md#5-문제-해결) |
| Hand timeout E-STOP | UDP 링크 확인. `recv_timeout_ms` 는 로봇별 값이니 `integrated_bringup/config/<robot>/udp_hand_node_*.yaml` 을 본다 |
| TSID (dynamic) QP 가 거의 매 tick 실패 (`[wbc] Dynamic QP failed` 반복, solve 수 ms) | `wbc_diag.csv` 를 `plot_rtc_log --stats` 로 읽는다 — `QP converged` 비율, `qp_status` 이름별 히스토그램 (MAX_ITER / PRIMAL_INFEASIBLE 구분), `joint_box_inverted` 비율. inverted > 0 이면 관절이 TSID `joint_limit.position_margin` 띠 안에 있는 것이다 — 그 margin 은 position 백본의 `integration.position_margin` 보다 작아야 한다 |
| 관절 궤적이 "정착" 인지 "밴드에 pin" 인지 모르겠다 | 컨트롤러 로그의 `joint band engaged:` WARN 구간은 pin 이다. Ctrl-C 로 끝내면 요약이 없다 |
| `ament_cmake_test` missing | `.venv` overlay 가 system site-packages 를 가림. 재활성화 후 ROS 환경 재로드 |
| 0.01 초 만의 configure 실패 `Failed to find .../package.sh`, 빌드 직후 테스트 바이너리 없음 | 잘못된 cwd 로 colcon 을 돌린 것. repo 안 `build/`·`install/`·`log/` 삭제 후 workspace root 에서 재실행 |
| 방금 넣은 test 가 목록에 없다, 실패 줄 번호가 소스와 어긋난다, `cmake --build build/<pkg> --target <test>` 가 출력 없이 끝난다 | `--cmake-args` 없는 plain `colcon build` 가 `BUILD_TESTING=OFF` 로 재구성해 test 타깃을 없앴고, `build/<pkg>/` 의 **옛 test 바이너리**가 새로 설치된 라이브러리에 링크된 채 돈다. `grep BUILD_TESTING build/<pkg>/CMakeCache.txt` 로 확인하고 `./build.sh -p <pkg> --tests` 로 다시 짓는다 — test 결과는 test 수 · 바이너리 mtime 으로 새것인지 본다 |
| env 미source 로 전 바이너리 일괄 실패 | 회귀가 아니다. [Test Commands](#test-commands) 의 서브셸 형태로 다시 실행한다 |
| 지운 config · launch 를 테스트나 `ros2 launch` 가 아직 찾는다 | `--symlink-install` 이 끊긴 링크를 남긴다. `./build.sh -p <pkg>` 는 빌드 뒤 지운다 (`find install/<pkg> -xtype l` 로 확인) |
| `No rule to make target '/opt/ros/<distro>/lib/lib<X>.so.<옛 버전>'` | ROS apt 업그레이드 뒤 옛 경로가 남은 것. `colcon build --cmake-force-configure` ([repo_scripts/README.md](../repo_scripts/README.md)) |
| sim 을 다시 띄웠는데 옛 씬이 응답한다 | launch 프로세스만 죽이면 `mujoco_simulator_node` · `integrated_rt_controller` 가 남아 계속 발행한다. 재기동은 세 단계다: launch 를 죽이고 → 남은 노드를 `pidof` 로 찾아 PID 로 죽이고 → SIGKILL 이 남긴 `/dev/shm/fastrtps_*` 를 지운다 (Fast DDS 는 정상 종료할 때만 자기 세그먼트를 지운다) |
| 세션 CSV 의 끝이 잘렸다, 스크립트에서 `ros2 launch` 에 보낸 SIGINT 가 아무 일도 안 한다 | SIGINT 로 끝낸다 — `-9` 는 CSV flush 를 날린다. 스크립트가 `&` 로 띄운 job 은 SIGINT 를 무시하도록 물려받고 `ros2 launch` 는 그대로 둔다. 노드는 자기 핸들러를 설치하므로 노드에 직접 `kill -INT $(pidof integrated_rt_controller mujoco_simulator_node)` (손 SIL: `udp_hand_node fake_hand_firmware` 둘 다) — launch 는 자식이 끝나면 따라 끝난다. 또는 스크립트에서 `set -m` 으로 띄우고 `kill -INT -- -<launch pid>` |
| 한 세션 CSV 안에서 열 수가 중간에 바뀐다 (pandas `Expected N fields … saw M`) | 세션 이름은 `YYMMDD_HHMMSS` 라 **같은 초에 띄운 두 기동은 한 세션 폴더를 공유**하고, 로거는 있던 CSV 에 헤더 없이 이어 쓴다 (다른 로봇이면 λ 열 수가 다르다). 그 세션이면 기동 시각을 확인하고, 끝난 세션은 다음 기동 전에 복사해 둔다 |
| 남겨 둔 세션이 사라졌다 | launch 는 기동할 때 `logging_data/` 를 `max_log_sessions` (출하 10) 로 잘라 오래된 세션을 지운다. 세션을 모으는 동안에는 `max_log_sessions:=<현재 개수 + 띄울 횟수 + 여유>` 를 주고 (`ls logging_data \| wc -l` 로 먼저 센다), 남길 세션은 끝나는 즉시 다른 곳으로 복사한다 |
| 켜 둔 sim 이 디스크를 채운다 | 활성 컨트롤러는 대기 중에도 tick 마다 CSV 를 쓴다 (무장한 catching 컨트롤러는 약 3.4 GB/h). 확인이 끝나면 바로 내린다. 정리할 때는 `YYMMDD_HHMMSS` 세션 폴더만 지운다 — 옆의 `*.json` · `stats/` · `ur_plot/` 은 사용자 파일이다 |
| sim 의 `<group>/joint_states` 구독이 0 메시지, "incompatible QoS" 경고 | sim 은 상태를 BEST_EFFORT depth 1 로 발행한다. 구독도 BEST_EFFORT (sensor-data QoS) 로 한다 |

```bash
# exec 이름 = 노드 이름 = integrated_rt_controller (integrated_bringup 의 RT 노드 실행파일)
PID=$(pidof -s integrated_rt_controller) && ps -eLo pid,tid,cls,rtprio,psr,comm | grep $PID
ros2 lifecycle list /integrated_rt_controller
ros2 topic echo /system/estop_status
./repo_scripts/scripts/check_rt_setup.sh --summary
```

## 실기 RT 점검

### RT 권한

```bash
sudo groupadd realtime && sudo usermod -aG realtime $USER
echo "@realtime - rtprio 99" | sudo tee -a /etc/security/limits.conf
echo "@realtime - memlock unlimited" | sudo tee -a /etc/security/limits.conf
# 재로그인 필요. 나머지 RT 설정 (GRUB nohz_full · cpu_shield · IRQ) 은 ./install.sh robot --rt
```

### CPU Shield 검증

`cpu_shield.sh` 는 cpuset 을 만들기만 하고 런치가 CM 을 그 안으로 옮긴다. 격리가 실제로 서는지는 **실기** 에서만 확인된다. 기대값은 [repo_scripts/README.md](../repo_scripts/README.md) 의 코어 레이아웃 함수 (`get_cm_shield_cpus` · `get_role_slot` 등) 로 얻는다.

```bash
sudo ./repo_scripts/scripts/cpu_shield.sh on --robot
cset shield -s                                   # user 집합 == get_cm_shield_cpus 출력
CM=$(pidof -s integrated_rt_controller)          # 런치(shield-on) 후
grep Cpus_allowed_list /proc/$CM/status          # 위와 동일해야 함
ps -eLo comm,psr,cls,rtprio -p $CM | grep -E "rt_control|rt_callback|nrt_"   # pin · FIFO (nrt_* 는 TS 가 정상)
grep -rE "rc=22|setaffinity failed|Thread config failed" ~/.ros/log/<run>/   # 결과 없어야 (EINVAL 회귀)
```

두 번째 런치 로그에 `CPU shield already active (cset user cpuset present)` 가 보이면 게이트가 활성 shield 를 다시 만들지 않은 것이다.

### 손 CAN FD 게이트 · MPC soak

실기에서 돌리는 두 런북은 패키지 문서가 갖는다.

- 손 CAN FD 버스 게이트 (한 손 · 두 손, SIL · 실기): [udp_hand_driver/docs/canfd-hand-gate.md](../udp_hand_driver/docs/canfd-hand-gate.md)
- Kinodynamic MPC soak (제어 PC 의 연산 시간 판정): [rtc_mpc/docs/kinodynamic-mpc-soak.md](../rtc_mpc/docs/kinodynamic-mpc-soak.md)

### Tracing

thread 별 core 사용이나 callback 소요 시간은 CSV 로 알 수 없다. LTTng 트레이스를 캡처해 본다. 명령 전체는 [tracing.md](tracing.md).

```bash
./install.sh --tracing                                                       # 1회 설정
ros2 launch integrated_bringup sim_ur5e_p1a.launch.py enable_tracing:=true   # 캡처
./repo_scripts/scripts/timeline.sh                                           # Perfetto JSON 변환
```

## 더 읽기

- 변경 위치별로 무엇을 돌리는가: [agent_docs/sensor-matrix.md](../agent_docs/sensor-matrix.md)
- 결과를 어떻게 판정하는가 (누적 XML · skip · timeout · sanitizer · 할당 게이트): [agent_docs/testing-debug.md](../agent_docs/testing-debug.md)
- 검증 절차 (mutation 루프 · 두 빌드의 짝 비교 · 스크립트에서 sim 을 띄우고 멈추는 법): [agent_docs/procedures/verification.md](../agent_docs/procedures/verification.md)
- 함정이 실제로 발현한 사례와 근거: [testing-rationale.md](reference/testing-rationale.md)
