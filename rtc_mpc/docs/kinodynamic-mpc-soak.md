# Kinodynamic MPC soak

`test_kinodynamic_mpc_soak` 를 무장해 MPC 의 연산 시간 · 누수 · 주기 유지를 판정하는 런북이다.

## 무엇을 도는가

`test_kinodynamic_mpc_soak` 는 평소 12 조합 (stance 정지 · walk rollout · walk 교란 + overrun × 60 Hz · 1/dt × SIE · RK2) 을 3 s 씩 smoke 로 돈다. smoke 는 publish deadline 을 끈다 (`RTC_MPC_SOAK_DEADLINE_MS` 로 켠다) — 모든 solve 가 deadline 을 받으므로 solve 가 주기보다 긴 호스트에서는 첫 plan 이 영영 안 나온다; 무장 run 은 한 주기 (제어 PC 판정). 무장 (`RTC_RUN_MPC_SOAK=1`) 하면 조합마다 `RTC_MPC_SOAK_SECONDS` (기본 600) 를 돌아 일반 test 시간 상한을 넘으므로 `with_verify_hold.sh` 로 따로 띄운다. PASS 는 failed solve 0 · 창 전체 online tick 의 평균 node shift (grid index 의 폭 ÷ tick 수) ≥ 0.9 × 주기의 node 수 (thread 가 주기보다 빨리 돌지 않음 — 느린 호스트는 평균이 커질 뿐이다) · warm-up (기본 60 s) 뒤 heap 증가 0 (누수 게이트) · 할당 수가 후반에 늘지 않음 — 무장 run 의 30 tick 이상 묶음에서 뒤 1/3 중앙값 ≤ 앞 1/3 최대; smoke 는 보고 (같은 (shift, iteration) 묶음도 값 자체는 line search trial 수로 흔들려 분포는 보고) 뿐이고, solve p50 / p99 / max · overrun · deadline miss · withheld · 정책 나이 (RT 쪽이 2 ms 마다 본 `now − observation` 의 p50 / p99 / max 와 `RTC_MPC_SOAK_AGE_LIMIT_MS` — 기본 출하 `max_policy_age_s` — 초과 횟수 · 시간; soak 의 manager 는 나이로 evict 하지 않는다) 는 보고다. 요약은 `build/rtc_mpc/test_results/rtc_mpc/test_kinodynamic_mpc_soak.summary.{csv,json}` 에 남는다 (각 knob 과 지표는 테스트 파일 머리 주석).

**연산 시간 (주기 · online 예산 · 적분기) 은 제어 PC 의 무장 soak 로 판정한다** — 같은 커밋을 설치하고, MPC thread 를 격리 코어에 SCHED_FIFO 로 고정한다. 개발 PC 의 수치는 참고로만 나란히 둔다.

## 실행

```bash
# <ws> = colcon workspace root, <repo> = 그 안의 이 repo 절대경로.
# <core> = 그 호스트의 격리 코어, FIFO 60 = mpc_main 우선순위 — FIFO 는 코어 고정이 필수이고
# 상태 writer (테스트 thread) 는 자동으로 다른 코어에 고정된다 (RTC_MPC_SOAK_WRITER_CPU 로 지정 가능, 같은 코어는 거부).
# 병렬 solve 는 RTC_MPC_SOAK_SLOTS=<mpc slot>,<worker slot>,… (slot 의미, thread 하나에 하나 — 길이가 thread 수)
# 로 주고, 한 slot 이면 RTC_MPC_SOAK_CPU=<core> 와 같다. MPC thread 가 OpenMP team 크기를 스스로 정하므로
# OMP_NUM_THREADS 는 무관하다 (OMP_PROC_BIND · OMP_PLACES 가 있으면 pool 을 거부). writer 는 slot 전부를 피한다.
# RTC_MPC_SOAK_COMMIT=$(git -C <repo> rev-parse --short HEAD) 를 주면 요약에 commit 이 남는다.
# realtime 권한이 없으면 FIFO 0 (SCHED_OTHER) 으로 돌고, 실제 적용된 정책 · 우선순위 · worker 배치는 요약이 다시 읽어 적는다
( cd <ws> && source <repo>/repo_scripts/scripts/setup_env.sh >/dev/null 2>&1 && \
  RTC_RUN_MPC_SOAK=1 RTC_MPC_SOAK_SECONDS=600 RTC_MPC_SOAK_CPU=<core> \
  RTC_MPC_SOAK_FIFO_PRIORITY=60 <repo>/repo_scripts/scripts/with_verify_hold.sh \
  colcon test --packages-select rtc_mpc --ctest-args -R test_kinodynamic_mpc_soak \
  --event-handlers console_direct+ --return-code-on-test-failure )
```

## 옵션과 주의

조합 일부만 돌리려면 `GTEST_FILTER='*walk_rollout_1_over_dt*'` 를 더한다. soak 는 test 프로세스라 cset shield 의 "user" cpuset 으로 adopt 되지 않는다 — shield 가 켜져 있으면 격리 코어로의 고정이 EINVAL 로 실패해 pool 이 거부된다. shield 를 끄고 돌리거나 (`cpu_shield.sh off`) `cset shield --exec` 로 shield 안에서 띄운다. slot 후보는 `get_mpc_worker_slots <ncpu> <profile>` ([repo_scripts/README.md](../../repo_scripts/README.md)). online 예산 · publish 규칙은 `RTC_MPC_SOAK_MAX_ITERS` · `RTC_MPC_SOAK_AL_ITERS` · `RTC_MPC_SOAK_DEADLINE_MS` · `RTC_MPC_SOAK_PRIM_TOL` 로 바꾸고, `RTC_MPC_SOAK_RESET_LINE_SEARCH=1` 은 solver 평가 스위치 `reset_line_search` 를 켠다 (기본 10 · 1 · 한 주기 · 잔차 허용 0.05 — soak 자체의 기본값이다. 출하 online 예산은 변수로 준다). 출하 g1_loco 의 예산은 `max_iters` 2 · AL 1 · `period_nodes` 2 에 `refine_iters` 2 이고 잔차 보류는 껐다 (`RTC_MPC_SOAK_PRIM_TOL=0`). soak 에는 `refine_iters` 가 없으므로 `RTC_MPC_SOAK_MAX_ITERS` 를 2 (연장 없음) 와 4 (매번 다 연장한 상한) 로 따로 잰다. b7_loco 는 `max_iters` 6 · 연장 없음이고 잔차 허용은 기본값 그대로다. 1/dt 조합의 주기는 `RTC_MPC_SOAK_PERIOD_NODES=<N>` (1 ≤ N < horizon node 수, 기본 1 — controller 의 `period_nodes` 와 같은 뜻) 로 1 / (N · dt) 가 된다. 조합 이름은 그대로이고 N 은 요약 JSON 의 `period_nodes` 에 남으니 N 마다 `RTC_MPC_SOAK_OUT_DIR` 을 따로 준다. 60 Hz 조합은 N 과 무관해 N ≥ 2 에서는 skip 한다. publish deadline 기본은 한 주기 (35 ms × N) 다. 요약의 행마다 `mean_shift_nodes` · `period_in_nodes` 가 남는다. timeout · crash 는 gtest XML 에 남지 않으니 ctest 요약 (`colcon test-result`) 으로 판정한다.
