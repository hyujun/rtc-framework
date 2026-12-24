# Tracing — 계측 계약·판정 근거

> **이 문서는 헌법이 아니다.** 규범은 [agent_docs/testing-debug.md](../../agent_docs/testing-debug.md) §Tracing 이 갖고, 사용법은 [docs/tracing.md](../tracing.md) 가 갖는다. 여기는 그 예외와 계측을 빼는 이유만 둔다. 둘이 어긋나면 규범이 옳다. span 트리는 `grep -rn RTC_TRACE_SCOPE` 로 본다.

## 2-layer span 계약

규칙 (L1 경계 · executor 콜백의 L2) 은 [testing-debug.md](../../agent_docs/testing-debug.md) §Tracing 이 갖는다. L3 예외 목록도 거기에 있다.

예외 근거 없이 2-layer 밖으로 깊이 내려가지 않는 이유는, span 하나가 RT hot path 에서 비용이고 flame 스택이 깊어질수록 사람이 읽을 수 없게 되기 때문이다.

## Cadence 판정

판정 규칙은 [testing-debug.md](../../agent_docs/testing-debug.md) §Tracing 이 갖는다. 지표는 목표 주기 대비 간격의 평균 · 분산 · 최댓값 (worst overrun) 이다. `sim_step` 의 physics 비용은 `sim_wait_command` 와 `ThrottleIfNeeded` 를 뺀 나머지다 (sim 은 lock-step 이라 controller 명령을 기다린다).

## span 이 없거나 따로 놓인 자리 (의도)

계측 누락처럼 보이는 자리의 의도만 적는다.

* `CM::PublishHandoff` 는 CSV 가 못 가르는 자리를 가르려고 둔 span 이다 (#222): `cm_timing_log.csv` 의 `t_publish_us` 가 이 handoff 끝에서 끊기므로, 긴 tick 의 잔차 (`t_total_us` − 세 phase 합) 가 span 안 (복사) 인지 뒤 (스케줄 손실) 인지는 trace 로 본다.
* hand tail 에 publish span 이 없는 것은 publish 가 pull 이라서다 (#345) — 비용은 executor 스레드에서 찾는다.
* MPC solve 는 단일 스레드라 (#380) worker span 이 없다. 병렬화하면 계측 지점은 aligator 의 OpenMP 풀이 된다.
* `owned_topics_publish` 는 active controller 가 하나뿐이라 컨트롤러별 wrapper 를 두지 않는다.

## 계측 제외 (의도적)

| 제외 대상 | 이유 |
|---|---|
| DDS / rclcpp 내부 스레드 | kernel `sched_switch` timeline 으로 관측한다 (UST span 불필요) |
| 프로세스 main 스레드 | 노드 구성 후 50 ms sleep 루프만 도는 대기 스레드 |
| 일시적 lifecycle 스레드 | `on_configure` / `on_activate` 1회성 경로 |
| python 노드 (target generator, GUI 등) | `RTC_TRACE_SCOPE` 는 C++ 매크로 |
| `rtc_communication::Transceiver::RecvLoop` | production 사용처가 없다. 첫 실사용 driver 가 들어올 때 계측한다 |
