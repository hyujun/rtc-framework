# RT 호스트 설정 — 결정의 근거

> **이 문서는 헌법이 아니다.** 절차는 [rt-optimization.md](../rt-optimization.md) 가, 규범은 [invariants.md](../../agent_docs/invariants.md#rt-host--runtime-preconditions) 의 RT-HOST-1~3 이 갖는다. 여기는 그 설정이 *왜* 이런 모양인지를 둔다. 둘이 어긋나면 invariants.md 가 옳다.

## RT 코어 집합이 모든 tier 에서 1-3 인 이유

RT 스레드는 `rt_control` · `rt_callback` · `mpc_main` 셋뿐이다. 상위 슬롯은 아무것도 실행하지 않는 `mpc_worker` 가 차지하고 있어 회수했다 (#380) — Aligator 의 OpenMP 런타임은 자기 스레드를 직접 만들어 외부 스레드를 받지 않는다. 그러므로 상위 코어가 RT 집합에 되돌아오면 아무도 실행하지 않는 코어를 격리하고 있다는 뜻이다. non-RT lane 은 `rt_callback` 과 동거한다 (#349) — FIFO 가 CFS 를 선점하므로 지연 계약이 유지된다. tier 별 기대값은 `repo_scripts/test/test_rt_common.sh` 의 `test_get_rt_cores_with_siblings_non_smt` 에 **손으로 쓴 리터럴**로 둔다: 생성물끼리 대조하면 잘못된 표가 일치해 버려 잡히지 않는다.

## CM cpuset 은 RT 스레드 코어보다 넓다

cset 은 *프로세스* 를 가두므로 cpuset 은 같은 프로세스의 non-RT lane 코어까지 덮어야 한다 (안 덮으면 self-pin 이 EINVAL 이다). 지금 합집합이 RT 집합과 같은 것은 **레이아웃의 우연이지 계산의 전제가 아니다** — 그래서 `get_cm_shield_cpus` 는 합집합을 유지한다. 반대로 *다른 프로세스* 의 스레드는 shield 안 코어에 pin 할 수 없어 `udp_hand_driver` failure detector 의 `cpu_core = -1` 규칙이 생겼다 (#345).

## cset adopt 와 fail-closed

shield 는 cpuset 만 만들고 CM adopt 는 런치의 몫이며 (#151), adopt 실패 시 ACTIVATE 를 내지 않는다 (#344) — 경위는 `rtc_tools.launch.cpu_shield` 모듈 docstring 이 갖는다. 검증기가 필수 스레드 미발견을 FAIL 로 다루는 것은, "검증 통과" 가 "검사할 대상이 없었다" 와 구분되지 않았던 사고 때문이다.

## RT-HOST-3 의 degraded 예외 (arm RT 루프)

`arm_driver` 의 제어 루프는 `taskset` (main thread 만 옮긴다) 이 아니라 CM 파라미터로 핀한다 (#343). arm 코어는 shield 밖이라 이 루프는 affinity + FIFO 만 보장받고 다른 system task · IRQ 로부터 격리되지는 않는다.

cpuset 을 재설계해 arm 코어까지 보호하는 대신 **degraded 예외로 인정하고 실측 게이트를 두는 쪽을 택했다.** 이유는 둘이다. RTDE 는 어차피 커널 네트워크 스택과 소켓을 공유하므로 코어 격리만으로 닫히지 않는다. shield 를 arm 코어까지 넓히면 CM adopt 계약 (cset shield 는 user / system 2 분할) 과 충돌한다. 게이트는 NUC13 에서 `verify_rt_runtime.sh` 통과 + `cm_timing_log.csv` 지터 회귀 없음이다. 6 코어 tier 의 측정 조건 (arm + hand 동시 구동) 은 [rt-optimization.md](../rt-optimization.md) §4.3.

`verify_rt_runtime.sh` 가 arm 루프를 FIFO 우선순위로 찾는 것은, FIFO 요청이 거부돼도 affinity 는 적용되어 위치만 보는 검사가 강등된 루프를 통과시키기 때문이다.

## 격리에 `isolcpus` 를 쓰지 않는 이유

빌드 중에도 코어가 묶이고, 재부팅 없이 풀 수 없고, non-RT lane 과 driver 까지 tickless 가 되기 때문이다. 격리는 런타임 `cset shield` 가 맡는다.

## GRUB 을 drop-in 으로 쓰고 실패하면 되돌리는 이유

`/etc/default/grub` 을 sed 로 고치면 사용자가 넣은 값과 섞여 무엇이 우리 것인지 알 수 없고, 되돌리려면 백업을 골라야 한다. drop-in 은 지우면 끝이다. drop-in 은 나중에 읽히므로 옛 방식으로 고쳐 둔 PC 에서도 같은 이름의 파라미터가 두 번 남지 않는다. 같은 이유로 옛 체크아웃의 스크립트로 돌아가려면 drop-in 을 먼저 지워야 한다.

`update-grub` 은 `grub.d` 스크립트 하나가 실패해도 반쯤 쓴 `grub.cfg` 를 남길 수 있다. 부팅하지 않는 제어 PC 는 현장에서 고치기 어려우므로, 새 `grub.cfg` 에 지금 커널의 항목과 우리 값이 있는지 확인하고 아니면 이전 파일을 되돌린다.

## IRQ 고정을 부팅 서비스로 두는 이유

`/proc/irq/*/smp_affinity` 는 재부팅하면 초기화된다. 손으로 다시 실행하는 절차는 잊히고, 그 증상은 드문 jitter 라 원인을 찾기 어렵다. mask 는 코어 배치에서 계산한 값을 생성 시점에 박는다 — 부팅 스크립트가 저장소의 계산 코드에 기대면 체크아웃을 옮기거나 지웠을 때 조용히 깨진다. 대신 CPU 수가 달라지면 틀린 mask 를 쓰지 않고 실패한다. `default_smp_affinity` 를 함께 쓰는 것은 서비스가 돈 뒤에 생기는 IRQ (USB 어댑터 등) 때문이다.

## 커널 서명을 확인하지 못하면 멈추는 이유

커널은 root 로 도는 코드 전부의 바탕이다. 예전에는 공개 키를 받지 못하거나 검증이 실패해도 경고만 하고 빌드했으므로, 바뀐 tarball 이 경고 한 줄과 함께 설치될 수 있었다. 공개 키는 저장소에 두고 그것만 믿는다 — key server 에서 받으면 확인하려는 대상과 같은 네트워크를 믿게 된다.

## CycloneDDS 의 affinity 제약

CycloneDDS 에는 CPU affinity 설정이 없어 (`<Threads>` 는 stack 과 scheduling 만 담는다, #164) DDS 스레드는 launch 의 `taskset` 이 고정한다.
