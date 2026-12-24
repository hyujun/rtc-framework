# Testing — 근거·실측·사례

> **이 문서는 헌법이 아니다.** 규범은 [agent_docs/testing-debug.md](../../agent_docs/testing-debug.md) 가 갖고, 실행 방법은 [docs/testing.md](../testing.md) 가 갖는다. 여기는 코드에서 읽어낼 수 없는 결정의 이유와 실측의 결론만 둔다. 둘이 어긋나면 testing-debug.md 가 옳다.

## Sensor Matrix 보충

테스트별 "무엇을 판별하는가" 는 각 테스트 파일의 헤더 주석이 갖는다. 공통 원칙은 하나다: **fixture 는 판별하려는 차이를 일부러 비대칭으로 만들고, 그 비대칭이 깨지면 스스로 알린다.** 대칭 fixture 는 틀린 구현도 통과시킨다.

- **sanitizer 빌드** — 전용 수단이 없어 별도 `--build-base` / `--install-base` 에 `RelWithDebInfo` + `-fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer` 로 빌드하고 바이너리를 직접 실행한다. `ScopedAllocGate` TU 는 `new`→`malloc` 교체가 alloc-dealloc-mismatch 를 내므로 그 TU 만 `ASAN_OPTIONS=alloc_dealloc_mismatch=0` 으로 돌린다.
- **`malloc_gate.hpp` TU 는 ASan 아래에서 실행할 수 없다** — 실행 파일이 `malloc` 계열을 정의해 ASan 할당기와 섞인다. 그 경로의 sanitizer 판정은 gate 없는 짝 테스트 (`test_clik_multiframe`) 가 대신한다.
- skip 은 미검증이다. mujoco 처럼 `.venv` 에만 있는 의존성의 테스트와, 정책 파일 (`RTC_POLICY_DIR`) 이 필요한 `test_demo_inference_real_model` 이 로컬에서 조용히 skip 될 수 있다.

## Revert-verification

가드와 그 테스트를 함께 추가하면 **테스트 통과는 가드가 동작한다는 증거가 아니다** — 원복해도 green 인 false green 이 실제로 관측됐다. 형태와 절차는 [testing-debug.md](../../agent_docs/testing-debug.md) §Revert-verification.

## Test fixtures

규칙은 [testing-debug.md](../../agent_docs/testing-debug.md) §Test fixtures. repo 밖 패키지를 resolve 하는 fixture 는 clean 환경에서 red 인데 개발 PC 에서는 안 보인다 — 게이트 `validate_test_fixtures.py` 가 있는 이유다. skip guard 도 막는 이유는 테스트가 clean 환경에서 조용히 빠지기 때문이고 (#952), vendor 할 수 없는 모델은 합성 대리 (`robots/p1b_surrogate/`) 로 바꾼다. 게이트가 못 보는 경로 (Python 도구가 프로파일의 `urdf.package` 를 resolve 하는 테스트) 는 격리 셸에서만 잡혔다.

## ROS_DOMAIN_ID 격리와 병렬

노드를 만드는 테스트가 기본 도메인 0 을 공유하면 discovery 버스와 Fast DDS SHM port 를 함께 써서 다른 패키지의 pub/sub 테스트가 깨지고, 심하면 rmw endpoint 생성·소멸에서 멈춘다 (timeout 상향으로 없어지지 않는다). 번호는 손으로 고르면 충돌했으므로 `validate_test_domains.py` 가 소스에서 파생한다.

패키지 안 병렬 (`colcon.pkg` `-j`, pytest-xdist) 은 실측에서 테스트 wall-clock 을 절반 이하로 줄여 켰다. 직렬 복귀는 [docs/testing.md](../testing.md#test-commands).

## 세션 디렉토리 격리

`RTC_SESSION_DIR` 없이 컨트롤러를 configure 하는 테스트는 workspace 의 실제 `logging_data/` 세션에 행을 남긴다 (실험 세션을 오염시킨 사례). 파일마다 등록하는 방식은 빠뜨렸으므로, 세션을 쓰는 테스트가 있는 패키지는 CMakeLists 의 test 블록 끝에서 `rtc_base_isolate_test_sessions()` 를 부른다 (#932). 테스트 하나가 빈 세션을 따로 가져야 하면 `setenv` 대신 `rtc_base/testing/isolated_session_dir.hpp` 의 `ScopedSessionDir` 를 쓴다 (#935).

## `.venv` 격리의 false-green

규칙은 [AGENTS.md](../../AGENTS.md) §9.2 와 [testing-debug.md](../../agent_docs/testing-debug.md) §테스트 격리. `colcon` 과 colcon 이 생성하는 console script 의 shebang 이 `/usr/bin/python3` 라, venv 를 activate 해도 `colcon test` · `ros2 run` 은 시스템 python 으로 돈다 (실제 인터프리터는 `log/latest_test/<pkg>/command.log`). 빌드·테스트 CI 가 없어 이 skip 을 잡아 줄 다른 게이트가 없다. venv python 직접 실행 ([docs/testing.md](../testing.md#test-commands)) 에서 `PYTHONPATH=rtc_tools` 를 앞에 두는 이유는, repo 루트에서는 바깥 `rtc_tools/` 디렉토리가 namespace package 로 잡혀 안쪽 `rtc_tools` 패키지를 가리기 때문이다 (`rtc_tools.analysis` 를 import 하는 다른 패키지의 테스트도 같다).

## 계측 함정

측정 규칙은 [testing-debug.md](../../agent_docs/testing-debug.md) §Test 측정 이 갖는다. 그 항들은 모두 실제로 잘못된 보고를 낳은 경로에서 나왔다 — 남은 XML 의 합산, 건너뛴 빌드 뒤의 옛 요약, usage 오류를 "실패 없음" 으로 읽은 정규식 검사, XML 을 못 남긴 timeout.

- `Test time = 60.0x sec` 는 crash 가 아니라 `ament_add_test` 기본 TIMEOUT 이다.
- CMake 에 등록되지 않은 `test/test_*` 는 어떤 수치에도 나타나지 않는다. `validate_test_registration.py` 가 막지만 토큰만 읽어 거짓인 `if()` 안의 등록은 통과한다.

## RT-1 zero-allocation 게이트

선택 규칙·무장 방식은 [testing-debug.md](../../agent_docs/testing-debug.md) §RT-1 zero-allocation 게이트. `malloc_gate.hpp` 는 `operator new` · Eigen 게이트가 못 본 C 라이브러리 · 공유 라이브러리 안 할당 (`libddsc` 의 tick 당 할당, wrapper 경유 ProxQP `update()`·`solve()`) 때문에 있다.

## CLIK 제동 거리 한계의 실측

`test_clik_multiframe` 실측에서 `Config::brake_from_torque` 를 켜면 위치 한계 접근의 QP 실패가 사라졌다. 남는 가속 → 제동 전환 tick 의 실패는 `brake_margin` 으로도 다 없어지지 않았고, 그 fixture 에서는 ProxQP 가 실행 가능한 문제에 PRIMAL_INFEASIBLE 을 낸 것이었다 (#654). 식과 휴리스틱의 한계는 `clik_reference.hpp` 머리 주석.

## Coverage 함정

명령은 [docs/testing.md](../testing.md), 빌드 트리 분리는 [testing-debug.md](../../agent_docs/testing-debug.md) §Coverage · sanitizer 빌드.

- **`rtc_mpc` 는 Debug 로 재면 안 된다.** Debug 가 proxsuite all-zero-C assert 를 표면화하고, aligator 0.19.0 의 contact_rich MPC 는 `LD_PRELOAD=$DEPS/install/lib/libmimalloc.so` 없이 `free(): invalid pointer` 로 죽는다 ([rtc_mpc/README.md](../../rtc_mpc/README.md) §문제 해결).
- **`integrated_bringup` 은 Debug 에서 `test_demo_task_controller` 가 abort 한다.** non-finite Jacobian 주입 케이스가 pinocchio 의 `assert(R.isUnitary())` 에 걸리는 것이라 회귀가 아니다 — 판정은 Release 재실행으로 한다.
- **LifecycleNode 유닛 커버리지** 는 friend accessor `rtc::ControllerLifecycleTestAccess` 로 실 robot / RT 권한 없이 낸다.
