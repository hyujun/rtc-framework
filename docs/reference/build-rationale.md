# 빌드 병렬도·메모리·시간 — 근거·실측

> **이 문서는 헌법이 아니다.** 사용자가 쓰는 knob 과 증상 감별은 [repo_scripts/README.md](../../repo_scripts/README.md) "빌드 병렬도와 메모리" · "빌드 시간 줄이기" · "흔한 실패와 감별" 이 갖고, colcon cwd · `.venv` 규칙은 [AGENTS.md](../../AGENTS.md) §9 가 갖는다. 여기는 그 기본값이 *왜* 이런 모양인지와 실측의 결론만 둔다. 둘이 어긋나면 README 와 AGENTS.md 가 옳다. 실측은 6C/12T · 32 GB · Release 클린 빌드 기준이며 인용하기 전에 다시 잰다.

## colcon 기본 병렬도가 호스트를 세우는 이유

colcon 의 병렬도는 두 층이다 — 동시에 빌드하는 **패키지 수** (`--parallel-workers`) 와 패키지 안의 **make job 수**. colcon-cmake 는 `MAKEFLAGS` 에 `-j`/`-l` 이 없으면 패키지마다 `-j<논리 코어> -l<논리 코어>` 를 붙이고, `-l` 은 loadavg 만 볼 뿐 메모리는 보지 않는다. 그래서 colcon 기본값의 동시 컴파일 수 상한은 *패키지 수 × 논리 코어* 이고, 코어가 많고 RAM 이 그만큼 크지 않은 호스트는 그것만으로 메모리가 바닥난다 (실제로 빌드 중 호스트가 섰다). 이 repo 가 패키지를 한 번에 하나씩 (`.colcon/defaults.yaml` 의 `parallel-workers: 1`) 빌드하고 병렬도를 make job 수 하나로 정하는 출발점이다.

## 기본값 `min(물리 코어, RAM / 4 GB)` 의 실측

- **패키지를 나누지 않는 이유**: 같은 job 예산을 두 패키지로 나눠도 클린 빌드는 빨라지지 않고 (무거운 패키지들이 의존성 사슬로 이어져 있다), 패키지 하나 재빌드는 job 이 절반이라 훨씬 느리다.
- **SMT 형제를 세지 않는 이유**: 물리 코어 수를 넘긴 job 은 시간은 조금 줄고 메모리는 크게 늘었다.
- **job 당 4 GB 인 이유**: 최악 TU 하나 (`rtc_urdf_bridge/src/rt_model_handle.cpp`) 가 들어가는 값이다. 비용이 최적화가 아니라 템플릿 인스턴스화에서 나오므로 `-O` 를 낮춰도 줄지 않는다.
- **`-l` 을 넣지 않는 이유**: load 제한은 빌드와 무관한 시스템 부하까지 예산에서 깎아 더 느렸다.
- **빌드·테스트를 Stop hook 의 turn 끝에서 뺀 이유**: 무거운 패키지의 전체 재컴파일이 당시 hook 상한을 넘었다. 지금 경로는 `.claude/hooks/verify-changes.sh --run` 이다.

## 메모리 상한의 설계

job 수는 평균을 맞추는 장치다 — job 당 4 GB 는 최악 TU 하나가 들어가는 값이지 모든 job 이 동시에 최악인 경우의 합이 아니고, 빌드 밖에서 메모리를 쓰는 프로그램도 계산에 없다. 그 꼬리는 `MemoryMax` 가 걸린 systemd user scope 로 막는다 (`rt_common.sh` `build_mem_scope_prefix`).

- **기본 RAM 상한이 두 값 (RAM 비율 · 시작 시점 `MemAvailable` 비율) 중 작은 쪽인 이유**: 다른 프로그램이 이미 메모리를 쓰는 호스트에서는 RAM 비율만으로는 없는 메모리를 약속해, scope 한도에 닿기 전에 호스트가 swap 에 빠진다.
- **기본 상한이 swap 을 허용하는 이유**: 0 으로 막으면 RAM 이 작은 호스트는 최악 TU 하나도 못 빌드한다.
- **`RTC_BUILD_MEM_MAX` 를 직접 주면 swap 이 0 인 이유**: 사용자가 준 값이 전부여야 한다. 쓸 수 없는 값을 거부하는 것은, 통과시켰을 때 probe 가 죽고 "user session 없음" 으로 오진된 채 상한 없이 빌드됐기 때문이다.

### OOM 판정이 systemd 버전에 따라 다른 이유

systemd 253 미만은 scope 에 `OOMPolicy` 가 없어 OOM 이 나도 unit 의 `Result` 로 드러나지 않는다 — `build_mem_scope_end` (`rt_common.sh`) 가 cgroup 의 `memory.events` 도 보는 이유다. 구 버전 동작은 해당 배포판이 아니라 신 버전에서 `OOMPolicy=continue` 로 흉내 내 확인했다.

## 테스트를 기본으로 빌드하지 않는 이유

컴파일 시간의 절반 이상이 테스트이고, 빼면 클린 빌드가 거의 절반으로 준다. 메모리 최대는 줄지 않는다 — 가장 무거운 TU 들은 제품 코드 쪽에 있다.

**`-DBUILD_TESTING` 을 매번 명시하는 이유**: CMake 가 이 값을 캐시하므로 생략하면 직전 빌드의 선택이 남는다. `verify-changes.sh` 는 같은 이유로 CMake 캐시를 따로 확인한다 (`pkgs_built_without_tests`).

## ccache

이득은 같은 TU 를 다시 컴파일하는 빌드 (`build.sh -c`, 브랜치 전환, 별도 build base) 뿐이고, 채워진 캐시에서는 수 분이 수십 초가 되는 대신 빈 캐시의 첫 빌드는 조금 느리다. launcher 는 빈 값까지 매 빌드 명시한다 — ccache 로 configure 한 트리는 끄거나 지운 뒤에도 캐시된 launcher 를 계속 부른다. clangd 는 `compile_commands.json` 의 ccache prefix 를 스스로 걷어낸다.

## colcon cwd · `source` 파이프 사고의 경로

[AGENTS.md](../../AGENTS.md) §9.1 의 서브셸 표준형이 생긴 이유다.

- **cwd drift**: 위반은 룰을 몰라서가 아니라 cwd drift 로 재발한다. `cd <rtc_ws> &&` 만으로는 다음 호출에 cwd 가 남아 "cd 금지" 라는 반대 규율과 충돌하는데, 서브셸 표준형은 그 충돌을 없앤다.
- **증상이 빌드 실패가 아니라는 점이 비싸다**: repo 안에 별도 `build/`·`install/`·`log/` 트리가 생겨 같은 세션의 검증들이 서로 모순되는 결과를 낸다. 결과가 설명 불가하게 엇갈리면 코드를 의심하기 전에 `ls src/rtc-framework/build` 부터 친다.
- 증상 · 감별 표는 [repo_scripts/README.md](../../repo_scripts/README.md) "흔한 실패와 감별". 인터프리터를 `-DPython3_EXECUTABLE` 로 고정하는 것을 `deactivate` 보다 우선하는 이유는, venv 가 없어도 PATH 앞의 다른 python 이 잡힐 수 있기 때문이다.

## 의존성 조달과 CI

- fmt · mimalloc · coal · pinocchio · aligator 는 `repo_scripts/scripts/build_deps.sh` 가 `<rtc_ws>/deps/stack` 로 소스 빌드한다. aligator 만 소스 빌드하던 것을 coal · pinocchio 까지 넓힌 이유는 컴파일 옵션이다 — 셋과 워크스페이스는 Eigen 객체를 주고받으므로 옵션이 하나여야 하고, apt 판은 그 옵션을 고를 수 없다.
- 라이브러리 이름의 접미사 `_rtc_<variant>` 는 apt 판과 SONAME 이 같아 한 process 에 섞이는 것을 막는다. proxsuite 는 헤더뿐이라 (소비하는 TU 의 옵션으로 컴파일된다) apt 의 것을 쓴다. robotpkg fallback 은 두지 않는다.
- 기본 variant `avx2` (CPU 가 x86-64-v3 를 지원할 때, 아니면 `base`) 는 `-march=x86-64-v3 -mno-fma -ffp-contract=off` 다. AVX2 는 MPC solve 를 줄인다 (수치는 #1370). FMA 를 더하면 중앙값이 조금 더 줄지만 답이 실행마다 바뀌었다: AVX2 와 함께 켜면 같은 process 가 같은 문제를 두 번 풀어도 결과가 갈리고 실패하는 테스트의 집합이 매번 달라졌으며, `-mno-fma` 로 사라졌다. Eigen 이 대입의 앞부분을 scalar 로, 나머지를 packet 으로 계산하고 그 경계가 버퍼 주소에 달려 있어 packet 쪽만 융합되기 때문으로 본다 (연산 단위로 추적하지는 않았다).
- 섞인 빌드는 컴파일 · 링크를 통과하고 실행 중에 깨지므로 (AVX 는 Eigen 고정 크기 타입의 정렬을 16 → 32 로 바꾼다) 길마다 막는다: 패키지 사이는 configure 의 variant 대조, 한 바이너리 안은 링커 (`repo_scripts/cmake/rtc_eigen_abi.h`), shared library 는 SONAME, 없는 CPU 는 `-z x86-64-v3` 표식을 읽은 loader 가 막는다.
- 빌드·테스트 CI 는 소요 시간 대비 효용이 낮다는 사용자 판단으로 제거했다.
