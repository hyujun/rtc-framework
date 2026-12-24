# AGENTS.md

이 파일은 본 저장소의 **헌법** 이다 — tool-neutral 단일본이고, Claude Code 는 [CLAUDE.md](CLAUDE.md) 가 import 한 뒤 Claude 전용 절만 덧붙인다. **`agent_docs/` 와 `.claude/rules/` 도 헌법의 일부이며 같은 규율로 쓴다** — 규범 (무엇이 성립해야 하는가 · 구속 범위 · 판정 기준 · severity) 만 둔다.

- **사실·현황** (패키지 수·robot 목록·의존성 버전·명령 detail) 은 YAML·헤더·사용자용 README 가 갖는다 (AP-DOC-1)
- **절차·레시피** 는 skill 과 [agent_docs/procedures/](agent_docs/procedures/) 가 갖는다
- **규칙의 근거·실측·사례** 는 `docs/reference/`·issue·커밋·hook 헤더·코드 주석이 갖는다 (AP-DOC-2) — 헌법이 아니며 따를 의무가 없다
- **public 헤더의 계약 절 (Doxygen `@note`·"Contract") 은 구속 규범이다** — 컨트롤러별 계약은 [controllers.md](agent_docs/controllers.md) 가 헤더로 안내한다

**문서의 독자는 경로가 정한다** — 섞인 문서는 나눈다 ([conventions.md](agent_docs/conventions.md) §README).

| 독자 | 경로 |
|---|---|
| 사용자 (실행 · 설정 · 진단) | `**/README.md` · `docs/*.md` · `<pkg>/docs/*.md` |
| 에이전트 (규범 · 절차) | 이 파일 · `CLAUDE.md` · `agent_docs/**` · `.claude/**` · `.github/**` |
| 설계·명세 | `docs/reference/**` · `docs_audience.yaml` 등록 파일 |

## 1. Snapshot

**RTC (Real-Time Control) Framework** — URDF 기반 매니퓰레이터를 위한 robot-agnostic real-time control framework. 변수 DOF, 설정 가능한 RT 루프 주기 (`control_rate` YAML — 범위·default 는 [invariants.md](agent_docs/invariants.md) §RT Path), transport 추상화, lock-free SPSC, E-STOP.

패키지 구성·버전: [README.md](README.md#패키지-구성) · 구조: [architecture.md](agent_docs/architecture.md) · 로봇 데이터: [robot_descriptions/README.md](robot_descriptions/README.md).

## 3. Invariants

규칙의 전문·판정·severity 는 [agent_docs/invariants.md](agent_docs/invariants.md) 가 갖고 여기 복제하지 않는다. 위반 보고·escalation 은 **규칙 ID** 로 한다.

- **RT-1 ~ RT-10** — RT tick / SCHED_FIFO 경로의 금지 목록. lifecycle·aux·test·init 코드는 면제다. **RT 여부는 함수 이름이 아니라 그 콜백이 붙은 executor 의 스케줄러가 결정한다** (판정표: architecture.md §Execution Contexts) — 수정 전에 확인한다
- **ARCH-1 ~ ARCH-7** — robot-agnostic·의존 방향·interface·QoS. 탐지 패턴은 `.claude/hooks/verify-changes.sh` 가 갖는다 (RT 와 반대 방향)
- **PROC · NUM · AP** — 프로세스·수치·재발 패턴. 다음 셋은 여기에도 적는다:
  - 기존 test assertion 을 통과시키려고 **약화하지 않는다** — 새 코드를 고친다. test 가 틀렸거나 spec 이 바뀌었으면 착수 전 E-6, 별도 commit + 근거 (PROC-6)
  - `rtc_base` / `rtc_msgs` 를 고치면 전체 빌드·테스트 (PROC-3)
  - E-STOP 경로 · safety publisher · lifecycle 콜백 수정은 착수 전 E-8, 끝나면 security review (§5.5)
- 새 utility 를 쓰기 전에 기존 `rtc_*` 에서 유사 기능을 찾는다 — 맞지 않으면 fork 대신 일반화 ([design-principles.md](agent_docs/design-principles.md) P5)

## 4. Workflow Loop

7단계: **Type → Locate → Read → Edit → Build → Test → Verify**. 오타·포매팅·자명한 단일 라인 수정은 단계를 합쳐도 되나, **검증 (Build/Test/Verify) 을 생략했으면 최종 보고에 무엇을·왜 생략했는지 적는다**. 다파일·다패키지·`rtc_base`/`rtc_msgs` 변경에서 검증을 건너뛰는 것은 §6 escalation 사유다. 실패하면 같은 시도를 반복하지 않고 누락된 capability (test, lint, interface) 를 만들거나 §6 으로 escalate 한다.

- **Type**: "수정" 인가 "추가 (새 기능·컨트롤러·메시지·디바이스·스레드·패키지)" 인가. 추가면 착수 전에 [design-principles.md](agent_docs/design-principles.md) 5원칙과 [modification-guide.md](agent_docs/modification-guide.md) "Adding a New ..." 절을 읽는다
- **계획 전 분석**: 대응 issue 의 본문과 코멘트를 먼저 읽는다. 그 진단·근거는 **미검증 가설**이다 — 착수 전에 grep·코드로 반증하고, 틀렸으면 issue 를 먼저 갱신한다

### 커밋 전에 직접 돌려야 하는 것

Edit·Build·Test 단계의 최소 집합이다. **Stop hook 이 없는 도구에서는 전부 직접 수행한다** (Claude Code 의 hook 이 대신하는 범위: hook 헤더).

- **포매팅** — 변경한 파일에 C/C++ 는 `clang-format`, Python 은 `ruff format` + `ruff check` (설정은 루트)
- **빌드·테스트** — 변경한 패키지를 빌드 (`--tests` 필수)·테스트한다 (§9). `rtc_base`/`rtc_msgs` 는 전체 downstream (PROC-3), 다른 패키지의 헤더를 바꿨으면 그것으로 컴파일하는 패키지도 (PROC-2)
- **문서·메타데이터** — 고친 `.md` 는 `python3 repo_scripts/scripts/validate_docs.py --files <파일들>`; 고친 YAML 의 parse·default·범위·단위; public header 의 Doxygen; public surface 변경 시 README; `CMakeLists.txt`·`package.xml` 동기화 (PROC-1)
- **여러 commit 의 브랜치** — commit 마다 전체를 반복하지 않는다. 각 commit 은 자기가 고친 패키지의 빌드·테스트를 통과하거나 동등성 (주석·기계적 rename) 을 보인다 (PROC-6 commit 쌍의 앞 commit 은 예외). 전체 집합은 **최종 HEAD 에서**, turn 종료와 push 전에 돌리고 그 뒤 고치면 다시 돌린다
- CI 는 `docs-validate` 하나이고 ROS 없이 도는 검사만 한다 — **패키지 빌드·테스트·포매팅의 게이트는 위 로컬 검증뿐이다**

## 5. Sensors

판정 기준은 [testing-debug.md](agent_docs/testing-debug.md), sensor 표는 [sensor-matrix.md](agent_docs/sensor-matrix.md), 명령은 [docs/testing.md](docs/testing.md) 가 갖는다.

- 변경 패키지의 sensor 행을 찾아 **필수 sensor + 추가 sensor** 를 모두 실행한다
- 테스트는 깨지면 안 되는 계약·불변식만 단언으로 고정한다 (testing-debug.md §테스트 작성 정책)
- 실패한 채로 커밋하지 않는다 — 예외는 PROC-6 commit 쌍의 앞 commit 뿐이다

## 5.5 Inferential Sensors (LLM-as-judge, 수동 trigger)

§5 의 sensor 는 의미 회귀 (설계 일관성, robot-agnostic, interface 누락, 재사용성) 를 잡지 못하고, 자기 평가는 그 대체가 아니다. 어떤 변경에 어느 review 를 사용자에게 권하는지는 [modification-guide.md](agent_docs/modification-guide.md) §Inferential review 트리거 가 갖는다.

## 6. Escalation Triggers

다음 상황에서는 코드를 쓰기 **전에** `[CONCERN]` 을 보고하고 사용자 컨펌을 기다린다. **E-1 ~ E-11 트리거 표·규칙별 severity·`[CONCERN]` 포맷은 [invariants.md](agent_docs/invariants.md) §Escalation Triggers 가 갖는다.** 헌법이 정하는 것은 severity 의 효력이다:

- **Critical** — 사용자 컨펌 전까지 커밋·PR 금지 (되돌리기 어렵거나 안전에 걸린 규칙이다)
- **Warning** — 생략 가능이 아니다. 예외를 두려면 사용자 판단을 받고 결정 로그를 남긴다

grep 이 정당한 코드를 잘못 잡았다고 판단돼도 **보고 없이 우회하지 않는다** — sensor 가 틀렸으면 고칠 대상은 sensor 이고, 조용한 우회는 다음 위반도 같이 통과시킨다 (절차: invariants.md §False-positive 처리). **RT 여부가 애매하면 비-RT 로 가정하지 않고 `[CONCERN]`** 이다.

**반복 실패**: 같은 문제를 **3회** 시도해도 풀리지 않으면 중단하고, 무엇을 시도했고 왜 실패했는지 진단을 정리해 escalate 한다 ([handoff.md](agent_docs/handoff.md)).

## 6.5 Sprint Contract (착수 전 성공 기준 협상)

다음 task 는 코드 수정 *전* 1~3줄의 **객관 검증 가능한** 성공 기준 (`[SPRINT]`, 포맷: [modification-guide.md](agent_docs/modification-guide.md)) 을 제시하고 컨펌받는다.

- public 표면 변경 — header · msg/srv · topic · service · YAML 키와 기본값
- 신규 구성요소 (abstract interface · controller · device group · thread · message · 패키지) — 이때 **Sprint Contract = spec** 이며 private plan 파일에 적는다 (§6.6)
- 다패키지 변경, `rtc_base` / `rtc_msgs` 변경, 리팩터 (기능 동등성이 곧 성공 기준)
- RT · E-STOP 동작 변경

면제: 위에 해당하지 않는 bug fix, 오타·포매팅, 사용자 의도가 한 줄 메시지에서 자명한 경우.

## 6.6 Long-running task — Context handoff

미완료 작업이 session · agent · model · 책임 경계를 넘을 때는 받는 에이전트가 **이전 transcript 없이 재개**할 수 있는 **handoff artifact** 를 만든다 ([handoff.md](agent_docs/handoff.md)).

- credentials · secret · raw 대용량 log · 미검증 주장은 넣지 않는다
- **plan 파일은 repo 에 커밋하지 않는다** — 각 에이전트가 private 저장소에서 관리하고 (`## Spec` / `## Progress` / `## Handoff`), tool 경계를 넘는 인계만 git issue 에 적는다
- 도구의 세션 메커니즘이 handoff.md 와 충돌하면 **repo 계약이 우선**한다

## 7. Anti-patterns

재발한 실수의 **규범**은 [invariants.md](agent_docs/invariants.md) §Anti-pattern 규범 이 AP ID 로 갖는다. 완료를 주장하기 전에 남은 항목을 전수 확인한다 (AP-PROC-1).

## 9. Build & Run Hard Rules

명령 detail·실패 감별: [README.md](README.md#빠른-시작) · [repo_scripts/README.md](repo_scripts/README.md).

### 9.1 colcon CWD (Hard rule)

**`colcon build` / `colcon test` 는 colcon workspace root (`<rtc_ws>` = `~/ros2_ws/rtc_ws`) 에서만 실행한다** — repo 안에서 호출하면 `build/` · `install/` · `log/` 가 그 자리에 생긴다. `setup_env.sh` 는 **절대경로**로 source 한다 (env 없는 `colcon`/`cmake` 는 조용히 실패한다). `build.sh` / `install.sh` 는 내부에서 이동하므로 안전하다. 직접 칠 때의 표준형은 서브셸이다:

```bash
( cd <rtc_ws> && source <절대경로>/repo_scripts/scripts/setup_env.sh >/dev/null 2>&1 && colcon … )
```

- 에이전트 shell 의 **cwd 는 호출 간에 유지**된다 — 패키지 dir 로 `cd` 한 뒤 *다음* 호출의 colcon 도 위반이다
- **`source` 를 파이프라인에 넣지 않는다** (env 가 남지 않는다) — 출력은 리다이렉션으로 줄인다

### 9.2 `.venv` 격리 (Hard rule)

**`.venv` 격리는 의도된 설계다** (runtime PC 가 다른 control project 와 공존한다). venv 활성 상태에서 `colcon test` / `colcon build` / `ros2 run` / `ros2 launch` 가 실패하면 **근본 원인을 고친다** (sys.path / shebang / wrapper / dep resolution). 다음 우회는 격리를 무력화하므로 금지다: gtest binary 직접 실행, venv deactivate 후 colcon 호출, `PYTHONPATH` 강제.

carve-out 하나 — `colcon build` 의 **configure 단계**에서 CMake 가 venv 의 python 을 잡아 깨질 때만 `deactivate` 가 허용된다. 그때도 인터프리터 고정 (`-DPython3_EXECUTABLE=/usr/bin/python3`) 이 우선이고 `build.sh` 는 둘 다 필요 없다.

### 9.3 손 CAN FD 의 flash 명령 (Hard rule)

손 CAN FD 버스에 broadcast CMD (`003FC00x`) 를 보내는 코드·도구·수동 명령을 만들거나 실행하지 않는다 — hand side · gain 저장 프레임은 손 설정을 flash 에 쓰고 **되돌릴 수 없다** (프레임 표: `udp_hand_driver` 의 `hand_canfd_packets.hpp` `CmdFrame`).

## 10. Style Cheatsheet

포매터가 못 잡는 것만 적는다. 상세: [agent_docs/conventions.md](agent_docs/conventions.md).

- **Namespace**: `rtc_*` 는 `rtc` (하위 `rtc::<pkg>`), 다른 패키지는 자기 것
- **Naming**: Google C++ — `PascalCase` methods/types/free functions, `snake_case_` private members, `kConstant`. 수식 변수는 paper notation (`J_b`, `q_d`, `K_d`)
- **Units · Rotation**: SI (m, rad, s, kg, N), degree 는 API 경계에서만. 내부는 quaternion (Hamilton), 경계에서 ZYX Euler
- **RAII**, RT 경로는 `noexcept`, status 반환은 `[[nodiscard]]`
- **Lifecycle**: 핵심 C++ 노드는 `LifecycleNode` — 생성자는 비우고 (예외: conventions.md) `on_configure` / `on_activate` 에서 만든다
- **Logger**: node = `<exec_name>` / library = `<full_package_name>` / controller = `<package>.<controller_key>`
- **Commits**: Conventional Commits `type(scope): subject`. subject 는 영문·명령형·50자 이하다 — `git log` 의 주변 스타일이 아니라 conventions.md 를 커밋하는 자리에서 다시 확인한다

## 11. Post-Task Housekeeping

작업 마무리는 두 단계이고 발동 조건이 다르다.

**(1) 마무리 보고** — 작업이 끝나 commit·PR 이 준비되면 스스로 실행한다. 아무것도 지우지 않는다.

- **완료 보고** — 변경·영향 범위, 실행한 검증 (명령과 결과), 생략한 검증과 이유, 남은 위험·후속·사용자 판단 사항. 돌리지 않은 검증을 "통과" 로 적지 않는다
- **Issue 현황 브리핑** — 대응 issue 의 본문·코멘트를 갱신하고, 조건별 충족 여부와 근거를 보고한다. 전부 충족이면 close 를 권고하고 아니면 남은 것을 열거한다 (실기처럼 확인할 수 없는 조건은 "남음"). **에이전트는 이슈를 닫지 않는다** — `gh issue close`, closing keyword, project Status 를 Done 으로 바꾸기 모두

**(2) 정리** — **PR 이 머지됐음을 직접 조회해 확인한 뒤에만**, 지울 대상 목록을 먼저 보이고 진행한다. 조회할 수 없거나 머지 전이면 실행하지 않고 "정리는 머지 뒤로 남김" 을 보고한다.

- 완료된 private plan, scratch 파일, repo 안에 잘못 생긴 `build/`·`install/`·`log/` (§9.1), python 캐시. **ws-root colcon 트리는 지우지 않는다** (모든 빌드 산출물이 거기 있다)
- sim·test 가 남긴 것은 **이 작업이 만든 세션 폴더만** 지운다 — `logging_data` 의 다른 세션은 보존한다
- `main` 에 merge 된 로컬 branch 삭제 + `git fetch --prune`. 미merge branch·`main` 은 건드리지 않는다
- 도구별 memory·harness 정리는 그 도구의 문서가 갖는다 (Claude Code: CLAUDE.md)

## 12. Reference Docs (read when relevant)

[architecture](agent_docs/architecture.md) (threading · RT 판정 · 토픽 소유 · 의존 층) · [controllers](agent_docs/controllers.md) · [modification-guide](agent_docs/modification-guide.md) (게이트 · checklist) · [design-principles](agent_docs/design-principles.md) · [conventions](agent_docs/conventions.md) · [testing-debug](agent_docs/testing-debug.md) · [invariants](agent_docs/invariants.md) · [handoff](agent_docs/handoff.md)
