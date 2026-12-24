# Conventions

**이 파일은 스타일 가이드다.** 위반 시 escalation 대상인 규칙 (RT / ARCH / PROC / NUM / AP) 과 `[CONCERN]` 포맷은 [invariants.md](invariants.md) 가 갖는다. 규약의 근거·예시·세부는 헌법 밖 [conventions-rationale.md](../docs/reference/conventions-rationale.md).

## Domain Conventions

`rtc_*` 패키지 전체에 적용한다. integration 패키지는 이를 상속하고 하드웨어 제약을 추가할 수 있다.

- **Frame · Rotation · Units**: 오른손 좌표계, 내부는 Hamilton quaternion · 경계는 ZYX Euler, SI ([AGENTS.md](../AGENTS.md) §10). 보간은 `slerp` only (RT-6), degree 입력은 radian 으로 명시 변환
- **Jacobian**: Body Jacobian 기본. Spatial 은 `_spatial` suffix
- **Dynamics**: $M(q)\ddot{q} + C(q,\dot{q})\dot{q} + g(q) = \tau$. Pinocchio RNEA 기반
- **Variable naming**: Paper notation — `J_b` (body Jacobian), `q_d` (desired joint), `x_e` (EE pose), `K_d` (stiffness)
- **Singularity**: σ_min-적응형 damped pseudoinverse (`max_damping` = λ_max, `singularity_threshold` = σ₀ via YAML), near-zero division guard (NUM-1; 명세: [compliance-conventions.md](../rtc_controllers/docs/compliance-conventions.md))
<!-- validate-docs: allow D10 -->
- **`§N.M` 표기**: 숫자 절번호는 헌법 (`AGENTS.md §6`) 에만, 그 밖은 파일 내부 명명 섹션 (`§RT Path Invariants`) 으로 쓴다. 맨 번호와 추적되지 않는 명세의 절 번호는 쓰지 않는다 — 규칙을 자기완결로 쓰고 추적되는 문서의 절을 링크한다.

## Code Conventions

- **Namespace**: `rtc_*` 패키지는 `rtc` 와 그 하위 (`rtc::tsid` · `rtc::mpc` 처럼 패키지별). 예외 하나: `rtc_urdf_bridge` 는 top-level `rtc_urdf_bridge` — 다른 패키지가 널리 쓰는 공개 API 라 개명하지 않는다. 그 밖의 패키지 (integration · 드라이버 · 도구) 는 자기 top-level namespace 를 갖는다. 어느 쪽이든 새 코드는 그 패키지에 이미 있는 namespace 를 따른다
- **Naming**: Google C++ ([AGENTS.md](../AGENTS.md) §10; local · parameter 는 `snake_case`). `.clang-tidy` 가 같은 규칙을 적지만 hook · CI 가 돌리지 않는다 — 강제 수단은 리뷰다
- **C++20**: `jthread` / `stop_token`, `std::span`, `string_view`, concepts, `[[likely]]/[[unlikely]]`, `constexpr`, structured bindings, `optional` / `expected`
- **RAII**: Raw `new` / `delete` 금지. **`static_assert`** on template params
- **Method split 은 consumer 이름으로**: 여러 downstream (RT wire / CSV log / ROS publish) 을 채우는 method 를 쪼갤 때는 조각마다 그것이 섬기는 consumer 이름을 쓴다 (`WriteJointCommand()` / `FillLogOutput()` / `FillPublishOutput()`). stage · 순서 이름 (`Phase3a`, `Step2`) 이나 데이터 source 이름은 쓰지 않는다. 두 consumer 가 같은 필드를 읽으면 공유 helper 로 빼지 말고 양쪽에서 독립적으로 write 한다. RT / wire-bound method 를 가장 앞에 가장 짧게 둔다. 어느 출력 필드를 어느 consumer 가 읽는지는 그 method 선언 위의 주석이 밝힌다
- **Eigen**: pre-allocated buffers, `noalias()`, zero heap on the RT path. `auto` 로 Eigen expression 을 받지 않는다 (RT-5). 부호 · 스칼라를 붙인 행렬곱 (`-(A*B)`) 은 `noalias()` 여도 heap 임시를 만든다 — 곱을 먼저 대입하고 부호는 따로 적용한다
- **정의역 가드**: `acos` / `asin` / `sqrt` / `log` 의 입력은 호출 전에 정의역으로 clamp 한다. 부동소수 `== 0.0` 비교 대신 크기에 맞는 eps 를 쓰고, quaternion 은 성분별로 비교하지 않는다 (q 와 −q 는 같은 회전)
- **Lifecycle**: 핵심 C++ 노드는 `rclcpp_lifecycle::LifecycleNode`. Empty constructor; `on_configure` (Tier 1) / `on_activate` (Tier 2). Safety publisher 는 standalone `rclcpp::create_publisher`. 프로세스 안의 child node 는 `use_global_arguments(false)` 로 만들고 (이름 · remap 이 겹친다), 여러 LifecycleNode 를 도는 executor 는 소멸 전에 `cancel()` + `remove_node()` 를 명시한다
    - **Tier 0 예외**: 어떤 lifecycle transition 보다 먼저 확정돼야 하는 것만 생성자에 둘 수 있다 — ① executor 에 넘길 callback group, ② 그 스레드를 어디에 pin 할지 정하는 파라미터 declare. 판정 기준은 "configure 가 오기 전에 이미 필요한가" 다. 리소스 (publisher / subscription / timer / 디바이스 핸들) 는 여전히 금지이고, 이 예외를 쓰는 노드는 생성자에 그 이유를 한 줄로 남긴다
- **ROS 2 API**: 명시 `rclcpp::QoS` (`KEEP_LAST` depth 1 — ARCH-6; reliability · durability 는 lane 마다 정해진 값을 유지), `MutuallyExclusiveCallbackGroup`, 범위 지정 `ParameterDescriptor`
- **Formatting SSoT**: C++ 는 [`.clang-format`](../.clang-format), Python 은 [`pyproject.toml`](../pyproject.toml) (ruff). **`ament_uncrustify` / `ament_lint_common` 사용 금지** (clang-format 과 영구 충돌한다; meta 패키지를 쓰면 skip 할 수 없다). 새 패키지는 개별 lint depend 만: `ament_cmake_cppcheck` / `ament_cmake_lint_cmake` / `ament_cmake_xmllint`
- **Test-only 헤더는 install 하지 않는다**: gtest · Eigen 등 테스트 의존을 끌어오는 공유 헤더는 `<pkg>/test/include/<pkg>/testing/` 에 두고 (`include/` 아래는 ament symlink install 이 전부 싣는다), 형제 패키지의 테스트는 그 패키지가 `CONFIG_EXTRAS` 로 내보내는 `<pkg>_add_test_includes(<target>)` 로만 소비한다 (경로 박제 금지, 원형은 `rtc_base/cmake/`)
- **Include grouping**: `.clang-format` 의 `IncludeCategories` 가 정한다. 손으로 blank line 을 넣어 나누지 않는다 — 분리가 필요하면 `.clang-format` 패턴을 추가한다

## Logging

| 계층 | Logger 이름 포맷 | 예시 |
|------|------------------|------|
| Node-owned (robot bringup 의 lifecycle node) | `<exec_name>` (= ROS 노드 이름 = 실행 파일 이름) | `integrated_rt_controller` |
| Library-level (agnostic base/framework) | `<full_package_name>` | `rtc_controller_interface` |
| Controller-level (구체 컨트롤러) | `<package>.<controller_key>` | `integrated_bringup.demo_joint_controller` |

- 점 (`.`) 하나만 허용한다. 패키지 prefix 를 축약하지 않는다.
- 컨트롤러 내부 로그는 `rclcpp::get_logger("<pkg>.<controller>")` 정적 logger 를 멤버로 캐시한다. base class 의 공통 로그는 library logger + 메시지 본문의 `[<controller_name>]` prefix 로 호출자를 밝힌다.
- 메시지 본문에 클래스·노드 이름을 박지 않는다 — logger 이름이 식별자다. 짧은 기능 영역 태그 (`[grasp]`) 는 허용. 한 노드가 여러 thread 에서 찍으면 prefix 는 **출력 thread** 를 식별한다 (`rtc_mujoco_sim` 의 `[SimLoop]` · `[Viewer]`), 문장은 Sentence-case.

| 레벨 | 용도 |
|------|------|
| `FATAL` | 프로세스를 계속 실행할 수 없는 상태 |
| `ERROR` | 복구 불가능한 실패, 사용자 개입 필요 |
| `WARN` | 복구 가능한 실패/이상 상태, 자동 재시도 중 |
| `INFO` | 사용자가 알아야 할 1 Hz 미만 상태 전환 |
| `DEBUG` | 개발자 진단용 (기본 꺼짐) — 고빈도 경로는 전용 서브-로거로 격리 |

- 비-RT 주기 경로 (고빈도 폴링 · 센서 콜백) 에서 반복될 수 있는 로그는 `*_THROTTLE` 로만 찍고, 주기는 그 패키지 logging 헤더의 표준 상수를 쓴다. RT path 의 로그는 이 절이 아니라 [invariants.md](invariants.md) RT-3 이 정한다.
- 핫패스 로그는 포맷 인자 수를 최소화하고 상세 데이터는 상태 구조체 · CSV 로 넘긴다. non-RT 경로의 `INFO` 는 grep 한 줄로 진단 가능하도록 풍부하게 쓴다.
- 서브-로거 계층은 런타임 필터링 단위다.

## Controller-owned CSV logging (`logs:` schema)

데이터 CSV 는 controller 가 직접 소유한다 — CM 은 logging authority 가 아니다. 컨트롤러 YAML 에 `topics:` 의 sibling 으로 `logs:` 섹션을 두고 각 항목은 메시지 타입을 schema 키로 쓴다.

- `msg_type` (필수): `rtc_msgs/<*Log>` 또는 integration 패키지의 private POD 로그. closed-set 검증이라 오타는 parse 시 hard fail 이다.
- `instance` (필수): 코드의 `RegisterLog<MsgT>("<instance>", ...)` 와 1:1 매칭이고 CSV 파일 stem 이다 (`<session>/controllers/<config_key>/<instance>.csv`). **경로 단위로 unique** 하게 짓는다 (같은 device 의 state / sensor 는 `hand_state` / `hand_sensor`). 빈 값·중복 등록은 hard fail, 코드가 등록하지 않은 instance 는 skip 이다.
- POD 미러는 integration 패키지의 `logging/<msg>_pod.hpp` 에 둔다. capacity 는 그 robot 의 hardware 에 맞게 정한다 (`rtc_base` 에 robot constant 금지 — ARCH-1).
- controller 는 **`Compute()` 에서만** push 한다 (parameter callback · 비-RT thread 에서 push 금지).
- 첫 numeric column 은 `state.t_relative_s` 다. controller 는 `chrono::*::now()` 를 부르지 않는다.

## Documentation Requirements

- **Doxygen for public API**: `@brief`, `@param`, `@return`, `@note` on every public class/function
- **주석은 그 자리에서 읽고 이해된다** — 무엇을, 왜를 문장으로 쓴다. 이슈 번호는 근거의 출처로만 덧붙이고 설명을 대신하지 못한다. 추적되지 않는 문서의 절 · 결정 ID 는 쓰지 않는다. 새로 쓰거나 고치는 주석에 적용하고 기존 주석을 일괄 재작성하지 않는다 (근거를 지어내게 된다). 테스트의 이슈 추적은 허용
- **수식은 소유 헤더 한 곳에 완전하게** 적는다 — 기호 정의 · 단위 · 좌표계 · 부호 · 가정, paper reference (author, year, eq number). 다른 곳은 심볼 이름으로 가리킨다
- **FSM**: Document valid transitions, entry/exit conditions, timeout behaviors
- **Thread safety**: 공유 data member 는 sync 메커니즘을 명시한다 (SeqLock, SPSC, atomic, mutex)
- **새 md 파일명**: kebab-case 소문자 (예외 README·AGENTS·CLAUDE·SKILL). 기존 파일 rename 은 전용 변경에서만
- **서비스·메시지 계약의 소유자** (AP-DOC-1 · AP-DOC-2): 같은 문장을 여러 곳에 쓰지 말고 **축을 나눈다**:
  - `.srv` / `.msg` 주석 = **wire 계약 SSoT** (필드 의미, 판정 기준, 거부 조건, 권한) — 호출자가 알아야 하는 전부
  - 소비 패키지 README = 그 패키지를 쓰는 방법 (명령 · 토픽 · 설정). 계약은 `.srv` 를, 수치의 근거는 `docs/reference/` 를 링크
  - `rtc_msgs/README.md` = 색인 (타입 · 용도 · 토픽/서비스 이름 · 발행 노드 + SSoT 링크). 필드 표 · 근거 산문 금지
  - `.cpp` 파일 헤더 = 구현 선택. 계약 재서술 금지

## README

사용자 문서 (`**/README.md` · `docs/*.md` · `<pkg>/docs/*.md`) 의 독자는 이 workspace 를 쓰는 사람 · 처음 보는 사람이다. 골격 예시 · 목적지 표: [readme-guide.md](../docs/reference/readme-guide.md).

- **독자 판정 순서**: `**/test/data/**` 는 제외 → `docs/reference/**` (설계) → 에이전트 경로 → `repo_scripts/config/docs_audience.yaml` (`design` 근거 · 유도 / `spec` 계약 명세 — 헌법이 링크한 절만 구속) → 나머지는 사용자. 섞인 문서는 분류하지 않고 나눈다 — 판정 질문은 **"이 절을 지우면 누가 막히는가"**
- **따라 하기 순서**: 전제조건 → 복사 가능한 명령 → 기대 결과 → 멈추는 법 → 사용자가 바꾸는 설정 → 증상별 문제 해결. 실행해 보지 않은 기대 결과는 쓰지 않는다
- **헌법 링크** (`AGENTS.md` · `agent_docs/`) 는 `더 읽기` 절에만 둔다. 반대로 에이전트 문서에는 설치 튜토리얼을 쓰지 않는다

- **담는 것**: 무엇인지 · 누가 쓰는지 · 복사해 실행할 수 있는 명령 (경로 · 실행파일 · 인자가 실재) · 인터페이스 · 설정 위치
- **담지 않는 것**: 규칙 ID · `[CONCERN]` · hook · skill · 근거 · 실측 · 이력 (`docs/reference/` · git log) · 구현 내부 · 구현자 계약 (헤더 Doxygen) · 테스트 설계 · `.msg` · YAML · 헤더의 사본 (링크). 사용자에게도 필요한 사실이면 남긴다
- **H2**: `개요` · `빠른 시작` · `패키지 구성` · `인터페이스` · `설정` · `디렉토리` · `문제 해결` · `더 읽기` · `의존성` 에서 골라 이 순서로 (세부는 H3)
- **형태**: 표 셀 ≤200자 · 산문 줄 ≤500자 · 트리는 디렉토리 2단계 · 한 줄 ≤60자 (파일 설명은 헤더 주석) · 이슈 번호는 `더 읽기` 에만
- **언어**: 한국어 "한다" 체. 제어 · 로봇 technical 용어는 영어 (Jacobian · impedance · lifecycle), 식별자 · 명령 · 경로는 원문
- **인용된 절**: 내용을 남기거나 (압축 허용), 옮기면 같은 변경에서 인용 쪽을 모두 고치고 heading 을 지운다 — stub heading 금지
- **크기**: `readme_budget.yaml` (D14). 다시 쓴 README 는 `strict` 를 달고 예산을 내린다

## Commit Message Conventions

Follow **Conventional Commits**: `type(scope): subject` + optional body + optional footer.

- **Types**: `feat` | `fix` | `docs` | `style` | `refactor` | `perf` | `test` | `chore`
- **Scope**: package name or broad tag (`multi-pkg`, `launch`) when the change spans packages. One scope per commit — split unrelated changes.
- **Subject**: English, imperative mood, capitalized first letter, no trailing period, <= 50 chars counted after `type(scope): `.
- **Body / footer** (optional, blank line before each, wrap at 72): explain *what* and *why*, not *how*. Reference issues as `Refs: #N` (PR body: `For #N`), never with a closing keyword (`close`/`fix`/`resolve` + `#N`, even across a line break) — GitHub closes the issue on merge, and the agent never closes an issue ([AGENTS.md](../AGENTS.md) §11). PR merge commits keep GitHub's default subject.
- **Merge method**: 기본은 **no-ff merge commit** (`gh pr merge --merge`) 이다 — 커밋 본문 (PROC-6 근거 등) 이 `main` 에 남는다. squash · rebase 는 사용자 지시 때만. 머지할 때 `--delete-branch` 로 로컬·원격 브랜치를 함께 정리한다.
