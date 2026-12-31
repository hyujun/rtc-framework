# 검증 절차

에이전트가 검증을 **실행하는 방법**이다. 무엇을 돌리는지는 [sensor-matrix.md](../sensor-matrix.md), 결과의 판정은 [testing-debug.md](../testing-debug.md), 사람이 치는 기본 명령은 [docs/testing.md](../../docs/testing.md) 가 갖는다.

## Mutation 루프

mutant 마다 패키지 전체를 다시 짓지 않는다 — 판정할 테스트 타깃만 기존 캐시로 빌드하고 그 테스트만 돌린다.

```bash
# workspace root, setup_env.sh 를 source 한 서브셸에서 ([AGENTS.md](../../AGENTS.md) §9.1)
cmake --build build/<pkg> --target <test 타깃들>
colcon test --packages-select <pkg> --ctest-args -R '^(<test 타깃들>)$'      # 판정: test_results/<pkg>/*.gtest.xml 의 <failure
( cd build/<pkg> && LD_LIBRARY_PATH=$PWD:$LD_LIBRARY_PATH ctest -R '^(<test 타깃들>)$' )   # 공유 라이브러리를 바꾼 mutant
```

루프를 믿기 전에 **무변형 대조 1 회** (테스트가 실제로 돌았는가) 와 **첫 mutant 가 red 인가** 를 본다. 아래는 모두 거짓 green · 거짓 red 를 낸 경로다.

| 함정 | 처방 |
|---|---|
| 빌드를 plain `colcon build` 로 하면 `.colcon/defaults.yaml` 의 `BUILD_TESTING=OFF` 가 트리를 재구성해 test 타깃이 사라지고, colcon 은 성공을 보고한다 | 루프의 빌드는 `cmake --build build/<pkg> --target` 만 쓴다. 구성 (새 `find_package` 포함) 은 `verify-changes.sh --run` 에 맡긴다 — `cmake -S/-B` 직접 재구성은 workspace install 을 못 찾는다 |
| 테스트 바이너리는 build 트리가 아니라 **install 트리의 `lib<pkg>.so`** 를 싣는다 (`ldd` 로 확인). `colcon test` 는 `LD_LIBRARY_PATH` 앞에 install 경로를 다시 붙인다 | `.so` 를 바꾼 mutant 는 위 셋째 줄의 `ctest` 로 돌린다 |
| 정적 라이브러리 패키지 (`ls build/<pkg>/*.a`) 는 test 바이너리에 라이브러리가 박힌다 | 루프가 끝나 원복한 뒤 라이브러리만이 아니라 **test 타깃까지** 다시 빌드한다 — 아니면 마지막 mutant 가 바이너리에 남는다 |
| 원복을 `cp -p` · `shutil.copy2` · `shutil.move` 로 하면 옛 mtime 이 되살아나 make 가 다시 컴파일하지 않는다 | 원복은 내용만 쓰고 `touch` 한다 |
| `git checkout -- <file>` 원복은 그 파일의 미커밋 수정까지 HEAD 로 되돌린다 | 루프 전에 고친 사본을 따로 두고 그것으로 원복한다 |
| 빌드 출력을 ` error ` 로 거르면 gcc 의 `error:` 가 빠져 컴파일 실패가 조용히 지나가고 옛 바이너리가 돈다 | 필터는 `error` 로, 판정은 테스트 출력으로 따로 한다. commit 을 같은 파이프의 `&&` 에 잇지 않는다 |
| 루프가 소스를 바꿔 끼우는 동안 띄운 리뷰는 그때 걸린 mutant 를 결함으로 보고한다 | 리뷰는 루프가 끝나 트리를 원복한 뒤에 띄운다 |

필터로 조용했던 mutant 만 넓은 바이너리로 다시 확인하고, 루프 뒤에는 원복한 소스로 `verify-changes.sh --run` 을 돌린다. 어떤 mutant 를 만들어야 하는지 (게이트의 fail-closed 확인) 는 [testing-debug.md](../testing-debug.md) 가 갖는다.

## 스크립트에서 sim · 노드를 띄우고 멈추기

- **멈춤은 SIGINT 다** — `-9` 는 CSV flush 를 날린다. 비대화형 셸이 `&` 로 띄운 job 은 SIGINT 를 SIG_IGN 으로 물려받고 `ros2 launch` 는 그것을 그대로 둔다. 노드는 자기 핸들러를 설치하므로 노드에 직접 `kill -INT $(pidof integrated_rt_controller mujoco_simulator_node)` 를 보낸다 (손 SIL 은 `udp_hand_node fake_hand_firmware` 둘 다) — launch 는 자식이 끝나면 따라 끝난다
- **프로세스 그룹으로 죽이려면 `set -m`** 으로 띄우고 `kill -INT -- -<launch pid>`. job control 은 `( … )` 서브셸로 상속되지 않는다 — 서브셸 안에서 띄우면 그 첫 줄에 다시 `set -m` 을 둔다. `setsid <launch> &` 의 `$!` 는 새 세션의 리더가 아닐 수 있으니 그룹 id 는 `ps -eo pid,pgid,cmd` 로 읽는다
- **노드는 `pidof <실행 파일 이름>` 으로 찾는다.** `pkill -f` · `pgrep -f` 는 명령을 `bash -c '…'` 로 감싼 자기 셸의 커맨드라인과도 매칭한다 (자기 셸을 죽인다). `pgrep -x` 는 15 자에서 잘려 0 건이 된다. 직접 띄운 것은 띄울 때의 `$!` 로 죽인다 — `ros2 launch` · `ros2 topic pub` 은 실행 파일이 python 이라 `$!` 뿐이다
- **재기동은 세 단계다**: launch 를 멈추고 → 남은 노드를 `pidof` 로 찾아 PID 로 멈추고 → SIGKILL 이 남긴 `/dev/shm/fastrtps_*` 를 지운다
- **`ros2 topic pub` 은 `--times N` 에서도 구독자를 기다린다.** 구독자가 없을 수 있는 토픽에는 `-w 0` 을 주고, 스크립트 안의 `ros2 topic pub` · `ros2 topic hz` 는 `timeout N` 으로 감싼다
- **세션 보존**: launch 는 기동할 때 `logging_data/` 를 `max_log_sessions` 로 잘라 오래된 세션을 지운다. 모든 기동 (확인용 한 번도) 에 `max_log_sessions:=<현재 개수 + 계획한 기동 수 + 여유>` 를 주고, 판정에 쓸 세션은 끝나는 즉시 복사한다. `run_arms.py` 는 이 인자를 스스로 넣지 않으니 `--launch-arg max_log_sessions:=<N>` 으로 준다 — 그 `--logging-root` 는 세션을 **찾는** 곳일 뿐이고 launch 는 언제나 workspace 의 `logging_data/` 에 쓴다
- 활성 컨트롤러는 대기 중에도 tick 마다 CSV 를 쓴다 — 확인이 끝나면 바로 내리고, 사용자를 기다리는 동안 sim 을 띄워 두지 않는다

## install 트리가 source 를 그대로 싣는 곳

`--symlink-install` 이라 다음은 **빌드 없이** source 가 실린다: `rtc_tools` 의 python, `integrated_bringup` 의 `config/**/*.yaml`, `robot_descriptions` 의 모델 (MJCF · URDF), 헤더.

- 여러 run 을 띄우는 평가 · 스윕 동안에는 이 파일들을 고치지 않는다. 임시로 바꿨으면 복원하고 바이트를 확인한다
- 반대로 YAML · 모델만 바꾼 시험은 재빌드 없이 돌릴 수 있다
- **`rtc_mpc` 는 정적 라이브러리다** — 그것을 고친 probe · 변형은 링크하는 `integrated_bringup` 까지 다시 빌드해야 바이너리에 들어간다. batch 전에 `strings` 로 실린 것을 확인한다
- colcon 의 `install(DIRECTORY …)` 는 설치본을 지우지 않고 덮는다. 다른 브랜치가 만든 config 디렉토리와 지운 파일의 끊긴 symlink 가 남아, 설치본을 나열 · 대조하는 테스트가 **만든 적 없는 디렉토리 · 없는 파일** 로 실패한다. 그 패키지의 install 트리만 지우고 다시 빌드한다 (workspace 트리 전체는 지우지 않는다)

## 코드가 다른 두 빌드의 짝 비교

부모 commit 대 변경처럼 바이너리가 다른 두 arm 을 sim 으로 비교할 때는 대조 arm 을 **overlay workspace** 로 세운다.

1. `git archive <sha> | tar -x` 로 별도 workspace 에 풀고, 본 workspace 환경을 source 한 채 그 workspace root 에서 바뀐 패키지와 그것을 정적으로 링크하는 패키지를 함께 빌드한다 (두 arm 의 빌드 타입을 맞춘다). `src/<repo dir>/` 아래에 풀고, `deps.repos` 가 같으면 `<overlay>/deps` 를 본 workspace 의 `deps` 로 symlink 한다 — **그 링크로 `build_deps.sh` 를 돌리지 않는다** (본 workspace 의 `deps/stack` 을 지운다). 다르면 overlay 에서 따로 빌드한다
2. 로그 루트는 `COLCON_PREFIX_PATH` 첫 항목의 parent 로 정해지므로 overlay 를 source 하면 세션이 overlay 쪽 `logging_data` 로 간다 — overlay workspace 에 본 workspace `logging_data` 로 가는 symlink 를 먼저 만든다
3. run 마다 overlay 의 `install/local_setup.bash` 를 source 하고, 드라이버가 `ros2 pkg prefix <pkg>` 로 overlay 인지 검사한다
4. batch 전에 두 arm 의 실행 파일 해시가 **다른지** 확인한다 (본 workspace 의 설치본은 build 트리로의 symlink 라 `find -type f` 로는 안 잡힌다)
