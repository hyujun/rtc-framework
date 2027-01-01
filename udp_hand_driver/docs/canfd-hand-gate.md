# 손 CAN FD 게이트

proto2 손 (CAN FD) 의 버스 타이밍을 한 번의 run 으로 판정하는 런북이다. 한 손 · 두 손, vcan0 SIL · 실기 모두 같은 스크립트를 쓴다.

> **broadcast CMD (`003FC00x`) 는 보내지 않는다** — 손 설정을 flash 에 쓰고 되돌릴 수 없다. 이 문서의 `cansend` 는 전부 REQ 다.

## 한 run

한 run 은 [run_hand_canfd_gate.sh](../../repo_scripts/scripts/run_hand_canfd_gate.sh) 하나다: 버스 기록 → 노드 기동 (`hand_sides`) → 손마다 `link_status` true 대기 → `--duration` 초 → `/hand/estop` true (run 은 E-Stop 으로 끝난다) → 노드에 SIGINT → 손마다 `analyze_hand_canfd_gate` → 요약 한 줄. 산출물은 `--out` (기본 `./hand_gate_<시각>`) 아래 `bus.log` · `node.log` · `session/` · `gate_<side>.md` · `.json` 이다.

도중에 Ctrl-C (또는 SIGTERM) 를 받으면 E-Stop 을 한 번 보내고 (최대 15 초) 노드를 멈춘 뒤 판정 없이 130 으로 끝난다 — E-Stop 이 전달되지 않아도 노드는 멈춘다. 멈추는 동안의 Ctrl-C 는 무시되므로 기다린다. 링크가 올라오지 않아 3 으로 끝나는 경우에는 E-Stop 을 보내지 않는다.

```bash
# 개발 PC, vcan0 SIL (fake 둘) — colcon test 와 동시에 돌리지 않는다
./repo_scripts/scripts/run_hand_canfd_gate.sh --sil --duration 60
# 실기: can0 1 M / 8 M FD, 손 node id 1 · 2 — broadcast · 400 Hz 가 기본 (IXXAT USB-to-CAN FD)
./repo_scripts/scripts/run_hand_canfd_gate.sh --iface can0 --duration 300
# 네이티브 CAN 호스트 (Jetson AGX Thor, mttcan can1): 500 Hz 가 운용값 (broadcast 는 T 를 쓰지 않는다)
./repo_scripts/scripts/run_hand_canfd_gate.sh --iface can1 --duration 300 --rate 500
# per_hand (기본 250 Hz · T 0.9)
./repo_scripts/scripts/run_hand_canfd_gate.sh --iface can0 --duration 300 --req-mode per_hand
```

## 실기 전 확인

- 두 손이 각각 REQ 에 답하는지 본다: `candump can0` 을 띄우고 `cansend can0 00404000##1` (오른손) · `cansend can0 00408000##1` (왼손) 에 RESP 3 프레임 (`0080004x` · `0080008x`) 이 오는지
- broadcast REQ 는 `cansend can0 007FC000##1` 한 번에 두 손의 RESP 6 프레임이 오는지 본다
- 측정 중에는 servo reset 을 부르지 않는다 — 손의 힘이 풀리고 버스에 servo 명령 프레임이 섞여 측정 조건이 달라진다
- candump 이 없는 PC 는 같은 형식의 python 기록기로 대신한다

## 판정

- **PASS**: 손마다 (a)–(e) PASS, (x) 0, link down 0. (c) 의 문턱은 주기 / 1.1 (400 Hz 에서 2273 µs) — 미달이면 `--rate` 를 낮춰 다시 잰다 (per_hand 는 250 → 200). 두 손 zero-write 간격 행은 보고만 한다
- **종료 코드**: 0 PASS · 1 FAIL · 2 UNDECIDED (한 번 재측정) · 3 run 또는 판정 불가 (손 이름이 빈 `--sides` · 판정기가 죽음 · 보고서 없음 포함) · 130 Ctrl-C · SIGTERM 으로 중단
- **broadcast REQ** (기본): 수신 마감은 tick 시작 + (슬롯 − `broadcast_tail_guard_ms`) 라 `--recv-timeout` 은 per_hand 에서만 의미가 있다 (거부는 per_hand 의 `손 수 × 2 × T ≥ 주기` 뿐). 손마다 (a)–(e) 에 `x.no_overlap` 대신 `x.broadcast_sets` 를 본다 — 같은 손 RESP idx 중복 0 · 버스트 중 호스트 CMD 0 · 한 손만 빠진 창 비율이 (d) 의 문턱. 버스의 REQ 가 모드와 다르면 판정기가 exit 3 이다. 한 손만 세트 timeout 이 나면 펌웨어 쪽 응답 순서 전제가 바뀐 것이다

## 운용 주기를 정하는 법

운용 주기는 write tick (CMD 4 → REQ → RESP 6, 노드 `t_total`) p99 × 1.1 로 호스트마다 잡는다 — (c) 문턱과 같은 식이다. 출하 운용값은 IXXAT USB-to-CAN FD 호스트 400 Hz, 네이티브 CAN 호스트 (mttcan) 500 Hz 다.

per_hand 와 broadcast 를 비교할 때는 같은 날 연속 5 회를 돈다: per_hand read-only (`--recv-timeout 0.9`) → broadcast read-only → per_hand write → broadcast write → per_hand read-only (처음과 끝의 차이가 재현 폭이고, 넷 다 `--rate 250`). write run 은 손마다 사인파 명령 발행기를 따로 띄운다 (두 write run 의 `write_pairs / total_cycles` 차이 ≤ 5 %). 기준은 broadcast tick p99 ≤ 같은 종류 per_hand p99 − 0.2 ms 이고, 보고표에는 `REQ → 늦은 F2` 와 `첫 CMD → 늦은 F2` 를 같이 적는다.

## SIL 과 실기 기동 확인

게이트 없이 링크만 확인할 때의 명령이다.

- proto2 SIL: `ros2 launch udp_hand_driver udp_hand.launch.py sil_mode:=firmware protocol_version:=2` → `/hand/link_status` true · `/hand/sensor_states` 의 `contact_flag`
- 두 손 SIL: `hand_sides:=right,left loop_rate_hz:=400` (기본 broadcast REQ) → `/hand/right/link_status` · `/hand/left/link_status` true. per_hand 는 `req_mode:=per_hand loop_rate_hz:=250 recv_timeout_ms:=0.9`
- robot 손 설정 yaml: `params_file:=<yaml> namespace:=<ns>` — 예: `params_file:=$(ros2 pkg prefix integrated_bringup)/share/integrated_bringup/config/b7_p2/udp_hand_node_p2.yaml namespace:=/p2 sil_mode:=firmware` → fake 2개 · `/p2/right/link_status` · `/p2/left/link_status` true
- 실기 proto2: `recv_timeout_ms:=0.9 hand_side:=<side>` (출하 0.4 는 매 사이클 타임아웃이다). echo 펌웨어는 `cmd_ack:=echo`
- **vcan0 에서 proto2 SIL 과 `colcon test` 를 동시에 돌리지 않는다** — `test_canfd_hand_comm` 이 같은 노드 id 공간을 쓰고, SIL 트래픽이 보이면 vcan 케이스가 전부 실패한다 ("proto2 hand traffic on vcan0")
