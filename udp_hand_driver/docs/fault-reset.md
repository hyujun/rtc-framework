# Fault reset 서비스

구동 중 모터 드라이버에 오류가 나 손이 명령을 따르지 않을 때, 오류를 지우고 손을 다시 쓸 수 있게 하는 `std_srvs/Trigger` 서비스다. 명령을 받은 손은 servo 를 껐다 켜고 스스로 homing 한다 (proto2 손은 약 20 s).

> ⚠️ 부르면 손이 **스스로 움직인다**. 손가락 사이를 비우고 부른다. 시작된 homing 은 이 노드에서 멈출 수 없다. **시스템 E-Stop (`/rtc_cm/trigger_estop`, timeout) 이 걸려 있어도 서비스는 받아들여지고 손이 움직인다** — 이 노드는 시스템 E-Stop 을 받지 않는다.

## 전제 조건

- `protocol_version: "2"` 이고 노드 하나가 한 손만 돌린다
- 손 firmware 가 homing 이 끝났다는 완료 응답을 보낸다. 보내지 않는 firmware 에서는 항상 실패한다
- 명령을 내는 쪽이 손의 측정 자세를 따라온다. homing 뒤 명령이 측정 자세에서 0.1 rad 안에 들어와야 노드가 명령을 다시 보낸다. `hand_joint_controller` 는 먼저 `mode` 를 `damping` 으로 바꾼다
- 시스템 E-Stop 이 풀려 있다. 걸려 있으면 controller manager 가 멈춘 자세를 계속 명령하므로 `damping` 이어도 측정 자세를 따라오지 않는다

## 부르기

오른손:

```bash
ros2 param set /hand_joint_controller/hand_joint_controller mode damping
ros2 service call /p2/right/fault_reset std_srvs/srv/Trigger
ros2 param set /hand_joint_controller/hand_joint_controller mode tracking
```

왼손은 서비스 이름만 `/p2/left/fault_reset` 이다. `success=True` 가 아니면 `tracking` 으로 바꾸지 않고 아래 표를 본다.

성공하면 약 20 s 뒤 `success=True` 와 `outcome=done` 이 나온다. 그동안 `joint_states` 는 나오지 않고 (실제 관절 각이 아니다) 명령도 손에 가지 않는다.

## 멈추는 법

없다. E-Stop 을 걸거나 노드를 꺼도 손은 homing 을 끝까지 한다. 급하면 손 전원을 끈다.

## 설정

바꾼 값은 노드를 다시 configure 해야 (bring-up 재시작) 적용된다. p2 양손은 `integrated_bringup/config/<robot>/udp_hand_node_p2.yaml` 에 있다.

| 키 | 기본값 | 설명 |
|---|---|---|
| `fault_reset_service` | `""` | 서비스 이름. `""` 면 만들지 않는다 |
| `fault_reset_method` | `driver_reset` | `driver_reset` 은 MCU0 + MCU1 을 reset 하고 (sub-command 7), `fault_clear` 는 모터 드라이버의 오류만 지운다 (5) |
| `fault_reset_complete_timeout_s` | `30.0` | 보낸 뒤 손의 완료 응답까지 기다리는 시간 [s], 1–60 |

- 두 방식은 응답이 없을 때가 다르다. `fault_clear` 는 다시 보낸다. `driver_reset` 은 손이 이미 reset 중일 수 있어 다시 보내지 않고 완료 응답을 기다린다
- controller manager 의 `device_timeout_values` 는 `fault_reset_complete_timeout_s` + 0.5 s 보다 길어야 한다. 짧으면 복구 중에 E-Stop 이 걸린다. p2 양손은 30 s 와 35 s 다. 손이 정말 끊겼을 때의 자동 E-Stop 도 그만큼 늦게 온다

## 실패했을 때

`success=False` 면 `message` 의 `outcome` 을 본다. "명령 차단" 은 손에 명령이 가지 않고 `servo_reset` 도 거부되는 상태이며, 다음 fault reset 이 성공하거나 노드를 다시 activate 하면 풀린다. 다시 activate 할 때는 먼저 `mode` 를 `damping` 으로 바꾼다 — `tracking` 이면 손이 이전 목표로 바로 움직인다.

| `outcome` | 손의 상태 | 명령 차단 | 할 일 |
|---|---|---|---|
| `refused` | 이번 요청은 보내지 않았다 | 전과 같다 | `reason` 을 본다. `busy` 는 진행 중인 reset 을 기다린다. `not_running` · `not_available` 은 노드 상태와 구성을 본다 |
| `not_sent` | 명령이 나가지 않았다 | 전과 같다 | CAN 연결을 확인하고 다시 부른다 |
| `rejected` | 손이 이 명령을 모른다 | 전과 같다 | firmware 를 확인하거나 `fault_reset_method` 를 바꾼다 |
| `no_reply` · `no_completion` | 모른다. 아직 움직일 수 있다 | 예 | 아래 순서대로 한다 |
| `aborted` · `estop` · `timeout` | 모른다. 아직 움직일 수 있다 | 예 | 아래 순서대로 한다 |
| `failed` | 손이 복구나 homing 실패를 알렸다 | 예 | 손에 걸린 것이 없는지 보고 다시 부른다 |
| `no_telemetry` | homing 은 끝났고 상태가 오지 않는다 | 예 | 손 전원과 CAN 연결을 확인하고 다시 부른다 |
| `command_far` | homing 은 끝났고 명령이 측정 자세와 멀다 | 예 | 시스템 E-Stop 이 걸려 있으면 원인을 본 뒤 먼저 푼다. 컨트롤러를 `damping` 으로 두고 다시 부른다 |

손의 상태를 모를 때:

1. 손이 멈출 때까지 손대지 않는다. 그 전에 다시 부르거나 노드를 다시 activate 하지 않는다
2. 손 전원과 CAN 연결을 확인하고 bring-up 을 다시 띄운다
3. 손에 힘이 없으면 servo 가 꺼진 채다. 노드는 복구 도중에 servo ON 을 보내지 않는다. `servo_reset` 이나 `fault_reset` 을 불러 켠다

## 한계

protocol 에 요청 번호가 없다. 같은 명령의 늦은 응답이 오면 새 요청의 응답과 구분하지 못한다.

## 더 읽기

- [servo reset](../README.md#servo-reset-서비스) — homing 없이 servo 만 껐다 켠다
- [demo sequence CLI 의 자동 복구](../../integrated_bringup/docs/demo-controller-sequence.md#따라오지-못하는-손의-자동-복구) — 이 서비스를 스스로 부르는 쪽
- [시스템 E-Stop 해제](../../rtc_controller_manager/README.md#글로벌-e-stop-해제-rtc_cmclear_estop-서비스) — 사유를 확인하고 푸는 방법
