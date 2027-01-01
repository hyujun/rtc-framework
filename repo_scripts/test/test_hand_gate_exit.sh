#!/bin/bash
# test_hand_gate_exit.sh — run_hand_canfd_gate.sh 의 종료 계약 (스크립트 헤더).
#
# 계약 1 (판정): 판정기가 죽었거나 보고서가 없으면 3 이다 — 0 (PASS) 이나 1 · 2 로
# 읽히면 재지 않은 손이 판정된 것이 된다.
# 계약 2 (중단): INT · TERM 을 몇 번 받든 E-Stop 을 정확히 한 번 보내고, **그 뒤에**
# 노드를 멈추고, 130 으로 끝난다. E-Stop 이 실패해도 노드는 멈춘다. 노드가 없으면
# 보내지 않는다.
#
# 격리 방식: 스크립트 사본을 임시 트리에 두고 setup_env.sh 를 빈 파일로 바꾼다 (실물은
# ROS 를 PATH 앞에 넣어 stub 을 가린다). ros2 · candump 는 stub 이고 CAN 도 노드도
# 없다. Ctrl-C 는 pty 에 0x03 을 써서 낸다 — 터미널이 foreground 그룹에만 신호를
# 주는 것이 이 계약이 깨지는 경로라, kill 로는 재현되지 않는다. **실제 노드가 E-Stop 과
# SIGINT 에 어떻게 답하는지는 이 파일이 보지 못한다** (실기 게이트).
#
# 실행: ./test_hand_gate_exit.sh   (exit 0 = PASS)
set -eu -o pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/lib/assert.sh"

TMP="$(mktemp -d)"
cleanup() {
  # a failing case may leave stub processes: end only the pids they logged
  local p
  for p in $(cat "$TMP"/case/*/pids 2>/dev/null); do kill -KILL "$p" 2>/dev/null || true; done
  rm -rf "$TMP"
}
trap cleanup EXIT

GATE="$TMP/repo/repo_scripts/scripts/run_hand_canfd_gate.sh"
mkdir -p "${GATE%/*}" "$TMP/bin" "$TMP/sys/class/net/can0" "$TMP/case"
cp "${SCRIPT_DIR}/../scripts/run_hand_canfd_gate.sh" "$GATE"
: >"${GATE%/*}/setup_env.sh"

# ── stubs ────────────────────────────────────────────────────────────────────
# $CASE/events: one word per line, in order. Knobs (env): LINK=up|down,
# PUB_RC (number, or "hang"), NODE=normal|stubborn|dies, GATE_RC, REPORT=yes|no.
cat >"$TMP/bin/ros2" <<'STUB'
#!/bin/bash
ev() { echo "$1" >>"$CASE/events"; }
echo "$$" >>"$CASE/pids"
case "$1 $2" in
  "launch udp_hand_driver")
    [[ "$NODE" == dies ]] && { ev node-died; exit 1; }
    if [[ "$NODE" == stubborn ]]; then trap '' INT; else trap 'ev node-stop; exit 0' INT; fi
    trap 'ev node-stop; exit 0' TERM
    ev node-start
    while :; do sleep 0.05; done ;;
  "topic echo")
    [[ "$LINK" == up ]] && echo "data: true"
    exec sleep 100 ;;
  "topic pub")
    [[ "$*" == *" /hand/estop std_msgs/msg/Bool {data: true}" ]] || { ev bad-pub; exit 1; }
    ev estop-begin
    [[ "$PUB_RC" == hang ]] && exec sleep 100
    sleep 1
    ev estop-end
    exit "$PUB_RC" ;;
  "run rtc_tools")
    while [[ $# -gt 0 ]]; do [[ "$1" == --json-out ]] && json=$2; shift; done
    [[ "$REPORT" == yes ]] && echo '{"verdict": "STUB", "checks": []}' >"$json"
    exit "$GATE_RC" ;;
  *) ev "unexpected:$1-$2"; exit 1 ;;
esac
STUB
printf '#!/bin/bash\necho "$$" >>"$CASE/pids"\nexec sleep 100\n' >"$TMP/bin/candump"
chmod +x "$TMP/bin"/*

# drive.py WAIT SIGNAL COUNT MODE -- CMD...: run CMD as the session leader of a
# new pty, and once WAIT (regex) shows in its output or events file deliver
# SIGNAL (ctrl-c | term | none) COUNT times, 0.3 s apart. MODE=closed-pipe:
# stdout/stderr go to a pipe whose reader is gone by then (`| tee` after
# Ctrl-C). Prints "exit code, seconds from the first signal to the exit".
cat >"$TMP/drive.py" <<'PY'
import os, pty, re, select, signal, sys, time

wait, sig, count, mode = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
cmd = sys.argv[6:]
events = os.path.join(os.environ["CASE"], "events")
pr, pw = os.pipe()
pid, fd = pty.fork()
if pid == 0:
    # A runner started with `&` from a script passes SIGINT on as ignored.
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    signal.signal(signal.SIGPIPE, signal.SIG_DFL)
    if mode == "closed-pipe":
        os.dup2(pw, 1)
        os.dup2(pw, 2)
    os.close(pr)
    os.close(pw)
    os.execvp(cmd[0], cmd)
os.close(pw)
src = {fd} | ({pr} if mode == "closed-pipe" else set())
text, sent, first, start = "", 0, None, time.monotonic()
next_at = None
while True:
    for f in select.select(list(src), [], [], 0.05)[0]:
        try:
            data = os.read(f, 4096)
        except OSError:
            data = b""
        if not data:
            src.discard(f)
        text += data.decode(errors="replace")
    done, status = os.waitpid(pid, os.WNOHANG)
    now = time.monotonic()
    if done:
        break
    if now - start > 40:
        os.kill(pid, signal.SIGKILL)
        os.waitpid(pid, 0)
        print("timeout 99")
        sys.exit()
    if first is None and sig != "none":
        seen = text + (open(events).read() if os.path.exists(events) else "")
        if re.search(wait, seen):
            first = next_at = now + 0.3
            if mode == "closed-pipe":
                src.discard(pr)
                os.close(pr)
    if next_at is not None and sent < count and now >= next_at:
        os.write(fd, b"\x03") if sig == "ctrl-c" else os.kill(pid, signal.SIGTERM)
        sent += 1
        next_at = now + 0.3
rc = os.waitstatus_to_exitcode(status)
print(rc, int(now - first) if first else 0)
PY

# start NAME "KNOB=.. KNOB=.." WAIT SIGNAL COUNT MODE [gate args...] — in the
# background: the cases are independent and mostly wait.
start() {
  local name=$1 knobs=$2 wait=$3 sig=$4 count=$5 mode=$6
  shift 6
  mkdir -p "$TMP/case/$name"
  : >"$TMP/case/$name/events"
  # shellcheck disable=SC2086  # knobs are words
  env -i PATH="$TMP/bin:/usr/bin:/bin" HOME="$TMP" TERM=dumb CASE="$TMP/case/$name" \
    RTC_SYSFS_ROOT="$TMP/sys" LINK=up PUB_RC=0 NODE=normal GATE_RC=0 REPORT=yes $knobs \
    python3 "$TMP/drive.py" "$wait" "$sig" "$count" "$mode" -- \
    bash "$GATE" --out "$TMP/case/$name/out" "$@" >"$TMP/case/$name/result" 2>&1 &
}
rc_of() { cut -d' ' -f1 "$TMP/case/$1/result"; }
secs_of() { cut -d' ' -f2 "$TMP/case/$1/result"; }
events_of() { paste -sd' ' "$TMP/case/$1/events"; }
survivors() {
  local p n=0
  for p in $(cat "$TMP/case/$1/pids" 2>/dev/null); do
    if kill -0 "$p" 2>/dev/null; then n=$((n + 1)); fi
  done
  echo "$n"
}

NOSIG=(x none 0 tty)
# ── contract 1 ───────────────────────────────────────────────────────────────
start pass "" "${NOSIG[@]}" --duration 0
start crash "GATE_RC=139" "${NOSIG[@]}" --duration 0
start no_report "REPORT=no" "${NOSIG[@]}" --duration 0
start traceback "GATE_RC=1 REPORT=no" "${NOSIG[@]}" --duration 0
start fail "GATE_RC=1" "${NOSIG[@]}" --duration 0
start no_side "" "${NOSIG[@]}" --duration 0 --sides ,
start no_value "" "${NOSIG[@]}" --duration 0 --sides
# a report left by an earlier run in the same --out
mkdir -p "$TMP/case/stale/out"
for side in right left; do
  echo '{"verdict": "PASS", "checks": []}' >"$TMP/case/stale/out/gate_$side.json"
done
start stale "REPORT=no" "${NOSIG[@]}" --duration 0

# ── contract 2 ───────────────────────────────────────────────────────────────
# The run lasts longer than the driver's 40 s limit: a gate that goes on
# measuring after the signal is a timeout, not a slow pass.
for sig in ctrl-c term; do
  for n in 1 2; do
    start "run_${sig}_$n" "" "links up" "$sig" "$n" tty --duration 100
    start "link_${sig}_$n" "LINK=down" "node-start" "$sig" "$n" tty --duration 100
  done
done
start in_estop "" "estop-begin" ctrl-c 1 tty --duration 0
start tee "" "links up" ctrl-c 1 closed-pipe --duration 100
start pub_fails "PUB_RC=1" "links up" ctrl-c 1 tty --duration 100
start pub_hangs "PUB_RC=hang" "links up" ctrl-c 1 tty --duration 100
start stubborn "NODE=stubborn" "links up" ctrl-c 1 tty --duration 100
start node_dead "NODE=dies" "links up" ctrl-c 1 tty --duration 100
wait

expect_eq "two passing reports: exit" 0 "$(rc_of pass)"
expect_eq "one FAIL with a report: exit" 1 "$(rc_of fail)"
for c in crash no_report traceback stale; do expect_eq "$c: exit" 3 "$(rc_of "$c")"; done
expect_eq "no side: exit" 3 "$(rc_of no_side)"
expect_eq "no side: nothing launched" "" "$(events_of no_side)"
expect_eq "option without its value: exit" 3 "$(rc_of no_value)"

ONE_STOP="node-start estop-begin estop-end node-stop"
for c in {run,link}_{ctrl-c,term}_{1,2} in_estop tee pub_fails stubborn; do
  expect_eq "$c: exit" 130 "$(rc_of "$c")"
  expect_eq "$c: one E-Stop, then the node stop" "$ONE_STOP" "$(events_of "$c")"
  expect_eq "$c: nothing left running" 0 "$(survivors "$c")"
done
for c in {run,link}_{ctrl-c,term}_{1,2}; do
  expect_eq "$c: ends within seconds" yes "$( (( $(secs_of "$c") < 10 )) && echo yes || echo "no: $(secs_of "$c") s")"
done
# the publish is bounded (15 s), and the node is stopped after it
expect_eq "publish hangs: exit" 130 "$(rc_of pub_hangs)"
expect_eq "publish hangs: node stopped" "node-start estop-begin node-stop" "$(events_of pub_hangs)"
expect_eq "publish hangs: nothing left running" 0 "$(survivors pub_hangs)"
expect_eq "node dead: exit" 130 "$(rc_of node_dead)"
expect_eq "node dead: no E-Stop" "node-died" "$(events_of node_dead)"

summary_and_exit "test_hand_gate_exit"
