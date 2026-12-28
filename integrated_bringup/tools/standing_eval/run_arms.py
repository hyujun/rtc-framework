#!/usr/bin/env python3
"""Stand the floating-base sim profile under its arms and record each run.

One run = one fresh simulator on one time axis: launch (the profile's initial
joint controller holds the keyframe on its MJCF servo gains) → ``--settle`` s
→ the arm's switch step → ``--lead`` s → the stance recorder from its first
message for ``--duration`` s. The arms differ only in the switch step:

  servo   nothing (the MJCF servo holds the robot)            — the baseline
  lowpd   the joint controller's primary-group PD gains are set to the
          locomotion controller's (``pd_feedforward.kp/kd`` parameters), no
          feedforward                                          — PD alone
  loco    /rtc_cm/switch_controller to the locomotion controller; the call
          must answer ok and the active controller must be it  — the latched pose
  mpc     the same switch, the launch with enable_mpc:=true: the controller
          stands on its MPC's plan
  mpc_nofb
          as mpc, with the plan's Riccati feedback off, which the
          profiles ship on (sim_overlay:=mpc_riccati_off)     — what the feedback adds
  reentry the loco switch, then an EVENT SCRIPT under one long recording,
          the operator's way back after a stop: window A (``--duration``) →
          /rtc_cm/trigger_estop → ``--hold`` → /rtc_cm/clear_estop (the CM
          hands back to the joint controller, checked as in estop) → the robot
          stood up again: the joint controller's goal set to the stand pose
          (``estop.arm_safe_position`` of its shipped YAML, the stand
          keyframe's joints) → ``--upright-wait`` → /sim/reset (the whole scene
          back to that keyframe, upright and still) → ``--settle`` → switch to
          the locomotion controller → ``--lead`` → window B (``--duration``)
                                                                    — re-entry
  estop   the loco switch, then: ``--hold-lead`` → /rtc_cm/trigger_estop (its
          reply must say success) → ``--hold`` under the CM's hold →
          /rtc_cm/clear_estop (its reply must say ok and name the post-clear
          switch to the joint controller; the active controller must then be
          ``--joint-controller``) → ``--settle`` → switch to the locomotion
          controller → ``--lead`` → a window (``--duration``)   — the operator stop
  walk    the loco switch with the MPC on (enable_mpc:=true, never mpc_off),
          then the walking command script (twist_script.py, the sim-second
          table rtc_tools.analysis.walk_metrics.COMMAND_SCRIPTS[``--script``],
          default WALK_SCRIPT, published on ``--cmd-topic``): its start is marked once the controller's
          subscription matched; the stop window is its last ``--stop-window``
          s; the run ends when the script has rested, or ``--stop-hold`` s
          later (a ``stop_hold`` window: no command is published, the
          controller's command filter zeroes the stale input) — walking
  walk_estop as walk, and ``--estop-at`` s into the script /rtc_cm/trigger_estop
          (its reply must say success) → a ``hold`` window of ``--hold`` s →
          the script stopped; no clear (its check runs on the wall clock)
                                                                    — a stop while walking

The event arms start the recorder in the background for the whole script
(stopping it once the script is done) and mark every event in run.json with
its wall offset from the recorder's start and its wall-clock stamp — the
recorder CSV's time axis, since the sim stamps its sensor messages with the
wall clock; the windows are judged from the CSV between their marks
(``windows`` in run.json, the stance_metrics numbers), beside the recorder's
own JSON over the whole run. A step whose reply is not what the script expects
ends the run with ``error`` in run.json and a non-zero exit. reentry and
estop run with the plain launch (no MPC) or, under ``--mpc-layout``, with
sim_overlay:=mpc_off like loco; the walk arms always run under the MPC. The
recorder and the command script are stopped whatever ends the script (an
error, an exception): the script first, then the recorder, then the launch.

With ``--mpc-layout`` every arm runs under enable_mpc:=true (the same CPU
layout), and loco (and the two event arms) turn the MPC off again with
sim_overlay:=mpc_off — the control arm of an MPC evaluation. ``--mpc-threads N`` solves on N threads:
every arm launched with enable_mpc:=true also gets layout_profile:=mpc_par_sim
(the simulation worker profile, whose worker cores are the absent drivers'
slots) and mpc_threads:=N. A pool needs mpc_main's SCHED_FIFO (realtime
rights on the host); without them activation is refused. The tool refuses up
front a count the profile cannot seat on this host and a ``--launch`` that
declares no ``mpc_threads`` (the argument would be ignored and the run would
still be recorded as N threads). ``--rtf R`` caps the sim at R × real time
(``max_rtf:=R``). Under ``--mpc-sync free_run`` it is also the tools' clock:
settle, lead and the recording are sim seconds scaled by 1 / R (the sim stamps
its sensor messages with the wall clock, so the recorder's duration, its wall
limit and its JSON's times are wall seconds), so a host slower than the control
PCs gives the MPC the solve time per simulated second that a fast one would —
and 1.43 × the solves per simulated second at R 0.7, a slack the robot does not
have. ``max_rtf`` is a ceiling: check the sim reached it (the CM's timing lines
report sim seconds per wall interval).

``--mpc-sync {lockstep,free_run}`` (default ``lockstep``, the sim launch's
default) passes mpc_sync:=<value> to every arm (the launch accepts it with the
MPC off) and records it in run.json. Under ``lockstep`` the simulator's
real-time factor follows the solve, so the tools run on SIM time instead of
``--rtf``'s fixed wall = 1 / R conversions — for every arm, with or without the
MPC: settle, lead, the event scripts' sleeps and the recording length count
``/sim/time`` seconds (SimClock; the command script gets ``--clock sim``, the
recorder ``--sim-time-topic`` and a ``sim_t`` column), and ``walk_gate.py
--probe`` no longer applies. The wall bound of every such wait is sim seconds /
``--min-rtf`` (default 0.1) + a margin: a sim slower than that floor, or one that
stops publishing ``/sim/time``, raises (naming the floor) instead of hanging the
batch — raise ``--min-rtf``'s denominator on a host whose solve drags the factor
below it. ``free_run`` is the robot's clocking (the MPC thread on the wall clock)
and the old wall × R tools.

``--cmd-start T0`` (lock-step only) makes a walk run a CELL: the command script
starts when the controller has run ``T0 + k × --cmd-start-step`` seconds since
its activation (its tick count on ``--status-topic`` over ``--control-rate``)
and publishes one message per sim time instead of on the wall clock
(twist_script.py ``--start-at`` / ``--publish sim``). A lock-step run is
deterministic, and the MPC solves on a node grid from the stream's start, so
neither K repeats of one start nor starts a whole number of MPC periods apart
are K samples: their paths stay within a few cm of each other. Samples come
from cells whose command differs; count them by walk_gate.json's
``walk_trajectories`` (the path clusters), not by K. T0 must leave room for the switch's own calls and ``--lead`` — a
controller already past the start when the script is ready ends the run with an
error instead of starting late. ``--k0 N`` numbers the runs N … N + K − 1 (a
batch continued or run in parts keeps one start per k); run.json records
``cmd_start_s``, and the script's start line the activation's sim time.

``--cell-scale LO HI`` / ``--cell-yaw-delay LO HI`` (the walk script; either
clock) give each walk run a COMMAND cell: every command times a scale, and the
yaw step delayed by a hold of B's command (rtc_tools.analysis.walk_metrics.
walk_cell — B, C and the script's length stay, D is shorter, so the judged
windows and the step count's limit are the same in every cell). Run k's values
are element k + 1 of the Halton sequence in base 2 (scale) and base 3 (delay)
over the given ranges — a function of k alone, so a batch run in parts gets the
same cells, and the first K of them cover the ranges evenly for any K; without
one option its value is nominal (1, 0 s). run.json's ``cell`` records both, and
walk_gate.py / walk_eval judge the run on its own cell's script.

``--source`` names every arm's state source by its overlay, whatever the
profile ships: truth (the default) = sim_overlay:=estimator_truth, inekf =
estimator_inekf. An arm that already runs with an overlay gets the two merged
into one file under ``<out>/overlays/`` (one overlay per launch; two that set
one key to different values are refused up front). run.json records the source.

``--terrain SPEC`` runs every arm on a floor that is not flat: a copy of the
profile's plant with the spec's terrain (rtc_tools terrain_mjcf — a tilted
floor, a step, a grid of random heights; gravity as it is) written to
``<out>/terrain/terrain.xml`` and given to the launch as one more overlay piece
(merged like ``--source``'s). The copy is checked as compiled before any run —
``flat`` must be the plant's own model, any other must have its surface where
the spec says — and run.json's ``terrain`` records the spec, the copy's hash
and whether the simulator loaded it (a run that did not is an error).
``--terrain-joints FILE`` also sets joint friction / damping on that copy
(terrain_mjcf ``joints``: absolute values per joint); the copy is then checked
to differ from the plant in the floor and those joints' compiled values only,
and the record carries the values. A run on
a terrain is read by terrain_report.py; the stance windows count a fall over
the support surface (stance_metrics), with or without a terrain. On a slope use
``--script forward``: the walk script's yaw step turns the heading against it.

A run is judged fallen by rtc_tools.analysis.fall_criterion; ``--no-fall-tilt``
and ``--no-fall-height`` leave one of its conditions out for a task that bends or
lowers the body by design. run.json's ``fall_criterion`` records what was on,
for a judge that reads the recording again; with both off nothing says the robot
stayed up, so ``fallen`` is null and a gate on it fails.

Each run's recorder CSV / JSON and the controller log session land in
``<out>/<arm>_<k>/``. Run it under ``repo_scripts/scripts/with_verify_hold.sh``
so no build starts between runs, with the workspace environment sourced.
"""

from __future__ import annotations

import argparse
import contextlib
import hashlib
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from dataclasses import asdict
from pathlib import Path

import yaml

from integrated_bringup.stand_pose import stand_pose
from rtc_tools.analysis import fall_criterion as fc, stance_metrics as sm, walk_metrics as wm
from rtc_tools.analysis.weight_overlay import WeightOverlayError, merge_overlay_files
from rtc_tools.launch.cpu_shield import mpc_solver_threads
from rtc_tools.validation import terrain_mjcf
from rtc_tools.validation.model_match import model_match

LOCO = "locomotion_controller"
ARMS = ("servo", "loco", "lowpd", "mpc", "mpc_nofb", "reentry", "estop", "walk", "walk_estop")
# arms whose switch step activates the locomotion controller without its MPC
# under --mpc-layout (the walk arms activate it with its MPC, always)
LOCO_ARMS = ("loco", "reentry", "estop")
WALK_ARMS = ("walk", "walk_estop")
# a script (SCRIPTS) under a background recording
EVENT_ARMS = ("reentry", "estop", *WALK_ARMS)
# The state-source overlay of each ``--source`` (config/<profile>/sim_overlays/).
SOURCE_OVERLAYS = {"truth": "estimator_truth", "inekf": "estimator_inekf"}
TWIST_SCRIPT = Path(__file__).resolve().parent / "twist_script.py"
TWIST_START_TIMEOUT_S = 90.0  # [wall] the script's wait for the controller's subscription
WORKER_PROFILE = "mpc_par_sim"  # the simulation worker profile (--mpc-threads)
OPERATOR_ESTOP_REASON = "operator_request"  # the CM's reason for /rtc_cm/trigger_estop
# The event arms' recorder is stopped (SIGINT) once the script is done; its
# own --duration is only a bound, this much past the script's sleeps: every
# call is a `ros2` CLI call (0.5-1.5 s of start-up and discovery each) the
# sleeps do not count.
RECORDER_MARGIN_S = 30.0
RECORDER_GRACE_S = 1.0  # recording past the last mark before the stop


def default_overlay(arm: str, mpc_layout: bool) -> str | None:
    """The sim_overlay an arm runs with when none is given (module docstring)."""
    if arm in LOCO_ARMS and mpc_layout:
        return "mpc_off"
    return {"mpc_nofb": "mpc_riccati_off"}.get(arm)


def source_overlays(
    arms: list[str],
    mpc_layout: bool,
    overlays: dict[str, str],
    source: str,
    merge_dir: Path | None = None,
    profile: str = "",
) -> dict[str, str]:
    """`overlays` with the state source's overlay on every arm (``--source``).

    Every arm runs with the source's overlay (SOURCE_OVERLAYS), so the source is
    the one named even where the profile ships another. A launch takes one
    overlay, so an arm that already has one (its own or a given one) gets the
    two merged into ``<merge_dir>/<arm>_<source>.yaml`` (rtc_tools
    weight_overlay: a leaf the two set to different values is an error; the
    components and their hashes go to the file's ``.meta.json``).
    """
    if source not in SOURCE_OVERLAYS:
        raise ValueError(f"--source {source}: one of {sorted(SOURCE_OVERLAYS)}")
    source_overlay = SOURCE_OVERLAYS[source]
    out = dict(overlays)
    for arm in arms:
        own = overlays.get(arm, default_overlay(arm, mpc_layout))
        if not own:
            out[arm] = source_overlay
            continue
        if merge_dir is None:
            raise ValueError(
                f"--source {source}: arm {arm} runs with sim_overlay {own}; no merge dir"
            )
        from integrated_bringup.sim_overlay import resolve_sim_overlay

        merged = merge_dir / f"{arm}_{source}.yaml"
        try:
            merge_overlay_files(
                [Path(resolve_sim_overlay(o, profile)) for o in (own, source_overlay)], merged
            )
        except (WeightOverlayError, RuntimeError) as e:
            raise ValueError(f"--source {source}: arm {arm}: {e}") from e
        out[arm] = str(merged)
    return out


def launch_args(
    arm: str,
    mpc_layout: bool,
    overlays: dict[str, str],
    mpc_threads: int | None = None,
    mpc_sync: str | None = None,
) -> list[str]:
    """The arm's launch arguments (module docstring); `overlays` replaces an arm's overlay."""
    under_mpc = arm in ("mpc", "mpc_nofb", *WALK_ARMS) or mpc_layout
    overlay = overlays.get(arm, default_overlay(arm, mpc_layout))
    pool = (
        [f"layout_profile:={WORKER_PROFILE}", f"mpc_threads:={mpc_threads}"]
        if under_mpc and mpc_threads is not None
        else []
    )
    # Every arm: the launch wires the simulator's wait from it with the MPC off too.
    sync = [f"mpc_sync:={mpc_sync}"] if mpc_sync is not None else []
    return (
        (["enable_mpc:=true"] if under_mpc else [])
        + pool
        + sync
        + ([f"sim_overlay:={overlay}"] if overlay else [])
    )


def check_mpc_threads(p: argparse.ArgumentParser, threads: int, launch: str) -> None:
    """Refuse ``--mpc-threads`` before the first run rather than once per run.

    The launch would refuse a count its profile cannot seat — after the tool
    has waited out the sensor-topic timeout, on every arm and every k.
    """
    try:
        mpc_solver_threads(str(threads), WORKER_PROFILE)
    except RuntimeError as e:
        p.error(str(e))
    shown = sh(["ros2", "launch", "integrated_bringup", launch, "--show-args"], timeout=60.0)
    if "'mpc_threads':" not in shown.stdout:
        p.error(f"{launch} declares no mpc_threads argument")


def sh(cmd: list[str], timeout: float = 30.0) -> subprocess.CompletedProcess:
    """Run a command; a timeout is a failed result (rc 124), not an exception."""
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, check=False)
    except subprocess.TimeoutExpired as exc:
        out = exc.stdout.decode() if isinstance(exc.stdout, bytes) else (exc.stdout or "")
        return subprocess.CompletedProcess(cmd, 124, out, "timeout")


def wait_topic(topic: str, timeout: float) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        r = sh(["ros2", "topic", "echo", "--once", topic], timeout=15.0)
        if r.returncode == 0 and r.stdout.strip():
            return True
        time.sleep(0.5)
    return False


def active_controller() -> str:
    r = sh(
        ["ros2", "topic", "echo", "--once", "--field", "data", "/rtc_cm/active_controller_name"]
    )
    return r.stdout.strip().splitlines()[0].strip() if r.stdout.strip() else ""


def gains(runtime_yaml: Path) -> tuple[list[float], list[float]]:
    pd = yaml.safe_load(runtime_yaml.read_text())[LOCO]["pd_feedforward"]
    return [float(x) for x in pd["kp"]], [float(x) for x in pd["kd"]]


def service_call(service: str, srv_type: str, request: str) -> str:
    """``ros2 service call``; its stdout (the reply's fields print as `name=value`)."""
    return sh(["ros2", "service", "call", service, srv_type, request]).stdout


def switch_controller(name: str) -> tuple[bool, str, str]:
    """Activate `name`; (the reply said ok AND it is the active controller, the reply, the active one)."""
    req = f"{{activate_controllers: ['{name}'], deactivate_controllers: [], strictness: 1}}"
    out = service_call("/rtc_cm/switch_controller", "rtc_msgs/srv/SwitchController", req)
    if "ok=True" not in out:
        return False, out.strip()[-300:], ""
    time.sleep(0.3)
    active = active_controller()
    return active == name, out.strip()[-300:], active


def trigger_estop() -> tuple[bool, str]:
    """The operator stop; (the reply said success, the reply)."""
    out = service_call("/rtc_cm/trigger_estop", "std_srvs/srv/Trigger", "{}")
    return "success=True" in out, out.strip()[-300:]


def clear_estop(reason_ack: str) -> tuple[bool, str]:
    """Clear the latch; (the reply said ok, the reply)."""
    out = service_call(
        "/rtc_cm/clear_estop", "rtc_msgs/srv/ClearEstop", f"{{reason_ack: '{reason_ack}'}}"
    )
    return "ok=True" in out, out.strip()[-400:]


def post_clear_switch_ok(reply: str, joint_controller_class: str | None) -> bool:
    """The clear's reply reports the post-clear switch (estop_on_clear) as ok.

    The CM names the controller by its class (`Name()`), not its config key;
    with `joint_controller_class` None only the ok is checked.
    """
    marker = "post-clear switch to '"
    i = reply.find(marker)
    if i < 0:
        return False
    rest = reply[i + len(marker) :]
    name, sep, tail = rest.partition("': ")
    if not sep or not tail.startswith("ok"):
        return False
    return joint_controller_class is None or name == joint_controller_class


def switch_step(arm: str, args: argparse.Namespace, note: dict) -> bool:
    if arm == "servo":
        return True
    if arm == "lowpd":
        kp, kd = gains(args.runtime_yaml)
        for name, vals in (("pd_feedforward.kp", kp), ("pd_feedforward.kd", kd)):
            r = sh(["ros2", "param", "set", args.joint_node, name, json.dumps(vals)])
            note[name] = r.stdout.strip() or r.stderr.strip()
            if "successful" not in r.stdout.lower():
                return False
        return True
    ok, reply, active = switch_controller(LOCO)
    note["switch"] = reply
    note["active_controller"] = active
    return ok


class WallClock:
    """The event scripts' clock (a test substitutes its own).

    `now` is the monotonic clock the marks' offsets are on; `epoch` is the
    wall clock, which is the recorder's time axis: the simulator stamps its
    sensor messages with it (module docstring), so a mark's `sim_stamp` is
    read here instead of from a message.
    """

    def sleep(self, seconds: float) -> None:
        time.sleep(seconds)

    def now(self) -> float:
        return time.monotonic()

    def epoch(self) -> float:
        return time.time()


SIM_TIME_TOPIC = "/sim/time"


class SimClockTimeout(RuntimeError):
    """The sim's time did not advance as asked within the wall bound (a dead sim)."""


class SimClock:
    """WallClock's interface on SIM time (``--mpc-sync lockstep``).

    `sleep(s)` returns once ``/sim/time`` has advanced by `s` since the call
    (polling a small rclpy node's subscription), and raises SimClockTimeout when
    ``s / min_rtf + 5`` wall seconds pass first (the sim slower than the
    `min_rtf` floor, or gone). `now` and `epoch` stay the wall clocks: the
    marks' offsets and the recorder's axis. `poll` / `wall` are the test seams:
    ``poll(timeout_s)`` returns the latest sim time (None before the first
    message).
    """

    def __init__(
        self,
        topic: str = SIM_TIME_TOPIC,
        poll=None,
        wall=time.monotonic,
        min_rtf: float = 0.1,
    ) -> None:
        self._topic = topic
        self._min_rtf = min_rtf
        self._wall = wall
        self._latest: float | None = None
        self._node = None
        self._poll = poll if poll is not None else self._ros_poll

    def _ros_poll(self, timeout_s: float) -> float | None:
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import Float64

        if self._node is None:
            if not rclpy.ok():
                rclpy.init()
            self._node = rclpy.create_node("run_arms_sim_clock")
            self._node.create_subscription(
                Float64,
                self._topic,
                lambda m: setattr(self, "_latest", float(m.data)),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
            )
        rclpy.spin_once(self._node, timeout_sec=timeout_s)
        return self._latest

    def sleep(self, seconds: float) -> None:
        bound = seconds / self._min_rtf + 5.0
        deadline = self._wall() + bound
        # Elapsed = the sum of the forward steps: a /sim/reset (the reentry arm)
        # sets the sim time back to 0 and must not stall the sleep.
        elapsed = 0.0
        prev = None
        while True:
            latest = self._poll(0.05)
            if latest is not None:
                if prev is not None and latest > prev:
                    elapsed += latest - prev
                prev = latest
                if elapsed >= seconds:
                    return
            if self._wall() > deadline:
                raise SimClockTimeout(
                    f"{self._topic} advanced {elapsed:.3f} s of "
                    f"the {seconds:.3f} s asked within {bound:.1f} wall s (the sim below the "
                    f"--min-rtf floor {self._min_rtf}, or not running?)"
                )

    def now(self) -> float:
        return time.monotonic()

    def epoch(self) -> float:
        return time.time()

    def close(self) -> None:
        if self._node is not None:
            self._node.destroy_node()
            self._node = None


def _switch_loco(args: argparse.Namespace) -> tuple[bool, dict, str]:
    ok, reply, active = switch_controller(LOCO)
    return (
        ok,
        {"active_controller": active, "reply": reply},
        "the switch to the locomotion controller failed",
    )


def stand_goal(
    runtime_yaml: Path, joint_controller: str, group: str
) -> tuple[list[str], list[float]]:
    """The joint controller's stand pose: its ``estop.arm_safe_position`` (the
    stand keyframe's joints), named by the profile's ``devices.<group>`` roster.

    Both files are the profile's own, found from the runtime fragment's place
    (``config/<profile>/controllers/locomotion/runtime.yaml``).
    """
    return stand_pose(runtime_yaml.resolve().parents[2], joint_controller, group)


def _stand_goal(args: argparse.Namespace) -> tuple[bool, dict, str]:
    names, pose = stand_goal(args.runtime_yaml, args.joint_controller, args.body_group)
    topic = f"/{args.joint_controller}/{args.body_group}/joint_goal"
    msg = (
        "{goal_type: joint, joint_names: ["
        + ", ".join(names)
        + "], joint_target: ["
        + ", ".join(repr(x) for x in pose)
        + "]}"
    )
    # -w 1: the active joint controller owns the topic; wait for it, then once.
    r = sh(["ros2", "topic", "pub", "--once", "-w", "1", topic, "rtc_msgs/msg/RobotTarget", msg])
    return r.returncode == 0, {"topic": topic}, f"the stand goal was not published on {topic}"


def _sim_reset(args: argparse.Namespace) -> tuple[bool, dict, str]:
    out = service_call("/sim/reset", "std_srvs/srv/Trigger", "{}")
    return (
        "success=True" in out,
        {"reply": out.strip()[-200:]},
        "/sim/reset did not report success",
    )


def _trigger_estop(args: argparse.Namespace) -> tuple[bool, dict, str]:
    ok, reply = trigger_estop()
    return ok, {"reply": reply}, "trigger_estop did not report success"


def _clear_estop(args: argparse.Namespace) -> tuple[bool, dict, str]:
    ok, reply = clear_estop(OPERATOR_ESTOP_REASON)
    switched = post_clear_switch_ok(reply, args.joint_controller_class)
    active = active_controller()
    fields = {"post_clear_switch_ok": switched, "active_controller": active, "reply": reply}
    if not ok:
        return False, fields, "clear_estop did not report ok"
    if not switched:
        return False, fields, "the clear's reply does not report the post-clear switch as ok"
    if active != args.joint_controller:
        return False, fields, f"after the clear the active controller is {active!r}"
    return True, fields, ""


def stop_group(proc: subprocess.Popen | None, timeout: float = 60.0) -> int | None:
    """SIGINT to the process's group, then SIGKILL after `timeout`; its exit code."""
    if proc is None:
        return None
    if proc.poll() is None:
        with contextlib.suppress(ProcessLookupError):
            os.killpg(proc.pid, signal.SIGINT)
    try:
        return proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        with contextlib.suppress(ProcessLookupError):
            os.killpg(proc.pid, signal.SIGKILL)
        return proc.wait()


def read_events(path: Path) -> list[dict]:
    """The JSON lines of a command script's log (anything else is skipped)."""
    out = []
    if path.is_file():
        for line in path.read_text().splitlines():
            try:
                out.append(json.loads(line))
            except ValueError:
                continue
    return out


def push_arguments(args: argparse.Namespace) -> list[str]:
    """The command script's push arguments (``--push``); none without a push."""
    push = getattr(args, "push", None)  # absent on a caller that never parsed --push
    if push is None:
        return []
    return ["--push", *(str(x) for x in push), "--push-body", args.push_body]


def friction_overlay(mu: float, sim_node: str) -> dict:
    """A params overlay setting the scene's sliding friction to `mu` for every contact.

    The simulator's contact override replaces each contact's parameters with
    one set; the others are written at the simulator's defaults (MuJoCo's own),
    so on a scene that does not set them only the sliding friction changes.
    """
    return {
        sim_node: {
            "ros__parameters": {
                "solver": {
                    "contact_override": {
                        "enable": True,
                        "o_friction": [float(mu), float(mu), 0.005, 0.0001, 0.0001],
                    }
                }
            }
        }
    }


def arm_overlays(
    arms: list[str], given: list[str], friction: float | None, merge_dir: Path, profile: str,
    sim_node: str = "mujoco_simulator",
) -> dict[str, str]:  # fmt: skip
    """{arm: its one overlay} from the ``--overlay ARM=…`` list and ``--friction``.

    An arm named once keeps that value as given. An arm with several pieces
    (named more than once, or once plus the friction piece) gets them merged
    into ``<merge_dir>/<arm>.yaml`` — a launch takes one overlay.
    """
    pieces: dict[str, list[str]] = {}
    for item in given:
        arm, _, value = item.partition("=")
        if not value:
            raise ValueError(f"--overlay {item}: expected ARM=NAME-or-PATH")
        pieces.setdefault(arm, []).append(value)
    if friction is not None:
        if not (friction > 0.0):
            raise ValueError(f"--friction must be > 0, got {friction}")
        merge_dir.mkdir(parents=True, exist_ok=True)
        path = merge_dir / "friction.yaml"
        path.write_text(yaml.safe_dump(friction_overlay(friction, sim_node)))
        for arm in arms:
            pieces.setdefault(arm, []).append(str(path))
    out: dict[str, str] = {}
    for arm, values in pieces.items():
        if len(values) == 1:
            out[arm] = values[0]
            continue
        from integrated_bringup.sim_overlay import resolve_sim_overlay

        merged = merge_dir / f"{arm}.yaml"
        try:
            merge_overlay_files([Path(resolve_sim_overlay(v, profile)) for v in values], merged)
        except (WeightOverlayError, RuntimeError) as e:
            raise ValueError(f"--overlay {arm}: {e}") from e
        out[arm] = str(merged)
    return out


# Where a terrain's compiled surface is read against its spec [m]: a lattice
# over the ground a run covers, off the round numbers a spec's edges sit on.
TERRAIN_CHECK_POINTS = [(-1.0 + 0.371 * i, -1.5 + 0.293 * j) for i in range(25) for j in range(11)]
TERRAIN_HEIGHT_TOL_M = 1e-9


def find_key(node, key: str):
    """The first value of `key` in a parameter tree; None when it has none."""
    if isinstance(node, dict):
        if key in node:
            return node[key]
        for value in node.values():
            found = find_key(value, key)
            if found is not None:
                return found
    return None


def terrain_model(
    spec: str,
    floor: str,
    source: Path,
    out_dir: Path,
    joints: dict[str, dict[str, float]] | None = None,
) -> dict:
    """The terrain's copy of the plant `source` under `out_dir`, checked as compiled.

    A flat terrain's copy must compile to the source's own model (the baseline
    is the shipped plant, not a look-alike) — with `joints`, to it but for
    those joints' compiled friction / damping, which must be the values asked
    for; any other must have its surface where the spec says. Returns the run's
    record of it (``model`` = the copy).
    """
    terrain = terrain_mjcf.parse_spec(spec)
    out_dir.mkdir(parents=True, exist_ok=True)
    model = out_dir / "terrain.xml"
    record = {
        **terrain_mjcf.generate(source, model, terrain, floor, joints),
        "model": str(model),
        "source": str(source),
        "source_sha256": file_sha256(source),
        "flat": terrain.is_flat,
    }
    if joints:
        allowed = {terrain_mjcf.JOINT_FIELDS[k] for v in joints.values() for k in v}
        record["compiled_joint_error"] = terrain_mjcf.compiled_joint_error(model, joints)
        if not record["compiled_joint_error"] <= TERRAIN_HEIGHT_TOL_M:
            raise ValueError(
                f"--terrain-joints: the compiled joints are {record['compiled_joint_error']} "
                "off the values asked for"
            )
    else:
        allowed = set()
    if terrain.is_flat:
        record["compiled_differences"] = terrain_mjcf.compiled_differences(source, model)
        if set(record["compiled_differences"]) - allowed:
            raise ValueError(
                f"--terrain {spec}: the flat copy does not compile to its source "
                f"({', '.join(record['compiled_differences'])})"
            )
    else:
        record["compiled_height_error"] = terrain_mjcf.compiled_height_error(
            model, source, terrain, TERRAIN_CHECK_POINTS, floor
        )
        if not record["compiled_height_error"] <= TERRAIN_HEIGHT_TOL_M:
            raise ValueError(
                f"--terrain {spec}: the compiled surface is {record['compiled_height_error']} m "
                "off the spec"
            )
    return record


def terrain_overlays(
    arms: list[str],
    mpc_layout: bool,
    overlays: dict[str, str],
    model: Path,
    merge_dir: Path,
    profile: str,
    sim_node: str = "mujoco_simulator",
) -> dict[str, str]:
    """`overlays` with the terrain's plant on every arm (``--terrain``).

    The plant is one overlay piece (the simulator's ``model_path``); an arm
    that already runs with an overlay — its own default included — gets the
    two merged into ``<merge_dir>/<arm>_terrain.yaml``.
    """
    merge_dir.mkdir(parents=True, exist_ok=True)
    piece = merge_dir / "terrain.yaml"
    piece.write_text(yaml.safe_dump({sim_node: {"ros__parameters": {"model_path": str(model)}}}))
    out = dict(overlays)
    for arm in arms:
        own = overlays.get(arm, default_overlay(arm, mpc_layout))
        if own is None:
            out[arm] = str(piece)
            continue
        from integrated_bringup.sim_overlay import resolve_sim_overlay

        merged = merge_dir / f"{arm}_terrain.yaml"
        try:
            merge_overlay_files([Path(resolve_sim_overlay(own, profile)), piece], merged)
        except (WeightOverlayError, RuntimeError) as e:
            raise ValueError(f"--terrain: arm {arm}: {e}") from e
        out[arm] = str(merged)
    return out


def terrain_loaded(record: dict, launch_log: str) -> bool:
    """Whether the plant the simulator loaded is the terrain's copy."""
    loaded = PLANT_LINE.search(launch_log)
    return loaded is not None and Path(loaded.group(1)) == Path(record["model"])


def cmd_start_s(args: argparse.Namespace) -> float | None:
    """The run's command start [s since the controller's activation]; None = at once."""
    t0 = getattr(args, "cmd_start", None)  # absent on a caller that never parsed it
    if t0 is None:
        return None
    return t0 + getattr(args, "run_k", 0) * getattr(args, "cmd_start_step", 0.0)


def halton(i: int, base: int) -> float:
    """The i-th element (i ≥ 1) of the van der Corput sequence in `base`, in (0, 1)."""
    f, x = 1.0, 0.0
    while i > 0:
        f /= base
        x += f * (i % base)
        i //= base
    return x


def cell_command(args: argparse.Namespace) -> dict | None:
    """The run's command cell (module docstring): ``scale`` and ``yaw_delay_s``
    from run number k's Halton point (bases 2 and 3, element k + 1) over the
    ``--cell-scale`` / ``--cell-yaw-delay`` ranges; None without either option."""
    scale_range = getattr(args, "cell_scale", None)
    delay_range = getattr(args, "cell_yaw_delay", None)
    if scale_range is None and delay_range is None:
        return None
    i = getattr(args, "run_k", 0) + 1

    def at(rng, u: float, nominal: float) -> float:
        return nominal if rng is None else rng[0] + u * (rng[1] - rng[0])

    return {
        "scale": at(scale_range, halton(i, 2), 1.0),
        "yaw_delay_s": at(delay_range, halton(i, 3), 0.0),
    }


def cell_arguments(args: argparse.Namespace) -> list[str]:
    """The command script's cell arguments (``--cmd-start``, the command cell);
    none without either."""
    out: list[str] = []
    start = cmd_start_s(args)
    if start is not None:
        out += [
            "--publish",
            "sim",
            "--start-at",
            repr(start),
            "--tick-topic",
            args.status_topic,
            "--control-rate",
            repr(args.control_rate),
        ]
    cell = cell_command(args)
    if cell is not None:
        out += ["--scale", repr(cell["scale"]), "--yaw-delay", repr(cell["yaw_delay_s"])]
    return out


def _twist_start(args: argparse.Namespace) -> tuple[bool, dict, str]:
    """Start the command script; ok once it reports its start (the subscriber
    matched and, in a cell, the controller reached the start)."""
    log_path = args.run_out / "twist.log"
    with open(log_path, "w") as log:
        args.twist_proc = subprocess.Popen(
            [
                sys.executable,
                str(TWIST_SCRIPT),
                "--topic",
                args.cmd_topic,
                *(
                    ["--clock", "sim"]
                    if getattr(args, "mpc_sync", None) == "lockstep"
                    else ["--rtf", str(args.rtf or 1.0)]
                ),
                *cell_arguments(args),
                "--script",
                args.script,
                *push_arguments(args),
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
    # A cell's start is sim seconds away: its wall bound is the sim's floor.
    wait_s = (cmd_start_s(args) or 0.0) / getattr(args, "min_rtf", 1.0)
    end = time.monotonic() + TWIST_START_TIMEOUT_S + wait_s
    while time.monotonic() < end:
        exited = args.twist_proc.poll() is not None  # before the read: its last line counts
        started = [e for e in read_events(log_path) if e.get("event") == "start"]
        if started:
            return True, {"script_wall": started[0].get("wall")}, ""
        if exited:
            break
        time.sleep(0.05)
    return False, {"rc": args.twist_proc.poll()}, "the command script did not start"


def _twist_end(args: argparse.Namespace) -> tuple[bool, dict, str]:
    """The script's own end (its last sleep and the rest commands)."""
    try:
        rc = args.twist_proc.wait(timeout=60.0)
    except subprocess.TimeoutExpired:
        rc = stop_group(args.twist_proc)
    args.twist_proc = None
    return rc == 0, {"rc": rc}, "the command script did not end cleanly"


def _twist_stop(args: argparse.Namespace) -> tuple[bool, dict, str]:
    """Stop the script now (it rests on the way out)."""
    rc = stop_group(args.twist_proc)
    args.twist_proc = None
    return rc is not None, {"rc": rc}, "the command script was not running"


def walk_until_stop_window(args: argparse.Namespace) -> float:
    """The script's length before its last ``--stop-window`` s [s, sim]."""
    return wm.script_length(wm.COMMAND_SCRIPTS[args.script]) - args.stop_window


# The event scripts (module docstring), one step per entry: ("sleep", its
# length), ("window", its name[, its length] — `--duration` long without one,
# marked at both ends), ("optional_window", its name, its length — a window
# only when that length is > 0, else no step and no marks), ("call", its mark
# name, the action). A length is the
# argument holding it or a function of the arguments. An action returns
# (ok, the fields its mark carries, what failed). The recorder's length is
# derived from the same table (script_duration).
SCRIPTS = {
    "reentry": (
        ("window", "window_a"),
        ("call", "trigger_estop", _trigger_estop),
        ("sleep", "hold"),
        ("call", "clear_estop", _clear_estop),
        ("call", "stand_goal", _stand_goal),
        ("sleep", "upright_wait"),
        ("call", "sim_reset", _sim_reset),
        ("sleep", "settle"),
        ("call", "switch_loco", _switch_loco),
        ("sleep", "lead"),
        ("window", "window_b"),
    ),
    "estop": (
        ("sleep", "hold_lead"),
        ("call", "trigger_estop", _trigger_estop),
        ("sleep", "hold"),
        ("call", "clear_estop", _clear_estop),
        ("sleep", "settle"),
        ("call", "switch_loco", _switch_loco),
        ("sleep", "lead"),
        ("window", "window"),
    ),
    "walk": (
        ("call", "twist_start", _twist_start),
        ("sleep", walk_until_stop_window),
        ("window", "stop", "stop_window"),
        ("call", "twist_end", _twist_end),
        ("optional_window", "stop_hold", "stop_hold"),
    ),
    "walk_estop": (
        ("call", "twist_start", _twist_start),
        ("sleep", "estop_at"),
        ("call", "trigger_estop", _trigger_estop),
        ("window", "hold", "hold"),
        ("call", "twist_stop", _twist_stop),
    ),
}


def step_length(args: argparse.Namespace, length) -> float:
    """A step's length [s, sim]: the argument it names, or the function of the arguments."""
    return length(args) if callable(length) else getattr(args, length)


def window_length(args: argparse.Namespace, step: tuple) -> float:
    """A window step's length [s, sim]: its own, or `--duration`."""
    return step_length(args, step[2]) if len(step) > 2 else args.duration


def run_events(arm: str, args: argparse.Namespace, note: dict, clock, t0: float) -> bool:
    """The arm's event script (SCRIPTS) with the recorder already running.

    Every call and every window end appends a mark to note["events"] — its
    name, the wall offset from `t0` (the recorder's start) and the wall-clock
    stamp (`sim_stamp`, the recorder CSV's time axis); a call whose reply is
    not the expected one stops the script with note["error"]. The windows'
    marks bound the judged intervals.
    """
    lockstep = getattr(args, "mpc_sync", None) == "lockstep"
    wall = 1.0 / args.rtf if args.rtf and not lockstep else 1.0
    events: list[dict] = note.setdefault("events", [])

    def mark(name: str, **fields) -> None:
        events.append(
            {"name": name, "wall_s": clock.now() - t0, "sim_stamp": clock.epoch(), **fields}
        )

    for step in SCRIPTS[arm]:
        if step[0] == "sleep":
            clock.sleep(step_length(args, step[1]) * wall)
        elif step[0] == "optional_window" and not window_length(args, step) > 0.0:
            continue
        elif step[0] in ("window", "optional_window"):
            mark(f"{step[1]}_start")
            clock.sleep(window_length(args, step) * wall)
            mark(f"{step[1]}_end")
        else:
            ok, fields, what = step[2](args)
            mark(step[1], ok=ok, **fields)
            if not ok:
                note["error"] = what
                return False
    return True


def script_duration(arm: str, args: argparse.Namespace) -> float:
    """The event script's length [s, sim]: its sleeps and windows (SCRIPTS)."""
    total = 0.0
    for step in SCRIPTS[arm]:
        if step[0] == "sleep":
            total += step_length(args, step[1])
        elif step[0] in ("window", "optional_window"):
            total += window_length(args, step)
    return total


def window_metrics(
    csv_path: Path, events: list[dict], z_ref: float, fall: fc.FallCriterion | None = None
) -> dict:
    """stance_metrics over the CSV between each window's start and end marks."""
    if not csv_path.is_file():
        return {}
    samples = sm.read_csv(csv_path)
    marks = {e["name"]: e.get("sim_stamp") for e in events}
    # A fall is counted over the support surface, from the recording's start.
    support_ref = sm.support_reference(samples, 5.0)
    out: dict = {}
    for name in sorted({n[: -len("_start")] for n in marks if n.endswith("_start")}):
        t_start, t_end = marks.get(f"{name}_start"), marks.get(f"{name}_end")
        if t_start is None or t_end is None:
            out[name] = {"error": "a window mark has no sim stamp"}
            continue
        inside = [s for s in samples if t_start <= s.t <= t_end]
        try:
            m = sm.compute(
                inside,
                settle_s=0.0,
                force_threshold_n=5.0,
                z_ref=z_ref,
                fall=fall,
                support_ref=support_ref,
            )
        except ValueError as e:
            out[name] = {"error": str(e)}
            continue
        out[name] = {"t_start": t_start, "t_end": t_end, **asdict(m)}
    return out


def solver_threads(launch_log: Path) -> int | None:
    """The thread count the MPC thread started with, from the controller's log line."""
    found = re.findall(r"MPC thread started: .*?(\d+) solver thread\(s\)", launch_log.read_text())
    return int(found[-1]) if found else None


def newest_session(root: Path, after: float) -> Path | None:
    """The session a run wrote: the one holding the newest CSV written after `after`.

    Session folders are named to the second (to the minute before #1156), so two runs
    share one only within a second or under one ``RTC_SESSION_DIR``, and the folder's
    own mtime does not move when a file inside it is rewritten.
    """
    if not root.is_dir():
        return None
    best, best_t = None, after
    for d in root.iterdir():
        if not d.is_dir():
            continue
        for f in d.rglob("*.csv"):
            t = f.stat().st_mtime
            if t >= best_t:
                best, best_t = d, t
    return best


# ── provenance ────────────────────────────────────────────────────────────

REPO = Path(__file__).resolve().parents[3]
CONFIG_SOURCE = Path(__file__).resolve().parents[2] / "config"
PLANT_LINE = re.compile(r"\[MuJoCoSimulator\] Loaded '([^']+)'")


def file_sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def tree_sha256(root: Path, files: list[Path]) -> str | None:
    """One hash of `files` (paths relative to `root`) read under `root`; None if one is missing."""
    digest = hashlib.sha256()
    for rel in files:
        path = root / rel
        if not path.is_file():
            return None
        digest.update(str(rel).encode() + b"\0" + path.read_bytes() + b"\0")
    return digest.hexdigest()


def config_hashes(profile: str, installed_root: Path, source_root: Path = CONFIG_SOURCE) -> dict:
    """The profile's configuration as the launch read it against the checkout's.

    The launch reads the installed copy, and parts of an install tree are
    copies made at build time rather than links: a build older than the
    checkout runs other values than the ones the commit names. The file list is
    the checkout's, so a file an older build left behind does not count.
    """
    source = source_root / profile
    files = sorted(p.relative_to(source) for p in source.rglob("*") if p.is_file())
    return {
        "profile": profile,
        "files": len(files),
        "source_sha256": tree_sha256(source, files),
        "installed_sha256": tree_sha256(installed_root / profile, files),
    }


def overlay_record(launch_args: list[str], profile: str) -> dict | None:
    """The run's overlay file: its path, hash and the generator's note beside it, if any.

    The note is ``<overlay>.meta.json`` (what the overlay was generated from —
    the search parameters of a tuning candidate).
    """
    values = [a.split(":=", 1)[1] for a in launch_args if a.startswith("sim_overlay:=")]
    if not values:
        return None
    from integrated_bringup.sim_overlay import resolve_sim_overlay

    path = Path(resolve_sim_overlay(values[-1], profile))
    record: dict = {"path": str(path), "sha256": file_sha256(path)}
    meta = path.with_suffix(".meta.json")
    if meta.is_file():
        record["meta"] = json.loads(meta.read_text())
    return record


def find_urdf(node) -> dict | None:
    """The first ``urdf: {package, path}`` mapping of a parameter tree."""
    if isinstance(node, dict):
        urdf = node.get("urdf")
        if isinstance(urdf, dict) and "package" in urdf and "path" in urdf:
            return urdf
        for value in node.values():
            found = find_urdf(value)
            if found is not None:
                return found
    return None


def plant_path(loaded: str) -> Path:
    """The file the simulator's plant line names: a package:// URI resolved to its share directory
    (Path would collapse the scheme's "//"), anything else as it is."""
    if loaded.startswith("package://"):
        from ament_index_python.packages import get_package_share_directory

        package, _, rel = loaded[len("package://") :].partition("/")
        return Path(get_package_share_directory(package)) / rel
    return Path(loaded)


def model_record(base_yaml: Path, launch_log: str) -> dict:
    """The controller's URDF against the plant the simulator loaded (model_match)."""
    from ament_index_python.packages import get_package_share_directory

    loaded = PLANT_LINE.search(launch_log)
    urdf = find_urdf(yaml.safe_load(base_yaml.read_text()))
    if loaded is None or urdf is None:
        return {"error": "no plant line in the launch log" if loaded is None else "no urdf"}
    urdf_path = Path(get_package_share_directory(urdf["package"])) / urdf["path"]
    plant = loaded.group(1)
    try:
        plant = plant_path(plant)
        match = model_match(urdf_path, plant, urdf.get("root_joint_type") == "floating")
    except Exception as exc:  # an unverified model is recorded as such, never as a match
        return {
            "urdf": str(urdf_path),
            "plant": str(plant),
            "error": f"{type(exc).__name__}: {exc}",
        }
    return {
        "urdf": str(urdf_path),
        "plant": str(plant),
        "plant_sha256": file_sha256(plant),
        **match,
    }


def git_state(repo: Path = REPO) -> dict:
    """The checkout's commit and whether anything tracked or unignored differs from it."""

    def git(*cmd: str) -> str | None:
        r = subprocess.run(["git", "-C", str(repo), *cmd], capture_output=True, text=True)
        return r.stdout.strip() if r.returncode == 0 else None

    status = git("status", "--porcelain")
    return {"commit": git("rev-parse", "HEAD"), "dirty": None if status is None else bool(status)}


def provenance(profile: str, launch_args: list[str], launch_log: str) -> dict:
    """What a judge needs to tell this run's build, configuration and plant from another's."""
    from ament_index_python.packages import get_package_share_directory

    installed = Path(get_package_share_directory("integrated_bringup")) / "config"
    return {
        **git_state(),
        "config": config_hashes(profile, installed),
        "overlay": overlay_record(launch_args, profile),
        "model_match": model_record(installed / profile / "_base.yaml", launch_log),
    }


def run_once(arm: str, k: int, args: argparse.Namespace) -> dict:
    out = args.out / f"{arm}_{k}"
    out.mkdir(parents=True, exist_ok=True)
    args.run_k = k
    extra = (
        launch_args(arm, args.mpc_layout, args.overlay, args.mpc_threads, args.mpc_sync)
        + args.launch_arg
    )
    lockstep = args.mpc_sync == "lockstep"
    fall = fc.from_args(args)
    wall = 1.0
    if args.rtf:
        extra.append(f"max_rtf:={args.rtf}")
        wall = 1.0 if lockstep else 1.0 / args.rtf  # lock-step: sim seconds (SimClock)
    # The run's own settings the judge (walk_gate.py) reads back.
    note: dict = {
        "arm": arm,
        "k": k,
        "launch_args": extra,
        "rtf": args.rtf,
        "z_ref": args.z_ref,
        "stop_window": args.stop_window,
        "stop_hold": args.stop_hold,
        "fall_criterion": fall.to_record(),
        "source": args.source,
        "script": args.script,
        "cmd_start_s": cmd_start_s(args) if arm in WALK_ARMS else None,
        # The command cell (walk_metrics.walk_cell) the judges read the run on.
        "cell": cell_command(args) if arm in WALK_ARMS else None,
        # The disturbances the run was given (None = none), for the judge.
        "scenario": {
            "push": None
            if args.push is None
            else dict(
                zip(("t_s", "duration_s", "fx", "fy", "fz"), args.push, strict=True),
                body=args.push_body,
                point=[0.0, 0.0, 0.0],
            ),
            "friction": args.friction,
        },
    }
    if args.mpc_sync is not None:
        note["mpc_sync"] = args.mpc_sync
    terrain = getattr(args, "terrain_record", None)  # absent on a caller that never parsed it
    if terrain is not None:
        note["terrain"] = dict(terrain)
    args.run_out = out
    args.twist_proc = None
    clock = None
    t_start = time.time()
    with open(out / "launch.log", "w") as log:
        launch = subprocess.Popen(
            ["ros2", "launch", "integrated_bringup", args.launch, "enable_viewer:=false", *extra],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            if not wait_topic(args.sensor_topic, 90.0):
                note["error"] = "no sensor topic"
                return note
            if lockstep:
                clock = SimClock(min_rtf=args.min_rtf)
            sleep = clock.sleep if clock is not None else time.sleep
            sleep(args.settle * wall)
            note["switch_ok"] = switch_step(arm, args, note)
            if not note["switch_ok"]:
                note["error"] = "switch step failed"
                return note
            sleep(args.lead * wall)
            event_arm = arm in EVENT_ARMS
            record_s = (
                script_duration(arm, args) + RECORDER_MARGIN_S if event_arm else args.duration
            ) * wall
            recorder_cmd = [
                "ros2",
                "run",
                "rtc_tools",
                "run_stance_metrics",
                "--sensor-topic",
                args.sensor_topic,
                "--pos",
                "pelvis_pos",
                "--quat",
                "pelvis_quat",
                "--foot-pos",
                "left_sole_pos",
                "right_sole_pos",
                "--contact",
                "left_sole_contact",
                "right_sole_contact",
                "--contact-sign",
                "-1",
                "--duration",
                str(record_s),
                "--settle",
                "0",
                "--z-ref",
                str(args.z_ref),
                *fall.to_args(),
                "--start-now",
                "--csv",
                str(out / "stance.csv"),
                "--json",
                str(out / "stance.json"),
            ]
            if lockstep:  # the recorder counts sim seconds and adds the sim_t column
                recorder_cmd += [
                    "--sim-time-topic",
                    SIM_TIME_TOPIC,
                    "--min-rtf",
                    str(args.min_rtf),
                ]
            if event_arm:
                # The recorder in the background for the whole script; the
                # script's marks window the CSV afterwards.
                with open(out / "recorder.log", "w") as rec_log:
                    # Its own session: `ros2 run` does not pass SIGINT on —
                    # the group gets it, and the recorder writes its CSV and
                    # JSON on that interrupt.
                    recorder = subprocess.Popen(
                        recorder_cmd,
                        stdout=rec_log,
                        stderr=subprocess.STDOUT,
                        start_new_session=True,
                    )
                    try:
                        t0 = time.monotonic()
                        note["events_ok"] = run_events(
                            arm, args, note, clock if clock is not None else WallClock(), t0
                        )
                        sleep(RECORDER_GRACE_S * wall)
                    finally:
                        # The script first (it rests the command), then the recorder —
                        # the recorder whatever stopping the script raised.
                        try:
                            if args.twist_proc is not None:
                                note["twist_rc"] = stop_group(args.twist_proc)
                                args.twist_proc = None
                        finally:
                            note["recorder_rc"] = stop_group(recorder)
                if arm in WALK_ARMS:
                    note["twist_events"] = read_events(out / "twist.log")
                note["windows"] = window_metrics(
                    out / "stance.csv", note["events"], args.z_ref, fall
                )
            else:
                rec = sh(
                    recorder_cmd,
                    timeout=(
                        args.duration / args.min_rtf + 60
                        if lockstep
                        else args.duration * 4 * wall + 60
                    ),
                )
                note["recorder_rc"] = rec.returncode
                (out / "recorder.log").write_text(rec.stdout + rec.stderr)
            note["active_controller_end"] = active_controller()
        finally:
            if clock is not None:
                clock.close()
            stop_group(launch, timeout=20.0)
            session = newest_session(args.logging_root, t_start)
            if session is not None:
                # Only this run's files: a folder shared with an earlier run keeps its too.
                for f in session.rglob("*"):
                    if f.is_file() and f.stat().st_mtime >= t_start:
                        dst = out / "session" / f.relative_to(session)
                        dst.parent.mkdir(parents=True, exist_ok=True)
                        shutil.copy2(f, dst)
                note["session"] = session.name
            # What the controller ran, beside what the tool asked for.
            note["solver_threads"] = solver_threads(out / "launch.log")
            try:
                note["provenance"] = provenance(
                    args.profile, extra, (out / "launch.log").read_text(errors="replace")
                )
            except Exception as exc:  # the run's data is kept; the judge refuses it
                note["provenance_error"] = f"{type(exc).__name__}: {exc}"
            if terrain is not None:
                # A run on another plant than its terrain's is not that terrain's run.
                note["terrain"]["loaded"] = terrain_loaded(
                    terrain, (out / "launch.log").read_text(errors="replace")
                )
                if not note["terrain"]["loaded"]:
                    note["error"] = "the simulator did not load the terrain's model"
            (out / "run.json").write_text(json.dumps(note, indent=2) + "\n")
    return note


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--out", type=Path, required=True)
    p.add_argument(
        "--arms",
        nargs="+",
        default=["servo", "loco", "lowpd"],
        choices=ARMS,
    )
    p.add_argument(
        "--mpc-layout",
        action="store_true",
        help="every arm under enable_mpc:=true; loco with sim_overlay:=mpc_off",
    )
    p.add_argument(
        "--mpc-threads",
        type=int,
        default=None,
        metavar="N",
        help="MPC solver threads, on the simulation worker profile (module docstring)",
    )
    p.add_argument(
        "--mpc-sync",
        choices=("lockstep", "free_run"),
        default="lockstep",
        help="mpc_sync:= for every arm; lockstep (default) runs the tools on /sim/time, "
        "free_run on wall x rtf (module docstring)",
    )
    p.add_argument(
        "--min-rtf",
        type=float,
        default=0.1,
        help="lockstep: the sim's real-time floor the tools wait for — a sim-second wait is "
        "bounded by seconds / this + a margin (module docstring)",
    )
    p.add_argument("-k", type=int, default=5, help="runs per arm")
    p.add_argument("--k0", type=int, default=0, help="the first run's number (module docstring)")
    p.add_argument(
        "--cmd-start",
        type=float,
        default=None,
        metavar="T0",
        help="walk arms, lockstep: start the command script T0 + k x --cmd-start-step s after "
        "the controller's activation, publishing per sim time (module docstring)",
    )
    p.add_argument(
        "--cmd-start-step", type=float, default=0.0, help="the start's step per run number [s]"
    )
    p.add_argument(
        "--cell-scale",
        type=float,
        nargs=2,
        default=None,
        metavar=("LO", "HI"),
        help="walk arms: a command cell per run, every command times a scale in [LO, HI] "
        "(module docstring)",
    )
    p.add_argument(
        "--cell-yaw-delay",
        type=float,
        nargs=2,
        default=None,
        metavar=("LO", "HI"),
        help="walk arms: a command cell per run, the yaw step delayed by [LO, HI] s "
        "(module docstring)",
    )
    p.add_argument(
        "--status-topic",
        default="/locomotion_controller/g1/locomotion_status",
        help="--cmd-start: the controller's status topic (its tick count)",
    )
    p.add_argument(
        "--control-rate", type=float, default=500.0, help="--cmd-start: controller ticks per s"
    )
    p.add_argument("--launch", default="sim_g1_loco.launch.py")
    p.add_argument(
        "--profile",
        help="the launch's config profile (config/<profile>); default: from --launch "
        "(sim_<profile>.launch.py)",
    )
    p.add_argument(
        "--runtime-yaml",
        type=Path,
        required=True,
        help="the locomotion controller's runtime fragment (its PD gains)",
    )
    p.add_argument(
        "--overlay",
        action="append",
        default=[],
        metavar="ARM=OVERLAY",
        help="the arm's sim_overlay (a shipped name or a path), replacing its own; "
        "repeat it for one arm to merge several into one file",
    )
    p.add_argument(
        "--push",
        type=float,
        nargs=5,
        metavar=("T", "DUR", "FX", "FY", "FZ"),
        help="walk arms: one push at T sim seconds into the command script, for DUR sim "
        "seconds, a world-axis force [N] at the origin of --push-body",
    )
    p.add_argument("--push-body", help="the simulated body --push acts on (as the scene names it)")
    p.add_argument(
        "--friction",
        type=float,
        help="the scene's sliding friction for every contact (the simulator's contact "
        "override, merged into each arm's overlay)",
    )
    p.add_argument(
        "--terrain",
        metavar="SPEC",
        help="every arm on a copy of the profile's plant with this floor "
        "(rtc_tools terrain_mjcf: flat | tilt:… | step:… | grid:…), written under --out",
    )
    p.add_argument(
        "--terrain-floor",
        default="floor",
        help="--terrain: the name of the plant's floor plane geom",
    )
    p.add_argument(
        "--terrain-joints",
        type=Path,
        metavar="FILE",
        help="--terrain: YAML {joint: {frictionloss: F, damping: D}} set on the copy's "
        "joints (absolute values; rtc_tools terrain_mjcf joints)",
    )
    p.add_argument(
        "--launch-arg",
        action="append",
        default=[],
        metavar="NAME:=VALUE",
        help="passed to every launch (e.g. max_log_sessions:=200 while sessions are collected)",
    )
    p.add_argument("--joint-node", default="/demo_joint_controller/demo_joint_controller")
    p.add_argument(
        "--joint-controller",
        default="demo_joint_controller",
        help="the joint controller's config key (the switch service, active_controller_name)",
    )
    p.add_argument(
        "--joint-controller-class",
        default="DemoJointController",
        help="its class name, as the clear's reply names the post-clear switch target",
    )
    p.add_argument(
        "--hold-lead", type=float, default=2.0, help="estop: recording before the stop [s]"
    )
    p.add_argument(
        "--hold", type=float, default=10.0, help="estop / reentry: time under the hold [s]"
    )
    p.add_argument(
        "--upright-wait",
        type=float,
        default=4.0,
        help="reentry: the joint controller's time to reach the stand goal before /sim/reset [s]",
    )
    p.add_argument(
        "--body-group", default="g1", help="reentry: the body device group (its roster)"
    )
    p.add_argument(
        "--cmd-topic",
        default="/locomotion_controller/g1/cmd_vel",
        help="walk arms: the controller's Twist topic",
    )
    p.add_argument(
        "--stop-window",
        type=float,
        default=3.0,
        help="walk: the judged stand at the script's end, its last seconds [s, sim]",
    )
    p.add_argument(
        "--stop-hold",
        type=float,
        default=0.0,
        help="walk: keep recording this long after the command script has ended, the "
        "robot standing on the controller's zeroed stale command (a stop_hold window; "
        "0 = none) [s, sim]",
    )
    p.add_argument(
        "--estop-at",
        type=float,
        default=8.0,
        help="walk_estop: the stop's time into the command script [s, sim]",
    )
    p.add_argument("--sensor-topic", default="/g1/sim_sensors")
    p.add_argument("--z-ref", type=float, default=0.764431)
    fc.add_arguments(p)
    p.add_argument("--settle", type=float, default=2.0)
    p.add_argument("--lead", type=float, default=1.0)
    p.add_argument("--duration", type=float, default=10.0)
    p.add_argument(
        "--rtf", type=float, default=None, help="max_rtf for the sim (module docstring)"
    )
    p.add_argument("--logging-root", type=Path, required=True)
    p.add_argument(
        "--script",
        choices=sorted(wm.COMMAND_SCRIPTS),
        default="walk",
        help="the walk arms' command script (walk_metrics.COMMAND_SCRIPTS; walk = WALK_SCRIPT)",
    )
    p.add_argument(
        "--source",
        choices=sorted(SOURCE_OVERLAYS),
        default="truth",
        help="the controller's state source, by its overlay on every arm "
        "(truth = estimator_truth, inekf = estimator_inekf)",
    )
    args = p.parse_args(argv)
    if args.profile is None:
        named = re.fullmatch(r"sim_(.+)\.launch\.py", args.launch)
        if named is None:
            p.error(f"--profile is needed: --launch {args.launch} is not sim_<profile>.launch.py")
        args.profile = named.group(1)
    # The stop window inside the script's rest; the walking stop while it walks.
    script = wm.COMMAND_SCRIPTS[args.script]
    walking_s = wm.script_length(script[:-1])
    if not 0.0 < args.stop_window <= script[-1].length_s:
        p.error(f"--stop-window must be in (0, {script[-1].length_s}] s")
    if not (math.isfinite(args.stop_hold) and args.stop_hold >= 0.0):
        p.error("--stop-hold must be finite and >= 0 s")
    if not 0.0 < args.estop_at < walking_s:
        p.error(f"--estop-at must be in (0, {walking_s}) s — inside the walking part")
    if args.k0 < 0:
        p.error("--k0 must be >= 0")
    if args.cmd_start is not None:
        if args.mpc_sync != "lockstep":
            p.error("--cmd-start needs --mpc-sync lockstep (the script follows the sim's time)")
        if not (args.cmd_start > 0.0 and args.cmd_start_step >= 0.0 and args.control_rate > 0.0):
            p.error("--cmd-start and --control-rate must be > 0, --cmd-start-step >= 0")
    if args.cell_scale is not None or args.cell_yaw_delay is not None:
        if args.script != "walk":
            p.error("--cell-scale / --cell-yaw-delay make cells of the walk script only")
        lo_s, hi_s = args.cell_scale or (1.0, 1.0)
        lo_d, hi_d = args.cell_yaw_delay or (0.0, 0.0)
        try:  # both ends must make a cell
            wm.walk_cell(lo_s, lo_d)
            wm.walk_cell(hi_s, hi_d)
        except ValueError as e:
            p.error(str(e))
        if not (lo_s <= hi_s and lo_d <= hi_d):
            p.error("--cell-scale / --cell-yaw-delay: LO must be <= HI")
    if args.mpc_threads is not None:
        check_mpc_threads(p, args.mpc_threads, args.launch)
    if args.push is not None:
        t_push, dur = args.push[0], args.push[1]
        if not args.push_body:
            p.error("--push needs --push-body")
        if not (t_push >= 0.0 and dur > 0.0 and t_push + dur <= walking_s):
            p.error(f"--push: T and T + DUR must be inside the walking part [0, {walking_s}] s")
    try:
        args.overlay = arm_overlays(
            args.arms, args.overlay, args.friction, args.out / "overlays", args.profile
        )
        args.overlay = source_overlays(
            args.arms,
            args.mpc_layout,
            args.overlay,
            args.source,
            args.out / "overlays",
            args.profile,
        )
        args.terrain_record = None
        if args.terrain_joints is not None and args.terrain is None:
            raise ValueError("--terrain-joints sets joints on --terrain's copy: give --terrain")
        if args.terrain is not None:
            terrain_mjcf.parse_spec(args.terrain)  # a spec it cannot read, before any file
            joints = (
                terrain_mjcf.load_joints(args.terrain_joints)
                if args.terrain_joints is not None
                else None
            )
            from ament_index_python.packages import get_package_share_directory

            sim_yaml = (
                Path(get_package_share_directory("integrated_bringup"))
                / "config"
                / args.profile
                / "mujoco_simulator.yaml"
            )
            source = find_key(yaml.safe_load(sim_yaml.read_text()), "model_path")
            if not source:
                raise ValueError(f"--terrain: {sim_yaml} names no model_path")
            args.terrain_record = terrain_model(
                args.terrain,
                args.terrain_floor,
                plant_path(source),
                args.out / "terrain",
                joints,
            )
            args.overlay = terrain_overlays(
                args.arms,
                args.mpc_layout,
                args.overlay,
                Path(args.terrain_record["model"]),
                args.out / "overlays",
                args.profile,
            )
    except (ValueError, OSError, ET.ParseError) as e:
        p.error(str(e))
    notes = []
    for k in range(args.k0, args.k0 + args.k):
        for arm in args.arms:
            note = run_once(arm, k, args)
            notes.append(note)
            print(json.dumps(note), flush=True)
    # A part of a batch (--k0) keeps the other parts' lists.
    name = "runs.json" if args.k0 == 0 else f"runs_k{args.k0}.json"
    (args.out / name).write_text(json.dumps(notes, indent=2) + "\n")
    return (
        0
        if all(
            n.get("recorder_rc") == 0
            and n.get("events_ok", True)
            and (n.get("terrain") or {}).get("loaded", True)
            for n in notes
        )
        else 1
    )


if __name__ == "__main__":
    sys.exit(main())
