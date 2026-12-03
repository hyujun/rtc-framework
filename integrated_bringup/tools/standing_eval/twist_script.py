#!/usr/bin/env python3
"""Publish a velocity command script as geometry_msgs/Twist, then rest.

The script is one of rtc_tools.analysis.walk_metrics.COMMAND_SCRIPTS
(``--script``, default ``walk`` = WALK_SCRIPT; sim seconds). It waits for a
subscriber (the controller's), then publishes at ``--rate`` Hz on
the wall clock, the command of sim time ``wall elapsed × --rtf``, with depth 1.
``--clock sim`` takes the script's time from the simulator instead: t_sim is
the latest ``/sim/time`` (std_msgs/Float64) minus its value when the script
started — the clock of an MPC lock-step run, where the real-time factor follows
the solve and ``wall × rtf`` is wrong (``--rtf`` is then ignored). The segment
lookup, the push edges and the script's length all use that t_sim; publishing
stays on the wall clock at ``--rate`` unless ``--publish sim``: then one
message goes out per new ``/sim/time`` value, so the command the controller
reads is a function of sim time alone (a wall-clock publisher's jitter is what
made repeats of one lock-step run differ).

``--start-at T`` (with ``--clock sim``) starts the script when the CONTROLLER's
clock reaches T seconds: its ticks since activation (the ``--tick-key`` value of
the diagnostic_msgs/DiagnosticStatus on ``--tick-topic``) over
``--control-rate``: the coordinate of a lock-step run's command, so a start is
reproduced to the tick (whether two starts give two samples is the walk
judge's path clustering, walk_gate.py ``walk_trajectories``). The
activation's sim time is estimated as the smallest ``sim time − ticks / rate``
over the status messages heard before the start (a late message only raises the
estimate). Until the start the zero command is published. A controller already
past T when the script is ready is exit 7 (event ``start_passed``): the run is
refused, not started late.
``--scale S`` and ``--yaw-delay D`` publish a cell of the walk script
instead (rtc_tools.analysis.walk_metrics.walk_cell: every command × S, the yaw
step D seconds later, the length unchanged); the start line carries both.
After the script it publishes the zero command ``--rest-count`` times and
exits 0; SIGINT (the caller's stop) does the same at once.

Its stdout is JSON lines: ``{"event": "start", "wall": …, "clock": …}`` when the script
starts (after the subscriber matched), one per segment boundary, and
``{"event": "end", …}`` with how many messages went out. A subscriber that
never comes is exit 3, a stop before it came exit 4, a ``--clock sim`` run that
gets no ``/sim/time`` within ``--wait-sim-time`` exit 6 (event ``no_sim_time``), a
``--start-at`` run that hears no tick count within it exit 8 (event ``no_tick``) —
none has a start line. The start line of a ``--start-at`` run carries the
activation's estimated sim time (``activation_sim``) and the start's
(``start_sim``).
"""

from __future__ import annotations

import argparse
import contextlib
import json
import signal
import sys
import time

from rtc_tools.analysis.walk_metrics import (
    COMMAND_SCRIPTS,
    command_at,
    run_script,
    script_length,
    segment_at,
)


class WallAxis:
    """t_sim = wall elapsed × rtf (the default clock)."""

    def __init__(self, rtf: float) -> None:
        self._rtf = rtf
        self._t0 = time.monotonic()

    def elapsed(self) -> float:
        return (time.monotonic() - self._t0) * self._rtf

    def wake_in(self, until_sim: float) -> float:
        """Wall seconds until t_sim reaches `until_sim`."""
        return (until_sim - self.elapsed()) / self._rtf


class SimAxis:
    """t_sim = the latest sim time − the sim time at the script's start (--clock sim)."""

    POLL_S = 0.01  # a sim edge cannot be predicted in wall time: look this often

    def __init__(self) -> None:
        self.latest: float | None = None
        self._origin: float | None = None

    def observe(self, sim_time: float) -> None:
        self.latest = sim_time

    def start(self, origin: float | None = None) -> None:
        """The script's t_sim = 0 is `origin` [sim s]; the latest sim time without one."""
        self._origin = self.latest if origin is None else origin

    def elapsed(self) -> float:
        if self._origin is None or self.latest is None:
            return 0.0
        return self.latest - self._origin

    def wake_in(self, until_sim: float) -> float:
        return min(self.POLL_S, max(0.0, until_sim - self.elapsed()))


class TickOrigin:
    """The sim time of the controller's activation, from its tick count (--start-at).

    Each status message gives one estimate, ``sim time at its arrival − ticks /
    rate``. A message that arrives late raises its estimate and nothing lowers
    one by more than a sim-time publish interval, so the smallest is kept.
    """

    def __init__(self, control_rate: float) -> None:
        self._rate = control_rate
        self.activation_sim: float | None = None

    def observe(self, ticks: int, sim_time: float | None) -> None:
        if sim_time is None:
            return
        estimate = sim_time - ticks / self._rate
        if self.activation_sim is None or estimate < self.activation_sim:
            self.activation_sim = estimate

    def controller_time(self, sim_time: float) -> float | None:
        """The controller's seconds since activation at `sim_time`."""
        return None if self.activation_sim is None else sim_time - self.activation_sim


def status_value(msg, key: str) -> str | None:
    """The value of `key` in a DiagnosticStatus (None without the key)."""
    for kv in msg.values:
        if kv.key == key:
            return kv.value
    return None


def emit(**fields) -> None:
    print(json.dumps(fields), flush=True)


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--topic", default="/locomotion_controller/g1/cmd_vel")
    p.add_argument(
        "--rtf",
        type=float,
        default=1.0,
        help="sim seconds per wall second (--clock wall; ignored under --clock sim)",
    )
    p.add_argument(
        "--clock",
        choices=("wall", "sim"),
        default="wall",
        help="wall: t_sim = wall elapsed × --rtf; sim: t_sim from /sim/time (MPC lock-step)",
    )
    p.add_argument("--sim-time-topic", default="/sim/time")
    p.add_argument(
        "--wait-sim-time", type=float, default=30.0, help="--clock sim: first message [s, wall]"
    )
    p.add_argument("--rate", type=float, default=20.0, help="publish rate [Hz, wall]")
    p.add_argument(
        "--publish",
        choices=("wall", "sim"),
        default="wall",
        help="wall: at --rate; sim: one message per new /sim/time value (needs --clock sim)",
    )
    p.add_argument(
        "--start-at",
        type=float,
        default=None,
        metavar="T",
        help="start when the controller has run T s since its activation (needs --clock sim "
        "and --tick-topic)",
    )
    p.add_argument("--tick-topic", help="--start-at: the controller's DiagnosticStatus topic")
    p.add_argument("--tick-key", default="tick_count", help="its ticks-since-activation key")
    p.add_argument("--control-rate", type=float, default=500.0, help="controller ticks per s")
    p.add_argument("--wait-subscriber", type=float, default=60.0, help="[s, wall]")
    p.add_argument("--rest-count", type=int, default=5)
    p.add_argument("--script", choices=sorted(COMMAND_SCRIPTS), default="walk")
    p.add_argument(
        "--push",
        type=float,
        nargs=5,
        metavar=("T", "DUR", "FX", "FY", "FZ"),
        help="one push: at T sim seconds into the script, for DUR sim seconds, a world-axis "
        "force [N] at the origin of --push-body (the simulator's /sim/set_external_wrench)",
    )
    p.add_argument("--push-body", help="the simulated body the push acts on")
    p.add_argument(
        "--scale",
        type=float,
        default=1.0,
        help="a walk cell: every command times this (walk_metrics.walk_cell)",
    )
    p.add_argument(
        "--yaw-delay",
        type=float,
        default=0.0,
        help="a walk cell: the yaw step this many seconds later [s] (walk_metrics.walk_cell)",
    )
    args = p.parse_args(argv)
    if args.push is not None and not args.push_body:
        p.error("--push needs --push-body")
    cell = {"scale": args.scale, "yaw_delay_s": args.yaw_delay}
    try:
        script = run_script(args.script, {"cell": cell})
    except ValueError as e:
        p.error(str(e))
    if not args.rtf > 0.0 or not args.rate > 0.0 or not args.control_rate > 0.0:
        p.error("--rtf, --rate and --control-rate must be positive")
    if args.clock != "sim" and (args.publish == "sim" or args.start_at is not None):
        p.error("--publish sim and --start-at need --clock sim")
    if args.start_at is not None and not args.tick_topic:
        p.error("--start-at needs --tick-topic")

    import rclpy
    from diagnostic_msgs.msg import DiagnosticStatus
    from geometry_msgs.msg import Twist
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Float64

    stop = {"now": False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(now=True))
    signal.signal(signal.SIGTERM, lambda *_: stop.update(now=True))

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("walk_twist_script")
    pub = node.create_publisher(Twist, args.topic, 1)
    sent = 0
    sim_axis = SimAxis()
    if args.clock == "sim":
        node.create_subscription(
            Float64,
            args.sim_time_topic,
            lambda m: sim_axis.observe(float(m.data)),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
    axis: WallAxis | SimAxis = sim_axis
    origin = TickOrigin(args.control_rate)
    started = {"now": False}  # the origin is fixed once the script runs

    def on_status(msg) -> None:
        value = status_value(msg, args.tick_key)
        if value is not None and not started["now"]:
            with contextlib.suppress(ValueError):
                origin.observe(int(value), sim_axis.latest)

    if args.start_at is not None:
        node.create_subscription(
            DiagnosticStatus,
            args.tick_topic,
            on_status,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
    # The push: 0 = not yet, 1 = on, 2 = done. Its two calls are sent from this
    # loop's own clock, so the log's push times are the script's.
    push_state = 2 if args.push is None else 0
    push_client = None
    if args.push is not None:
        from rtc_msgs.srv import SetExternalWrench

        push_client = node.create_client(SetExternalWrench, "/sim/set_external_wrench")

    def push_call(force: tuple[float, float, float], event: str, t_sim: float) -> None:
        request = SetExternalWrench.Request()
        request.body_name = args.push_body
        request.wrench.force.x, request.wrench.force.y, request.wrench.force.z = force
        push_client.call_async(request)
        emit(event=event, wall=time.time(), t_sim=t_sim, body=args.push_body, force=list(force))

    start_fields: dict = {}
    try:
        if push_client is not None and not push_client.wait_for_service(timeout_sec=30.0):
            emit(event="no_push_service")
            return 5
        end = time.monotonic() + args.wait_subscriber
        while pub.get_subscription_count() < 1 and not stop["now"]:
            if time.monotonic() > end:
                emit(event="no_subscriber", topic=args.topic)
                return 3
            time.sleep(0.05)
        if stop["now"]:
            emit(event="interrupted_before_start", topic=args.topic)
            return 4
        if args.clock == "sim":
            end = time.monotonic() + args.wait_sim_time
            while sim_axis.latest is None and not stop["now"]:
                if time.monotonic() > end:
                    emit(event="no_sim_time", topic=args.sim_time_topic)
                    return 6
                rclpy.spin_once(node, timeout_sec=0.05)
            if stop["now"]:
                emit(event="interrupted_before_start", topic=args.topic)
                return 4
            if args.start_at is None:
                sim_axis.start()
            else:
                end = time.monotonic() + args.wait_sim_time
                while origin.activation_sim is None and not stop["now"]:
                    if time.monotonic() > end:
                        emit(event="no_tick", topic=args.tick_topic, key=args.tick_key)
                        return 8
                    rclpy.spin_once(node, timeout_sec=0.05)
                t_ctrl = origin.controller_time(sim_axis.latest) if not stop["now"] else None
                if t_ctrl is not None and t_ctrl > args.start_at:
                    emit(event="start_passed", t_controller=t_ctrl, start_at=args.start_at)
                    return 7
                # Rest on the zero command up to the start, one message per sim time.
                seen = None
                while not stop["now"]:
                    if origin.controller_time(sim_axis.latest) >= args.start_at:
                        break
                    if sim_axis.latest != seen:
                        seen = sim_axis.latest
                        pub.publish(Twist())
                        sent += 1
                    rclpy.spin_once(node, timeout_sec=SimAxis.POLL_S)
                if stop["now"]:
                    emit(event="interrupted_before_start", topic=args.topic)
                    return 4
                started["now"] = True
                start_fields = {
                    "activation_sim": origin.activation_sim,
                    "start_sim": origin.activation_sim + args.start_at,
                    "start_at": args.start_at,
                }
                sim_axis.start(start_fields["start_sim"])
        else:
            axis = WallAxis(args.rtf)
        total = script_length(script)
        t0 = time.monotonic()
        sent0 = sent  # the wall-rate schedule counts from the script's start
        emit(
            event="start",
            wall=time.time(),
            topic=args.topic,
            rtf=args.rtf,
            clock=args.clock,
            publish=args.publish,
            script=args.script,
            **cell,
            **start_fields,
        )
        period = 1.0 / args.rate
        last_seg = None
        while not stop["now"]:
            t_sim = axis.elapsed()
            if t_sim >= total:
                break
            seg = segment_at(script, t_sim)
            if seg != last_seg:
                emit(event="segment", name=seg, wall=time.time(), t_sim=t_sim)
                last_seg = seg
            vx, vy, wz = command_at(script, t_sim)
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
            pub.publish(msg)
            sent += 1
            # Sleep to the next publish, waking for a push edge that comes first.
            published_at = sim_axis.latest
            while True:
                now = time.monotonic()
                if args.clock == "sim":
                    rclpy.spin_once(node, timeout_sec=0.0)  # the latest /sim/time
                t_sim = axis.elapsed()
                if push_state == 0 and t_sim >= args.push[0]:
                    push_call(tuple(args.push[2:]), "push_on", t_sim)
                    push_state = 1
                if push_state == 1 and t_sim >= args.push[0] + args.push[1]:
                    push_call((0.0, 0.0, 0.0), "push_off", t_sim)
                    push_state = 2
                if args.publish == "sim":
                    # The next sim time (or the stop): a sim that stands still gets nothing.
                    if sim_axis.latest != published_at or stop["now"]:
                        break
                    rclpy.spin_once(node, timeout_sec=SimAxis.POLL_S)
                    continue
                next_publish = t0 + (sent - sent0) * period
                if now >= next_publish:
                    break
                wake = next_publish
                if push_state < 2:
                    edge = args.push[0] + (args.push[1] if push_state == 1 else 0.0)
                    wake = min(wake, now + axis.wake_in(edge))
                if args.clock == "sim":
                    # Spin to the wake (the subscription updates), polling for a sim edge.
                    rclpy.spin_once(node, timeout_sec=max(0.0, min(wake - now, SimAxis.POLL_S)))
                else:
                    time.sleep(max(0.0, wake - now))
            if push_client is not None and args.clock != "sim":
                rclpy.spin_once(node, timeout_sec=0.0)  # the service replies
    finally:
        if push_state == 1:  # interrupted under the push: do not leave it on
            push_call((0.0, 0.0, 0.0), "push_off", axis.elapsed())
        for _ in range(args.rest_count):
            pub.publish(Twist())
            sent += 1
            time.sleep(1.0 / args.rate)
        emit(event="end", wall=time.time(), sent=sent, interrupted=stop["now"])
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
