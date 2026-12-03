"""tools/standing_eval/twist_script.py (not installed — read from the source tree).

The script's time axes: the wall clock scaled by --rtf (the default) and the
sim clock of an MPC lock-step run (the latest /sim/time minus its value at the
script's start). The ROS loop itself is not run here.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

_PATH = Path(__file__).resolve().parents[1] / "tools" / "standing_eval" / "twist_script.py"
_SPEC = importlib.util.spec_from_file_location("standing_eval_twist_script", _PATH)
twist_script = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(twist_script)


def test_the_sim_axis_is_zero_at_the_start_and_follows_the_sim_time():
    axis = twist_script.SimAxis()
    assert axis.elapsed() == 0.0  # nothing heard yet
    axis.observe(250.0)
    axis.start()
    assert axis.elapsed() == 0.0
    axis.observe(250.75)
    assert axis.elapsed() == pytest.approx(0.75)
    axis.observe(262.0)  # the sim ran a long step: the script's time jumps with it
    assert axis.elapsed() == pytest.approx(12.0)


def test_the_sim_axis_wakes_for_an_edge_within_its_poll_interval():
    axis = twist_script.SimAxis()
    axis.observe(10.0)
    axis.start()
    axis.observe(10.499)
    assert axis.wake_in(0.5) == pytest.approx(0.001)  # the edge is 1 ms of sim away
    assert axis.wake_in(5.0) == twist_script.SimAxis.POLL_S
    assert axis.wake_in(0.1) == 0.0  # already past


def test_the_wall_axis_scales_by_the_rtf(monkeypatch):
    now = {"t": 1000.0}
    monkeypatch.setattr(twist_script.time, "monotonic", lambda: now["t"])
    axis = twist_script.WallAxis(0.5)
    now["t"] += 4.0
    assert axis.elapsed() == pytest.approx(2.0)
    assert axis.wake_in(3.0) == pytest.approx(2.0)  # 1 more sim second = 2 wall seconds


def test_the_sim_axis_starts_at_a_given_sim_time():
    axis = twist_script.SimAxis()
    axis.observe(12.0)
    axis.start(12.5)  # the script's zero is ahead of the latest sim time
    assert axis.elapsed() == pytest.approx(-0.5)
    axis.observe(13.0)
    assert axis.elapsed() == pytest.approx(0.5)


def test_the_activation_is_the_smallest_estimate_of_the_status_messages():
    origin = twist_script.TickOrigin(control_rate=500.0)
    assert origin.controller_time(10.0) is None  # nothing heard
    origin.observe(100, None)  # a status before the first sim time says nothing
    assert origin.activation_sim is None
    origin.observe(1000, 12.004)  # arrived 4 ms of sim late: 10.004
    assert origin.activation_sim == pytest.approx(10.004)
    origin.observe(1500, 13.000)  # on time: 10.000
    origin.observe(2000, 14.010)  # late again: does not raise the estimate
    assert origin.activation_sim == pytest.approx(10.0)
    assert origin.controller_time(13.5) == pytest.approx(3.5)


def test_a_status_value_is_read_by_its_key():
    class KV:
        def __init__(self, key, value):
            self.key, self.value = key, value

    class Msg:
        values = [KV("source", "stand"), KV("tick_count", "1234")]

    assert twist_script.status_value(Msg, "tick_count") == "1234"
    assert twist_script.status_value(Msg, "absent") is None


@pytest.mark.parametrize(
    "argv",
    [
        ["--publish", "sim"],  # the wall clock has no sim time to follow
        ["--start-at", "3.0", "--tick-topic", "/status"],
        ["--clock", "sim", "--start-at", "3.0"],  # no tick topic
    ],
)
def test_a_cell_needs_the_sim_clock_and_the_tick_topic(argv):
    with pytest.raises(SystemExit) as e:
        twist_script.main(argv)
    assert e.value.code == 2


@pytest.mark.parametrize(
    "argv",
    [
        ["--script", "turn", "--scale", "1.02"],  # a cell is a cell of the walk script
        ["--yaw-delay", "2.0"],  # D would have no length left
        ["--scale", "0"],
    ],
)
def test_a_command_cell_that_cannot_be_made_is_refused(argv):
    with pytest.raises(SystemExit) as e:
        twist_script.main(argv)
    assert e.value.code == 2
