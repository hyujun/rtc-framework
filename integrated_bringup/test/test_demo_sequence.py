"""demo_controller_sequence without ROS: the files, the readiness table, the run.

A fake ``Io`` sets the observation tick by tick, pinning every row of the operator
document's table and every way a run ends; ``test_demo_sequence_ros`` covers rclpy.
"""

from __future__ import annotations

import json
import math
import re
import shutil
import subprocess
from dataclasses import replace
from pathlib import Path

import pytest
import yaml

from integrated_bringup.demo_gui.sequence import ResolvedStep, SequenceRunner
from integrated_bringup.demo_gui.shipped import Calibration, posture_code
from integrated_bringup.demo_sequence import cli, env, files as f
from integrated_bringup.demo_sequence.fault_recovery import (
    ANSWER_TIMEOUT_S,
    LEFT_DAMPING,
    LEFT_TRACKING,
    MIN_FIRST_MOVE_S,
    MODE_UNKNOWN,
    SEED_S,
)
from integrated_bringup.demo_sequence.gates import DwellWatch, disk_verdict, drift_threshold_deg
from integrated_bringup.demo_sequence.orchestrator import (
    CONFIRM,
    DISK_SAMPLE_S,
    RUNNING,
    SPEED_TIMEOUT_S,
    Orchestrator,
    RunConfig,
)
from integrated_bringup.demo_sequence.readiness import (
    READY,
    REFUSE,
    WAIT,
    Observation,
    assess,
    runtime_abort,
)

CONFIG_DIR = Path(__file__).resolve().parents[1] / "config"
NAMES = ("j0", "j1")


# Each test builds the shipped copy a run reads under tmp_path, from p2's profile
# files and release presets of p2's own shipped table (any two: the names are ours).
_SHIPPED_P2 = json.loads((CONFIG_DIR / "p2" / "demo_gui" / "hand_presets.json").read_text())
_OPEN, _CLOSE = list(_SHIPPED_P2.values())[:2]
PRESETS = {"open": _OPEN, "close": _CLOSE}
SEQUENCE = {
    "steps": [
        {"preset": "close", "time_s": 1.0, "dwell_s": 2.0},
        {"preset": "open", "time_s": 1.0, "dwell_s": 0.0},
    ],
    "tolerance_deg": 2.0,
}
MISSING = object()
LOOP = ["--robot", "p2", "--mode", "loop", "--duration"]
LOOP_1H_YES = [*LOOP, "1h", "--yes"]


def _ship(tmp_path: Path, presets: object = PRESETS, sequence: object = SEQUENCE) -> str:
    """A config dir whose p2 shipped copy is ``presets`` / ``sequence``
    (MISSING: no such file; a str: the raw text)."""
    config = tmp_path / "config"
    shutil.copytree(CONFIG_DIR / "p2", config / "p2")
    shipped = config / "p2" / "demo_gui"
    for name, data in (("hand_presets.json", presets), ("sequence.json", sequence)):
        path = shipped / name
        if data is MISSING:
            path.unlink()
        else:
            path.write_text(data if isinstance(data, str) else json.dumps(data))
    return str(config)


def test_inputs_are_the_shipped_copy_resolved(tmp_path):
    inputs = f.load_run_inputs(_ship(tmp_path), "p2")
    assert [s.preset for s in inputs.steps] == ["close", "open"]
    assert inputs.steps[0].target_rad == pytest.approx(
        tuple(math.radians(v) for v in _CLOSE["positions_deg"])
    )
    assert inputs.tolerance_deg == 2.0


def test_inputs_write_nothing(tmp_path):
    config = _ship(tmp_path)
    before = sorted(p.relative_to(tmp_path) for p in tmp_path.rglob("*"))
    f.load_run_inputs(config, "p2")
    assert sorted(p.relative_to(tmp_path) for p in tmp_path.rglob("*")) == before


@pytest.mark.parametrize(
    "presets,sequence,needle",
    [
        (MISSING, SEQUENCE, "does not exist"),
        ({"open": {**_OPEN, "side": "left"}}, SEQUENCE, "another hand"),
        (PRESETS, {"steps": []}, "no steps"),
        (PRESETS, {"steps": [{"preset": "open", "time_s": 0.0}]}, "time_s"),
        (PRESETS, {"steps": [{"preset": "open", "time_s": 601.0}]}, "time_s"),
        (PRESETS, {"steps": [{"preset": "open", "time_s": 1.0, "dwell_s": -1}]}, "dwell_s"),
        (PRESETS, {"steps": [{"preset": "open", "time_s": True}]}, "time_s"),
        (PRESETS, {"steps": ["open"]}, "not an object"),
        (PRESETS, {"steps": [{"time_s": 1.0}]}, "names no preset"),
        (PRESETS, {"steps": [{"preset": "gone", "time_s": 1.0}]}, "no longer exists"),
        (PRESETS, {**SEQUENCE, "tolerance_deg": 40.0}, "tolerance_deg"),
        (
            {"open": {**_OPEN, "positions_deg": [0.0]}},
            {"steps": [{"preset": "open", "time_s": 1}]},
            "positions_deg is not 10 finite numbers",
        ),
    ],
)
def test_inputs_refuse_what_the_gui_would_clamp_or_drop(tmp_path, presets, sequence, needle):
    with pytest.raises(f.FileProblem, match=needle):
        f.load_run_inputs(_ship(tmp_path, presets, sequence), "p2")


def test_a_broken_json_names_the_file(tmp_path):
    with pytest.raises(f.FileProblem, match=r"sequence.json cannot be read"):
        f.load_run_inputs(_ship(tmp_path, sequence="{"), "p2")


@pytest.mark.parametrize("text,seconds", [("9h", 32400), ("90m", 5400), ("45s", 45), ("600", 600)])
def test_durations(text, seconds):
    assert cli.parse_duration(text) == seconds


@pytest.mark.parametrize(
    "argv",
    [
        [*LOOP, "30s", "--yes"],
        [*LOOP, "11h", "--yes"],
        [*LOOP, "1h", "--hold-abort-after", "0.05", "--yes"],
    ],
)
def test_out_of_range_arguments_exit_2(argv):
    assert cli.main(argv) == 2


@pytest.mark.parametrize(
    "argv",
    [
        ["--robot", "p2", "--mode", "once", "--duration", "1h"],
        ["--robot", "p3", "--mode", "loop"],
        # The run plays the shipped copy: there is no other file to point it at.
        [*LOOP, "1h", "--logging-root", "/x"],
    ],
)
def test_once_and_unknown_robots_are_refused(argv):
    with pytest.raises(SystemExit) as exc:
        cli.main(argv)
    assert exc.value.code == 2


def _seq(*rows) -> dict:
    return {"steps": [{"preset": "open", "time_s": 1.0, **r} for r in rows], "tolerance_deg": 2.0}


def _parse(*rows):
    return f.parse_sequence(_seq(*rows), "/s.json")[0]


def test_a_switch_point_is_read_into_the_step():
    steps = _parse({"next_at_pct": 1}, {"next_at_pct": 99}, {})
    assert [s.next_at_pct for s in steps] == [1, 99, 100]


@pytest.mark.parametrize(
    ("value", "needle"),
    [
        (True, "whole number"),
        (50.5, "whole number"),
        (50.0, "whole number"),
        ("50", "whole number"),
        (None, "whole number"),
        (0, "outside"),
        (-3, "outside"),
        (101, "outside"),
        (100, "omit next_at_pct"),
    ],
)
def test_a_malformed_switch_point_is_refused(value, needle):
    with pytest.raises(f.FileProblem, match=needle):
        _parse({"next_at_pct": value}, {})


def test_a_sequence_without_a_settling_step_is_refused_on_every_path(tmp_path):
    rows = ({"next_at_pct": 50}, {"next_at_pct": 20})
    with pytest.raises(f.FileProblem, match="no 100 % step"):
        _parse(*rows)
    with pytest.raises(f.FileProblem, match="no 100 % step"):
        f.load_run_inputs(_ship(tmp_path, sequence=_seq(*rows)), "p2")


def test_a_shipped_wave_loads_into_resolved_steps(tmp_path):
    seq = _seq({"preset": "close", "next_at_pct": 40}, {"preset": "open"})
    inputs = f.load_run_inputs(_ship(tmp_path, sequence=seq), "p2")
    assert [s.next_at_pct for s in inputs.steps] == [40, 100]


def _point_cli_at(monkeypatch, config: str, logs: Path) -> None:
    monkeypatch.setattr(cli, "shipped_config_dir", lambda: config)
    monkeypatch.setattr(env, "logging_root", lambda: (str(logs), ""))


def test_a_sequence_without_a_settling_step_exits_2(tmp_path, capsys, monkeypatch):
    seq = _seq({"preset": "close", "next_at_pct": 40})
    _point_cli_at(monkeypatch, _ship(tmp_path, sequence=seq), tmp_path)
    assert cli.main(LOOP_1H_YES) == 2
    assert "no 100 % step" in capsys.readouterr().err


def test_a_missing_file_exits_2_before_ros(tmp_path, capsys, monkeypatch):
    _point_cli_at(monkeypatch, _ship(tmp_path, sequence=MISSING), tmp_path)
    assert cli.main(LOOP_1H_YES) == 2
    err = capsys.readouterr().err
    assert "sequence.json does not exist" in err and "build.sh" in err


def test_without_a_terminal_start_must_be_given(capsys, monkeypatch):
    monkeypatch.setattr("sys.stdin.isatty", lambda: False)
    assert cli.main([*LOOP, "1h"]) == 2
    assert "--yes" in capsys.readouterr().err


@pytest.mark.parametrize(
    "given,expected_rmw,uri_set",
    [
        ({}, env.CYCLONE, True),
        ({"RMW_IMPLEMENTATION": env.CYCLONE}, env.CYCLONE, True),
        ({"RMW_IMPLEMENTATION": env.CYCLONE, "CYCLONEDDS_URI": "file:///x"}, env.CYCLONE, False),
        ({"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"}, "rmw_fastrtps_cpp", False),
    ],
)
def test_rmw_is_aligned_with_the_robot_launch(given, expected_rmw, uri_set):
    environ = dict(given)
    notes = env.align_rmw(environ, uri=lambda: "file:///stack.xml")
    assert environ["RMW_IMPLEMENTATION"] == expected_rmw
    assert (environ.get("CYCLONEDDS_URI") == "file:///stack.xml") is uri_set
    if expected_rmw != env.CYCLONE:
        assert any("WARNING" in n for n in notes)


def test_link_topics_match_the_shipped_driver_yaml():
    from integrated_bringup.demo_sequence.ros_io import LINK_TOPICS

    for robot, topic in LINK_TOPICS.items():
        doc = yaml.safe_load((CONFIG_DIR / robot / "udp_hand_node_p2.yaml").read_text())
        assert doc["/**"]["ros__parameters"]["link_status_topic"] == topic


def test_every_installed_entry_script_has_a_shebang():
    # install(PROGRAMS) without the line: `ros2 run` says "Exec format error"
    # (this CLI's first bring-up did).
    cmake = (CONFIG_DIR.parent / "CMakeLists.txt").read_text()
    scripts = sorted(set(re.findall(r"PROGRAMS (scripts/\S+\.py)", cmake)))
    assert "scripts/demo_controller_sequence.py" in scripts
    for script in scripts:
        first = (CONFIG_DIR.parent / script).read_text().splitlines()[0]
        assert first == "#!/usr/bin/env python3", script


GOOD = Observation(
    now=0.0,
    cm_nodes=1,
    param_nodes=1,
    active_pubs=1,
    estop_pubs=1,
    active="hand_joint_controller",
    estop=False,
    joint_age=0.01,
    steady_s=5.0,
    roster_ok=True,
    positions=(0.0, 0.0),
    link_pubs=1,
    link=True,
    goal_pubs=1,
    goal_matched=1,
    mode="tracking",
    mode_age=0.0,
    cap=10.0,
    retarget=True,
)


def test_a_complete_stack_is_ready():
    assert assess(GOOD, cm_seen=True).kind == READY
    assert runtime_abort(GOOD, link_required=True) == ""


@pytest.mark.parametrize(
    "change,needle",
    [
        (
            {
                "cm_nodes": 0,
                "param_nodes": 0,
                "active_pubs": 0,
                "estop_pubs": 0,
                "joint_age": None,
            },
            "controller manager",
        ),
        ({"joint_age": None}, "joint_states"),
        ({"steady_s": 1.0}, "steady"),
        ({"mode": None}, "parameters"),
        ({"cap": None}, "parameters"),
        ({"goal_matched": 0}, "subscriber"),
        ({"link": False}, "link"),
        ({"link": None}, "link"),
    ],
)
def test_waiting_rows_name_what_is_missing(change, needle):
    verdict = assess(replace(GOOD, **change), cm_seen=False)
    assert verdict.kind == WAIT
    assert needle in verdict.reason


@pytest.mark.parametrize(
    "change,cm_seen,needle",
    [
        ({"estop": True}, False, "E-STOP"),
        ({"other_hand": True}, False, "other hand"),
        ({"cm_nodes": 2}, False, "exactly one"),
        ({"param_nodes": 2}, False, "exactly one"),
        ({"estop_pubs": 2}, False, "exactly one"),
        ({"cm_nodes": 0}, True, "disappeared"),
        ({"active": "demo_joint_controller"}, False, "not hand_joint_controller"),
        ({"mode": "damping"}, False, "mode"),
        ({"goal_pubs": 2}, False, "another publisher"),
        ({"roster_ok": False}, False, "--robot"),
    ],
)
def test_refusing_rows(change, cm_seen, needle):
    verdict = assess(replace(GOOD, **change), cm_seen=cm_seen)
    assert verdict.kind == REFUSE
    assert needle in verdict.reason


def test_a_visible_controller_that_never_answers_points_at_the_rmw():
    assert "RMW_IMPLEMENTATION" in assess(replace(GOOD, mode=None), cm_seen=True).reason


def test_a_latched_value_without_its_publisher_is_no_evidence():
    stale = replace(GOOD, active_pubs=0, active="demo_joint_controller", estop_pubs=0, estop=True)
    assert assess(stale, cm_seen=False).kind == WAIT


@pytest.mark.parametrize(
    "change,link_required,needle",
    [
        ({"joint_age": 1.2}, True, "joint_states"),
        ({"active_pubs": 0}, True, "gone"),
        ({"goal_matched": 0}, True, "subscribes"),
        ({"link": False}, True, "link"),
        ({"link_pubs": 0}, True, "link"),
        ({"estop": True}, True, "E-STOP"),
        ({"mode": "damping"}, True, "mode"),
        ({"active": "demo_joint_controller"}, True, "active controller"),
        ({"goal_pubs": 2}, True, "another publisher"),
        ({"cm_nodes": 0}, True, "controller manager"),
        ({"estop_pubs": 0}, True, "E-STOP status has no publisher"),
    ],
)
def test_runtime_aborts(change, link_required, needle):
    assert needle in runtime_abort(replace(GOOD, **change), link_required)


def test_no_link_publisher_is_fine_where_none_was_required():
    assert runtime_abort(replace(GOOD, link_pubs=0, link=None), link_required=False) == ""


def test_drift_threshold():
    assert drift_threshold_deg(2.0) == 7.0
    assert drift_threshold_deg(5.0) == 15.0


def test_a_short_drift_is_recorded_a_long_one_aborts():
    watch = DwellWatch(tolerance_deg=2.0, abort_after_s=1.0)
    big = math.radians(20.0)
    assert watch.feed(0.0, 1, "close", big, "j1") == ""
    assert watch.feed(0.5, 1, "close", big, "j1") == ""
    assert watch.feed(0.6, 1, "close", 0.0, "j1") == ""
    assert len(watch.records) == 1 and watch.records[0].joint == "j1"
    assert watch.feed(1.0, 1, "close", big, "j1") == ""
    assert "not holding" in watch.feed(2.1, 1, "close", big, "j1")


def test_disk_verdict():
    assert disk_verdict(10**10, 1e3, 3600) == ""
    assert "GB free" in disk_verdict(10**6, 1e5, 3600)


class FakeIo:
    def __init__(self, obs: Observation) -> None:
        self.t = 0.0
        self.obs = obs
        self.lines: list[str] = []
        self.said: list[str] = []
        self.published: list[tuple] = []
        self.speed_sets: list[float] = []
        self.answer: bool | None = True  # how a speed set answers
        self.service_up = True
        self.dropped = 0
        self._interrupts = 0
        self._terminated = False
        self.summaries: list[dict] = []
        self.summary_fails = False
        self.free = 10**12
        self.bytes = 0

    def now(self):
        return self.t

    def wall(self):
        return f"t={self.t:.1f}"

    def observe(self):
        return replace(self.obs, now=self.t)

    def set_speed(self, speed):
        if not self.service_up:
            return None
        self.speed_sets.append(speed)
        return len(self.speed_sets)

    def speed_result(self, handle):
        return self.answer

    def drop_speed(self, handle):
        self.dropped += 1

    def publish(self, target):
        self.published.append(tuple(target))

    def interrupts(self):
        return self._interrupts

    def terminated(self):
        return self._terminated

    def read_line(self):
        return self.lines.pop(0) if self.lines else None

    def say(self, text):
        self.said.append(text)

    def environment(self):
        return "ROS_DOMAIN_ID=-"

    def log_bytes(self):
        return self.bytes

    def free_bytes(self):
        return self.free

    def write_summary(self, data):
        if self.summary_fails:
            raise OSError("disk full")
        self.summaries.append(data)


STEPS = (
    ResolvedStep("close", (0.5, 1.0), 1.0, 2.0),
    ResolvedStep("open", (0.0, 0.0), 1.0, 0.0),
)


def _cfg(**kw) -> RunConfig:
    inputs = f.RunInputs(STEPS, 2.0, "/p.json", "/s.json")
    base = {
        "robot": "p2",
        "joint_names": NAMES,
        "inputs": inputs,
        "duration_s": 3600.0,
        "assume_yes": True,
    }
    base.update(kw)
    return RunConfig(**base)


def _ticks(orch: Orchestrator, io: FakeIo, seconds: float, dt: float = 0.02, follow=True):
    """Advance; ``follow``: the fake hand is at the last published target."""
    end = io.t + seconds
    while io.t < end and orch.outcome is None:
        orch.step()
        if follow and io.published:
            io.obs = replace(io.obs, positions=io.published[-1])
        io.t += dt
    return orch.outcome


def _running(io: FakeIo, **cfg) -> Orchestrator:
    orch = Orchestrator(io, _cfg(**cfg))
    while orch.state != RUNNING and orch.outcome is None and io.t < DISK_SAMPLE_S + 1.0:
        _ticks(orch, io, 0.02)
    assert orch.state == RUNNING, io.said
    return orch


def _until_dwelling(orch: Orchestrator, io: FakeIo) -> None:
    while orch.runner.state != "dwelling":
        _ticks(orch, io, 0.02)


def _plan_text(io: FakeIo) -> str:
    return next(t for t in io.said if t.startswith("robot p2:"))


def test_nothing_is_published_before_running():
    io = FakeIo(GOOD)
    orch = Orchestrator(io, _cfg(assume_yes=False))
    _ticks(orch, io, DISK_SAMPLE_S + 1.0)
    assert orch.state == CONFIRM and io.published == [] and io.speed_sets == []
    io.lines.append("yes\n")
    _ticks(orch, io, 0.1)
    assert orch.state == CONFIRM and io.published == []
    io.lines.append("start\n")
    _ticks(orch, io, 0.1)
    assert orch.state == RUNNING


def test_a_step_is_published_after_its_speed_set_answers():
    io = FakeIo(GOOD)
    io.answer = None
    orch = _running(io)
    _ticks(orch, io, 0.04)
    assert io.speed_sets and io.published == []
    io.answer = True
    _ticks(orch, io, 0.04)
    assert io.published == [STEPS[0].target_rad]


def test_a_refused_speed_set_sends_no_goal():
    io = FakeIo(GOOD)
    io.answer = False
    orch = _running(io)
    out = _ticks(orch, io, 0.1)
    assert out.code == 1 and "refused" in out.reason and io.published == []


def test_an_unanswered_speed_set_sends_no_goal_and_a_late_answer_is_ignored():
    io = FakeIo(GOOD)
    io.answer = None
    orch = _running(io)
    out = _ticks(orch, io, SPEED_TIMEOUT_S + 0.2)
    assert out.code == 1 and "unanswered" in out.reason and io.dropped == 1
    io.answer = True
    orch.step()
    assert io.published == []


def test_the_loop_runs_and_stops_at_the_end_of_a_cycle_when_the_duration_is_over():
    io = FakeIo(GOOD)
    orch = _running(io, duration_s=60.0)
    out = _ticks(orch, io, 200.0)
    assert out.code == 0
    cycles = orch.runner.cycle
    assert cycles >= 2
    # every cycle sent both steps, and nothing after the last cycle
    assert len(io.published) == 2 * cycles
    assert io.summaries[-1]["exit_code"] == 0
    assert io.summaries[-1]["steps"][0]["reached"] == cycles


def test_the_duration_expiring_in_a_dwell_finishes_that_cycle():
    io = FakeIo(GOOD)
    orch = _running(io, duration_s=60.0)
    # The duration counts from START (after the disk sample), not from t = 0.
    while orch.runner.state != "dwelling" or io.t < orch._clock.ends:
        _ticks(orch, io, 0.02)
    sent = len(io.published)
    out = _ticks(orch, io, 30.0)
    assert out.code == 0
    assert len(io.published) == sent + 1  # the cycle's second step, then nothing


def test_no_parameter_service_sends_no_goal_and_says_so():
    io = FakeIo(GOOD)
    io.service_up = False
    orch = _running(io)
    out = _ticks(orch, io, 0.1)
    assert out.code == 1 and "not available" in out.reason and io.published == []


def test_a_stop_names_its_cause():
    io = FakeIo(GOOD)
    orch = _running(io, duration_s=60.0)
    out = _ticks(orch, io, 200.0)
    assert out.code == 0 and "duration is over" in out.reason
    assert "stopped at the end of cycle" in out.reason


def test_a_disk_stop_at_a_cycle_end_is_not_a_success():
    io = FakeIo(GOOD)
    orch = _running(io, heartbeat_s=1.0)
    io.bytes, io.free = 10**9, 10**6  # the logs grew fast: the heartbeat's re-check fails
    out = _ticks(orch, io, 60.0)
    assert out.code == 1 and out.reason.startswith("disk:")
    assert io.summaries[-1]["end_reason"].startswith("disk:")


def test_a_flickering_stack_still_meets_the_startup_timeout():
    io = FakeIo(GOOD)
    orch = Orchestrator(io, _cfg(startup_timeout_s=3.0))
    while orch.outcome is None and io.t < 60.0:
        ready = int(io.t / 0.5) % 2 == 0  # ready half of every second
        io.obs = replace(GOOD, joint_age=0.01 if ready else None)
        orch.step()
        io.t += 0.02
    assert orch.outcome is not None and orch.outcome.code == 3, "it waited past the bound"
    assert io.t < 10.0 and io.published == []


def test_ctrl_c_once_ends_at_the_cycle_end_twice_at_once():
    io = FakeIo(GOOD)
    orch = _running(io)
    io._interrupts = 1
    _ticks(orch, io, 0.5)
    assert orch.outcome is None
    io._interrupts = 2
    out = _ticks(orch, io, 0.1)
    assert out.code == 130


def test_sighup_stops_at_once_with_a_summary():
    io = FakeIo(GOOD)
    orch = _running(io)
    io._terminated = True
    out = _ticks(orch, io, 0.1)
    assert out.code == 130 and io.summaries[-1]["exit_code"] == 130


def test_ctrl_c_at_the_prompt_sends_nothing():
    io = FakeIo(GOOD)
    orch = Orchestrator(io, _cfg(assume_yes=False))
    _ticks(orch, io, DISK_SAMPLE_S + 1.0)
    io._interrupts = 1
    out = _ticks(orch, io, 0.1)
    assert out.code == 130 and io.published == [] and io.summaries == []


@pytest.mark.parametrize(
    "change,needle",
    [
        ({"mode": "damping"}, "mode"),
        ({"goal_pubs": 2}, "another publisher"),
        ({"estop": True}, "E-STOP"),
        ({"link": False}, "link"),
    ],
)
def test_a_change_while_running_aborts_and_sends_nothing_more(change, needle):
    io = FakeIo(GOOD)
    orch = _running(io)
    _ticks(orch, io, 1.5)
    sent = len(io.published)
    io.obs = replace(io.obs, **change)
    out = _ticks(orch, io, 0.1)
    assert out.code == 1 and needle in out.reason and len(io.published) == sent


def test_joint_states_stopping_in_a_dwell_aborts():
    io = FakeIo(GOOD)
    orch = _running(io)
    _until_dwelling(orch, io)
    io.obs = replace(io.obs, joint_age=1.1)
    out = _ticks(orch, io, 0.1, follow=False)
    assert out.code == 1 and "joint_states" in out.reason


def test_a_loop_pause_with_fresh_samples_does_not_abort():
    # ROS stamps samples in their callbacks and drains them before judging, so
    # a 1.2 s stall of this process still sees fresh joint_states.
    io = FakeIo(GOOD)
    orch = _running(io)
    io.t += 1.2
    _ticks(orch, io, 0.1)
    assert orch.outcome is None


def test_a_long_dwell_drift_aborts_a_short_one_is_recorded():
    io = FakeIo(GOOD)
    orch = _running(io)
    _until_dwelling(orch, io)
    pushed = (STEPS[0].target_rad[0], STEPS[0].target_rad[1] + math.radians(20))
    io.obs = replace(io.obs, positions=pushed)
    _ticks(orch, io, 0.5, follow=False)
    io.obs = replace(io.obs, positions=STEPS[0].target_rad)
    _ticks(orch, io, 0.1, follow=False)
    assert orch.outcome is None and len(orch.watch.records) == 1
    _ticks(orch, io, 10.0)  # next cycle's dwell
    _until_dwelling(orch, io)
    io.obs = replace(io.obs, positions=pushed)
    out = _ticks(orch, io, 1.5, follow=False)
    assert out.code == 1 and "not holding" in out.reason


def test_a_summary_failure_mid_run_continues_the_final_one_exits_4():
    io = FakeIo(GOOD)
    orch = _running(io, heartbeat_s=1.0)
    io.summary_fails = True
    _ticks(orch, io, 3.0)
    assert orch.outcome is None and any("summary not written" in s for s in io.said)
    io._interrupts = 2
    out = _ticks(orch, io, 0.1)
    assert out.code == 4


def test_not_ready_until_the_deadline_exits_3_with_the_environment():
    io = FakeIo(replace(GOOD, cm_nodes=0, joint_age=None))
    out = _ticks(Orchestrator(io, _cfg(startup_timeout_s=3.0)), io, 4.0)
    assert out.code == 3 and "ROS_DOMAIN_ID" in out.reason and io.published == []


def test_a_cm_that_appears_then_vanishes_exits_3_at_once():
    io = FakeIo(replace(GOOD, joint_age=None))
    orch = Orchestrator(io, _cfg())
    _ticks(orch, io, 0.5)
    io.obs = replace(io.obs, cm_nodes=0)
    out = _ticks(orch, io, 0.1)
    assert out.code == 3 and "disappeared" in out.reason


def test_a_run_that_does_not_fit_the_disk_is_refused():
    io = FakeIo(GOOD)
    io.free = 10**9
    orch = Orchestrator(io, _cfg(duration_s=36000.0))

    def grow():
        io.bytes += 100_000  # 5 MB/s at dt 0.02

    while orch.outcome is None and io.t < 10:
        grow()
        _ticks(orch, io, 0.02)
    assert orch.outcome.code == 3 and "GB free" in orch.outcome.reason


def test_link_was_absent_at_start_so_it_is_not_required():
    io = FakeIo(replace(GOOD, link_pubs=0, link=None))
    orch = _running(io)
    out = _ticks(orch, io, 5.0)
    assert out is None and io.published


def test_runner_stop_at_cycle_end_finishes_the_pass():
    runner = SequenceRunner()
    assert runner.start(STEPS, "loop", 2.0, NAMES) == ""
    t = 0.0
    sent = []
    pos = (0.0, 0.0)
    runner.stop_at_cycle_end()
    while runner.running and t < 30:
        step = runner.tick(t, pos, 0.0)
        if step is not None:
            sent.append(step.preset)
            runner.on_sent(runner.token, t)
            pos = step.target_rad
        t += 0.05
    assert sent == ["close", "open"] and not runner.aborted and runner.cycle == 1


def _working_copy(root: Path, presets: object, sequence: object) -> None:
    """The GUI's working copy in a logging root — what the run used to read."""
    (root / "hand_presets_p2.json").write_text(json.dumps(presets))
    (root / "demo_gui_sequences_p2.json").write_text(json.dumps(sequence))


@pytest.mark.parametrize("working", ["missing", "other"])
def test_the_run_plays_the_shipped_copy_whatever_the_working_copy_holds(
    tmp_path, monkeypatch, working
):
    """Field-PC contract: pull + build + this command plays what was committed; a
    stale or edited GUI working copy changes nothing."""
    from integrated_bringup.demo_sequence import ros_io

    root = tmp_path / "logging_data"
    root.mkdir()
    if working == "other":
        _working_copy(root, {"open": {**_OPEN, "positions_deg": [0.0] * 10}}, SEQUENCE)
    config = _ship(tmp_path)
    _point_cli_at(monkeypatch, config, root)
    seen = {}

    def run(args, profile, inputs, log_root):
        seen.update(inputs=inputs, root=log_root)
        return 0

    monkeypatch.setattr(ros_io, "run", run)
    assert cli.main(LOOP_1H_YES) == 0
    inputs = seen["inputs"]
    assert [x.preset for x in inputs.steps] == ["close", "open"]
    assert inputs.steps[0].target_rad == pytest.approx(
        tuple(math.radians(v) for v in _CLOSE["positions_deg"])
    )
    assert inputs.posture_code == posture_code(PRESETS, SEQUENCE)
    assert inputs.preset_path == str(Path(config, "p2", "demo_gui", "hand_presets.json").resolve())
    assert inputs.calibration is not None and seen["root"] == str(root)


def test_the_installed_share_is_followed_to_the_files_it_links(tmp_path):
    """A symlink install links each file: the run names what it read."""
    real = Path(_ship(tmp_path / "src"))
    config = tmp_path / "share" / "config"
    for path in sorted(real.rglob("*")):
        target = config / path.relative_to(real)
        if path.is_dir():
            target.mkdir(parents=True)
        else:
            target.symlink_to(path)
    inputs = f.load_run_inputs(str(config), "p2")
    assert inputs.sequence_path == str(real / "p2" / "demo_gui" / "sequence.json")


def _git(cwd: Path, *args: str) -> str:
    return subprocess.run(
        ["git", "-c", "user.name=t", "-c", "user.email=t@t", *args],
        cwd=cwd,
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()


def _shipped_paths(config: Path) -> tuple:
    return tuple(
        str(config / "p2" / "demo_gui" / n) for n in ("hand_presets.json", "sequence.json")
    )


def test_the_commit_line_names_the_last_commit_and_local_changes(tmp_path):
    repo = tmp_path / "repo"
    config = Path(_ship(repo))
    _git(repo, "init", "-q")
    _git(repo, "add", ".")
    _git(repo, "commit", "-q", "-m", "postures")
    head = _git(repo, "log", "-1", "--format=%h %cs")
    paths = _shipped_paths(config)
    assert f.provenance(paths) == head
    Path(paths[1]).write_text(json.dumps({**SEQUENCE, "tolerance_deg": 3.0}))
    assert f.provenance(paths) == f"{head} + local changes"
    # A shipped file git does not track yet (promote has just written it).
    _git(repo, "rm", "-q", "--cached", paths[1])
    _git(repo, "commit", "-q", "-m", "untrack")
    assert f.provenance(paths).endswith(" + local changes")


def test_no_git_no_commit_line(tmp_path):
    paths = _shipped_paths(Path(_ship(tmp_path)))
    assert f.provenance(paths) == ""


def _calibration(offsets=(0.0, 5.0), names=NAMES):
    return Calibration("drv.yaml", names, (1.0, 1.0), tuple(offsets))


RECORDED = _calibration()


def test_a_driver_on_the_recorded_calibration_is_ready():
    obs = replace(GOOD, driver_nodes=1, driver_calibration=_calibration())
    assert assess(obs, True, RECORDED).kind == READY


def test_a_driver_on_another_calibration_refuses_and_says_restart():
    obs = replace(GOOD, driver_nodes=1, driver_calibration=_calibration((0.0, -5.0)))
    verdict = assess(obs, True, RECORDED)
    assert verdict.kind == REFUSE
    assert "j1 joint_position_offsets_deg -5 (recorded 5)" in verdict.reason
    assert "restart the bring-up" in verdict.reason


def test_a_driver_not_read_yet_is_waited_for():
    verdict = assess(replace(GOOD, driver_nodes=1), True, RECORDED)
    assert verdict.kind == WAIT and "hand driver calibration" in verdict.reason


def test_a_driver_whose_parameters_are_no_calibration_refuses():
    obs = replace(GOOD, driver_nodes=1, driver_problem="/udp_hand_node has no joint_state_names")
    verdict = assess(obs, True, RECORDED)
    assert verdict.kind == REFUSE and "cannot be read" in verdict.reason


@pytest.mark.parametrize(
    "obs,recorded",
    [
        # A sim: no driver node and no link_status — nothing to compare.
        (replace(GOOD, link_pubs=0, link=None), RECORDED),
        # No record ships beside the postures: not checked.
        (replace(GOOD, driver_nodes=1), None),
    ],
)
def test_the_calibration_is_not_checked_without_a_driver_or_a_record(obs, recorded):
    assert assess(obs, True, recorded).kind == READY


def test_the_link_alone_marks_a_driver_whose_node_is_not_seen_yet():
    """link_status is the driver's topic: no READY without its calibration."""
    assert assess(replace(GOOD, driver_nodes=0), True, RECORDED).kind == WAIT


def test_a_calibration_mismatch_exits_3_before_anything_is_sent():
    obs = replace(GOOD, driver_nodes=1, driver_calibration=_calibration((1.0, 5.0)))
    io = FakeIo(obs)
    inputs = replace(_cfg().inputs, calibration=RECORDED)
    out = _ticks(Orchestrator(io, _cfg(inputs=inputs)), io, 1.0)
    assert out.code == 3 and "j0 joint_position_offsets_deg" in out.reason
    assert io.published == []


def _plan_and_summary(**inputs):
    io = FakeIo(replace(GOOD, driver_nodes=1, driver_calibration=_calibration()))
    run_inputs = replace(_cfg().inputs, calibration=RECORDED, **inputs)
    orch = _running(io, inputs=run_inputs)
    plan = _plan_text(io)
    return plan, orch.summary()


def test_the_plan_and_the_summary_name_the_postures():
    plan, summary = _plan_and_summary(posture_code="1a2b3c4d", provenance="0123abc 2026-11-25")
    assert "posture code 1a2b3c4d" in plan
    assert "commit   0123abc 2026-11-25" in plan
    assert "presets  /p.json" in plan and "sequence /s.json" in plan
    assert "calibration the running driver's = the recorded one" in plan
    assert summary["posture_code"] == "1a2b3c4d"
    assert summary["commit"] == "0123abc 2026-11-25"
    assert (summary["preset_file"], summary["sequence_file"]) == ("/p.json", "/s.json")


def test_no_commit_line_when_git_cannot_tell():
    plan, summary = _plan_and_summary(posture_code="1a2b3c4d", provenance="")
    assert "commit" not in plan and summary["commit"] == ""


def test_a_missing_calibration_record_refuses_with_the_build_hint(tmp_path):
    config = Path(_ship(tmp_path))
    (config / "p2" / "demo_gui" / "calibration.yaml").unlink()
    with pytest.raises(f.FileProblem, match=r"calibration.yaml does not exist .*build.sh"):
        f.load_run_inputs(str(config), "p2")


def test_the_wrong_hand_on_the_domain_is_named_before_its_calibration():
    """Another hand's stack also runs another calibration; the domain message
    is the one that says what to fix."""
    obs = replace(
        GOOD, driver_nodes=1, driver_calibration=_calibration((9.0, 9.0)), other_hand=True
    )
    verdict = assess(obs, True, RECORDED)
    assert verdict.kind == REFUSE and "ROS_DOMAIN_ID" in verdict.reason


def test_two_hand_drivers_on_the_domain_refuse():
    obs = replace(GOOD, driver_nodes=2, driver_calibration=_calibration())
    verdict = assess(obs, True, RECORDED)
    assert verdict.kind == REFUSE and "2 hand drivers" in verdict.reason


WAVE = (
    ResolvedStep("close", (0.5, 1.0), 1.0, 0.0, 50),
    ResolvedStep("open", (0.0, 0.0), 1.0, 0.0),
)


def _wave_run(io: FakeIo) -> Orchestrator:
    inputs = f.RunInputs(WAVE, 2.0, "/p.json", "/s.json")
    return _running(io, inputs=inputs)


def test_a_switched_step_is_not_reached_and_records_where_the_hand_was():
    io = FakeIo(GOOD)  # the hand rests at (0, 0): far from the first target
    orch = _wave_run(io)
    _ticks(orch, io, 3.0, follow=False)
    first = orch.summary()["steps"][0]
    assert first["switched"] >= 1 and first["reached"] == 0
    assert first["reach_s_mean"] is None
    assert first["switch_error_deg_max"] > 30.0  # ~57 deg off: no arrival was needed
    second = orch.summary()["steps"][1]
    assert second["reached"] >= 1 and second["switched"] == 0
    # The first goal went out, then the second at 50 % of 1 s, not after 1 s.
    assert io.published[:2] == [WAVE[0].target_rad, WAVE[1].target_rad]


def test_the_lag_is_the_publish_after_the_switch_due_time():
    io = FakeIo(GOOD)
    orch = _wave_run(io)
    while not io.published:
        _ticks(orch, io, 0.02, follow=False)
    io.answer = None  # the next speed set takes a while to answer
    while orch.runner.index != 1:
        _ticks(orch, io, 0.02, follow=False)
    _ticks(orch, io, 0.3, follow=False)
    io.answer = True
    _ticks(orch, io, 0.1, follow=False)
    step = orch.summary()["steps"][0]
    assert len(io.published) >= 2 and step["switched"] == 1
    assert 0.28 <= step["lag_s_mean"] <= 0.45 and step["lag_s_max"] == pytest.approx(
        step["lag_s_mean"], abs=1e-3
    )


def test_an_arrival_only_run_keeps_the_old_summary_values():
    io = FakeIo(GOOD)
    orch = _running(io)
    _ticks(orch, io, 6.0)
    for row in orch.summary()["steps"]:
        assert row["switched"] == 0 and row["lag_s_mean"] is None and row["reached"] >= 1


@pytest.mark.parametrize("retarget, said", [(False, "false"), (None, "not declared")])
def test_a_controller_that_restarts_from_rest_plays_every_step_to_the_arrival(retarget, said):
    """continuous_retarget off or absent: an early goal would stop-and-go, so the
    run ignores next % and says so up front."""
    io = FakeIo(replace(GOOD, retarget=retarget))
    orch = _wave_run(io)
    _ticks(orch, io, 3.0, follow=False)  # the hand stays far from the first target
    assert orch.summary()["steps"][0]["switched"] == 0
    assert io.published == [WAVE[0].target_rad]  # no second goal without an arrival
    plan = _plan_text(io)
    assert f"next at % IGNORED: the controller's continuous_retarget is {said}" in plan


def test_the_plan_shows_the_switch_point_only_where_it_is_set():
    io = FakeIo(replace(GOOD, driver_nodes=1, driver_calibration=_calibration()))
    inputs = f.RunInputs(WAVE, 2.0, "/p.json", "/s.json", calibration=RECORDED)
    _running(io, inputs=inputs)
    lines = _plan_text(io).splitlines()
    assert "next at  50 %" in next(x for x in lines if " 1. close" in x)
    assert "next at" not in next(x for x in lines if " 2. open" in x)


# ── Servo reset between loops (--servo-reset-every) ──────────────────────────

RESET_OK = (
    True,
    "outcome=done off=replied off_result=0 on=replied on_result=0 on_sends=1 max_gap_ms=130.5",
)


class ResetIo(FakeIo):
    """FakeIo with the driver's servo_reset service; ``reply`` None = no answer yet."""

    def __init__(self, reply=RESET_OK) -> None:
        super().__init__(replace(GOOD, servo_reset_ready=True))
        self.reply = reply
        self.reset_up = True
        self.resets_at: list[int] = []  # goals published when each reset was asked for
        self.resets_dropped = 0

    def start_servo_reset(self):
        if not self.reset_up:
            return None
        self.resets_at.append(len(self.published))
        return len(self.resets_at)

    def servo_reset_result(self, handle):
        return self.reply

    def drop_servo_reset(self, handle):
        self.resets_dropped += 1


def _until_reset(io: ResetIo, every: int = 1) -> Orchestrator:
    """A run whose first servo reset was just asked for."""
    orch = _running(io, servo_reset_every=every)
    while not io.resets_at and orch.outcome is None:
        _ticks(orch, io, 0.02)
    assert io.resets_at, orch.outcome
    return orch


def test_the_servos_are_reset_after_every_n_loops_and_the_run_goes_on():
    io = ResetIo()
    orch = _running(io, servo_reset_every=2, duration_s=60.0)
    out = _ticks(orch, io, 200.0)
    assert out.code == 0
    # Two goals a loop: asked for after loops 2, 4, … and not after the last one.
    expected = [2 * c for c in range(2, orch.runner.cycle, 2)]
    assert len(expected) >= 2 and io.resets_at == expected
    assert io.published == [s.target_rad for s in STEPS] * orch.runner.cycle
    assert out.summary["servo_reset"] == {
        "every": 2,
        "done": len(expected),
        "on_resends": 0,
        "off_unconfirmed": 0,
        "max_gap_ms": 130.5,
        "failure": "",
    }


def test_without_the_option_no_servo_reset_is_asked_for_or_reported():
    io = ResetIo()
    out = _ticks(_running(io, duration_s=60.0), io, 200.0)
    assert out.code == 0 and io.resets_at == [] and "servo_reset" not in out.summary


def test_step_1_waits_for_the_answer_the_link_a_new_sample_and_the_pose():
    io = ResetIo(reply=None)
    orch = _until_reset(io)
    sent, sets = len(io.published), len(io.speed_sets)
    good = io.obs

    def held(**change):
        io.obs = replace(good, **change)
        _ticks(orch, io, 0.3, follow=False)
        assert orch.outcome is None, orch.outcome
        assert (len(io.published), len(io.speed_sets)) == (sent, sets), change

    held(link=False)
    io.reply = RESET_OK
    held(link=False)
    held(joint_age=0.9)
    held(positions=(0.5, 0.0))
    io.obs = good
    _ticks(orch, io, 0.1, follow=False)
    assert io.published[sent:] == [STEPS[0].target_rad]


def test_a_lost_reply_and_resends_are_counted():
    io = ResetIo((True, "outcome=done off=unconfirmed on=replied on_sends=3 max_gap_ms=bad"))
    orch = _until_reset(io)
    _ticks(orch, io, 0.2)
    stats = orch.summary()["servo_reset"]
    assert (stats["done"], stats["on_resends"], stats["off_unconfirmed"]) == (1, 2, 1)
    assert stats["max_gap_ms"] == 0.0


@pytest.mark.parametrize(
    "reply,change,needle",
    [
        ((False, "outcome=on_no_reply on_sends=3"), {}, "outcome=on_no_reply"),
        (None, {}, "did not answer"),
        (RESET_OK, {"link": False}, "link is still down"),
        (RESET_OK, {"positions": (0.5, 0.0)}, "j0 is still"),
    ],
)
def test_a_reset_that_does_not_bring_the_hand_back_ends_the_run(reply, change, needle):
    io = ResetIo(None)
    orch = _until_reset(io)
    sent = len(io.published)
    io.reply, io.obs = reply, replace(io.obs, **change)
    out = _ticks(orch, io, 5.0, follow=False)
    assert out.code == 1 and needle in out.reason
    assert needle in out.summary["servo_reset"]["failure"]
    assert len(io.published) == sent and io.resets_dropped == 1


@pytest.mark.parametrize(
    "change,needle",
    [
        ({"estop": True}, "E-STOP"),
        ({"link_pubs": 0}, "link"),
        ({"joint_age": 1.5}, "joint_states"),
    ],
)
def test_only_the_link_value_is_excused_during_a_reset(change, needle):
    io = ResetIo(None)
    orch = _until_reset(io)
    io.obs = replace(io.obs, **change)
    out = _ticks(orch, io, 0.1, follow=False)
    assert out.code == 1 and needle in out.reason
    assert "servos may be OFF" in out.reason


def test_a_service_gone_at_the_reset_ends_the_run():
    io = ResetIo()
    io.reset_up = False
    out = _ticks(_running(io, servo_reset_every=1), io, 60.0)
    assert out.code == 1 and "service is gone" in out.reason
    assert len(io.published) == len(STEPS)


def test_ctrl_c_during_a_reset_finishes_it_and_sends_no_step():
    io = ResetIo(None)
    orch = _until_reset(io)
    sent = len(io.published)
    io._interrupts = 1
    assert _ticks(orch, io, 0.5) is None
    io.reply = RESET_OK
    out = _ticks(orch, io, 0.5)
    assert out.code == 0 and "Ctrl-C" in out.reason and "servo reset" in out.reason
    assert len(io.published) == sent and out.summary["servo_reset"]["done"] == 1


def test_a_second_ctrl_c_during_a_reset_waits_for_the_answer_only():
    io = ResetIo(None)
    orch = _until_reset(io)
    io._interrupts = 2
    assert _ticks(orch, io, 0.5) is None
    io.reply = RESET_OK
    out = _ticks(orch, io, 0.5)
    assert out.code == 130 and "OFF" not in out.reason

    io = ResetIo(None)  # never answered: the wait is bounded
    orch = _until_reset(io)
    io._interrupts = 2
    out = _ticks(orch, io, 5.0)
    assert out.code == 1 and "servos may be OFF" in out.reason


def test_sigterm_during_a_reset_stops_at_once_and_says_the_outcome_is_unknown():
    io = ResetIo(None)
    orch = _until_reset(io)
    io._terminated = True
    out = _ticks(orch, io, 0.1)
    assert out.code == 130 and "outcome unknown" in out.reason


def test_the_reset_service_is_waited_for_only_when_it_is_used():
    assert assess(GOOD, cm_seen=True).kind == READY
    verdict = assess(GOOD, cm_seen=True, servo_reset=True)
    assert verdict.kind == WAIT and "servo_reset" in verdict.reason
    ready = replace(GOOD, servo_reset_ready=True)
    assert assess(ready, cm_seen=True, servo_reset=True).kind == READY


def test_a_negative_reset_interval_exits_2(capsys):
    assert cli.main([*LOOP_1H_YES, "--servo-reset-every", "-1"]) == 2
    assert "--servo-reset-every" in capsys.readouterr().err


def test_a_last_step_that_hands_over_early_cannot_be_reset_at(tmp_path, capsys, monkeypatch):
    seq = _seq({"preset": "close"}, {"next_at_pct": 40})
    _point_cli_at(monkeypatch, _ship(tmp_path, sequence=seq), tmp_path)
    assert cli.main([*LOOP_1H_YES, "--servo-reset-every", "1"]) == 2
    assert "last step" in capsys.readouterr().err


def test_reset_services_match_the_shipped_driver_yaml():
    from integrated_bringup.demo_sequence.ros_io import SERVO_RESET_SERVICES

    assert set(SERVO_RESET_SERVICES) == set(cli.ROBOTS)
    for robot, service in SERVO_RESET_SERVICES.items():
        doc = yaml.safe_load((CONFIG_DIR / robot / "udp_hand_node_p2.yaml").read_text())
        assert doc["/**"]["ros__parameters"]["servo_reset_service"] == service


# ── Fault recovery (--fault-recovery) ────────────────────────────────────────

FAULT_OK = (True, "outcome=done accepted=yes completed=yes result=0 sends=1 homing_ms=3200.0")
HOME = (0.1, 0.1)


class FaultIo(ResetIo):
    """ResetIo with the controller's mode and the driver's fault_reset service.

    ``stuck``: the hand does not move whatever is published. ``fault_reply`` None:
    homing — no joint samples, link down; an answer brings the hand back at HOME.
    ``events``: goals, mode sets and fault resets in the order they were made.
    """

    def __init__(self, fault_reply=None) -> None:
        super().__init__()
        self.obs = replace(self.obs, fault_reset_ready=True)
        self.fault_reply = fault_reply
        self.fault_up = True
        self.stuck = False
        self.mode_answer: bool | None = True
        self.events: list[str] = []
        self.faults_dropped = self.modes_dropped = 0
        self._homing_since: float | None = None

    def set_mode(self, mode):
        self.events.append(mode)
        return mode

    def mode_result(self, handle):
        if self.mode_answer:
            self.obs = replace(self.obs, mode=handle)
        return self.mode_answer

    def drop_mode(self, handle):
        self.modes_dropped += 1

    def start_fault_reset(self):
        if not self.fault_up:
            return None
        self.events.append("fault_reset")
        self._homing_since = self.t
        self.obs = replace(self.obs, link=False)
        return len(self.events)

    def fault_reset_result(self, handle):
        if self.fault_reply is not None and self._homing_since is not None:
            self._homing_since = None
            if self.fault_reply[0]:
                self.stuck = False
                self.obs = replace(self.obs, link=True, positions=HOME)
        return self.fault_reply

    def drop_fault_reset(self, handle):
        self.faults_dropped += 1

    def observe(self):
        age = 0.01 if self._homing_since is None else self.t - self._homing_since + 0.01
        return replace(self.obs, now=self.t, joint_age=max(age, self.obs.joint_age))

    def publish(self, target):
        assert self.obs.mode == "tracking", "a goal the controller refuses"
        self.events.append("goal")
        super().publish(target)
        if not self.stuck:
            self.obs = replace(self.obs, positions=tuple(target))


def _go(orch: Orchestrator, io: FaultIo, seconds: float):
    return _ticks(orch, io, seconds, follow=False)


def _until_homing(io: FaultIo, **cfg) -> Orchestrator:
    """A run whose hand stopped following at step 2 and was just asked to reset."""
    orch = _running(io, **{"fault_recovery": 1, **cfg})
    _until_dwelling(orch, io)
    io.stuck = True
    while "fault_reset" not in io.events and orch.outcome is None:
        _go(orch, io, 0.02)
    assert "fault_reset" in io.events, orch.outcome
    return orch


def test_a_hand_that_stops_following_is_recovered_and_the_loop_starts_again():
    io = FaultIo()
    orch = _until_homing(io)
    sent = len(io.published)
    assert io.events[-2:] == ["damping", "fault_reset"]
    # Homing: silent, link down, mode damping — for longer than any of them may last otherwise.
    assert _go(orch, io, 9.0) is None
    assert len(io.published) == sent and io.events[-1] == "fault_reset"

    io.fault_reply = FAULT_OK
    answered = io.t
    while len(io.published) == sent and orch.outcome is None:
        _go(orch, io, 0.02)
    assert io.events[-3:] == ["fault_reset", "tracking", "goal"]
    assert io.published[-1] == STEPS[0].target_rad and io.t - answered >= SEED_S
    # The speed is planned from where the hand homed, not from where it got stuck.
    assert io.speed_sets[-1] == pytest.approx((STEPS[0].target_rad[1] - HOME[1]) / 1.0)

    cycle = orch.runner.cycle
    assert _go(orch, io, 10.0) is None and orch.runner.cycle > cycle
    faults = orch.summary()["fault_reset"]
    assert (faults["count"], faults["ok"], faults["failed"]) == (1, 1, 0)
    (record,) = faults["records"]
    assert (record["step"], record["preset"], record["cycle"]) == (2, "open", 1)
    assert "j1" in record["reason"] and record["result"] == FAULT_OK[1]
    assert record["seconds"] >= 9.0


def test_every_fault_reset_is_logged_with_its_number_and_counted():
    io = FaultIo(FAULT_OK)
    orch = _until_homing(io, heartbeat_s=5.0, duration_s=60.0)
    _go(orch, io, 10.0)  # recovered, and loops completed since
    io.stuck = True
    out = _go(orch, io, 200.0)
    assert out.code == 0, out.reason
    faults = out.summary["fault_reset"]
    assert (faults["count"], faults["ok"], faults["failed"]) == (2, 2, 0)
    assert [r["number"] for r in faults["records"]] == [1, 2]
    # What the operator looks for: each one as it begins, and the count at the end.
    for number in (1, 2):
        assert sum(f"FAULT RESET #{number}" in t for t in io.said) == 1
    assert "2 fault reset(s)" in io.said[-1]


def test_a_second_failure_before_a_loop_completes_ends_the_run():
    io = FaultIo(FAULT_OK)
    orch = _until_homing(io)
    while orch.runner.state != "dwelling":  # step 1 reached again
        _go(orch, io, 0.02)
    io.stuck = True
    out = _go(orch, io, 20.0)
    assert out.code == 1 and "not reached" in out.reason and "not recovered again" in out.reason
    assert io.events.count("fault_reset") == 1
    assert io.obs.mode == "tracking"


def test_the_limit_counts_recoveries_in_a_row():
    io = FaultIo(FAULT_OK)
    orch = _until_homing(io, fault_recovery=2)
    for _ in range(2):
        while orch.runner.state != "dwelling" and orch.outcome is None:
            _go(orch, io, 0.02)
        io.stuck = True
        while not io.published or (io.stuck and orch.outcome is None):
            _go(orch, io, 0.02)
    assert orch.outcome.code == 1 and io.events.count("fault_reset") == 2


@pytest.mark.parametrize("cfg", [{"fault_recovery": 0}, {}])
def test_without_the_option_the_run_ends_as_before(cfg):
    io = FaultIo(FAULT_OK)
    orch = _running(io, **cfg)
    _until_dwelling(orch, io)
    io.stuck = True
    out = _go(orch, io, 20.0)
    assert out.code == 1 and "not reached" in out.reason
    assert "damping" not in io.events and "fault_reset" not in out.summary
    assert "fault" not in io.said[-1] and "fault" not in _plan_text(io)


def test_a_simulated_hand_is_not_recovered_and_the_plan_says_so():
    io = FaultIo(FAULT_OK)
    io.obs = replace(io.obs, link_pubs=0, link=None, fault_reset_ready=False)
    orch = _running(io, fault_recovery=1)
    assert "fault recovery off (no hand driver" in _plan_text(io)
    _until_dwelling(orch, io)
    io.stuck = True
    out = _go(orch, io, 20.0)
    assert out.code == 1 and "damping" not in io.events


def test_the_plan_warns_that_the_hand_may_home_by_itself():
    io = FaultIo()
    _running(io, fault_recovery=1)
    assert "HOMES BY ITSELF" in _plan_text(io)


def test_a_driver_without_the_service_is_not_started_unless_the_option_is_off():
    verdict = assess(GOOD, cm_seen=True, fault_reset=True)
    assert verdict.kind == WAIT and "--fault-recovery 0" in verdict.reason
    assert assess(GOOD, cm_seen=True).kind == READY
    assert assess(replace(GOOD, fault_reset_ready=True), True, fault_reset=True).kind == READY
    sim = replace(GOOD, link_pubs=0, link=None)
    assert assess(sim, cm_seen=True, fault_reset=True).kind == READY


def test_a_stale_measurement_is_no_joint_that_does_not_follow():
    runner = SequenceRunner()
    runner.start(STEPS, "loop", 2.0, NAMES)
    for age, missed in ((0.01, True), (5.0, False), (None, False)):
        runner.rewind()
        runner.tick(0.0, (0.0, 0.0), 0.01)
        runner.on_sent(runner.token, 0.0)
        runner.tick(30.0, (0.0, 0.0), age)
        assert runner.aborted and runner.missed is missed, age


def test_a_dwell_drift_is_recovered():
    io = FaultIo(FAULT_OK)
    orch = _running(io, fault_recovery=1)
    _until_dwelling(orch, io)
    io.obs = replace(io.obs, positions=(0.5, 0.0))
    assert _go(orch, io, 10.0) is None
    (record,) = orch.summary()["fault_reset"]["records"]
    assert "drifted" in record["reason"] and record["step"] == 1 and record["ok"]


@pytest.mark.parametrize(
    "reply,change,recovered",
    [
        (RESET_OK, {"positions": (0.5, 0.0)}, True),
        ((False, "outcome=on_rejected on_result=2"), {}, True),
        ((False, "outcome=on_no_reply on_sends=3"), {}, False),
        ((False, "outcome=no_telemetry"), {}, False),
        (RESET_OK, {"link": False}, False),
        (None, {}, False),
    ],
)
def test_a_servo_reset_is_recovered_only_where_the_hand_talks(reply, change, recovered):
    io = FaultIo(FAULT_OK)
    io.reply = None
    orch = _running(io, servo_reset_every=1, fault_recovery=1)
    while not io.resets_at:
        _go(orch, io, 0.02)
    io.reply, io.obs = reply, replace(io.obs, **change)
    while orch.outcome is None and "fault_reset" not in io.events:
        _go(orch, io, 0.02)
    assert ("fault_reset" in io.events) is recovered
    if not recovered:
        assert orch.outcome.code == 1
        return
    io.reply = RESET_OK
    sent = len(io.published)
    while len(io.published) == sent and orch.outcome is None:
        _go(orch, io, 0.02)
    # Step 1 is not held for another servo reset; the next one is due a loop later.
    assert len(io.resets_at) == 1
    _go(orch, io, 5.0)
    assert len(io.resets_at) == 2 and orch.summary()["servo_reset"]["failure"] == ""


def test_a_recovery_after_completed_loops_asks_for_no_servo_reset_at_step_1():
    io = FaultIo(FAULT_OK)
    orch = _running(io, servo_reset_every=2, fault_recovery=1)
    while orch.runner.cycle < 2 or orch.runner.state != "dwelling":
        _go(orch, io, 0.02)
    assert len(io.resets_at) == 1
    io.stuck = True
    while "tracking" not in io.events:
        _go(orch, io, 0.02)
    _go(orch, io, 1.0)
    assert len(io.resets_at) == 1 and io.published[-1] == STEPS[0].target_rad
    assert orch.runner.cycle == 2


@pytest.mark.parametrize(
    "change,needle",
    [
        ({"estop": True}, "E-STOP"),
        ({"estop_pubs": 0}, "E-STOP"),
        ({"active_pubs": 0}, "controller manager"),
        ({"link_pubs": 0}, "link"),
        ({"goal_pubs": 2}, "another publisher"),
    ],
)
def test_everything_else_still_ends_the_run_while_recovering(change, needle):
    io = FaultIo()
    orch = _until_homing(io)
    sent = len(io.published)
    _go(orch, io, 0.1)
    io.obs = replace(io.obs, **change)
    out = _go(orch, io, 0.1)
    assert out.code == 1 and needle in out.reason
    assert "may still be homing" in out.reason and "damping" in out.reason
    assert len(io.published) == sent and io.faults_dropped == 1
    faults = out.summary["fault_reset"]
    assert (faults["count"], faults["failed"]) == (1, 1)


@pytest.mark.parametrize("change", [{"joint_age": 1.5}, {"link": False}, {"mode": "damping"}])
def test_what_a_recovery_excuses_ends_the_run_at_any_other_time(change):
    obs = replace(GOOD, **change)
    assert runtime_abort(obs, link_required=True)
    assert runtime_abort(obs, link_required=True, recovering=True) == ""


def test_a_failed_or_unanswered_reset_ends_the_run_in_damping():
    for reply, needle in (
        ((False, "outcome=failed result=2"), "outcome=failed"),
        (None, "did not answer"),
    ):
        io = FaultIo()
        orch = _until_homing(io)
        sent = len(io.published)
        io.fault_reply = reply
        out = _go(orch, io, ANSWER_TIMEOUT_S + 2.0)
        assert out.code == 1 and needle in out.reason and LEFT_DAMPING in out.reason
        assert io.events[-1] == "fault_reset" and io.obs.mode == "damping"
        assert len(io.published) == sent and out.summary["fault_reset"]["failed"] == 1


def test_no_reply_from_driver_warns_that_homing_may_continue():
    io = FaultIo()
    orch = _until_homing(io)
    io.fault_reply = (False, "outcome=no_reply")
    out = _go(orch, io, 0.1)
    assert out.code == 1 and "outcome=no_reply" in out.reason
    assert "hand may still be homing" in out.reason


@pytest.mark.parametrize("answer,needle", [(False, "refused"), (None, "unanswered")])
def test_without_damping_no_fault_reset_is_asked_for(answer, needle):
    io = FaultIo(FAULT_OK)
    io.mode_answer = answer
    orch = _running(io, fault_recovery=1)
    _until_dwelling(orch, io)
    io.stuck = True
    out = _go(orch, io, 20.0)
    assert out.code == 1 and needle in out.reason and "no fault reset" in out.reason
    assert "fault_reset" not in io.events


@pytest.mark.parametrize("mode,age", [("damping", 0.0), ("tracking", None), ("tracking", 60.0)])
def test_a_hand_somebody_let_go_is_not_homed(mode, age):
    """The run knew ``tracking`` from a read made before the hand was missed; a new
    one says damping, or there is none."""
    io = FaultIo(fault_reply=FAULT_OK)
    orch = _running(io, fault_recovery=1)
    _until_dwelling(orch, io)
    io.stuck = True
    while orch._recovery is None and orch.outcome is None:
        _go(orch, io, 0.02)
    io.obs = replace(io.obs, mode=mode, mode_age=age)
    out = _go(orch, io, 5.0)
    assert out.code == 1 and "no fault reset was asked for" in out.reason
    assert set(io.events) == {"goal"}, "neither the hand nor the mode is touched"


def test_ctrl_c_or_the_duration_during_a_recovery_finishes_it_first():
    io = FaultIo()
    orch = _until_homing(io)
    sent = len(io.published)
    io._interrupts = 1
    assert _go(orch, io, 1.0) is None
    io.fault_reply = FAULT_OK
    out = _go(orch, io, 5.0)
    assert out.code == 0 and "Ctrl-C" in out.reason and "fault reset #1" in out.reason
    assert len(io.published) == sent and io.obs.mode == "tracking"

    io = FaultIo()
    orch = _until_homing(io)
    io._interrupts = 2
    out = _go(orch, io, 0.1)
    assert out.code == 130 and "may still be homing" in out.reason


def test_abort_with_pending_tracking_reports_the_mode_as_uncertain():
    io = FaultIo(FAULT_OK)
    orch = _until_homing(io)
    io.mode_answer = None
    while "tracking" not in io.events:
        _go(orch, io, 0.02)
    io.obs = replace(io.obs, estop=True)
    out = _go(orch, io, 0.1)
    assert out.code == 1 and MODE_UNKNOWN in out.reason
    assert LEFT_DAMPING not in out.reason


def test_abort_after_tracking_confirmation_does_not_claim_damping():
    io = FaultIo(FAULT_OK)
    orch = _until_homing(io)
    while io.obs.mode != "tracking":
        _go(orch, io, 0.02)
    io.obs = replace(io.obs, estop=True)
    out = _go(orch, io, 0.1)
    assert out.code == 1 and LEFT_TRACKING in out.reason
    assert LEFT_DAMPING not in out.reason


def test_unanswered_tracking_change_may_still_apply():
    io = FaultIo(FAULT_OK)
    orch = _until_homing(io)
    io.mode_answer = None
    out = _go(orch, io, 5.0)
    assert out.code == 1 and "unanswered" in out.reason
    assert MODE_UNKNOWN in out.reason
    assert LEFT_DAMPING not in out.reason


@pytest.mark.parametrize(
    "spoil,left",
    [
        ({"link": False}, LEFT_DAMPING),
        ({"joint_age": 5.0}, LEFT_DAMPING),
        ("tracking refused", LEFT_DAMPING),
        ("no parameter service", LEFT_DAMPING),
        ("mode unchanged", LEFT_TRACKING),
    ],
)
def test_a_homed_hand_that_cannot_go_on_gets_no_goal_and_the_mode_is_told(spoil, left):
    io = FaultIo()
    orch = _until_homing(io)
    sent = len(io.published)
    io.fault_reply = FAULT_OK
    if isinstance(spoil, dict):
        answer = io.fault_reset_result

        def spoiled(handle):
            result = answer(handle)
            io.obs = replace(io.obs, **spoil)
            return result

        io.fault_reset_result = spoiled
    elif spoil == "tracking refused":
        io.mode_answer = False
    elif spoil == "no parameter service":
        io.set_mode = lambda mode: None
    else:
        io.mode_result = lambda handle: True
    out = _go(orch, io, 10.0)
    assert out.code == 1 and left in out.reason
    assert len(io.published) == sent and out.summary["fault_reset"]["failed"] == 1


@pytest.mark.parametrize("gone", ["fault_reset", "parameters"])
def test_a_service_gone_at_the_recovery_asks_the_hand_for_nothing(gone):
    io = FaultIo(FAULT_OK)
    orch = _running(io, fault_recovery=1)
    _until_dwelling(orch, io)
    if gone == "fault_reset":
        io.fault_up = False
    else:
        io.set_mode = lambda mode: None
    io.stuck = True
    out = _go(orch, io, 20.0)
    assert out.code == 1 and "no fault reset was asked for" in out.reason
    assert "fault_reset" not in io.events


def test_a_second_ctrl_c_during_a_refused_servo_reset_starts_no_recovery():
    io = FaultIo(FAULT_OK)
    io.reply = None
    orch = _running(io, servo_reset_every=1, fault_recovery=1)
    while not io.resets_at:
        _go(orch, io, 0.02)
    io._interrupts = 2
    io.reply = (False, "outcome=on_rejected on_result=2")
    out = _go(orch, io, 1.0)
    assert out.code == 1 and "servos may be OFF" in out.reason
    assert "damping" not in io.events and "fault_reset" not in io.events
    assert out.summary["servo_reset"]["failure"]


def test_a_completed_servo_reset_refills_the_recoveries():
    io = FaultIo(FAULT_OK)
    orch = _running(io, servo_reset_every=1, fault_recovery=1)
    for n in (1, 2):
        resets = len(io.resets_at)
        while len(io.resets_at) == resets or orch.runner.state != "dwelling":
            _go(orch, io, 0.02)
            assert orch.outcome is None, orch.outcome
        io.stuck = True
        while io.events.count("fault_reset") < n:
            _go(orch, io, 0.02)
            assert orch.outcome is None, orch.outcome


def test_step_1_after_a_recovery_is_never_faster_than_a_second():
    quick = (replace(STEPS[0], time_s=0.3), STEPS[1])
    io = FaultIo(FAULT_OK)
    orch = _until_homing(io, inputs=f.RunInputs(quick, 2.0, "/p.json", "/s.json"))
    first = len(io.speed_sets)
    while len(io.speed_sets) == first:
        _go(orch, io, 0.02)
    distance = quick[0].target_rad[1] - HOME[1]
    assert io.speed_sets[-1] == pytest.approx(distance / MIN_FIRST_MOVE_S)
    _go(orch, io, 0.1)
    assert orch.runner.expected_s >= MIN_FIRST_MOVE_S


def test_fault_recovery_is_on_by_default_and_checked(capsys):
    assert cli.build_parser().parse_args(LOOP_1H_YES).fault_recovery > 0
    assert cli.main([*LOOP_1H_YES, "--fault-recovery", "-1"]) == 2
    assert "--fault-recovery" in capsys.readouterr().err


def test_the_shipped_fault_reset_fits_the_watchdog_and_the_wait():
    """The controller manager's device timeout is the only automatic E-STOP for a silent
    hand: shorter than a recovery's silence, every recovery would end in an E-STOP."""
    from integrated_bringup.demo_sequence.ros_io import FAULT_RESET_SERVICES

    assert set(FAULT_RESET_SERVICES) == set(cli.ROBOTS)
    for robot, service in FAULT_RESET_SERVICES.items():
        driver, stack = (
            yaml.safe_load((CONFIG_DIR / robot / name).read_text())["/**"]["ros__parameters"]
            for name in ("udp_hand_node_p2.yaml", "robot.yaml")
        )
        assert driver["fault_reset_service"] == service
        assert driver["fault_reset_method"] in ("driver_reset", "fault_clear")
        complete = driver["fault_reset_complete_timeout_s"]
        # hand_fault_reset.hpp: + 0.5 s to steady telemetry, + 1.0 s to a command on
        # the pose; the node answers 0.5 s after that at the latest.
        (watchdog_ms,) = stack["device_timeout_values"]
        assert watchdog_ms / 1000.0 >= complete + 0.5 + 1.0
        assert complete + 2.0 + 0.5 <= ANSWER_TIMEOUT_S


def test_cli_wait_covers_the_maximum_driver_timeout():
    # hand_fault_reset.hpp permits 60 s + 0.5 s telemetry + 1 s rejoin;
    # udp_hand_node_publish.cpp adds 0.5 s service reply slack.
    assert ANSWER_TIMEOUT_S > 60.0 + 0.5 + 1.0 + 0.5
