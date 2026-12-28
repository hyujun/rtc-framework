"""tools/standing_eval/terrain_report.py (source tree): a run_arms run directory read back — its
own terrain, script and command start reach the summary; an unreadable run is an error line,
not a verdict.
"""

from __future__ import annotations

import csv
import importlib.util
import json
from pathlib import Path

import numpy as np

from rtc_tools.analysis import stance_metrics as sm, walk_metrics as wm

_PATH = Path(__file__).resolve().parents[1] / "tools" / "standing_eval" / "terrain_report.py"
_SPEC = importlib.util.spec_from_file_location("standing_eval_terrain_report", _PATH)
terrain_report = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(terrain_report)

DT = 0.01
T0 = 6.0  # the command's start on the simulator's time
Z0 = 0.76
SLOPE = 0.05  # tan of the terrain's pitch, about


def _write(path: Path, columns: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(columns)
        writer.writerows(zip(*columns.values(), strict=True))


def make_run(out: Path, k: int, spec: str | None, *, fault_at: float | None = None) -> Path:
    """A robot that glides the forward script on both feet, down the spec's slope."""
    run = out / f"walk_{k}"
    script = wm.COMMAND_SCRIPTS["forward"]
    t = np.arange(3.0, T0 + wm.script_length(script) + 1.0, DT)
    cmd = np.array([wm.command_at(script, x - T0)[0] for x in t])
    px = np.cumsum(cmd) * DT
    ground = -SLOPE * px if spec else np.zeros(len(t))
    samples = [
        sm.Sample(
            float(x),
            (px[i], 0.0, Z0 + ground[i]),
            (1.0, 0.0, 0.0, 0.0),
            ((px[i], 0.1, ground[i]), (px[i], -0.1, ground[i])),
            (160.0, 160.0),
        )
        for i, x in enumerate(t)
    ]
    run.mkdir(parents=True)
    sm.write_csv(run / "stance.csv", samples, 2, sim_t=list(t))
    fault = (t >= fault_at).astype(float) if fault_at is not None else np.zeros(len(t))
    tick = np.arange(len(t), dtype=float)
    _write(
        run / terrain_report.walk_gate.DIAG,
        {
            "t_relative_s": t - 2.0,
            "tick": tick,
            "cmd_vx": cmd,
            "contact_mask": np.full(len(t), 3.0),
            "fault_latched": fault,
            "fault_cause": fault * 5.0,
            "lambda_left_fz": np.full(len(t), 160.0),
            "lambda_right_fz": np.full(len(t), 160.0),
        },
    )
    _write(
        run / terrain_report.walk_gate.TRUTH,
        {
            "tick": tick,
            "truth_mask": np.full(len(t), 7.0),
            "truth_grf_left_fz": np.full(len(t), 160.0),
            "truth_grf_right_fz": np.full(len(t), 160.0),
        },
    )
    note = {
        "arm": "walk",
        "k": k,
        "z_ref": Z0,
        "stop_window": 3.0,
        "script": "forward",
        "twist_events": [{"event": "start", "start_sim": T0, "activation_sim": 2.0}],
    }
    if spec:
        note["terrain"] = {"spec": spec, "loaded": True}
    (run / "run.json").write_text(json.dumps(note))
    return run


def test_each_run_is_read_on_its_own_terrain(tmp_path, capsys):
    tilt = "tilt:pitch=-2.8624"  # atan(0.05)
    make_run(tmp_path, 0, None)
    make_run(tmp_path, 1, tilt)
    make_run(tmp_path, 2, tilt, fault_at=T0 + 6.0)
    assert terrain_report.main([str(tmp_path)]) == 0
    flat, slope, failed = json.loads((tmp_path / "terrain_report.json").read_text())
    assert flat["terrain"] == "flat" and flat["completed"] is True
    # 7.5 m down the slope: 0.375 m under the start, and not a fall.
    assert slope["terrain"] == tilt and slope["completed"] is True and slope["fallen"] is False
    assert abs(slope["support_rise_end"] + 0.375) < 2e-3
    assert abs(slope["loaded_foot_residual"]["max"]) < 1e-4  # the feet are on the spec's terrain
    assert slope["base_over_support"]["height_vs_support_max"] < 1e-9
    assert failed["completed"] is False and failed["fault_cause"] == "plan loss"
    assert abs(failed["failure"]["t_since_start_s"] - 6.0) < 2 * DT
    lines = capsys.readouterr().out.splitlines()
    assert "COMPLETED" in lines[0] and "COMPLETED" in lines[1]
    assert "FAILED fault at 6.0" in lines[2] and "(plan loss)" in lines[2]


def test_a_run_is_judged_by_the_fall_criterion_it_recorded(tmp_path, capsys):
    run = make_run(tmp_path, 0, None)
    note = json.loads((run / "run.json").read_text())
    off = {"tilt_rad": None, "drop_m": None}
    (run / "run.json").write_text(json.dumps({**note, "fall_criterion": off}))
    make_run(tmp_path, 1, None)  # recorded before the key: every condition on
    assert terrain_report.main([str(tmp_path)]) == 0
    unjudged, judged = json.loads((tmp_path / "terrain_report.json").read_text())
    assert unjudged["fallen"] is None and unjudged["completed"] is None
    assert judged["fallen"] is False and judged["completed"] is True
    assert "NOT JUDGED" in capsys.readouterr().out.splitlines()[0]


def test_a_run_it_cannot_read_is_an_error_not_a_verdict(tmp_path, capsys):
    assert terrain_report.main([str(tmp_path)]) == 2  # no run at all
    run = make_run(tmp_path, 0, None)
    note = json.loads((run / "run.json").read_text())
    (run / "run.json").write_text(json.dumps({**note, "twist_events": []}))
    broken = make_run(tmp_path, 1, None)
    (broken / "stance.csv").unlink()
    refused = make_run(tmp_path, 2, "tilt:pitch=2")
    note = json.loads((refused / "run.json").read_text())
    (refused / "run.json").write_text(
        json.dumps({**note, "error": "the simulator did not load the terrain's model"})
    )
    assert terrain_report.main([str(tmp_path)]) == 1
    reports = json.loads((tmp_path / "terrain_report.json").read_text())
    assert "no sim-time start" in reports[0]["error"]
    assert "FileNotFoundError" in reports[1]["error"]
    assert "did not load" in reports[2]["error"] and reports[2]["terrain"] == "tilt:pitch=2"
    assert capsys.readouterr().out.count("ERROR") == 3


URDF = """<robot name="r">
  <link name="base"/><link name="a"/><link name="b"/><link name="c"/><link name="d"/>
  <joint name="ankle_roll" type="revolute"><parent link="base"/><child link="a"/>
    <limit lower="-0.25" upper="0.25" effort="1" velocity="1"/></joint>
  <joint name="knee" type="revolute"><parent link="a"/><child link="b"/>
    <limit lower="0" upper="2" effort="1" velocity="1"/></joint>
  <joint name="wheel" type="continuous"><parent link="b"/><child link="c"/></joint>
  <joint name="mount" type="fixed"><parent link="c"/><child link="d"/></joint>
</robot>
"""


def test_the_joints_margins_come_from_the_urdf_run_json_names(tmp_path):
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(URDF)
    run = make_run(tmp_path / "out", 0, None)
    note = json.loads((run / "run.json").read_text())
    (run / "run.json").write_text(
        json.dumps({**note, "provenance": {"model_match": {"urdf": str(urdf)}}})
    )
    t = np.arange(3.0, T0 + 30.0, DT)
    _write(
        (run / terrain_report.walk_gate.DIAG).with_name("body_state.csv"),
        {
            "t_relative_s": t - 2.0,
            "actual_pos_ankle_roll": np.full(len(t), -0.21),
            "actual_pos_knee": np.full(len(t), 0.5),
            "actual_pos_wheel": t,  # no range: not read
        },
    )
    assert terrain_report.joint_limits({}) is None
    broken = tmp_path / "broken.urdf"
    broken.write_text("<robot name='b'><joint")  # a model that does not parse: no limits
    assert (
        terrain_report.joint_limits({"provenance": {"model_match": {"urdf": str(broken)}}}) is None
    )
    assert terrain_report.joint_limits(json.loads((run / "run.json").read_text())) == {
        "ankle_roll": (-0.25, 0.25),
        "knee": (0.0, 2.0),
    }
    m = terrain_report.report(run)["joint_limit_margin"]["walking_min"]
    assert list(m) == ["ankle_roll", "knee"]
    assert abs(m["ankle_roll"] - 0.04) < 1e-9 and abs(m["knee"] - 0.5) < 1e-9
    bare = make_run(tmp_path / "bare", 0, None)  # no provenance: no margins, still a report
    assert terrain_report.report(bare)["joint_limit_margin"] is None
