"""tools/standing_eval/walk_gate.py (not installed — read from the source tree).

What the walking judge reads off a run: the controller's cumulative MPC
counter line, the CM's refused-output lines, the gait order of the shipped
table, a check's verdict on a missing value, and the E-STOP edge of a
walk_estop run.
"""

from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path

import pytest

_PATH = Path(__file__).resolve().parents[1] / "tools" / "standing_eval" / "walk_gate.py"
_SPEC = importlib.util.spec_from_file_location("standing_eval_walk_gate", _PATH)
walk_gate = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(walk_gate)

GAIT_YAML = (
    Path(__file__).resolve().parents[1]
    / "config"
    / "g1_loco"
    / "controllers"
    / "locomotion"
    / "gait.yaml"
)

MPC_LINE = (
    "[INFO] [1.0] [integrated_bringup.locomotion_controller]: [locomotion] mpc: solves {n} "
    "(failed 0, deadline miss 1, withheld 2, overrun 3), solve p50 120.5 ms p99 180.0 ms; "
    "refused: epoch 0 state 0 age {age} dim 0 implausible 0 (last check 0)\n"
)


def test_the_last_counter_line_is_read(tmp_path):
    log = tmp_path / "launch.log"
    log.write_text("[INFO] boot\n")
    assert walk_gate.mpc_counters(log) is None
    log.write_text(MPC_LINE.format(n=10, age=4) + MPC_LINE.format(n=20, age=5))
    c = walk_gate.mpc_counters(log)
    assert c["solves"] == 20 and c["refused_age"] == 5 and c["overrun"] == 3
    assert c["solve_p99_ms"] == 180.0
    assert "gain_node_clamps" not in c, "a line without the Riccati counters omits them"
    assert walk_gate.mpc_counters(tmp_path / "missing.log") is None


def test_the_riccati_counters_are_read_at_the_lines_end(tmp_path):
    log = tmp_path / "launch.log"
    log.write_text(
        MPC_LINE.format(n=10, age=4).replace(
            "(last check 0)",
            "(last check 0, held 7); riccati: gain node clamps 12, feedback skips 3",
        )
    )
    c = walk_gate.mpc_counters(log)
    assert c["gain_node_clamps"] == 12 and c["feedback_skips"] == 3
    assert c["implausible"] == 0 and c["refused_age"] == 4


def test_the_cms_refusals_are_counted(tmp_path):
    log = tmp_path / "launch.log"
    log.write_text(
        "[WARN] Command-type rejected on the RT path: x\n[INFO] ok\n" + MPC_LINE.format(n=1, age=0)
    )
    assert walk_gate.cm_rejected_lines(log) == 1, "the MPC's own `refused:` line is not the CM's"


def test_the_gait_order_is_the_shipped_sequence():
    assert walk_gate.gait_names(GAIT_YAML) == ["stance", "slow_walk", "walk"]


def test_the_walk_period_is_the_walk_gaits_last_switching_time(tmp_path):
    y = tmp_path / "gait.yaml"
    y.write_text(
        "locomotion_controller:\n  gait:\n    sequence: [stance, walk]\n    gaits:\n"
        "      stance: {switching_times: [0.0, 0.5]}\n"
        "      walk: {switching_times: [0.0, 0.4, 0.5, 0.9, 1.0]}\n"
    )
    assert walk_gate.walk_period(y) == 1.0
    with pytest.raises(ValueError):
        walk_gate.walk_period(y, walk_gait="trot")
    y.write_text(
        "locomotion_controller:\n  gait:\n    sequence: [walk]\n    gaits:\n      walk: {switching_times: [0.0, 0.0]}\n"
    )
    with pytest.raises(ValueError):
        walk_gate.walk_period(y)
    # The shipped table has one, and the windows it gives fit the script.
    shipped = walk_gate.walk_period(GAIT_YAML)
    assert shipped > 0.0
    assert walk_gate.wm.windows_fit(shipped) is None


def test_a_gait_table_the_windows_cannot_use_is_refused_up_front(tmp_path, capsys):
    head = "locomotion_controller:\n  gait:\n    sequence: [stance, walk]\n    gaits:\n"
    for body, why in (
        ("      walk: {switching_times: [0.0, 0.5, 1.0, 1.5, 2.1]}\n", "longer than B"),
        ("      stance: {switching_times: [0.0, 0.5]}\n", "no `walk` gait"),
    ):
        y = tmp_path / "gait.yaml"
        y.write_text(head + body)
        with pytest.raises(SystemExit) as e:
            walk_gate.main([str(tmp_path), "--gait-yaml", str(y)])
        assert e.value.code == 2
        assert why in capsys.readouterr().err


def test_a_run_of_another_command_script_is_refused_not_graded(tmp_path, capsys):
    for name, note in (
        ("walk_0", {}),
        ("walk_1", {"script": "walk"}),
        ("walk_2", {"script": "curve"}),
    ):
        (tmp_path / name).mkdir()
        (tmp_path / name / "run.json").write_text(json.dumps(note))
    for extra in ([], ["--probe"]):
        with pytest.raises(SystemExit) as e:
            walk_gate.main([str(tmp_path), "--gait-yaml", str(GAIT_YAML), *extra])
        assert e.value.code == 2
        err = capsys.readouterr().err
        assert "walk_2:curve" in err
        assert "walk_0" not in err and "walk_1" not in err


def test_a_missing_value_fails_its_check():
    assert not walk_gate.check("x", None, 1.0, "<=")["pass"]
    assert not walk_gate.check("x", math.nan, 1.0, "<=")["pass"]
    assert walk_gate.check("x", 1.0, 1.0, "<=")["pass"]
    assert walk_gate.check("x", 0, 0, "==")["pass"]


def _estop_run(tmp_path: Path, mode_under_estop: int, fault_jump: bool) -> Path:
    run = tmp_path / "walk_estop_0"
    diag_dir = run / walk_gate.DIAG.parent
    diag_dir.mkdir(parents=True)
    cols = ["t_relative_s", "tick", "estop", "mode", "fault_count", "base_pz"]
    rows = []
    for i in range(20):
        est = int(i >= 10)
        mode = mode_under_estop if est else 1
        fault = 1 if (fault_jump and i >= 15) else 0
        rows.append([i * 0.002, i, est, mode, fault, 0.75 - 0.001 * max(0, i - 10)])
    (run / walk_gate.DIAG).write_text(
        ",".join(cols) + "\n" + "".join(",".join(str(v) for v in r) + "\n" for r in rows)
    )
    (run / "run.json").write_text(
        json.dumps({"events": [{"name": "trigger_estop", "ok": True}], "windows": {}})
    )
    (run / "launch.log").write_text("")
    return run


def test_the_estop_edge_passes_when_held_waiting_and_fault_free(tmp_path):
    r = walk_gate.judge_estop(_estop_run(tmp_path, mode_under_estop=0, fault_jump=False))
    assert r["pass"], r["failed"]
    assert r["report"]["z_at_trigger"] == 0.75
    assert r["report"]["trigger_t_s"] == 10 * 0.002


def test_the_estop_edge_fails_on_a_mode_or_a_fault(tmp_path):
    r = walk_gate.judge_estop(_estop_run(tmp_path, mode_under_estop=1, fault_jump=True))
    assert set(r["failed"]) == {"not_waiting_under_estop", "fault_count_change"}


def _stance_csv(path, sim_t=None):
    """A 20 s recording at 10 Hz of a still robot; the wall stamps run at 0.5 × the sim's."""
    from rtc_tools.analysis import stance_metrics as sm

    samples = [
        sm.Sample(
            t=1000.0 + 0.2 * i,
            pos=(0.0, 0.0, 0.76),
            quat=(1.0, 0.0, 0.0, 0.0),
            feet=((0.0, 0.1, 0.0), (0.0, -0.1, 0.0)),
            loads=(100.0, 100.0),
        )
        for i in range(100)
    ]
    sm.write_csv(path, samples, 2, sim_t)
    return samples


def test_the_stop_window_is_cut_on_sim_t_when_the_recording_has_it(tmp_path, monkeypatch):
    cut = {}
    real = walk_gate.sm.compute

    def spy(tail, **kw):
        cut["n"] = len(tail)
        return real(tail, **kw)

    monkeypatch.setattr(walk_gate.sm, "compute", spy)
    monkeypatch.setattr(walk_gate, "load_diag", lambda run: (None, {"t_relative_s": [0.0, 20.0]}))
    monkeypatch.setattr(walk_gate, "height_vs_plan", lambda *a: 0.0)
    # wall 0.2 s apart, sim 0.1 s apart (rtf 0.5): the last 3 sim s hold 31 rows
    _stance_csv(tmp_path / "stance.csv", [0.1 * i for i in range(100)])
    walk_gate.control_stop_window([tmp_path], 3.0, 1.0, 0.76)
    assert cut["n"] == 31
    # without the column the wall window is window / rtf: rtf 1 → 3 wall s = 16 rows
    _stance_csv(tmp_path / "stance.csv")
    walk_gate.control_stop_window([tmp_path], 3.0, 1.0, 0.76)
    assert cut["n"] == 16


def test_the_probe_does_not_apply_to_lockstep_runs(tmp_path, capsys):
    for name in ("walk_0", "mpc_0"):
        (tmp_path / name).mkdir()
        (tmp_path / name / "run.json").write_text(json.dumps({"mpc_sync": "lockstep"}))
    assert walk_gate.main([str(tmp_path), "--gait-yaml", str(GAIT_YAML), "--probe"]) == 0
    assert "does not apply" in capsys.readouterr().out
    assert not (tmp_path / "walk_probe.json").exists()
    (tmp_path / "walk_0" / "run.json").write_text(json.dumps({"mpc_sync": "free_run"}))
    assert not walk_gate.all_lockstep(tmp_path)


def test_the_step_limit_is_a_share_of_the_touch_downs_the_gait_schedules(tmp_path):
    assert walk_gate.touchdowns_per_cycle(GAIT_YAML) == 2  # a biped walk: one per foot
    # the limit the judge had as a constant: 14 steps at the 1.4 s cycle
    assert walk_gate.steps_min(1.4, 2) == 14
    # the same share of a shorter cycle's schedule is more steps
    assert walk_gate.steps_min(walk_gate.walk_period(GAIT_YAML), 2) == math.ceil(
        0.7 * 2 * 14.0 / walk_gate.walk_period(GAIT_YAML)
    )
    assert walk_gate.steps_min(1.0, 2) == 20  # 19.6 rounds up
    assert walk_gate.steps_min(2.8, 4) == 14  # twice the touch-downs at twice the cycle
    y = tmp_path / "gait.yaml"
    y.write_text(
        "gait:\n  sequence: [walk]\n  gaits:\n"
        "    walk: {modes: [[a, b]], switching_times: [0.0, 1.0]}\n"
    )
    with pytest.raises(ValueError, match="no touch-down"):
        walk_gate.touchdowns_per_cycle(y)
    y.write_text("gait:\n  sequence: [walk]\n  gaits:\n    walk: {switching_times: [0.0, 1.0]}\n")
    with pytest.raises(ValueError, match="modes"):
        walk_gate.touchdowns_per_cycle(y)


def test_the_joint_speeds_are_the_peaks_of_the_scripts_rows():
    import numpy as np

    t = np.arange(10) * 0.1
    diag = {
        "t_relative_s": t,
        "v_knee": np.array([9.0, 1.0, -3.0, 2.0, 1.0, 1.0, 1.0, 1.0, 1.0, 8.0]),
        "v_hip": np.array([0.0, 0.5, 0.5, np.nan, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5]),
        "tick_count": np.arange(10) + 100.0,
    }
    header = ["t_relative_s", "v_knee", "v_hip", "v_absent", "tau_servo_knee"]
    r = walk_gate.joint_speeds(header, diag, 0.1, 0.9)  # rows 1 … 8: the 9.0 and 8.0 are outside
    assert r["peak"] == 3.0 and r["peak_joint"] == "knee"
    assert r["joints"]["hip"]["max"] == 0.5  # the NaN row is left out
    assert set(r["joints"]) == {"knee", "hip"}
    assert walk_gate.joint_speeds(["t_relative_s"], diag, 0.0, 1.0) is None
    assert walk_gate.tick_count_at(diag, 0.25) == 103  # the first row at or after
    assert walk_gate.tick_count_at(diag, 5.0) is None


def test_a_path_is_the_planar_base_position_from_its_start_on_a_fixed_grid():
    import numpy as np

    t = np.arange(0.0, 3.0, 0.002)
    diag = {"t_relative_s": t, "base_px": 5.0 + 0.5 * t, "base_py": -2.0 + 0.0 * t}
    path = walk_gate.trajectory_path(diag, 1.0, 2.0, step=0.1)
    assert path.shape == (11, 2)
    np.testing.assert_allclose(path[:, 0], 0.05 * np.arange(11), atol=1e-12)
    np.testing.assert_allclose(path[:, 1], 0.0, atol=1e-12)

    # A NaN row is dropped and the hole bridged; a hole longer than cover_tol
    # leaves no path.
    holed = {k: v.copy() for k, v in diag.items()}
    holed["base_px"][700] = np.nan
    np.testing.assert_allclose(walk_gate.trajectory_path(holed, 1.0, 2.0, step=0.1), path)
    gap = {k: v.copy() for k, v in diag.items()}
    gap["base_py"][(t > 1.2) & (t < 1.6)] = np.nan
    assert walk_gate.trajectory_path(gap, 1.0, 2.0, step=0.1, cover_tol=0.5) is not None
    assert walk_gate.trajectory_path(gap, 1.0, 2.0, step=0.1, cover_tol=0.3) is None

    # A log that ends within cover_tol of t1 holds its last position; one that
    # ends earlier, starts after t0, runs back in time or lacks a column has none.
    short = {k: v[t < 1.95] for k, v in diag.items()}
    held = walk_gate.trajectory_path(short, 1.0, 2.0, step=0.1, cover_tol=0.1)
    assert held.shape == (11, 2)
    assert held[-1, 0] == pytest.approx(0.5 * (t[t < 1.95][-1] - 1.0))
    assert walk_gate.trajectory_path(short, 1.0, 2.0, step=0.1, cover_tol=0.01) is None
    assert walk_gate.trajectory_path(diag, -0.5, 2.0, step=0.1) is None
    back = {k: v.copy() for k, v in diag.items()}
    back["t_relative_s"][900] = back["t_relative_s"][899]
    assert walk_gate.trajectory_path(back, 1.0, 2.0, step=0.1) is None
    assert walk_gate.trajectory_path({"t_relative_s": t, "base_px": t}, 1.0, 2.0) is None


def _path(offset_y: float, n: int = 5):
    import numpy as np

    # A straight walk along x that has drifted `offset_y` sideways by its last
    # sample (linearly, from 0 at the start).
    s = np.linspace(0.0, 1.0, n)
    return np.stack([s, offset_y * s], axis=1)


def _walk(*offsets):
    return [{"report": {"trajectory_path": None if o is None else _path(o)}} for o in offsets]


def test_runs_whose_paths_stay_within_the_link_are_one_trajectory():
    walk = _walk(0.0, 0.02, 0.01)
    out = walk_gate.group_trajectories(walk, link_m=0.03)
    assert out["trajectories"] == 1 and out["unplaced_runs"] == 0
    assert [r["report"]["trajectory"] for r in walk] == [0, 0, 0]
    assert all("trajectory_path" not in r["report"] for r in walk)
    assert out["pair_distance_min_m"] == pytest.approx(0.01)
    assert out["pair_distance_median_m"] == pytest.approx(0.01)
    assert out["join_all_m"] == pytest.approx(0.01)


def test_single_linkage_chains_runs_further_apart_than_the_link():
    # A–B 2 cm, B–C 2 cm, A–C 4 cm: one cluster at 3 cm, and the link that
    # joins all three is the longest chain edge, not A–C.
    out = walk_gate.group_trajectories(_walk(0.0, 0.02, 0.04), link_m=0.03)
    assert out["trajectories"] == 1
    assert out["join_all_m"] == pytest.approx(0.02)


def test_runs_further_apart_than_the_link_are_separate_trajectories():
    walk = _walk(0.0, 0.2, 0.0, 0.21)
    out = walk_gate.group_trajectories(walk, link_m=0.03)
    assert out["trajectories"] == 2
    assert [r["report"]["trajectory"] for r in walk] == [0, 1, 0, 1]
    assert out["join_all_m"] == pytest.approx(0.2)
    # The link is inclusive: a distance at it links, one just above it does not.
    assert walk_gate.group_trajectories(_walk(0.0, 0.03), link_m=0.03)["trajectories"] == 1
    assert walk_gate.group_trajectories(_walk(0.0, 0.0301), link_m=0.03)["trajectories"] == 2


def test_a_run_without_a_path_adds_no_sample():
    walk = [*_walk(0.0, None, 0.01), {"error": "no rows"}]
    out = walk_gate.group_trajectories(walk, link_m=0.03)
    assert out["trajectories"] == 1 and out["unplaced_runs"] == 2
    assert [r.get("report", {}).get("trajectory") for r in walk] == [0, None, 0, None]

    one = walk_gate.group_trajectories(_walk(0.0), link_m=0.03)
    assert one["trajectories"] == 1
    assert one["pair_distance_min_m"] is None and one["join_all_m"] is None
    none = walk_gate.group_trajectories([], link_m=0.03)
    assert none["trajectories"] == 0 and none["pair_distance_median_m"] is None
    json.dumps(none, allow_nan=False)  # strict JSON: None, never NaN


def test_paths_of_different_lengths_are_never_linked():
    assert walk_gate.trajectory_distance(_path(0.0, 5), _path(0.0, 6)) == math.inf
    walk = [
        {"report": {"trajectory_path": _path(0.0, 5)}},
        {"report": {"trajectory_path": _path(0.0, 6)}},
    ]
    out = walk_gate.group_trajectories(walk, link_m=1.0)
    assert out["trajectories"] == 2 and out["pair_distance_min_m"] is None
    assert out["join_all_m"] is None
    json.dumps(out, allow_nan=False)  # never Infinity


def test_runs_from_different_start_points_on_one_path_are_one_trajectory():
    # The planned touch-down ticks no longer decide it — they told apart runs
    # whose paths stayed within cm of each other. The paths, each from its own
    # start, do.
    import numpy as np

    t = np.arange(0.0, 2.0, 0.002)
    a = {"t_relative_s": t, "base_px": 0.3 * t, "base_py": 0.0 * t}
    b = {"t_relative_s": t, "base_px": 1.0 + 0.3 * t, "base_py": 0.5 + 0.001 * t}
    walk = [
        {"report": {"trajectory_path": walk_gate.trajectory_path(d, 0.5, 1.5)}} for d in (a, b)
    ]
    assert walk_gate.group_trajectories(walk)["trajectories"] == 1


def test_every_command_cell_is_held_to_the_same_step_count():
    nominal = walk_gate.steps_min(1.1, 2)
    for scale, delay in ((0.97, 0.0), (1.03, 0.999), (1.0, 0.5)):
        assert walk_gate.steps_min(1.1, 2, walk_gate.wm.walk_cell(scale, delay)) == nominal


def test_a_cell_run_is_summarised_on_its_own_script(monkeypatch, tmp_path):
    seen = {}

    def summary(header, diag, gaits, walk_gait="walk", stance_gait=None, script=None, **kw):
        seen.update(stance_gait=stance_gait, script=script)
        return {"error": "stub"}

    monkeypatch.setattr(walk_gate, "load_diag", lambda run: ([], {}))
    monkeypatch.setattr(walk_gate, "load_truth", lambda run, diag: None)
    monkeypatch.setattr(walk_gate.wm, "walk_summary", summary)
    run = tmp_path / "walk_0"
    run.mkdir()
    cell = {"scale": 1.02, "yaw_delay_s": 0.4}
    (run / "run.json").write_text(json.dumps({"script": "walk", "cell": cell}))
    r = walk_gate.judge_walk(run, ["stance", "slow_walk", "walk"], 1.1, {}, 3.0, 18)
    assert r["error"] == "stub"
    assert seen == {"stance_gait": None, "script": walk_gate.wm.walk_cell(1.02, 0.4)}

    (run / "run.json").write_text(json.dumps({"script": "walk"}))
    walk_gate.judge_walk(run, ["stance", "slow_walk", "walk"], 1.1, {}, 3.0, 18)
    assert seen["script"] is walk_gate.wm.WALK_SCRIPT

    (run / "run.json").write_text(json.dumps({"script": "walk", "cell": {"scale": 0.4}}))
    refused = walk_gate.judge_walk(run, ["walk"], 1.1, {}, 3.0, 18)
    assert refused["pass"] is False and "scale" in refused["error"]
