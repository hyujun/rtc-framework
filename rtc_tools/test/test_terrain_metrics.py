"""rtc_tools.analysis.terrain_metrics: a synthetic run on a known terrain, one
planted event at a time — the summary names it and only it."""

from __future__ import annotations

import math

import numpy as np
import pytest

from rtc_tools.analysis import stance_metrics as sm, terrain_metrics as tmx, walk_metrics as wm
from rtc_tools.validation.terrain_mjcf import height_at, parse_spec

DT = 0.002
T0 = 8.0  # the command's start on the simulator's time
ACTIVATION = 2.0  # the controller's log starts here on the simulator's time
Z0 = 0.76
SOLE = 0.03  # a foot centre's height over the ground it stands on
LIFT = 0.05
CYCLE = 1.4
WEIGHT = 320.0
SCRIPT = wm.COMMAND_SCRIPTS["forward"]
HEADER = ["t_relative_s", "lambda_left_fz", "lambda_right_fz"]


def _mask(p: float) -> int:
    """Both, left only, both, right only over one cycle."""
    if p < 0.1:
        return 3
    if p < 0.7:
        return 1
    if p < 0.8:
        return 3
    return 2


def _swing_lift(p: float, foot: int) -> float:
    """A half sine over the foot's own swing (left swings in [0.8, 1), right in [0.1, 0.7))."""
    lo, hi = ((0.8, 1.0), (0.1, 0.7))[foot]
    return LIFT * math.sin(math.pi * (p - lo) / (hi - lo)) if lo <= p < hi else 0.0


def run(
    spec: str,
    *,
    delay: float = 0.0,
    sink_from: float | None = None,
    fault_at: float | None = None,
    unloaded_before: bool = False,
):
    """Recorder samples, their sim times, the log and the truth log of one run."""
    terrain = parse_spec(spec)
    t = np.arange(5.0, T0 + wm.script_length(SCRIPT) + 1.0, DT)
    cmd = np.array([wm.command_at(SCRIPT, x - T0)[0] for x in t])
    px = np.cumsum(cmd) * DT
    walking = (t >= T0 + 1.0) & (t < T0 + 17.0)
    phase = ((t - T0 - 1.0) / CYCLE) % 1.0
    planned = np.where(walking, [_mask(p) for p in phase], 3)
    measured_phase = ((t - T0 - 1.0 - delay) / CYCLE) % 1.0
    measured = np.where(
        (t >= T0 + 1.0 + delay) & (t < T0 + 17.0 + delay), [_mask(p) for p in measured_phase], 3
    )
    samples = []
    for i, x in enumerate(t):
        feet, loads, ground = [], [], []
        for k, y in enumerate((0.1, -0.1)):
            g = height_at(terrain, px[i], y)
            on = bool((measured[i] >> k) & 1)
            lift = 0.0 if on else max(_swing_lift(measured_phase[i], k), 1e-4)
            feet.append((px[i], y, g + SOLE + lift))
            loads.append((WEIGHT / 2 if measured[i] == 3 else WEIGHT) if on else 0.0)
            if on:
                ground.append(g)
        if unloaded_before and x < T0 - 1.0:
            loads[1] = 0.0
        sink = 0.31 if sink_from is not None and x >= sink_from else 0.0
        support = sum(ground) / len(ground)
        samples.append(
            sm.Sample(
                float(x),
                (px[i], 0.0, Z0 + support - sink),
                (1.0, 0.0, 0.0, 0.0),
                tuple(feet),
                tuple(loads),
            )
        )
    n = len(t)
    fz = np.zeros((n, 2))
    for k in range(2):
        on = (measured >> k) & 1 == 1
        fz[:, k] = np.where(measured == 3, WEIGHT / 2, np.where(on, WEIGHT, 0.0))
    fault = (t >= fault_at) if fault_at is not None else np.zeros(n, dtype=bool)
    diag = {
        "t_relative_s": t - ACTIVATION,
        "cmd_vx": cmd,
        "contact_mask": planned.astype(float),
        "fault_latched": fault.astype(float),
        "fault_cause": np.where(fault, 5.0, 0.0),  # plan loss
    }
    truth = {
        "truth_grf_left_fz": fz[:, 0],
        "truth_grf_right_fz": fz[:, 1],
        "truth_mask": np.full(n, 7.0),
    }
    return terrain, samples, list(t), diag, truth


def summary(spec, **planted):
    terrain, samples, sim_t, diag, truth = run(spec, **planted)
    return tmx.summarise(
        samples, sim_t, HEADER, diag, truth, terrain, start_sim=T0, z_ref=Z0, script=SCRIPT
    )


def test_walking_down_a_slope_to_the_end_is_a_completed_run():
    s = summary("tilt:pitch=-5", delay=0.012)
    drop = 7.5 * math.tan(math.radians(5.0))
    assert s["stand"]["ok"] is True and s["stand"]["base_moved_max"] == 0.0
    assert s["completed"] is True and s["fallen"] is False and s["fault"] is False
    assert s["failure"] is None
    assert s["distance"] == pytest.approx(7.5, abs=0.01)
    assert s["support_rise_end"] == pytest.approx(-drop, abs=2e-3)  # 0.66 m under the start
    # The base stayed at its height over what it stood on, all the way and at the stop.
    assert abs(s["base_over_support"]["walking_min"]) < 1e-9
    assert s["base_over_support"]["height_vs_support_max"] == pytest.approx(0.0, abs=1e-9)
    # The feet stood on the terrain the spec describes and swung clear of it.
    assert abs(s["loaded_foot_residual"]["min"]) < 1e-9
    assert abs(s["loaded_foot_residual"]["max"]) < 1e-9
    assert s["swing_clearance"]["n"] >= 20
    assert LIFT * math.sin(0.2 * math.pi) - 2e-3 < s["swing_clearance"]["min"] <= LIFT
    # Every planned edge found its measured one, 12 ms late: measured - planned.
    c = s["contacts"]
    assert c["missed_edges"] == 0 and c["extra_edges"] == 0
    assert c["weight_n"] == pytest.approx(WEIGHT)
    assert c["touchdown_ms"]["mean"] == pytest.approx(12.0, abs=DT * 1e3)
    assert c["liftoff_ms"]["mean"] == pytest.approx(12.0, abs=DT * 1e3)


def test_an_early_touchdown_is_negative():
    c = summary("flat", delay=-0.02)["contacts"]
    assert c["touchdown_ms"]["max"] < 0.0
    assert c["touchdown_ms"]["mean"] == pytest.approx(-20.0, abs=DT * 1e3)


def test_a_step_is_not_counted_as_a_height_error():
    s = summary("step:x0=1.5,h=0.03")
    assert s["completed"] is True
    assert s["support_rise_end"] == pytest.approx(0.03)
    assert s["base_over_support"]["height_vs_support_max"] == pytest.approx(0.0, abs=1e-9)
    assert s["base_over_support"]["walking_max"] == pytest.approx(0.0, abs=1e-9)


def test_a_fault_ends_the_run_where_it_latched():
    s = summary("tilt:pitch=2", fault_at=T0 + 5.0)
    assert s["completed"] is False and s["fault"] is True and s["fallen"] is False
    assert s["fault_cause"] == "plan loss"
    f = s["failure"]
    assert f["kind"] == "fault" and f["t_fall_s"] is None
    assert f["t_since_start_s"] == pytest.approx(5.0, abs=2 * DT)
    assert f["distance"] == pytest.approx(0.5 + 3 * 0.5, abs=0.01)  # the ramp, then 3 s
    assert f["terrain_at_base"] == pytest.approx(f["distance"] * math.tan(math.radians(2.0)))
    assert f["support_rise"] == pytest.approx(f["terrain_at_base"], abs=2e-3)
    assert s["distance"] == pytest.approx(f["distance"])
    assert s["base_over_support"]["height_vs_support_max"] is None  # no stop window to read


def test_a_fault_mid_walk_is_a_failure_though_the_command_never_ends():
    # After its fault the controller logs the command it held: the script's end is absent.
    terrain, samples, sim_t, diag, truth = run("flat", fault_at=T0 + 5.0)
    held = np.asarray(sim_t) >= T0 + 5.0
    diag = {**diag, "cmd_vx": np.where(held, 0.5, diag["cmd_vx"])}
    s = tmx.summarise(
        samples, sim_t, HEADER, diag, truth, terrain, start_sim=T0, z_ref=Z0, script=SCRIPT
    )
    assert "error" not in s
    assert s["completed"] is False and s["failure"]["kind"] == "fault"
    assert s["failure"]["t_since_start_s"] == pytest.approx(5.0, abs=2 * DT)


def test_sinking_over_the_feet_is_a_fall_whatever_the_slope():
    s = summary("tilt:pitch=-5", sink_from=T0 + 4.0)
    assert s["completed"] is False and s["fallen"] is True and s["fault"] is False
    assert s["failure"]["kind"] == "fall"
    assert s["failure"]["t_since_start_s"] == pytest.approx(4.0, abs=2 * DT)
    both = summary("flat", sink_from=T0 + 4.0, fault_at=T0 + 3.0)
    assert both["failure"]["kind"] == "fault" and both["failure"]["t_fall_s"] == pytest.approx(
        4.0, abs=2 * DT
    )


def test_a_robot_that_did_not_stand_before_the_command_is_reported_so():
    s = summary("flat", unloaded_before=True)
    assert s["stand"]["ok"] is False and s["stand"]["all_feet_loaded"] is False
    assert s["completed"] is False and "failure" not in s and "error" not in s
    assert s["stand"]["upright"] is True
    # Lying still with both feet pressed on something is not standing either.
    terrain, samples, sim_t, diag, truth = run("flat")
    q = (math.cos(math.pi / 4), 0.0, math.sin(math.pi / 4), 0.0)
    down = [sm.Sample(x.t, (x.pos[0], 0.0, 0.03), q, x.feet, x.loads) for x in samples]
    s = tmx.summarise(
        down, sim_t, HEADER, diag, truth, terrain, start_sim=T0, z_ref=Z0, script=SCRIPT
    )
    assert s["stand"]["ok"] is False and s["stand"]["upright"] is False
    assert s["stand"]["all_feet_loaded"] is True and s["stand"]["base_moved_max"] == 0.0


def test_what_it_cannot_read_is_an_error_not_a_number():
    terrain, samples, sim_t, diag, truth = run("flat")
    kw = {"start_sim": T0, "z_ref": Z0, "script": SCRIPT}
    assert "error" in tmx.summarise([], None, HEADER, diag, truth, terrain, **kw)
    assert "error" in tmx.summarise(samples, sim_t[:-1], HEADER, diag, truth, terrain, **kw)
    nowhere = [math.nan] * len(sim_t)
    assert "error" in tmx.summarise(samples, nowhere, HEADER, diag, truth, terrain, **kw)
    # The recorder's first sample comes before the simulator's first time message.
    early = [math.nan, *sim_t[1:]]
    assert tmx.summarise(samples, early, HEADER, diag, truth, terrain, **kw)["completed"] is True
    late = {**kw, "start_sim": 4.0}
    assert "error" in tmx.summarise(samples, sim_t, HEADER, diag, truth, terrain, **late)
    quiet = {**diag, "cmd_vx": np.zeros(len(sim_t))}
    assert "error" in tmx.summarise(samples, sim_t, HEADER, quiet, truth, terrain, **kw)
    assert "error" in tmx.summarise(samples, sim_t, HEADER, diag, None, terrain, **kw)["contacts"]
