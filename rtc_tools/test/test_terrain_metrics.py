"""rtc_tools.analysis.terrain_metrics: a synthetic run on a known terrain, one
planted event at a time — the summary names it and only it."""

from __future__ import annotations

import math

import numpy as np
import pytest

from rtc_tools.analysis import (
    fall_criterion as fc,
    stance_metrics as sm,
    terrain_metrics as tmx,
    walk_metrics as wm,
)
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


def _joint_log(t: np.ndarray, columns: dict) -> dict:
    """A joint position log on the controller log's clock."""
    return {"t_relative_s": t - ACTIVATION, **{f"actual_pos_{k}": v for k, v in columns.items()}}


LIMITS = {
    "knee": (0.0, 2.0),
    "ankle_roll": (-0.25, 0.25),
    "hip_roll": (-0.5, 0.5),
    "finger": (0.0, 1.5),
}


def test_a_joint_near_its_limit_is_named_and_only_while_walking():
    terrain, samples, sim_t, diag, truth = run("flat")
    t = np.asarray(sim_t)
    # The ankle swings to 0.23 (0.02 short of its limit) at T0 + 5 and past it
    # long before the command, which no walking number may count; the knee
    # keeps 0.3 of range; a joint without limits is not read; a finger stands
    # against its stop and walks there: not a walking margin.
    ankle = np.where(t < T0 - 2.5, 0.26, 0.23 * np.exp(-(((t - T0 - 5.0) / 0.3) ** 2)))
    log = _joint_log(
        t,
        {"ankle_roll": ankle, "knee": np.full(t.size, 1.7), "free": t, "finger": np.zeros(t.size)},
    )
    hips = _joint_log(t[::2], {"hip_roll": np.full(t[::2].size, -0.45)})
    s = tmx.summarise(
        samples, sim_t, HEADER, diag, truth, terrain, start_sim=T0, z_ref=Z0, script=SCRIPT,
        joint_logs=[log, hips], joint_limits=LIMITS,
    )  # fmt: skip
    assert s["joint_limit_margin"]["standing_at_limit"] == ["finger"]
    m = s["joint_limit_margin"]["walking_min"]
    assert list(m) == ["ankle_roll", "hip_roll", "knee"]  # nearest its limit first
    assert m["ankle_roll"] == pytest.approx(0.02, abs=1e-6)
    assert m["hip_roll"] == pytest.approx(0.05) and m["knee"] == pytest.approx(0.3)
    assert s["failure"] is None
    without = tmx.summarise(
        samples, sim_t, HEADER, diag, truth, terrain, start_sim=T0, z_ref=Z0, script=SCRIPT
    )
    assert without["joint_limit_margin"] is None


def test_a_failure_records_the_joints_nearest_their_limits_when_it_came():
    fault = T0 + 6.0
    terrain, samples, sim_t, diag, truth = run("flat", fault_at=fault)
    t = np.asarray(sim_t)
    ankle = np.clip(0.1 + 0.05 * (t - T0), 0.0, 0.248)  # 2 mrad short of its limit by the fault
    log = _joint_log(t, {"ankle_roll": ankle, "knee": np.full(t.size, 1.7), "hip_roll": -ankle})
    s = tmx.summarise(
        samples, sim_t, HEADER, diag, truth, terrain, start_sim=T0, z_ref=Z0, script=SCRIPT,
        joint_logs=[log], joint_limits=LIMITS,
    )  # fmt: skip
    at = s["failure"]["joint_limit_margin"]
    assert list(at) == ["ankle_roll", "hip_roll", "knee"]  # 0.002, 0.252, 0.3 at the fault
    assert at["ankle_roll"] == pytest.approx(0.002, abs=1e-9)
    assert at["hip_roll"] == pytest.approx(0.252, abs=1e-9)


def test_the_qps_unsolved_ticks_and_the_anchor_errors_are_read_while_walking():
    fault = T0 + 6.0
    terrain, samples, sim_t, diag, truth = run("flat", fault_at=fault)
    t = np.asarray(sim_t)
    status = np.zeros(t.size)
    status[t < T0] = -1.0  # not run before the command: not a failure
    status[(t >= fault - 0.012) & (t < fault)] = 2.0  # 6 primal-infeasible ticks
    status[t > fault + 0.1] = 1.0  # after the run ended: not counted
    header = [
        *HEADER,
        *(f"anchor_err_{c}_{a}" for c in ("left", "right") for a in ("z", "rx", "ry")),
    ]
    nan = np.full(t.size, math.nan)
    roll = np.where(np.abs(t - T0 - 3.0) < 0.1, 0.08, 0.01)
    anchors = {
        "anchor_err_left_z": np.full(t.size, -0.004),
        "anchor_err_left_rx": roll,
        "anchor_err_left_ry": np.full(t.size, 0.06),
        "anchor_err_right_z": nan,
        "anchor_err_right_rx": nan,
        "anchor_err_right_ry": nan,
    }
    anchors["anchor_err_left_rx"][t < T0] = 0.5  # before the command: not counted
    s = tmx.summarise(
        samples, sim_t, header, {**diag, "qp_status": status, **anchors}, truth, terrain,
        start_sim=T0, z_ref=Z0, script=SCRIPT,
    )  # fmt: skip
    w = s["wbc"]
    assert w["qp_unsolved_ticks"] == 6 and w["qp_unsolved_by_status"] == {"2": 6}
    assert w["anchor_tilt_err_max_rad"]["left"] == pytest.approx(math.hypot(0.08, 0.06))
    assert w["anchor_tilt_err_max_rad"]["right"] is None  # never anchored
    assert w["anchor_height_err_max_m"] == {"left": pytest.approx(0.004), "right": None}
    plain = summary("flat")["wbc"]  # a log without these columns
    assert plain["qp_unsolved_ticks"] is None and plain["anchor_tilt_err_max_rad"] is None


def test_every_status_that_did_not_solve_is_counted():
    # 0 solved, -1 not attempted; the solver's failures and its refusals
    # (-2 row budget, -3 non-finite problem) are unsolved.
    status = np.array([0, -1, 1, 2, -2, -3, -3, 0, math.nan])
    w = tmx.wbc_health([], {"qp_status": status}, np.arange(status.size))
    assert w["qp_unsolved_ticks"] == 5
    assert w["qp_unsolved_by_status"] == {"-3": 2, "-2": 1, "1": 1, "2": 1}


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


def _bent(samples, sim_t, lo: float, hi: float, tilt: float):
    """The same run with the base pitched by `tilt` [rad] while lo <= t < hi."""
    q = (math.cos(tilt / 2), 0.0, math.sin(tilt / 2), 0.0)
    return [
        sm.Sample(s.t, s.pos, q, s.feet, s.loads) if lo <= t < hi else s
        for s, t in zip(samples, sim_t, strict=True)
    ]


def test_a_run_is_judged_on_the_conditions_it_left_on():
    terrain, samples, sim_t, diag, truth = run("flat")
    bent = _bent(samples, sim_t, T0 + 4.0, T0 + 5.0, math.radians(75.0))
    kw = {"start_sim": T0, "z_ref": Z0, "script": SCRIPT}

    def read(rows, fall):
        return tmx.summarise(rows, sim_t, HEADER, diag, truth, terrain, fall=fall, **kw)

    s = read(bent, fc.FallCriterion())
    assert s["fallen"] is True and s["completed"] is False
    s = read(bent, fc.FallCriterion(tilt_rad=None))  # a body that bends by design
    assert s["fallen"] is False and s["completed"] is True
    # Nothing on: a run to the end is not a completed one, and a fault still ends it.
    off = fc.FallCriterion(tilt_rad=None, drop_m=None)
    s = read(bent, off)
    assert s["fallen"] is None and s["completed"] is None
    terrain, samples, sim_t, diag, truth = run("flat", fault_at=T0 + 5.0)
    s = read(samples, off)
    assert s["fallen"] is None and s["completed"] is False and s["failure"]["kind"] == "fault"


def test_a_leaning_start_is_not_standing_whatever_the_fall_criterion():
    terrain, samples, sim_t, diag, truth = run("flat")
    lean = _bent(samples, sim_t, 0.0, T0, 0.6)  # short of a fall
    for fall in (fc.FallCriterion(), fc.FallCriterion(tilt_rad=None, drop_m=None)):
        s = tmx.summarise(
            lean, sim_t, HEADER, diag, truth, terrain,
            start_sim=T0, z_ref=Z0, script=SCRIPT, fall=fall,
        )  # fmt: skip
        assert s["stand"]["upright"] is False and s["completed"] is False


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
