"""What one run on a terrain did, over the surface it stood on.

A run on a slope or over a step cannot be read on world heights: the floor is
not where the flat-floor numbers assume it. This reads one run of any command
script — the recorder's samples (base, feet, loads), the controller's log and
the truth log — against the run's terrain
(:mod:`rtc_tools.validation.terrain_mjcf`) and says:

* ``stand``     — whether the robot stood before the command (upright by the
  fall's own definition, every foot loaded, the base within ``stand_move_m``
  of where the window opened). A robot that cannot stand on a terrain did not
  walk on it — and one already lying still has not stood;
* ``completed`` — no fault latched, no fall (over the support surface,
  :mod:`rtc_tools.analysis.stance_metrics`), recorded to the script's end;
* ``failure``   — for a run that did not complete: what came first (a fault or
  a fall), when after the command's start, how far the base had gone, how far
  the support had risen and the terrain's height under the base;
* ``base_over_support`` — the base height over the support surface less its
  standing value: its range while walking, and ``height_vs_support_max``, the
  largest |change| in the stop window (the support-relative reading of "the
  base is back at its height");
* ``touchdown`` / ``liftoff`` — measured − planned edge times per step (the
  planned contact mask against the true normal force, walk_metrics' edge
  matching): negative = the foot met the ground early;
* ``swing_clearance`` — the lowest height of a foot centre over the terrain in
  the middle of each swing, less that foot's standing value;
* ``loaded_foot_residual`` — a loaded foot's height over the terrain less its
  standing value: near 0 when the feet stand on the terrain the spec describes.

Nothing here judges: the caller holds the thresholds. Times are simulator
seconds; the controller's log is put on them by the command's start, which
both the log (``cmd_vx``) and the command script's own start record carry.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

import numpy as np

from rtc_tools.analysis import stance_metrics as sm, walk_metrics as wm
from rtc_tools.analysis.locomotion_diag import FAULT_CAUSE_NAMES
from rtc_tools.validation.terrain_mjcf import Terrain, height_at

SWING_MIDDLE = 0.6  # the fraction of a swing, about its middle, the clearance is read on
SWING_MIN_SAMPLES = 5


def _stats(values: Sequence[float], scale: float = 1.0) -> dict:
    v = np.asarray(values, dtype=float) * scale
    if v.size == 0:
        return {"n": 0, "mean": None, "min": None, "max": None, "median": None}
    return {
        "n": int(v.size),
        "mean": float(v.mean()),
        "min": float(v.min()),
        "max": float(v.max()),
        "median": float(np.median(v)),
    }


def _edge_times(
    planned: list[tuple[float, bool]], measured: list[tuple[float, bool]], rising: bool, window_s
) -> wm.EdgeMatch:
    return wm.match_edges(
        [e for e in planned if e[1] == rising], [e for e in measured if e[1] == rising], window_s
    )


def summarise(
    samples: Sequence[sm.Sample],
    sim_t: Sequence[float] | None,
    header: Sequence[str],
    diag: dict,
    truth: dict | None,
    terrain: Terrain,
    *,
    start_sim: float,
    z_ref: float,
    script: Sequence[wm.Segment],
    stop_window_s: float = 3.0,
    stand_s: float = 2.0,
    stand_move_m: float = 0.005,
    force_threshold_n: float = 5.0,
    fall_height_m: float = 0.30,
    fall_tilt_rad: float = 0.50,
    contact_on: float = 0.05,
    contact_off: float = 0.02,
    edge_window_s: float = 0.2,
) -> dict:
    """The run's terrain summary (module docstring).

    `sim_t` is the recorder's simulator time per sample (its own ``t`` when
    None; a sample without one is left out), `start_sim` the command script's start on it, `header` / `diag` the
    controller's log, `truth` the truth log on the log's rows (None without
    one), `script` the command script the run published.
    """
    if not samples:
        return {"error": "no recorder samples"}
    t = np.asarray([s.t for s in samples] if sim_t is None else sim_t, dtype=float)
    if len(t) != len(samples):
        return {"error": "the recorder's time column does not cover its samples"}
    # A sample taken before the simulator's first time message has no sim time.
    timed = np.isfinite(t)
    samples = [s for s, keep in zip(samples, timed, strict=True) if keep]
    t = t[timed]
    if not samples:
        return {"error": "no recorder sample has a simulator time"}
    pos = np.asarray([s.pos for s in samples])
    num_feet = len(samples[0].feet)
    feet = np.asarray([s.feet for s in samples]).reshape(len(samples), num_feet, 3)
    loads = np.asarray([s.loads for s in samples]).reshape(len(samples), num_feet)
    loaded = loads > force_threshold_n
    ground = np.asarray(
        [[height_at(terrain, f[0], f[1]) for f in row] for row in feet]
    )  # the terrain under each foot centre
    over = feet[:, :, 2] - ground
    rise = np.asarray(sm.support_rise(samples, force_threshold_n))
    over_support = pos[:, 2] - rise
    tilt = np.asarray([sm.tilt_rad(s.quat) for s in samples])
    script_s = wm.script_length(script)
    walk_end = start_sim + wm.script_length(script[:-1])  # the last segment is the stop
    end = start_sim + script_s
    out: dict = {"terrain": terrain.text, "start_sim": start_sim, "script_length_s": script_s}

    # Standing before the command.
    win = (t >= start_sim - stand_s) & (t < start_sim)
    if win.sum() < 2:
        return {**out, "error": f"no recording in the {stand_s} s before the command"}
    first = int(np.flatnonzero(win)[0])
    moved = float(np.linalg.norm(pos[win] - pos[first], axis=1).max())
    all_loaded = bool(loaded[win].all())
    upright = bool(
        ((over_support[win] >= z_ref - fall_height_m) & (tilt[win] <= fall_tilt_rad)).all()
    )
    base_ref = float(np.median(over_support[win]))
    foot_ref = np.asarray(
        [
            np.median(over[win & loaded[:, k], k]) if (win & loaded[:, k]).any() else math.nan
            for k in range(num_feet)
        ]
    )
    out["stand"] = {
        "ok": upright and all_loaded and moved <= stand_move_m,
        "upright": upright,
        "all_feet_loaded": all_loaded,
        "base_moved_max": moved,
        "base_tilt_max": float(tilt[win].max()),
        "base_over_support": base_ref,
        # The feet stand where the terrain says: their height difference against the spec's.
        "foot_height_spread_error": float(np.nanmax(foot_ref) - np.nanmin(foot_ref))
        if np.isfinite(foot_ref).any()
        else None,
    }

    if not out["stand"]["ok"]:
        # Nothing after the command is this terrain's walk (a controller that
        # refused the pose logs no command at all).
        return {**out, "completed": False}

    # The controller's log on the simulator's time, by the command's start.
    # The first tick with any command is the start to within a tick. (Not
    # wm.find_segments: it wants the command's end too, which a run that
    # faulted mid-walk never logs — the runs this report is for.)
    moving = np.flatnonzero(np.nan_to_num(diag["cmd_vx"]) > 1e-6)
    if moving.size == 0:
        return {**out, "error": "the command script was not found in cmd_vx"}
    t_diag = diag["t_relative_s"] + (start_sim - float(diag["t_relative_s"][moving[0]]))

    # What ended the run, if anything did.
    fell = np.flatnonzero(
        (t >= start_sim) & ((over_support < z_ref - fall_height_m) | (tilt > fall_tilt_rad))
    )
    t_fall = float(t[fell[0]]) if fell.size else None
    latched = np.flatnonzero((t_diag >= start_sim) & (diag["fault_latched"] > 0.5))
    t_fault = float(t_diag[latched[0]]) if latched.size else None
    cause = None
    if latched.size:
        code = diag["fault_cause"][latched[0]]
        cause = (
            FAULT_CAUSE_NAMES[int(code)]
            if math.isfinite(code) and 0 <= int(code) < len(FAULT_CAUSE_NAMES)
            else None
        )
    recorded_to_end = bool(t[-1] >= end - 0.5)
    out["fault"] = t_fault is not None
    out["fault_cause"] = cause
    out["fallen"] = t_fall is not None
    out["recorded_to_end"] = recorded_to_end
    out["completed"] = t_fault is None and t_fall is None and recorded_to_end
    failed_at = min((x for x in (t_fault, t_fall) if x is not None), default=None)
    origin = pos[int(np.flatnonzero(t >= start_sim)[0])] if (t >= start_sim).any() else pos[-1]

    def at(when: float) -> int:
        return int(min(np.searchsorted(t, when), len(t) - 1))

    def distance(i: int) -> float:
        return float(np.linalg.norm(pos[i, :2] - origin[:2]))

    out["distance"] = distance(at(min(failed_at if failed_at is not None else end, walk_end)))
    if failed_at is None:
        out["failure"] = None
    else:
        i = at(failed_at)
        out["failure"] = {
            "kind": "fault"
            if t_fall is None or (t_fault is not None and t_fault <= t_fall)
            else "fall",
            "t_since_start_s": failed_at - start_sim,
            "t_fault_s": None if t_fault is None else t_fault - start_sim,
            "t_fall_s": None if t_fall is None else t_fall - start_sim,
            "distance": distance(i),
            "support_rise": float(rise[i] - np.median(rise[win])),
            "terrain_at_base": height_at(terrain, pos[i, 0], pos[i, 1]),
        }
    until = min(failed_at, walk_end) if failed_at is not None else walk_end
    walking = (t >= start_sim) & (t <= until)

    # The base over the support surface.
    rel = over_support - base_ref
    stop = (t >= end - stop_window_s) & (t <= end)
    out["base_over_support"] = {
        "walking_min": float(rel[walking].min()) if walking.any() else None,
        "walking_max": float(rel[walking].max()) if walking.any() else None,
        "height_vs_support_max": float(np.abs(rel[stop]).max())
        if out["completed"] and stop.any()
        else None,
    }
    out["base_tilt_max_walking"] = float(tilt[walking].max()) if walking.any() else None
    out["support_rise_end"] = float(rise[at(until)] - np.median(rise[win]))

    # Feet over the terrain.
    clearances: list[float] = []
    for k in range(num_feet):
        idx = np.flatnonzero(walking & ~loaded[:, k])
        if idx.size == 0:
            continue
        for swing in np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1):
            if len(swing) < SWING_MIN_SAMPLES:
                continue
            trim = int(round(0.5 * (1.0 - SWING_MIDDLE) * len(swing)))
            middle = swing[trim : len(swing) - trim]
            clearances.append(float((over[middle, k] - foot_ref[k]).min()))
    out["swing_clearance"] = _stats(clearances)
    residual = [
        over[i, k] - foot_ref[k]
        for k in range(num_feet)
        for i in np.flatnonzero(walking & loaded[:, k])
    ]
    out["loaded_foot_residual"] = _stats(residual)

    # Planned against true contact edges.
    names = wm.contact_names(header)
    if truth is None or not names:
        out["contacts"] = {"error": "no truth file or no contact in the log"}
        return out
    nc = len(names)
    bits = wm.mask_bits(diag["contact_mask"], nc)
    normal = np.stack([truth[f"truth_grf_{c}_fz"] for c in names], axis=1)
    valid = wm.mask_bits(truth["truth_mask"], nc + 1)[:, 1:]  # bit 0 is the base lane
    normal = np.where(valid, normal, math.nan)
    before = (t_diag < start_sim) & (t_diag >= start_sim - stand_s) & valid.all(axis=1)
    weight = float(np.nanmean(normal[before].sum(axis=1))) if before.any() else math.nan
    run = (t_diag >= start_sim) & (t_diag <= until)
    down: list[float] = []
    up: list[float] = []
    missed = extra = 0
    for c in range(nc):
        planned = wm.edges(bits[run, c], t_diag[run])
        measured = wm.edges(
            wm.measured_contact(normal[run, c], contact_on * weight, contact_off * weight),
            t_diag[run],
        )
        for rising, sink in ((True, down), (False, up)):
            m = _edge_times(planned, measured, rising, edge_window_s)
            sink.extend(m.dt_s)
            missed += m.missed
            extra += m.extra
    out["contacts"] = {
        "names": names,
        "weight_n": weight,
        "touchdown_ms": _stats(down, 1e3),
        "liftoff_ms": _stats(up, 1e3),
        "missed_edges": missed,
        "extra_edges": extra,
    }
    return out
