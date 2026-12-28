"""What one run on a terrain did, over the surface it stood on.

A run on a slope or over a step cannot be read on world heights: the floor is
not where the flat-floor numbers assume it. This reads one run of any command
script — the recorder's samples (base, feet, loads), the controller's log and
the truth log — against the run's terrain
(:mod:`rtc_tools.validation.terrain_mjcf`) and says:

* ``stand``     — whether the robot stood before the command (upright: the
  base within ``stand_tilt_rad`` of vertical and no fallen one's height; every
  foot loaded; the base within ``stand_move_m`` of where the window opened).
  The run's own fall criterion does not loosen this. A robot that cannot
  stand on a terrain did not walk on it — and one already lying still has not
  stood;
* ``completed`` — no fault latched, no fall (over the support surface,
  :mod:`rtc_tools.analysis.fall_criterion`), recorded to the script's end.
  ``None`` when nothing else ended the run and its criterion judges no fall
  (``fallen`` is ``None`` then);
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
  standing value: near 0 when the feet stand on the terrain the spec describes;
* ``joint_limit_margin`` — with the joints' position log and their limits:
  each joint's smallest distance to its nearer position limit while walking,
  and (in ``failure``) the joints nearest their limits at the failure — how
  much of its range the walk already uses and whether a joint ran out of it.
  A joint that already stood at a limit before the command (within
  ``STANDING_AT_LIMIT``: a pose held against its stop) has no range for the
  walk to use; it is listed in ``standing_at_limit`` and read nowhere else;
* ``wbc`` — from the controller's log: the ticks its QP returned unsolved
  while walking (``qp_status`` > 0, by status) and each contact's largest
  anchor error (rotation about the horizontal axes, height) — how far a
  stance foot was from the pose its contact rows hold it to.

Nothing here judges: the caller holds the thresholds. Times are simulator
seconds; the controller's log is put on them by the command's start, which
both the log (``cmd_vx``) and the command script's own start record carry.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

import numpy as np

from rtc_tools.analysis import fall_criterion as fc, stance_metrics as sm, walk_metrics as wm
from rtc_tools.analysis.locomotion_diag import FAULT_CAUSE_NAMES
from rtc_tools.validation.terrain_mjcf import Terrain, height_at

SWING_MIDDLE = 0.6  # the fraction of a swing, about its middle, the clearance is read on
SWING_MIN_SAMPLES = 5
POSITION_PREFIX = "actual_pos_"  # a joint position log's column: the prefix and the joint
FAILURE_NEAREST_JOINTS = 3  # the joints a failure records nearest their limits
STANDING_AT_LIMIT = 1e-3  # a joint this close to a limit while standing stands at it [rad or m]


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


def joint_margins(
    logs: Sequence[dict],
    limits: dict[str, tuple[float, float]] | None,
    shift: float,
    t0: float,
    t1: float,
    failed_at: float | None,
    stand_s: float,
) -> dict:
    """Each limited joint's distance to its nearer position limit (negative =
    past it): ``walking_min`` the smallest over [t0, t1], joints in ascending
    order, and ``at_failure`` the FAILURE_NEAREST_JOINTS smallest at the last
    log row at or before `failed_at`. A joint within STANDING_AT_LIMIT of a
    limit in the `stand_s` before t0 is only listed (``standing_at_limit``).
    Log times + `shift` are simulator time. None without logs or limits."""
    if not logs or not limits:
        return {"walking_min": None, "standing_at_limit": None, "at_failure": None}
    walking: dict[str, float] = {}
    failure: dict[str, float] = {}
    held: list[str] = []
    for log in logs:
        t = np.asarray(log["t_relative_s"], dtype=float) + shift
        window = (t >= t0) & (t <= t1)
        standing = (t >= t0 - stand_s) & (t < t0)
        last = np.flatnonzero(t <= failed_at) if failed_at is not None else np.empty(0, int)
        for column, q in log.items():
            name = column[len(POSITION_PREFIX) :]
            if not column.startswith(POSITION_PREFIX) or name not in limits:
                continue
            lo, hi = limits[name]
            margin = np.minimum(np.asarray(q, dtype=float) - lo, hi - np.asarray(q, dtype=float))
            before = margin[standing]
            before = before[np.isfinite(before)]
            if before.size and before.min() <= STANDING_AT_LIMIT:
                held.append(name)
                continue
            inside = margin[window]
            inside = inside[np.isfinite(inside)]
            if inside.size:
                walking[name] = float(inside.min())
            if last.size and math.isfinite(margin[last[-1]]):
                failure[name] = float(margin[last[-1]])
    order = sorted(walking, key=walking.__getitem__)
    nearest = sorted(failure, key=failure.__getitem__)[:FAILURE_NEAREST_JOINTS]
    return {
        "walking_min": {k: walking[k] for k in order},
        "standing_at_limit": sorted(held),
        "at_failure": {k: failure[k] for k in nearest} if failed_at is not None else None,
    }


def wbc_health(header: Sequence[str], diag: dict, window: np.ndarray) -> dict:
    """The QP's unsolved ticks and each contact's largest anchor error over
    `window` (rows of the controller's log); a log without the status or the
    anchor columns gives None for them. Unsolved is every status but 0
    (solved) and -1 (nothing attempted): the solver's own failures and the
    refusals before it (-2 row budget, -3 non-finite problem, rtc_tsid
    wbc_types.hpp)."""
    out: dict = {
        "qp_unsolved_ticks": None,
        "qp_unsolved_by_status": None,
        "anchor_tilt_err_max_rad": None,
        "anchor_height_err_max_m": None,
    }
    if "qp_status" in diag:
        status = np.asarray(diag["qp_status"], dtype=float)[window]
        bad = status[np.isfinite(status) & (status != 0) & (status != -1)]
        codes, counts = np.unique(bad.astype(int), return_counts=True)
        out["qp_unsolved_ticks"] = int(bad.size)
        out["qp_unsolved_by_status"] = {str(c): int(n) for c, n in zip(codes, counts, strict=True)}
    names = wm.contact_names(header)
    if not names or f"anchor_err_{names[0]}_rx" not in diag:
        return out

    def peak(values: np.ndarray) -> float | None:
        values = values[np.isfinite(values)]
        return float(values.max()) if values.size else None

    out["anchor_tilt_err_max_rad"] = {
        c: peak(np.hypot(diag[f"anchor_err_{c}_rx"], diag[f"anchor_err_{c}_ry"])[window])
        for c in names
    }
    out["anchor_height_err_max_m"] = {
        c: peak(np.abs(np.asarray(diag[f"anchor_err_{c}_z"]))[window]) for c in names
    }
    return out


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
    stand_tilt_rad: float = 0.50,
    force_threshold_n: float = 5.0,
    fall: fc.FallCriterion | None = None,
    contact_on: float = 0.05,
    contact_off: float = 0.02,
    edge_window_s: float = 0.2,
    joint_logs: Sequence[dict] = (),
    joint_limits: dict[str, tuple[float, float]] | None = None,
) -> dict:
    """The run's terrain summary (module docstring).

    `sim_t` is the recorder's simulator time per sample (its own ``t`` when
    None; a sample without one is left out), `start_sim` the command script's start on it, `header` / `diag` the
    controller's log, `truth` the truth log on the log's rows (None without
    one), `script` the command script the run published. `joint_logs` are
    joint position logs on the controller log's clock (``t_relative_s`` and
    ``actual_pos_<joint>`` columns) and `joint_limits` the joints' position
    limits [rad or m]; without both there is no ``joint_limit_margin``.
    `fall` is what the run is judged fallen on (default: every condition on).
    """
    fall = fc.FallCriterion() if fall is None else fall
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
        ((over_support[win] >= z_ref - fc.FALL_DROP_M) & (tilt[win] <= stand_tilt_rad)).all()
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
    t_fall = None
    if fall.judged:
        fell = np.flatnonzero((t >= start_sim) & fall.fell(z_ref - over_support, tilt))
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
    out["fall_criterion"] = fall.to_record()
    out["fallen"] = t_fall is not None if fall.judged else None
    out["recorded_to_end"] = recorded_to_end
    whole = t_fault is None and t_fall is None and recorded_to_end
    out["completed"] = None if whole and not fall.judged else whole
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
    shift = start_sim - float(diag["t_relative_s"][moving[0]])  # the log's clock to sim time
    margins = joint_margins(joint_logs, joint_limits, shift, start_sim, until, failed_at, stand_s)
    out["joint_limit_margin"] = (
        None
        if margins["walking_min"] is None
        else {
            "walking_min": margins["walking_min"],
            "standing_at_limit": margins["standing_at_limit"],
        }
    )
    if out["failure"] is not None:
        out["failure"]["joint_limit_margin"] = margins["at_failure"]
    out["wbc"] = wbc_health(header, diag, (t_diag >= start_sim) & (t_diag <= until))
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
