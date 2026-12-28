#!/usr/bin/env python3
"""What each run of a run_arms output did on its terrain.

  terrain_report.py <out> [--arm walk]

For every ``<out>/<arm>_<k>/`` it reads run.json (the terrain's spec, the
command script, ``z_ref``, the command's start on the simulator's time, the
controller's URDF), stance.csv and the session's controller, truth and joint
state logs (the URDF's position limits against the joints' positions), and writes
rtc_tools.analysis.terrain_metrics' summary of each to
``<out>/terrain_report.json``: whether the robot stood before the command,
whether it walked the script to its end (no fault, no fall over the support
surface, by the fall criterion run.json records), where it failed if it did
not, and the support-relative numbers of the walk. A run without a terrain record is read on the flat floor.

It reads any command script (walk_gate.py judges the walk script only) and
judges nothing: one line per run, and exit 0 unless a run could not be read.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import sys
from pathlib import Path

from rtc_tools.analysis import (
    fall_criterion as fc,
    locomotion_diag as ld,
    stance_metrics as sm,
    terrain_metrics,
    walk_metrics as wm,
)
from rtc_tools.conversion.urdf_to_mjcf import classify_joints, is_xacro_file, process_xacro
from rtc_tools.validation.terrain_mjcf import parse_spec


def _sibling(name: str):
    """A tool of this directory (not installed, so not importable by package name)."""
    path = Path(__file__).resolve().with_name(f"{name}.py")
    spec = importlib.util.spec_from_file_location(f"standing_eval_{name}", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


walk_gate = _sibling("walk_gate")  # the session's file names, their readers, runs()


def start_sim(note: dict) -> float | None:
    """The command script's start on the simulator's time, from its own start record."""
    for event in note.get("twist_events") or []:
        if event.get("event") == "start" and event.get("start_sim") is not None:
            return float(event["start_sim"])
    return None


def joint_limits(note: dict) -> dict[str, tuple[float, float]] | None:
    """The position limits of the controller URDF's active joints that have a
    range, from the path run.json's provenance records (a xacro is expanded
    without arguments, as the controller loads it); None without one."""
    urdf = ((note.get("provenance") or {}).get("model_match") or {}).get("urdf")
    if not urdf or not Path(urdf).is_file():
        return None
    path = Path(urdf)
    try:
        joints = classify_joints(
            process_xacro(path) if is_xacro_file(path) else path.read_text()
        ).active
    except (Exception, SystemExit) as exc:  # noqa: BLE001 — one run's model is not every run's report
        # process_xacro exits without the xacro module and raises on a failed
        # expansion; the URDF parser raises on bad XML: this run has no limits
        print(f"terrain_report: {urdf}: no joint limits ({exc!r})", file=sys.stderr)
        return None
    return {
        name: (j.lower_limit, j.upper_limit)
        for name, j in joints.items()
        if j.upper_limit > j.lower_limit
    }


def joint_logs(run: Path) -> list[dict]:
    """The session's joint state logs beside the controller's log (one per
    device group, ``*_state.csv``)."""
    return [ld.read_table(p)[1] for p in sorted((run / walk_gate.DIAG).parent.glob("*_state.csv"))]


def report(run: Path) -> dict:
    """One run's terrain summary; ``error`` instead when the run cannot be read."""
    out: dict = {"run": run.name}
    try:
        note = json.loads((run / "run.json").read_text())
        out["terrain"] = (note.get("terrain") or {}).get("spec", "flat")
        out["k"] = note.get("k")
        if note.get("error"):
            return {**out, "error": f"run.json: {note['error']}"}
        t0 = start_sim(note)
        if t0 is None:
            return {**out, "error": "no sim-time start of the command script (lock-step runs)"}
        csv = run / "stance.csv"
        header, diag = walk_gate.load_diag(run)
        summary = terrain_metrics.summarise(
            sm.read_csv(csv),
            sm.read_sim_t(csv),
            header,
            diag,
            walk_gate.load_truth(run, diag),
            parse_spec(out["terrain"]),
            start_sim=t0,
            z_ref=float(note["z_ref"]),
            script=wm.run_script(note.get("script", "walk"), note),
            stop_window_s=float(note.get("stop_window", 3.0)),
            fall=fc.FallCriterion.from_record(note.get("fall_criterion")),
            joint_logs=joint_logs(run),
            joint_limits=joint_limits(note),
        )
    except (OSError, ValueError, KeyError) as exc:
        return {**out, "error": f"{type(exc).__name__}: {exc}"}
    return {**out, **summary}


def line(r: dict) -> str:
    """One run on one line."""
    if "error" in r:
        return f"{r['run']:12s} {r.get('terrain', '?'):36s} ERROR {r['error']}"
    if not r["stand"]["ok"]:
        st = r["stand"]
        state = (
            f"NO-STAND (upright {st['upright']}, feet loaded {st['all_feet_loaded']}, "
            f"moved {st['base_moved_max'] * 1e3:.1f} mm)"
        )
    elif r["completed"]:
        state = "COMPLETED"
    elif r["completed"] is None:
        state = "NOT JUDGED (to the end without a fault; the run's fall criterion is off)"
    else:
        f = r["failure"] or {}
        state = (
            f"FAILED {f.get('kind', 'short')} at {f.get('t_since_start_s', float('nan')):.2f} s, "
            f"{f.get('distance', float('nan')):.2f} m, support {f.get('support_rise', 0.0):+.3f} m"
            + (f" ({r['fault_cause']})" if r.get("fault_cause") else "")
        )
    return f"{r['run']:12s} {r['terrain']:36s} {state}"


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("out", type=Path, help="a run_arms --out directory")
    p.add_argument("--arm", default="walk")
    args = p.parse_args(argv)
    reports = [report(run) for run in walk_gate.runs(args.out, args.arm)]
    if not reports:
        print(f"terrain_report: no {args.arm}_<k> run under {args.out}", file=sys.stderr)
        return 2
    (args.out / "terrain_report.json").write_text(
        json.dumps(reports, indent=2, default=walk_gate._json) + "\n"
    )
    for r in reports:
        print(line(r))
    return 1 if any("error" in r for r in reports) else 0


if __name__ == "__main__":
    sys.exit(main())
