"""``mpc_sync:=`` of a locomotion sim launch: the MPC thread's clocking.

Either mode has the RT tick write each solve's state on its grid. ``lockstep``
(the sims' default) has it request the solve and wait for it; the simulator
waits for the tick, so the real-time factor follows the solve. Under
``free_run`` the MPC thread polls for that state on its own timer and the tick
does not wait, as on the robot — the shipped YAML's value. Lock-step needs the simulator's armed command wait to outlast the
controller's solve wait, else the sim steps on without the command the tick is
still computing. The mode in force is the argument, or the shipped YAML's when
the argument is empty; an overlay may not move the mode or either timeout (the
check would be blind to it).

Shared by the per-profile launches for the reason ``sim_overlay`` is: a second
transcription of this check is a second chance to wire the two waits apart.
"""

from __future__ import annotations

import os

import yaml
from ament_index_python.packages import get_package_share_directory

MPC_SYNC_MODES = ("free_run", "lockstep")
# The simulator's armed command wait under lock-step unless the launch line gives one [ms].
LOCKSTEP_ARMED_MS = 4000.0

_MODE_KEY = "locomotion_controller.mpc.sync.mode"
_WAIT_KEY = "locomotion_controller.mpc.sync.wait_timeout_s"
_ARMED_KEY = "sync_timeout_armed_ms"


def overlay_touches(overlay_path: str | None, *dotted_keys: str) -> list[str]:
    """The dotted keys of `dotted_keys` an overlay params file sets, under any
    node name (an overlay goes to both nodes; each reads its own section)."""
    if overlay_path is None:
        return []
    try:
        with open(overlay_path) as f:
            doc = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError):
        return []
    found = []
    for node_params in doc.values() if isinstance(doc, dict) else []:
        params = node_params.get("ros__parameters", {}) if isinstance(node_params, dict) else {}
        for key in dotted_keys:
            cursor = params
            for part in key.split("."):
                cursor = cursor.get(part) if isinstance(cursor, dict) else None
                if cursor is None:
                    break
            else:
                found.append(key)
            if key in params:  # a flat dotted name, as a CLI override lands
                found.append(key)
    return sorted(set(found))


def shipped_mpc_sync(profile: str) -> dict:
    """The locomotion controller's shipped `mpc.sync` section of `profile` ({}
    when the file has none). Under lock-step the launch refuses an overlay that
    changes its mode or wait, so the shipped values are the ones in force."""
    path = os.path.join(
        get_package_share_directory("integrated_bringup"),
        "config",
        profile,
        "controllers",
        "locomotion",
        "mpc.yaml",
    )
    try:
        with open(path) as f:
            doc = yaml.safe_load(f) or {}
        sync = doc.get("locomotion_controller", {}).get("mpc", {}).get("sync", {})
        return sync if isinstance(sync, dict) else {}
    except (OSError, AttributeError, yaml.YAMLError):
        return {}


def mpc_wait_timeout_s(profile: str) -> float:
    """The shipped `mpc.sync.wait_timeout_s` (2.0 when the file has none)."""
    try:
        return float(shipped_mpc_sync(profile).get("wait_timeout_s", 2.0))
    except (TypeError, ValueError):
        return 2.0


def apply_mpc_sync(
    mpc_sync: str,
    enable_mpc: str,
    sim_overlay: str | None,
    profile: str,
    ctrl_overrides: dict,
    sim_overrides: dict,
) -> None:
    """Write the controller's sync mode and, under lock-step with the MPC on,
    the simulator's armed wait into the two override dicts (in place).

    Raises RuntimeError for an unknown mode, an overlay that sets the mode (or,
    under lock-step, either timeout), and a solve wait at or above the armed
    wait.
    """
    if mpc_sync not in ("", *MPC_SYNC_MODES):
        raise RuntimeError(f"mpc_sync must be free_run or lockstep, got '{mpc_sync}'")
    touched = overlay_touches(sim_overlay, _MODE_KEY)
    if touched:
        raise RuntimeError(
            f"set {touched} with the mpc_sync launch argument, not a sim_overlay (the "
            "launch wires the simulator's wait from it)"
        )
    if mpc_sync != "":
        ctrl_overrides[_MODE_KEY] = mpc_sync
    effective_sync = mpc_sync or str(shipped_mpc_sync(profile).get("mode", "free_run"))
    # With the MPC off (enable_mpc:=false) nothing waits for a solve: the sim
    # keeps its short wait and an overlay may move the timeouts. (An mpc_off
    # overlay under enable_mpc:=true is still wired — the armed wait is
    # harmless there.)
    if effective_sync != "lockstep" or enable_mpc == "false":
        return
    # The two timeouts the check compares must be the ones the nodes read: the
    # shipped YAML and the launch's own arguments.
    touched = overlay_touches(sim_overlay, _WAIT_KEY, _ARMED_KEY)
    if touched:
        raise RuntimeError(
            f"mpc_sync lockstep: set {touched} with the launch arguments or the shipped "
            "YAML, not a sim_overlay (the launch checks their order)"
        )
    armed_ms = float(sim_overrides.get(_ARMED_KEY, LOCKSTEP_ARMED_MS))
    wait_s = mpc_wait_timeout_s(profile)
    if wait_s * 1000.0 >= armed_ms:
        raise RuntimeError(
            f"mpc_sync lockstep needs mpc.sync.wait_timeout_s ({wait_s}) below the "
            f"simulator's sync_timeout_armed_ms ({armed_ms} ms)"
        )
    sim_overrides[_ARMED_KEY] = armed_ms


def mpc_sync_argument_description() -> str:
    """The ``DeclareLaunchArgument`` description, so the launches say the same."""
    return (
        "How the MPC thread is clocked — either way the RT tick writes each solve's "
        "state every period_nodes * dt / tick ticks (whole, else the controller's "
        "configure fails): lockstep (the tick requests each solve and waits for it; the "
        "simulator waits for the tick, so the real-time factor follows the solve) or "
        "free_run (the MPC thread polls on its own timer and the tick does not wait, as "
        "on the robot). Empty -> the YAML's mpc.sync.mode (free_run). "
        "lockstep also sets the simulator's sync_timeout_armed_ms (4000 unless given) "
        "and refuses a wait_timeout_s at or above it; a sim_overlay may not set "
        "mpc.sync.mode. lockstep also needs control_rate / command.sample_rate_hz "
        "whole: an overlay that breaks it fails the controller's configure — run it "
        "free_run"
    )
