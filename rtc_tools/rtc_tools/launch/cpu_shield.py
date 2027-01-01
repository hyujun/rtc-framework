"""cset shield actions shared by every bringup launch (issues #151, #233, #344).

Two blocks used to be hand-copied into all five launch files — the shield-enable
``ExecuteProcess`` and the ``configure -> activate`` lifecycle chain — and both
drifted. ``robot_ur5e_p1b`` got the cset-aware shield detection (#151) and the
adopt step; ``robot_ur5e_p1a`` and the three sim launches kept the original
isolcpus-only detection and activate straight out of ``configuring -> inactive``.
Nothing tested that a launch file was wired correctly, so three consecutive fixes
landed in one twin only. This module is the single copy, and
``integrated_bringup/test/test_launch_shield_wiring.py`` pins that every launch
uses it.

Why the chain has to be here, not inline
----------------------------------------
The order is load-bearing, not stylistic. ``cpu_shield.sh on`` creates the "user"
cpuset but sweeps existing tasks into "system", so a controller started afterwards
inherits "system" and is barred from the RT cores. Its ``pthread_setaffinity_np``
then returns EINVAL, and ``ApplyThreadConfig`` (thread_utils.hpp) returns *before*
setting SCHED_FIFO and before ``pthread_setname_np`` — so the 500 Hz loop ends up
fair-scheduled, unpinned, and **unnamed**. The missing name is what made this so
quiet: ``verify_rt_runtime.sh`` finds threads by name, so it could not see the
threads it was meant to judge. Adopting the process into "user" *before* it spawns
those threads is the fix, and gating ACTIVATE on the adopt action's exit is what
makes the order deterministic instead of a race against an async sudo call.

``fail_closed`` (issue #344)
----------------------------
When the adopt genuinely fails while a shield is active, activating anyway means
running real-robot motion control on CFS. The chain therefore refuses to emit
ACTIVATE unless the adopt action exits 0, leaving the controller ``inactive`` and
the failure on screen. Without a shield the adopt exits 0 and the controller
activates as before. Only the dangerous case — a shield is up and the controller is
not in it, for whatever reason — holds the lifecycle back.

What sudo runs
--------------
``cpu_shield.sh on`` and ``adopt`` run as root, so they run from the root-owned copy
that ``install.sh --rt`` makes, and sudoers allows only that file. The unprivileged
questions (``check``, ``copy-state``) go to this checkout's own script, which knows the
layout this build expects. See ``pinning.SELECT_SHIELD_COPY``.
"""

from __future__ import annotations

from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    LogInfo,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

from rtc_tools.launch.pinning import (
    SELECT_SHIELD_COPY,
    adopt_process_into_shield,
    cpu_shield_path,
)
from rtc_tools.launch.thread_layout import get_mpc_worker_slots, get_physical_cpu_count
from rtc_tools.launch.thread_layout_generated import LAYOUT_PROFILES

SHIELD_MODES = ("--robot", "--sim")

# Layout profile ids — must match repo_scripts/config/thread_layout.yaml.
MPC_ON, MPC_OFF = "mpc_on", "mpc_off"
_MPC_FALSEY = ("false", "0", "no")
_MPC_TRUTHY = ("true", "1", "yes")


def mpc_layout_profile(enable_mpc):
    """Map a launch's tri-state ``enable_mpc`` to a layout profile id (#350).

    Only an explicit false opts out. An empty value means "defer to the
    controller YAML", and deferring has to keep the MPC cores reserved: the YAML
    can be overridden and a controller switch can spawn the MPC thread
    mid-session. The two errors are not symmetric — reserving cores nobody uses
    wastes them, while failing to reserve cores someone does use puts a
    SCHED_FIFO thread on a core the shield just handed back to "system".

    One mapping, used by both consumers. The cset shield and the controller's
    activation gate have to agree on which profile is in force; deriving that
    twice (once in the shield's shell, once here) is how they would drift into
    a shield built for MPC-off while the controller happily spawns MPC.

    Accepts a plain string (launches that already ``perform()``-ed it inside an
    ``OpaqueFunction``) or an unresolved substitution (the robot launches build
    their description outside one), and returns the same kind.
    """
    if isinstance(enable_mpc, str):
        return MPC_OFF if enable_mpc.strip().lower() in _MPC_FALSEY else MPC_ON
    if enable_mpc is None:
        return MPC_ON
    return PythonExpression(
        [
            "'",
            MPC_OFF,
            "' if '",
            enable_mpc,
            f"'.strip().lower() in {_MPC_FALSEY!r} else '",
            MPC_ON,
            "'",
        ]
    )


def mpc_enabled_choice(enable_mpc: str) -> bool | None:
    """The controller ``mpc.enabled`` a launch's ``enable_mpc`` string asks for.

    True / False for a recognised true / false, None (leave the controller YAML
    alone) for an empty or unrecognised value — the same spellings as
    :func:`mpc_layout_profile`, so the layout and the controller cannot read one
    value two ways: None and True both keep the MPC cores reserved.
    """
    value = enable_mpc.strip().lower()
    if value in _MPC_FALSEY:
        return False
    if value in _MPC_TRUTHY:
        return True
    return None


def resolve_layout_profile(layout_profile: str, enable_mpc: str) -> str:
    """The layout profile a simulation launch runs under.

    ``layout_profile:=`` names one explicitly; empty (the default) keeps the
    :func:`mpc_layout_profile` mapping of ``enable_mpc``, so a launch line that
    does not use the argument gets exactly the profile it got before it existed.
    An undeclared id raises: read as "the default", a misspelt worker profile
    would quietly shield no worker cores while the controller asks for a pool.

    The simulation launches only — no robot launch takes the argument, and
    ``cpu_shield.sh --robot`` refuses the ``sim_only`` profiles regardless.
    Which profile suits which ``enable_mpc`` is not checked here: the controller
    already refuses an MPC under a profile that drops the MPC cores.
    """
    value = layout_profile.strip()
    if not value:
        return mpc_layout_profile(enable_mpc)
    if value not in LAYOUT_PROFILES:
        raise RuntimeError(
            f"layout_profile '{value}' is not a declared layout profile; "
            f"declared: {', '.join(LAYOUT_PROFILES)}"
        )
    return value


def layout_profile_argument() -> DeclareLaunchArgument:
    """The ``layout_profile`` argument every simulation launch declares.

    One declaration, so the help text lists the profiles the manifest declares
    rather than a copy that goes stale in seven launch files.
    """
    return DeclareLaunchArgument(
        "layout_profile",
        default_value="",
        description=(
            f"CPU layout profile by name ({', '.join(LAYOUT_PROFILES)}); empty (the "
            "default) derives it from enable_mpc. mpc_par_sim adds MPC solver worker "
            "cores: the slots the absent arm and hand drivers free."
        ),
    )


def mpc_solver_threads(
    mpc_threads: str, layout_profile: str, physical_cores: int | None = None
) -> int | None:
    """``mpc_threads:=`` as the MPC solver's thread count; None when unset.

    A solve with N threads runs N - 1 OpenMP workers, one per worker slot of the
    layout profile on this host (``get_mpc_worker_slots``). The controller
    refuses a count the profile cannot seat, but only at activation — after the
    launch, the settle and the switch. Refusing here, from the same table, turns
    that into an error on the launch line. ``physical_cores`` overrides the host
    count (tests).
    """
    value = mpc_threads.strip()
    if not value:
        return None
    try:
        threads = int(value)
    except ValueError:
        raise RuntimeError(f"mpc_threads '{value}' is not an integer") from None
    if threads < 1:
        raise RuntimeError(f"mpc_threads {threads} is below 1")
    cores = get_physical_cpu_count() if physical_cores is None else physical_cores
    slots = get_mpc_worker_slots(layout_profile, cores)
    if threads - 1 > len(slots):
        raise RuntimeError(
            f"mpc_threads {threads} needs {threads - 1} MPC worker slot(s); layout profile "
            f"'{layout_profile}' reserves {len(slots)} on this {cores}-core host. Pick a "
            "worker profile with layout_profile:= (mpc_par_sim in simulation) or fewer threads."
        )
    return threads


def enable_cpu_shield(
    mode: str,
    *,
    log_prefix: str = "[RT]",
    gated: bool = True,
    layout_profile=None,
    pin_enabled=None,
) -> ExecuteProcess:
    """Enable the cset CPU shield for ``mode`` unless one is already active.

    ``mode`` is ``--robot`` or ``--sim``; both shield the same CM-spanning range
    (``cpu_shield.sh::compute_shield_cores`` funnels both to
    ``get_cm_shield_cpus``), so the flag only selects the mode-specific extras.

    ``layout_profile`` (issue #350) is the profile id the shield is built for —
    see :func:`mpc_layout_profile`, which derives it from the launch argument.
    Defaults to reserving the MPC cores, which is what every caller got before
    the profile axis existed.

    It rides ``bash -c``'s argv rather than being baked into the script text so
    both launch styles share one call shape: the robot launches build their
    description outside an ``OpaqueFunction`` and so cannot ``perform()`` a
    ``LaunchConfiguration`` here.

    The active-shield test runs ``cpu_shield.sh check`` **before** falling back
    to ``/sys/devices/system/cpu/isolated``. That order is the #151 fix: a cset
    shield writes nothing to ``isolated`` — that file is for isolcpus — so an
    isolcpus-only test reads an active cset shield as "not active" and re-runs
    ``on`` on every launch.

    ``check`` rather than a local ``cset shield -s | grep user`` (issue #349
    D14): presence is not currency. After a layout change the old, wider shield
    is still "present", so the grep skipped the reconfigure and the cores were
    never returned — while the log said the shield was active. ``check``
    compares the active mask against the desired one and exits non-zero when
    they differ *or when it cannot tell*, so the fall-through re-applies. It
    needs no root, which is why this stays a cheap pre-test rather than always
    paying the sudo path.

    ``gated=False`` drops the ``use_cpu_affinity`` :class:`IfCondition`, for
    callers that already decided in Python whether to build this action at all.

    ``pin_enabled`` is the ``gated=False`` caller's replacement for that
    condition: the flag rides argv as ``$2`` and the script no-ops (exit 0) when
    it is falsey, instead of the action never starting. That distinction is the
    whole point of issue #405 — once other actions hang off this one's
    ``OnProcessExit``, a condition that suppresses the process suppresses the
    *entire launch*, because the exit event never arrives. A no-op that still
    exits keeps the chain intact. Callers that pass ``gated=True`` (the
    historical default) must not build such a chain.
    """
    if mode not in SHIELD_MODES:
        raise ValueError(f"mode must be one of {SHIELD_MODES}, got {mode!r}")

    shield = cpu_shield_path()
    kwargs = {}
    if gated:
        kwargs["condition"] = IfCondition(LaunchConfiguration("use_cpu_affinity"))

    return ExecuteProcess(
        cmd=[
            "bash",
            "-c",
            f'SHIELD="{shield}"; '
            'if [ ! -f "$SHIELD" ]; then '
            f'  echo "{log_prefix} WARNING: cpu_shield.sh not found: $SHIELD"; exit 0; '
            "fi; "
            f'PROFILE="${{1:-{MPC_ON}}}"; '
            # $2 is the use_cpu_affinity flag for gated=False callers (#405).
            # Exit 0, not "never start" — the OnProcessExit chain downstream
            # needs the exit event even when pinning is off.
            'PIN="${2:-true}"; '
            'case "$PIN" in '
            "  false|False|FALSE|0|no|off) "
            f'    echo "{log_prefix} CPU shield skipped (use_cpu_affinity:=$PIN)"; exit 0 ;; '
            "esac; "
            "ISOLATED=$(cat /sys/devices/system/cpu/isolated 2>/dev/null); "
            "if command -v cset >/dev/null 2>&1 && "
            f'   "$SHIELD" check {mode} --profile "$PROFILE" >/dev/null 2>&1; then '
            f'  echo "{log_prefix} CPU shield already active and current (profile: $PROFILE)"; '
            'elif [ -n "$ISOLATED" ]; then '
            f'  echo "{log_prefix} CPU shield already active: Core $ISOLATED isolated (isolcpus)"; '
            "else "
            f'  echo "{log_prefix} CPU shield not active — enabling {mode} mode '
            '(profile: $PROFILE)..."; '
            + SELECT_SHIELD_COPY
            # A stale copy would shield other cores than this checkout expects.
            + '  if [ "$STATE" = stale ]; then '
            f'    echo "{log_prefix} WARNING: the root-owned cpu_shield.sh is out of date — '
            'skipping CPU shield. Run ./install.sh robot --rt"; '
            # Exit 0 on failure: whether a missing shield matters is decided by the
            # adopt step, which sees the shield that is really up.
            f'  elif ! sudo -n "$SHIELD" on {mode} --profile "$PROFILE"; then '
            f'    echo "{log_prefix} WARNING: cpu_shield.sh on failed (see the line above) '
            "— continuing without a new CPU shield. Passwordless sudo comes from "
            './install.sh robot --rt (setup_rt_sudoers + realtime group)"; '
            "  fi; "
            "fi",
            "rtc_cpu_shield",  # $0 for the script above
            layout_profile if layout_profile is not None else MPC_ON,
            pin_enabled if pin_enabled is not None else "true",
        ],
        output="screen",
        **kwargs,
    )


def activate_entities(lifecycle_node):
    """The EmitEvent list that drives ``lifecycle_node`` to ACTIVATE."""
    return [
        EmitEvent(
            event=ChangeState(
                lifecycle_node_matcher=lambda node: node == lifecycle_node,
                transition_id=Transition.TRANSITION_ACTIVATE,
            )
        )
    ]


def activate_or_refuse(lifecycle_node, returncode: int, *, label: str, log_prefix: str):
    """Entities to emit once the adopt action has exited with ``returncode``.

    The fail-closed decision, kept out of the launch plumbing so it can be tested
    as what it is: a two-branch rule about whether the robot is allowed to move.

    Non-zero means the adopt was needed and failed (see
    :func:`rtc_tools.launch.pinning.adopt_process_into_shield` for which exits are
    benign). Holding the controller in ``inactive`` is the safe direction — the
    alternative is 500 Hz motion control on CFS, unpinned. The launch stays up so
    the state can be inspected.
    """
    if returncode == 0:
        return activate_entities(lifecycle_node)
    return [
        LogInfo(
            msg=(
                f"{log_prefix} ERROR: shield adopt failed (exit {returncode}) — refusing to "
                f"ACTIVATE {label}. Its RT threads would lose both CPU affinity and "
                "SCHED_FIFO (setaffinity EINVAL, issue #151). Run ./install.sh robot --rt "
                "if the line above names sudo or cpu_shield.sh, or release the shield with "
                "'sudo cpu_shield.sh off', then relaunch."
            )
        )
    ]


def shield_adopt_then_activate(
    lifecycle_node,
    *,
    label: str = "integrated_rt_controller",
    process_grep: str = "integrated_rt_controller",
    log_prefix: str = "[RT]",
    fail_closed: bool = True,
):
    """Wire ``configuring -> inactive`` -> shield adopt -> ACTIVATE.

    Returns ``(adopt_action, adopt_after_configure, activate_after_adopt)``. The
    caller adds the two handlers to its launch description and keeps owning what
    triggers CONFIGURE — that differs by launch (the robot files gate it on the
    readiness-gate process exiting, the sim files on the MuJoCo node reaching
    ``active``) and is not part of this contract.

    The adopt runs after configure rather than at process start because the RT
    threads are spawned in ``on_activate``: the move only helps if it lands
    between the two.

    With ``fail_closed`` (default), ACTIVATE is emitted only when the adopt action
    exits 0 — see the module docstring for which failures are benign.
    """
    adopt_action = adopt_process_into_shield(label, process_grep, gated=False)

    adopt_after_configure = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=lifecycle_node,
            start_state="configuring",
            goal_state="inactive",
            entities=[
                LogInfo(msg=f"{log_prefix} configured — adopting {label} into CPU shield"),
                adopt_action,
            ],
        )
    )

    if fail_closed:

        def _on_adopt_exit(event, context):
            return activate_or_refuse(
                lifecycle_node, event.returncode, label=label, log_prefix=log_prefix
            )

        on_exit = _on_adopt_exit
    else:
        on_exit = activate_entities(lifecycle_node)

    activate_after_adopt = RegisterEventHandler(
        OnProcessExit(target_action=adopt_action, on_exit=on_exit)
    )

    return adopt_action, adopt_after_configure, activate_after_adopt
