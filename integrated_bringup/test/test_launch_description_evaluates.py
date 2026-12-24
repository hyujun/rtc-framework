"""Every bringup launch description actually builds, arguments and all (#397).

A bringup launch computes everything inside an ``OpaqueFunction``, which only
runs when the description is evaluated; import and AST checks never run it. A
use-before-assignment there once killed all three sim launches with the suite
green (#397, regression from #350).

A bare ``LaunchContext`` seeded with the declared defaults evaluates every
``OpaqueFunction`` with no ROS graph or node (actions are built, never
executed). Evaluating still touches the session tree: ``_isolated_logging_root``.

Asserted: the description builds, no ``OpaqueFunction`` raises, the result is not
vacuous. Not asserted: how many or which actions — both vary with host and
arguments, and helper calls belong to the AST tests.
"""

from __future__ import annotations

import importlib.util
import os
from typing import Any

import pytest
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.utilities import perform_substitutions
from launch_ros.parameter_descriptions import ParameterValue

from integrated_bringup.mpc_sync import LOCKSTEP_ARMED_MS, mpc_wait_timeout_s
from rtc_tools.launch.session import SESSION_DIR_CONFIG
from rtc_tools.launch.thread_layout import get_mpc_worker_slots, get_physical_cpu_count
from rtc_tools.utils.session_dir import is_session_dir_name, resolve_logging_root

SIM_LAUNCH_FILES = [
    "sim_ur5e_p1a.launch.py",
    "sim_ur5e_p1b.launch.py",
    "sim_iiwa7_leap.launch.py",
    "sim_g1_p1b.launch.py",
    "sim_g1_loco.launch.py",
    "sim_b7_loco.launch.py",
    "sim_p2.launch.py",
]

ROBOT_LAUNCH_FILES = [
    "robot_ur5e_p1a.launch.py",
    "robot_ur5e_p1b.launch.py",
    # Hand-only: no UR driver, no CM RT parameter file, so deliberately NOT in
    # test_launch_session_wiring's robot list.
    "robot_p2.launch.py",
]

LAUNCH_FILES = SIM_LAUNCH_FILES + ROBOT_LAUNCH_FILES

P1B_SIM = "sim_ur5e_p1b.launch.py"
LEAP_SIM = "sim_iiwa7_leap.launch.py"
G1_SIM = "sim_g1_p1b.launch.py"
G1_LOCO_SIM = "sim_g1_loco.launch.py"
B7_LOCO_SIM = "sim_b7_loco.launch.py"
P2_SIM = "sim_p2.launch.py"
# These ship no demo_wbc_controller config: `enable_mpc` is their CPU layout (and,
# on the locomotion sims, locomotion_controller.mpc.enabled).
LAYOUT_ONLY_SIMS = (G1_SIM, G1_LOCO_SIM, B7_LOCO_SIM, P2_SIM)

# Argument combinations, not just defaults: override arguments default to empty
# and are applied only when non-empty, so defaults alone never enter those branches.
SIM_COMBOS: list[tuple[str, dict[str, str]]] = [
    ("defaults", {}),
    # The CI / no-sudo path: drops the cset shield and the pinning timers.
    ("no_affinity", {"use_cpu_affinity": "false"}),
    # The axis #397 broke: MPC_OFF is the only value that is not the fallback.
    ("mpc_off", {"enable_mpc": "false"}),
    # A profile by name rather than through enable_mpc: the worker profile.
    ("worker_profile", {"enable_mpc": "true", "layout_profile": "mpc_par_sim"}),
    (
        "all_overrides",
        {
            "enable_viewer": "false",
            "viewer_input_enabled": "false",
            "model_path": "/nonexistent/scene.xml",
            "sync_timeout_ms": "50.0",
            "sync_timeout_armed_ms": "4000.0",
            "max_rtf": "10.0",
            "use_yaml_servo_gains": "true",
            "initial_controller": "demo_wbc_controller",
            "mpc_engine": "handler",
            "enable_mpc": "true",
        },
    ),
]

ROBOT_COMBOS: list[tuple[str, dict[str, str]]] = [
    ("defaults", {}),
    ("no_affinity", {"use_cpu_affinity": "false"}),
    ("mpc_off", {"enable_mpc": "false"}),
    # mock hardware adds the controller-switch TimerAction inside _launch_setup.
    ("mock_hardware", {"use_mock_hardware": "true", "enable_mpc": "true"}),
]


# Arguments not every launch can be driven with. `sim_overlay` drives an overlay
# the profile ships (iiwa7_leap ships none, #821; the locomotion sims' overlays are
# driven by their own tests); the catching planner arguments (#821) are the two
# throw-population sims'.
CATCH_MODES = {"catch_search_mode": "nlp", "catch_segment_mode": "mpc_docking"}
# Lock-step (default) arms the sim's command wait; free_run is the robot's
# clocking; the empty value falls back to the YAML's.
LOCO_SIM_COMBOS: list[tuple[str, dict[str, str]]] = [
    ("sim_lanes", {"sim_lanes": "true"}),
    ("mpc_lockstep", {"enable_mpc": "true", "mpc_sync": "lockstep"}),
    ("mpc_free_run", {"enable_mpc": "true", "mpc_sync": "free_run"}),
    ("mpc_sync_yaml", {"enable_mpc": "true", "mpc_sync": ""}),
    ("mpc_off_overlay", {"enable_mpc": "true", "sim_overlay": "mpc_off"}),
]
EXTRA_COMBOS: dict[str, list[tuple[str, dict[str, str]]]] = {
    "sim_ur5e_p1b.launch.py": [
        ("sim_overlay", {"sim_overlay": "inference_pole"}),
        ("sim_lanes", {"sim_lanes": "true"}),
        ("catch_modes", CATCH_MODES),
        ("catch_search_mode", {"catch_search_mode": "grid"}),
    ],
    "sim_iiwa7_leap.launch.py": [
        ("sim_lanes", {"sim_lanes": "true"}),
        ("catch_modes", CATCH_MODES),
        ("catch_segment_mode", {"catch_segment_mode": "mpc"}),
    ],
    # Declares both arguments but ships no overlay: only the lanes.
    "sim_g1_p1b.launch.py": [
        ("sim_lanes", {"sim_lanes": "true"}),
    ],
    "sim_g1_loco.launch.py": LOCO_SIM_COMBOS,
    "sim_b7_loco.launch.py": LOCO_SIM_COMBOS,
    "sim_p2.launch.py": [
        ("sim_lanes", {"sim_lanes": "true"}),
        ("side_left", {"side": "left"}),
    ],
    "robot_p2.launch.py": [
        ("side_left", {"side": "left"}),
        ("side_left_firmware", {"side": "left", "sil_mode": "firmware"}),
        ("logging_off", {"enable_logging": "false"}),
    ],
}


# Arguments a launch does not take although its siblings do: `mpc_engine` is
# demo_wbc_controller's, which these sims ship no config for.
ARGUMENTS_NOT_TAKEN: dict[str, set[str]] = {
    "sim_g1_p1b.launch.py": {"mpc_engine"},
    "sim_g1_loco.launch.py": {"mpc_engine"},
    "sim_b7_loco.launch.py": {"mpc_engine"},
    "sim_p2.launch.py": {"mpc_engine"},
}

# The sims whose RT node takes an `mpc_engine` override.
MPC_ENGINE_SIMS = [
    f for f in SIM_LAUNCH_FILES if "mpc_engine" not in ARGUMENTS_NOT_TAKEN.get(f, set())
]


def _combos(filename: str) -> list[tuple[str, dict[str, str]]]:
    base = SIM_COMBOS if filename in SIM_LAUNCH_FILES else ROBOT_COMBOS
    skipped = ARGUMENTS_NOT_TAKEN.get(filename, set())
    base = [
        (combo_id, {k: v for k, v in overrides.items() if k not in skipped})
        for combo_id, overrides in base
    ]
    return base + EXTRA_COMBOS.get(filename, [])


def _cases() -> list[tuple[str, str, dict[str, str]]]:
    return [
        (filename, combo_id, overrides)
        for filename in LAUNCH_FILES
        for combo_id, overrides in _combos(filename)
    ]


CASES = _cases()
CASE_IDS = [f"{filename}-{combo_id}" for filename, combo_id, _ in CASES]


@pytest.fixture(autouse=True)
def _isolated_logging_root(monkeypatch, tmp_path):
    """Point the session tree at ``tmp_path`` — and prove the redirect took.

    Evaluating a launch opens a session inside an ``OpaqueFunction`` and prunes
    past the configured count (#402). ``resolve_logging_root`` prefers
    ``$COLCON_PREFIX_PATH``, else walks the cwd and finds the real workspace; the
    assert makes a redirect that stopped working red instead of lost user data.
    """
    prefix = tmp_path / "install"
    prefix.mkdir()
    monkeypatch.setenv("COLCON_PREFIX_PATH", str(prefix))
    # ament_index reads AMENT_PREFIX_PATH, so the real share stays reachable.
    root = resolve_logging_root()
    assert root.startswith(str(tmp_path)), (
        f"logging root escaped the sandbox ({root}); evaluating these launches "
        f"would create and prune session directories under the real workspace"
    )
    return tmp_path


_MODULE_CACHE: dict[str, Any] = {}


def _load_launch_module(filename: str):
    """Load a launch file from the installed share, as ``ros2 launch`` does.

    Cached: import is side-effect free, and each case resolves the logging root afresh.
    """
    if filename not in _MODULE_CACHE:
        path = os.path.join(get_package_share_directory("integrated_bringup"), "launch", filename)
        spec = importlib.util.spec_from_file_location(f"_eval_{filename}", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        _MODULE_CACHE[filename] = module
    return _MODULE_CACHE[filename]


def _declared_arguments(description: LaunchDescription) -> dict[str, DeclareLaunchArgument]:
    return {
        entity.name: entity
        for entity in description.entities
        if isinstance(entity, DeclareLaunchArgument)
    }


def _seeded_context(description: LaunchDescription, overrides: dict[str, str]) -> LaunchContext:
    """A context carrying every declared default, then the case's overrides
    (without the defaults every ``perform`` raises on a lookup miss)."""
    context = LaunchContext()
    for name, argument in _declared_arguments(description).items():
        context.launch_configurations[name] = perform_substitutions(
            context, argument.default_value
        )
    context.launch_configurations.update(overrides)
    return context


def _on_exit_entities(handler: OnProcessExit) -> list:
    """Actions an ``OnProcessExit`` would run, without firing the event."""
    return list(handler.describe()[1] or [])


def _on_exit_target(handler: OnProcessExit):
    """The action this handler waits for.

    launch exposes no accessor, so this reads a name-mangled slot and raises if it
    moves: silently finding "no waiter" would be a false green on #405.
    """
    try:
        return handler._OnActionEventBase__action_matcher
    except AttributeError as exc:  # pragma: no cover - launch API change
        raise AssertionError(
            "launch's OnProcessExit no longer stores its target in "
            "_OnActionEventBase__action_matcher; this sensor must be reworked "
            "rather than deleted (issue #405)"
        ) from exc


def _text(token) -> str:
    """A command token's literal text (``cmd`` is List[List[Substitution]]; str()
    on the list yields repr addresses and would match nothing)."""
    if isinstance(token, (list, tuple)):
        return "".join(_text(part) for part in token)
    return str(getattr(token, "text", token))


def _shield_actions(entities) -> list:
    """The cset-shield ``ExecuteProcess``es, matched on the ``$0`` (``rtc_cpu_shield``)
    the helper passes its inline script."""
    found = []
    for entity in entities:
        if not isinstance(entity, ExecuteProcess):
            continue
        if any("rtc_cpu_shield" in _text(token) for token in entity.cmd or []):
            found.append(entity)
    return found


def _walk(entities, context) -> list:
    """Flatten ``entities``, running OpaqueFunctions and descending into handlers.

    Descending matters: #405 moved the robot launches' ``_launch_setup`` inside
    an ``OnProcessExit``, where a scan of ``description.entities`` would miss it.
    """
    out: list = []
    for entity in entities:
        out.append(entity)
        if isinstance(entity, OpaqueFunction):
            out.extend(_walk(entity.execute(context) or [], context))
        elif isinstance(entity, RegisterEventHandler) and isinstance(
            entity.event_handler, OnProcessExit
        ):
            out.extend(_walk(_on_exit_entities(entity.event_handler), context))
    return out


def _evaluate(filename: str, overrides: dict[str, str]) -> list:
    """Build the description, run its OpaqueFunctions, return their (unexecuted) actions."""
    description = _load_launch_module(filename).generate_launch_description()
    assert isinstance(description, LaunchDescription)
    context = _seeded_context(description, overrides)

    opaque = [e for e in _walk(description.entities, context) if isinstance(e, OpaqueFunction)]
    assert opaque, (
        f"{filename} declares no OpaqueFunction — either the launch was "
        "restructured (and this sensor no longer evaluates anything) or it "
        "regressed to a static description"
    )

    actions: list = []
    for function in opaque:
        actions.extend(function.execute(context) or [])
    return actions


@pytest.mark.parametrize(("filename", "combo_id", "overrides"), CASES, ids=CASE_IDS)
def test_launch_description_evaluates(filename, combo_id, overrides):
    """Evaluating must not raise. #397 was unconditional; a conditional failure
    (an override branch naming something unbound) only fails its own combo."""
    actions = _evaluate(filename, overrides)
    assert actions, (
        f"{filename} [{combo_id}] evaluated to no actions at all; the sensor "
        "would pass on an empty launch"
    )


@pytest.mark.parametrize(("filename", "combo_id", "overrides"), CASES, ids=CASE_IDS)
def test_combo_keys_are_declared_arguments(filename, combo_id, overrides):
    """Each override must name a declared argument: after a rename its combo would
    be a silent no-op and the branch would stop being covered."""
    declared = _declared_arguments(_load_launch_module(filename).generate_launch_description())
    unknown = sorted(set(overrides) - set(declared))
    assert not unknown, (
        f"{filename} [{combo_id}] overrides undeclared argument(s) {unknown}; "
        f"declared: {sorted(declared)}"
    )


@pytest.mark.parametrize("filename", MPC_ENGINE_SIMS)
def test_invalid_mpc_engine_is_rejected(filename):
    """Positive control: the OpaqueFunction body really runs — "nothing raised"
    alone would also pass on an inert sensor. A #397-shaped unbound name sits
    above this validation, so it raises first rather than being swallowed."""
    with pytest.raises(RuntimeError, match="Invalid mpc_engine"):
        _evaluate(filename, {"mpc_engine": "definitely-not-an-engine"})


# Arguments removed in #689 stay removed: `ros2 launch` silently ignores an
# undeclared argument, so only the declaration list can say.
@pytest.mark.parametrize("filename", SIM_LAUNCH_FILES)
def test_sim_launches_do_not_declare_pd_gain_arguments(filename):
    """`kp` / `kd` overrode an RT node parameter that nothing reads."""
    declared = _declared_arguments(_load_launch_module(filename).generate_launch_description())
    assert not {"kp", "kd"} & set(declared), sorted(declared)
    # Canary: the declaration list is really being read.
    assert "max_rtf" in declared, sorted(declared)


@pytest.mark.parametrize("filename", SIM_LAUNCH_FILES)
def test_arguments_a_launch_does_not_take_are_not_declared(filename):
    declared = set(
        _declared_arguments(_load_launch_module(filename).generate_launch_description())
    )
    for argument, skipping in (("mpc_engine", ARGUMENTS_NOT_TAKEN),):
        expected = argument not in skipping.get(filename, set())
        assert (argument in declared) is expected, (filename, argument, sorted(declared))


@pytest.mark.parametrize("filename", LAYOUT_ONLY_SIMS)
@pytest.mark.parametrize("enable_mpc", ["", "true", "false"])
def test_layout_only_sim_sends_the_wbc_controller_nothing(filename, enable_mpc):
    """These profiles ship no demo_wbc_controller config: `enable_mpc` must reach
    `rt_layout_profile` and no demo_wbc_controller parameter."""
    overrides = {"use_cpu_affinity": "false"}
    if enable_mpc:
        overrides["enable_mpc"] = enable_mpc
    values = _controller_values(overrides, filename)
    assert not [k for k in values if k.startswith("demo_wbc_controller")], sorted(values)
    # The default is "false" on this launch: no MPC cores shielded.
    expected = "mpc_on" if enable_mpc == "true" else "mpc_off"
    assert values.get("rt_layout_profile") == expected, values.get("rt_layout_profile")


LOCO_SIMS = (G1_LOCO_SIM, B7_LOCO_SIM)


@pytest.mark.parametrize("filename", LOCO_SIMS)
@pytest.mark.parametrize("enable_mpc, expected", [(None, False), ("true", True), ("false", False)])
def test_a_loco_sim_enable_mpc_sets_the_locomotion_mpc(filename, enable_mpc, expected):
    """`enable_mpc` (default false) maps onto locomotion_controller.mpc.enabled."""
    overrides = {"use_cpu_affinity": "false"}
    if enable_mpc is not None:
        overrides["enable_mpc"] = enable_mpc
    values = _controller_values(overrides, filename)
    assert values.get("locomotion_controller.mpc.enabled") is expected, sorted(values)


@pytest.mark.parametrize("filename", LOCO_SIMS)
@pytest.mark.parametrize(
    "enable_mpc, expected", [(None, "none"), ("true", None), ("false", "none")]
)
def test_a_loco_sim_without_the_mpc_turns_the_observed_contact_off(filename, enable_mpc, expected):
    """The observed contact needs the plan's schedule (configure refuses it without
    the MPC): MPC-off sets the source to none, MPC-on keeps the shipped value."""
    overrides = {"use_cpu_affinity": "false"}
    if enable_mpc is not None:
        overrides["enable_mpc"] = enable_mpc
    values = _controller_values(overrides, filename)
    assert values.get("locomotion_controller.contact_observation.source") == expected, sorted(
        values
    )


@pytest.mark.parametrize("filename", LOCO_SIMS)
@pytest.mark.parametrize(
    ("overrides", "mode", "armed"),
    [
        # default: lock-step is named, but with the MPC off nothing waits for a solve
        ({}, "lockstep", False),
        ({"enable_mpc": "true"}, "lockstep", True),
        ({"enable_mpc": "true", "mpc_sync": "free_run"}, "free_run", False),
    ],
)
def test_a_loco_sim_mpc_sync_wires_both_nodes(filename, overrides, mode, armed):
    """`mpc_sync` reaches the controller's sync mode; under lock-step with the MPC
    on, the sim's armed wait is set and exceeds the profile's solve wait."""

    profile = {G1_LOCO_SIM: "g1_loco", B7_LOCO_SIM: "b7_loco"}[filename]
    nodes, context = _nodes_by_name({"use_cpu_affinity": "false", **overrides}, filename)
    values = _override_values(nodes["integrated_rt_controller"], context)
    assert values.get("locomotion_controller.mpc.sync.mode") == mode, sorted(values)
    sim = _override_values(nodes["mujoco_simulator"], context)
    if armed:
        assert sim.get("sync_timeout_armed_ms") == LOCKSTEP_ARMED_MS, sorted(sim)
        assert mpc_wait_timeout_s(profile) * 1000.0 < LOCKSTEP_ARMED_MS
    else:
        assert "sync_timeout_armed_ms" not in sim, sorted(sim)


@pytest.mark.parametrize("filename", LOCO_SIMS)
def test_a_loco_sim_refuses_an_unknown_mpc_sync(filename):
    with pytest.raises(RuntimeError, match="mpc_sync must be"):
        _evaluate(filename, {"use_cpu_affinity": "false", "mpc_sync": "locked"})


def test_the_wbc_sims_still_send_the_mpc_overrides():
    """Positive control for the test above: where the controller exists, the same
    override dict does carry its keys."""
    values = _controller_values(
        {"use_cpu_affinity": "false", "enable_mpc": "true", "mpc_engine": "handler"}, P1B_SIM
    )
    assert values.get("demo_wbc_controller.mpc.enabled") is True, sorted(values)
    assert values.get("demo_wbc_controller.mpc.engine") == "handler", sorted(values)


def _shield_command_text(shield) -> str:
    """The shield action's command line as one string."""
    return " ".join(_text(token) for token in shield.cmd or [])


@pytest.mark.parametrize("filename", SIM_LAUNCH_FILES)
@pytest.mark.parametrize("enable_mpc", ["true", "false"])
def test_a_named_layout_profile_reaches_the_shield_and_the_controller(filename, enable_mpc):
    """`layout_profile:=` reaches both consumers; without it both get the
    `enable_mpc` mapping."""
    for overrides, expected in (
        ({"enable_mpc": enable_mpc}, "mpc_on" if enable_mpc == "true" else "mpc_off"),
        ({"enable_mpc": enable_mpc, "layout_profile": "mpc_par_sim"}, "mpc_par_sim"),
    ):
        values = _controller_values(overrides, filename)
        assert values.get("rt_layout_profile") == expected, (filename, overrides)
        shields = _shield_actions(_evaluate(filename, overrides))
        assert len(shields) == 1, (filename, overrides)
        # argv after the inline script: $0 (rtc_cpu_shield), the profile, pin_enabled.
        argv = _shield_command_text(shields[0]).split()
        name = max(i for i, token in enumerate(argv) if token == "rtc_cpu_shield")
        assert argv[name + 1] == expected, (filename, overrides, argv[name:])


@pytest.mark.parametrize("filename", SIM_LAUNCH_FILES)
def test_an_undeclared_layout_profile_refuses_the_launch(filename):
    with pytest.raises(RuntimeError, match="not a declared layout profile"):
        _evaluate(filename, {"use_cpu_affinity": "false", "layout_profile": "mpc_parr"})


@pytest.mark.parametrize("sim", LOCO_SIMS)
def test_a_loco_sim_mpc_threads_sets_the_solver_thread_count(sim):
    """`mpc_threads:=N` reaches the solver when the profile seats N - 1 workers on
    this host and refuses the launch otherwise; unset, the YAML's count stays."""
    key = "locomotion_controller.mpc.solver.num_threads"
    base = {"use_cpu_affinity": "false", "enable_mpc": "true"}
    assert key not in _controller_values(base, sim)

    seats = len(get_mpc_worker_slots("mpc_par_sim", get_physical_cpu_count()))
    pooled = {**base, "layout_profile": "mpc_par_sim", "mpc_threads": str(seats + 1)}
    values = _controller_values(pooled, sim)
    assert values.get(key) == seats + 1, sorted(values)
    assert values.get("rt_layout_profile") == "mpc_par_sim"

    with pytest.raises(RuntimeError, match="needs .* MPC worker slot"):
        _evaluate(sim, {**pooled, "mpc_threads": str(seats + 2)})
    # The default profile seats no worker: a pooled count needs the worker profile.
    with pytest.raises(RuntimeError, match="layout profile 'mpc_on' reserves 0"):
        _evaluate(sim, {**base, "mpc_threads": "2"})


# ── sim_overlay ──
# ROS 2 applies parameter sources in order, so WHERE the overlay lands matters:
# after the CLI dict it beats `model_path:=`, before mujoco_simulator.yaml it
# loses to it — both launch fine and run the wrong scene.


def _node_parameter_sources(node, context) -> list:
    """The node's parameter list: a resolved path, or a dict's key set, per entry.

    Reads launch_ros' name-mangled slot (as `_on_exit_target` does) and raises if
    an upgrade moves it.
    """
    try:
        entries = node._Node__parameters
    except AttributeError as exc:  # pragma: no cover - launch_ros API change
        raise AssertionError(
            "launch_ros Node no longer stores its parameters in _Node__parameters; "
            "this sensor must be reworked rather than deleted"
        ) from exc
    out: list = []
    for entry in entries:
        if isinstance(entry, dict):
            out.append({perform_substitutions(context, list(key)) for key in entry})
        else:
            try:
                out.append(perform_substitutions(context, entry.param_file))
            except PackageNotFoundError as exc:
                # `FindPackageShare` for a package this workspace lacks (e.g.
                # rtc_mujoco_sim without MuJoCo). The placeholder keeps the
                # entry's SLOT, which these cases compare by index.
                out.append(f"<unresolved package: {exc}>")
    return out


def _nodes_by_name(overrides: dict[str, str], filename: str = P1B_SIM):
    description = _load_launch_module(filename).generate_launch_description()
    context = _seeded_context(description, overrides)
    nodes = {
        entity._Node__node_name: entity
        for entity in _walk(description.entities, context)
        if hasattr(entity, "_Node__node_name")
    }
    return nodes, context


def _controller_values(overrides: dict[str, str], filename: str) -> dict:
    nodes, context = _nodes_by_name(overrides, filename)
    return _override_values(nodes["integrated_rt_controller"], context)


def _sim_values(overrides: dict[str, str], filename: str) -> dict:
    nodes, context = _nodes_by_name(overrides, filename)
    return _override_values(nodes["mujoco_simulator"], context)


def _index_of_file(sources: list, suffix: str) -> int:
    hits = [i for i, s in enumerate(sources) if isinstance(s, str) and s.endswith(suffix)]
    assert len(hits) == 1, f"expected exactly one parameter file ending in {suffix}: {sources}"
    return hits[0]


def test_sim_overlay_sits_between_the_profile_yaml_and_the_cli_overrides():
    nodes, context = _nodes_by_name(
        {
            "sim_overlay": "inference_pole",
            "model_path": "/nonexistent/scene.xml",
            "use_cpu_affinity": "false",
        }
    )
    overlay = "/sim_overlays/inference_pole.yaml"
    for name, cli_key in (
        ("mujoco_simulator", "model_path"),
        ("integrated_rt_controller", "max_log_sessions"),
    ):
        assert name in nodes, f"{P1B_SIM} built no node named {name}: {sorted(nodes)}"
        sources = _node_parameter_sources(nodes[name], context)
        at_overlay = _index_of_file(sources, overlay)
        at_profile = _index_of_file(sources, "/ur5e_p1b/mujoco_simulator.yaml")
        cli = [i for i, s in enumerate(sources) if isinstance(s, set) and cli_key in s]
        assert cli, f"{name}: no override dict carrying {cli_key}: {sources}"
        assert at_profile < at_overlay < cli[0], (
            f"{name}: the overlay must follow mujoco_simulator.yaml (to win over "
            f"it) and precede the command-line dict (to lose to it): {sources}"
        )


def test_no_sim_overlay_adds_no_parameter_file():
    nodes, context = _nodes_by_name({"use_cpu_affinity": "false"})
    for name in ("mujoco_simulator", "integrated_rt_controller"):
        sources = _node_parameter_sources(nodes[name], context)
        stray = [s for s in sources if isinstance(s, str) and "/sim_overlays/" in s]
        assert not stray, f"{name}: an overlay was applied without sim_overlay:= — {stray}"


# ── p2: side:= picks the hand's profile directory ──


@pytest.mark.parametrize("filename", [P2_SIM, "robot_p2.launch.py"])
@pytest.mark.parametrize(("side", "profile"), [("right", "p2"), ("left", "p2_left")])
def test_p2_side_selects_every_profile_file(filename, side, profile):
    """Every integrated_bringup parameter file comes from the side's profile: one
    right-hand file under side:=left gives the left hand the wrong roster/topics."""
    overrides = {"use_cpu_affinity": "false"}
    if side != "right":
        overrides["side"] = side
    nodes, context = _nodes_by_name(overrides, filename)
    share = os.path.join(get_package_share_directory("integrated_bringup"), "config")
    seen = []
    for name, node in nodes.items():
        for source in _node_parameter_sources(node, context):
            if isinstance(source, str) and source.startswith(share + os.sep):
                seen.append((name, os.path.relpath(source, share)))
    assert seen, f"{filename}: no integrated_bringup parameter file resolved"
    stray = [(n, rel) for n, rel in seen if rel.split(os.sep)[0] != profile]
    assert not stray, f"{filename} side:={side}: files outside config/{profile}: {stray}"
    assert "integrated_rt_controller" in {n for n, _ in seen}


@pytest.mark.parametrize("filename", SIM_LAUNCH_FILES)
def test_sim_controller_gets_no_hand_driver_parameter_file(filename):
    """The sims run no ``udp_hand_node``; its YAML would only declare ~50 unread
    driver keys on the CM node."""
    nodes, context = _nodes_by_name({"use_cpu_affinity": "false"}, filename)
    assert "integrated_rt_controller" in nodes, f"{filename}: no CM node: {sorted(nodes)}"
    sources = _node_parameter_sources(nodes["integrated_rt_controller"], context)
    stray = [
        s
        for s in sources
        if isinstance(s, str) and os.path.basename(s).startswith("udp_hand_node")
    ]
    assert not stray, f"{filename}: the CM was given hand driver YAML {stray}"


def test_unknown_sim_overlay_is_rejected():
    """A mistyped overlay must stop the launch, not quietly run the shipped scene."""
    with pytest.raises(RuntimeError, match=r"sim_overlay 'no_such_overlay'.*inference_pole"):
        _evaluate(P1B_SIM, {"sim_overlay": "no_such_overlay"})


# ── sim_lanes ──
# `sim_lanes:=true` turns BOTH lanes on and points them into this run's session
# tree (next to the controller CSVs they are joined with); the default is unchanged.
LANED_SIMS = (P1B_SIM, LEAP_SIM, G1_SIM, G1_LOCO_SIM, B7_LOCO_SIM, P2_SIM)
LANES = ("clock_lane", "ball_contact_lane")


def _override_values(node, context) -> dict:
    """All dict entries of the node's parameters, merged, keys and values resolved."""
    merged: dict = {}
    for entry in node._Node__parameters:
        if not isinstance(entry, dict):
            continue
        for key, value in entry.items():
            name = perform_substitutions(context, list(key))
            if isinstance(value, ParameterValue):
                value = value.evaluate(context)
            if (
                isinstance(value, (list, tuple))
                and value
                and not isinstance(value[0], (int, float, bool, str))
            ):
                value = perform_substitutions(context, list(value))
            if isinstance(value, str):
                # launch_ros keeps a substituted value as YAML text; read it as the node does.
                value = yaml.safe_load(value)
            merged[name] = value
    return merged


@pytest.mark.parametrize("filename", LANED_SIMS)
def test_sim_lanes_writes_both_lanes_into_the_session_sim_directory(filename):
    nodes, context = _nodes_by_name({"sim_lanes": "true", "use_cpu_affinity": "false"}, filename)
    values = _override_values(nodes["mujoco_simulator"], context)
    session_dir = context.launch_configurations[SESSION_DIR_CONFIG]
    assert is_session_dir_name(os.path.basename(session_dir)), session_dir
    paths = []
    for lane in LANES:
        assert values.get(f"{lane}.enabled") is True, (lane, values)
        path = values.get(f"{lane}.csv_path")
        assert path.endswith(os.path.join("sim", f"{lane}.csv")), path
        assert os.path.dirname(os.path.dirname(path)) == session_dir, (path, session_dir)
        paths.append(path)
    assert len(set(paths)) == 2, "the two lanes must not share a file"
    # The controller does not read the lanes; they are the sim node's alone.
    ctrl = _override_values(nodes["integrated_rt_controller"], context)
    assert not any(k.startswith(LANES) for k in ctrl), sorted(ctrl)


@pytest.mark.parametrize("filename", LANED_SIMS)
def test_no_sim_lanes_leaves_the_lanes_to_the_yaml(filename):
    values = _sim_values({"use_cpu_affinity": "false"}, filename)
    assert not any(k.startswith(LANES) for k in values), sorted(values)


@pytest.mark.parametrize("filename", LANED_SIMS)
def test_a_misspelled_sim_lanes_value_is_rejected(filename):
    with pytest.raises(RuntimeError, match="sim_lanes must be true or false"):
        _evaluate(filename, {"sim_lanes": "ture"})


# ── viewer_input_enabled (#822) ──
# It must reach the sim node as a bool; without it the YAML / node default stands.
@pytest.mark.parametrize("filename", SIM_LAUNCH_FILES)
@pytest.mark.parametrize(("value", "expected"), [("false", False), ("true", True)])
def test_viewer_input_enabled_reaches_the_sim_node_as_a_bool(filename, value, expected):
    values = _sim_values({"viewer_input_enabled": value, "use_cpu_affinity": "false"}, filename)
    assert values.get("viewer_input_enabled") is expected, sorted(values)


@pytest.mark.parametrize("filename", SIM_LAUNCH_FILES)
def test_no_viewer_input_enabled_leaves_it_to_the_yaml(filename):
    values = _sim_values({"use_cpu_affinity": "false"}, filename)
    assert "viewer_input_enabled" not in values, sorted(values)


# ── catch_search_mode / catch_segment_mode (#821) ──
# The `demo_catching_controller.*` override path CREATES whatever key it is given
# (see test_catch_lead_overlays.py), so a wrong key only shows as a configure
# warning once the sim is up: pin that the written keys are shipped keys.
CATCH_SIMS = (P1B_SIM, LEAP_SIM)
CATCH_KEYS = {
    "demo_catching_controller.catching.planner.search.mode": "nlp",
    "demo_catching_controller.catching.planner.segment.mode": "mpc_docking",
}
SHIPPED_CONTROLLER = {
    P1B_SIM: ("ur5e_p1b", "demo_catching_controller.yaml"),
    LEAP_SIM: ("iiwa7_leap", "demo_catching_controller.yaml"),
}


def _controller_overrides(filename: str, overrides: dict[str, str]) -> dict:
    """What the launch hands the RT node for `demo_catching_controller`, as leaves."""
    values = _controller_values({"use_cpu_affinity": "false", **overrides}, filename)
    return {k: v for k, v in values.items() if k.startswith("demo_catching_controller.")}


def _as_tree(leaves: dict) -> dict:
    """Dotted parameter names → the nested tree `ApplyControllerParamOverrides` writes."""
    tree: dict = {}
    for name, value in leaves.items():
        node = tree
        parts = name.split(".")
        for part in parts[:-1]:
            node = node.setdefault(part, {})
        node[parts[-1]] = value
    return tree


@pytest.mark.parametrize("filename", CATCH_SIMS)
def test_the_catch_mode_arguments_write_the_two_mode_keys_and_no_other(filename):
    assert _controller_overrides(filename, CATCH_MODES) == CATCH_KEYS
    # One argument alone writes its key alone: the other stays the shipped value.
    assert _controller_overrides(filename, {"catch_search_mode": "grid"}) == {
        "demo_catching_controller.catching.planner.search.mode": "grid"
    }
    # They are the controller's, not the simulator's.
    sim = _sim_values({"use_cpu_affinity": "false", **CATCH_MODES}, filename)
    assert not [k for k in sim if "catching" in k or "catch_" in k], sorted(sim)


@pytest.mark.parametrize("filename", CATCH_SIMS)
def test_no_catch_mode_argument_leaves_the_controller_to_its_yaml(filename):
    assert _controller_overrides(filename, {}) == {}


@pytest.mark.parametrize("filename", CATCH_SIMS)
def test_the_keys_the_catch_mode_arguments_write_are_shipped_controller_keys(filename):
    """The offline half of the throw driver's mirror read-back: a key one level off
    would be created, never read, and the unit would run the shipped pair."""
    from test_catch_lead_overlays import CONTROLLER, _shipped_tree, _unread_leaves

    robot, name = SHIPPED_CONTROLLER[filename]
    shipped = _shipped_tree(
        os.path.join(os.path.dirname(__file__), "..", "config", robot, "controllers", name)
    )
    written = _as_tree(_controller_overrides(filename, CATCH_MODES))
    assert list(written) == [CONTROLLER], written
    assert _unread_leaves(written[CONTROLLER], shipped) == []
    # Positive control: the same check does see a key that is one level off.
    shallow = {"planner": written[CONTROLLER]["catching"]["planner"]}
    assert _unread_leaves(shallow, shipped) == [
        "planner.search.mode: not in the shipped YAML",
        "planner.segment.mode: not in the shipped YAML",
    ]


@pytest.mark.parametrize("filename", CATCH_SIMS)
@pytest.mark.parametrize(
    ("argument", "value"),
    [
        ("catch_search_mode", "nlpp"),
        ("catch_search_mode", "mpc"),  # a segment mode is not a search mode
        ("catch_segment_mode", "docking"),
        ("catch_segment_mode", "grid"),
        ("catch_segment_mode", "MPC"),
    ],
)
def test_a_catch_mode_that_is_not_a_mode_is_rejected(filename, argument, value):
    with pytest.raises(RuntimeError, match=f"{argument} must be one of"):
        _evaluate(filename, {argument: value})


@pytest.mark.parametrize("filename", [f for f in SIM_LAUNCH_FILES if f not in CATCH_SIMS])
def test_the_other_sims_do_not_declare_the_catch_mode_arguments(filename):
    """`ros2 launch` ignores an undeclared argument: a throw driver pointed at one
    of these would run the shipped pair and say nothing."""
    declared = _declared_arguments(_load_launch_module(filename).generate_launch_description())
    assert not {"catch_search_mode", "catch_segment_mode"} & set(declared), sorted(declared)


# ── Shield-first ordering (#405) ──
# `enable_cpu_shield` is an ExecuteProcess, so declaration order is not completion
# order: `cset` was still moving tasks while ros2_control_node started and
# overwrote its cpu_affinity (NUC13 tier 12: `0-1,8-15` instead of `8`). No
# value-axis check sees it — only the description's shape, asserted here.
@pytest.mark.parametrize(("filename", "combo_id", "overrides"), CASES, ids=CASE_IDS)
def test_pinning_starts_only_after_the_cpu_shield(filename, combo_id, overrides):
    description = _load_launch_module(filename).generate_launch_description()
    context = _seeded_context(description, overrides)

    # Top level only, NOT _walk: the question is what sits beside the shield.
    top: list = []
    for entity in description.entities:
        top.append(entity)
        if isinstance(entity, OpaqueFunction):
            top.extend(entity.execute(context) or [])

    shields = _shield_actions(top)

    if not shields:
        # sim + use_cpu_affinity:=false never builds the action. Robot launches
        # pass gated=False so the chain's target always exists (#405).
        assert filename in SIM_LAUNCH_FILES and overrides.get("use_cpu_affinity") == "false", (
            f"{filename} [{combo_id}] builds no cpu-shield action. A robot launch "
            "that skips it has re-gated the action with IfCondition, which "
            "suppresses the OnProcessExit event and with it every node below."
        )
        return

    assert len(shields) == 1, f"{filename} [{combo_id}] builds {len(shields)} shield actions"
    shield = shields[0]

    waiters = [
        entity
        for entity in top
        if isinstance(entity, RegisterEventHandler)
        and isinstance(entity.event_handler, OnProcessExit)
        and _on_exit_target(entity.event_handler) is shield
    ]
    assert waiters, (
        f"{filename} [{combo_id}] starts the cpu shield but nothing waits for its "
        "exit — the drivers race cset and lose their pin (issue #405)"
    )

    waited = [e for handler in waiters for e in _on_exit_entities(handler.event_handler)]
    assert waited, f"{filename} [{combo_id}] waits for the shield but runs nothing afterwards"

    # No IfCondition on the chain's target: a false one means it never starts, so
    # ProcessExited never fires and everything in on_exit is dropped (#405).
    assert shield.condition is None, (
        f"{filename} [{combo_id}] gates the cpu-shield action with a condition "
        "while other actions wait for its exit — when that condition is false "
        "the exit event never arrives and the launch starts nothing at all. "
        "Use gated=False + pin_enabled=... so the script no-ops with exit 0."
    )

    # Nothing that spawns or pins may sit beside the shield. Exempt by name: the
    # session dir opens first (#402), tracing is opt-in and unpinned, and the
    # sims' ``launch_setup`` output was expanded above. The robot launches'
    # ``_launch_setup`` (UR driver) is deliberately NOT exempt.
    top_level_ok = {"launch_setup", "_open_session", "_build_trace_action"}
    beside = []
    for entity in top:
        if entity is shield or isinstance(entity, (DeclareLaunchArgument, RegisterEventHandler)):
            continue
        if isinstance(entity, OpaqueFunction):
            name = getattr(entity._OpaqueFunction__function, "__name__", "?")
            if name not in top_level_ok:
                beside.append(name)
            continue
        if type(entity).__name__ in (
            "Node",
            "LifecycleNode",
            "IncludeLaunchDescription",
            "TimerAction",
            "ExecuteProcess",
        ):
            beside.append(type(entity).__name__)
    assert not beside, (
        f"{filename} [{combo_id}] starts {beside} beside the shield instead of "
        "after it. Declaration order is not completion order — see issue #405."
    )


def _shipped_switch(profile: str, filename: str, key: str) -> bool:
    path = os.path.join(
        get_package_share_directory("integrated_bringup"), "config", profile, filename
    )
    with open(path, encoding="utf-8") as handle:
        return yaml.safe_load(handle)["/**"]["ros__parameters"][key]


@pytest.mark.parametrize(("side", "profile"), [("right", "p2"), ("left", "p2_left")])
@pytest.mark.parametrize("enable_logging", ["", "true", "false"])
def test_robot_p2_enable_logging_reaches_both_processes(side, profile, enable_logging):
    """`enable_logging:=false` (field switch for the high-rate CSVs) must reach the
    controller and the hand driver, else the disk fills; empty keeps the side's YAML."""
    overrides = {"use_cpu_affinity": "false", "side": side}
    if enable_logging:
        overrides["enable_logging"] = enable_logging
    nodes, context = _nodes_by_name(overrides, "robot_p2.launch.py")
    controller = _override_values(nodes["integrated_rt_controller"], context)
    driver = _override_values(nodes["udp_hand_node"], context)
    if enable_logging:
        expected_cm = expected_hand = enable_logging == "true"
    else:
        expected_cm = _shipped_switch(profile, "_base.yaml", "enable_logging")
        expected_hand = _shipped_switch(profile, "udp_hand_node_p2.yaml", "enable_timing_log")
    assert controller.get("enable_logging") is expected_cm, controller
    assert driver.get("enable_timing_log") is expected_hand, driver


def test_robot_p2_empty_enable_logging_keeps_a_yaml_that_turned_it_off(monkeypatch):
    """Not visible from the shipped files (both true): a YAML set to false stays
    false under the default empty argument."""
    module = _load_launch_module("robot_p2.launch.py")
    real = module._load_hand_params

    def logging_off(pkg, *relpath):
        params = dict(real(pkg, *relpath))
        params["enable_logging"] = params["enable_timing_log"] = False
        return params

    monkeypatch.setattr(module, "_load_hand_params", logging_off)
    nodes, context = _nodes_by_name({"use_cpu_affinity": "false"}, "robot_p2.launch.py")
    controller = _override_values(nodes["integrated_rt_controller"], context)
    driver = _override_values(nodes["udp_hand_node"], context)
    assert controller.get("enable_logging") is False, controller
    assert driver.get("enable_timing_log") is False, driver


def _teleop_include(filename: str, overrides: dict[str, str]):
    description = _load_launch_module(filename).generate_launch_description()
    context = _seeded_context(description, overrides)
    includes = [
        e for e in _walk(description.entities, context) if isinstance(e, IncludeLaunchDescription)
    ]
    return includes, context


@pytest.mark.parametrize(
    ("filename", "profile", "group"),
    [(G1_LOCO_SIM, "g1_loco", "g1"), (B7_LOCO_SIM, "b7_loco", "b7")],
)
@pytest.mark.parametrize("teleop", ["virtual", "pad"])
def test_teleop_adds_the_teleop_launch_and_sim_recover(filename, profile, group, teleop):
    overrides = {"use_cpu_affinity": "false", "teleop": teleop}
    includes, context = _teleop_include(filename, overrides)
    assert len(includes) == 1, includes

    def resolve(value):
        return value if isinstance(value, str) else perform_substitutions(context, list(value))

    arguments = {resolve(k): resolve(v) for k, v in includes[0].launch_arguments}
    assert arguments["input"] == teleop
    assert arguments["joy_topic"] == f"/locomotion_controller/{group}/joy"
    assert arguments["params_file"].endswith(f"/config/{profile}/teleop_input.yaml")
    assert os.path.isfile(arguments["params_file"])
    nodes, context = _nodes_by_name(overrides, filename)
    assert _override_values(nodes["sim_recover"], context) == {"profile": profile, "group": group}


@pytest.mark.parametrize("filename", [G1_LOCO_SIM, B7_LOCO_SIM])
def test_no_teleop_by_default(filename):
    includes, _ = _teleop_include(filename, {"use_cpu_affinity": "false"})
    assert includes == []
    nodes, _ = _nodes_by_name({"use_cpu_affinity": "false"}, filename)
    assert "sim_recover" not in nodes


@pytest.mark.parametrize(
    ("overrides", "joy"),
    [
        ({}, False),  # auto without a teleop: twist, as before the argument existed
        ({"teleop": "virtual"}, True),  # auto with a teleop: joy
        ({"teleop": "pad", "command_input": "joy"}, True),
        ({"command_input": "joy"}, True),
        ({"command_input": "twist"}, False),
    ],
)
@pytest.mark.parametrize("filename", LOCO_SIMS)
def test_a_loco_sim_command_input_follows_the_teleop(filename, overrides, joy):
    nodes, context = _nodes_by_name({"use_cpu_affinity": "false", **overrides}, filename)
    sources = _node_parameter_sources(nodes["integrated_rt_controller"], context)
    has_joy = any(
        isinstance(s, str) and s.endswith("/sim_overlays/joy_command.yaml") for s in sources
    )
    assert has_joy is joy, sources


@pytest.mark.parametrize("filename", LOCO_SIMS)
def test_a_loco_sim_refuses_twist_with_a_teleop(filename):
    with pytest.raises(ValueError, match="command_input:=twist"):
        _nodes_by_name(
            {"use_cpu_affinity": "false", "teleop": "virtual", "command_input": "twist"},
            filename,
        )
