"""Opening a session is a launch-time action, not a build-time side effect (#402).

Both robot launches called ``create_session_dir`` / ``cleanup_old_sessions`` while
*building* the description, so merely building one (``--show-args``, a linter, the next
test file) pruned ``logging_data`` (measured: 14 seeded, 1 created, 5 deleted per call).

The description is replayed here in entity order, only command-line overrides seeded:
pre-seeding defaults (as ``test_launch_description_evaluates`` does) would hide that the
session prologue must sit *below* the argument declarations (it reads
``max_log_sessions``). The RT node prunes again with its own ``max_log_sessions``
parameter, so effective retention is ``min(launch, node)``: both ends are asserted.
"""

from __future__ import annotations

import contextlib
import importlib.util
import os
from typing import Any

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
)
from launch.utilities import perform_substitutions
from launch_ros.actions import LifecycleNode

from rtc_tools.launch.cm_rt_params import CM_RT_PARAM_FILENAME
from rtc_tools.utils.session_dir import is_session_dir_name, resolve_logging_root

# Every installed launch file, discovered: a hand-written list left one launch
# outside these tests. The controller_manager RT parameter file is the UR
# driver's, so only the launches that start that driver write it.
LAUNCH_FILES = sorted(
    name
    for name in os.listdir(
        os.path.join(get_package_share_directory("integrated_bringup"), "launch")
    )
    if name.endswith(".launch.py")
)
CM_RT_LAUNCH_FILES = [name for name in LAUNCH_FILES if name.startswith("robot_ur5e_")]

RT_CONTROLLER_EXECUTABLE = "integrated_rt_controller"


@pytest.fixture(autouse=True)
def isolated_logging_root(monkeypatch, tmp_path):
    """Point the session tree at ``tmp_path``, and assert it: these tests prune, and
    ``resolve_logging_root``'s cwd fallback would find the real workspace."""
    prefix = tmp_path / "install"
    prefix.mkdir()
    monkeypatch.setenv("COLCON_PREFIX_PATH", str(prefix))
    # ament_index reads AMENT_PREFIX_PATH, so the real share stays reachable.
    root = resolve_logging_root()
    assert root.startswith(str(tmp_path)), (
        f"logging root escaped the sandbox ({root}); these tests prune sessions"
    )
    os.makedirs(root, exist_ok=True)
    return root


_MODULE_CACHE: dict[str, Any] = {}


def _load(filename: str):
    """Load a launch file from the *installed* share, as ``ros2 launch`` does."""
    if filename not in _MODULE_CACHE:
        path = os.path.join(get_package_share_directory("integrated_bringup"), "launch", filename)
        spec = importlib.util.spec_from_file_location(f"_session_{filename}", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        _MODULE_CACHE[filename] = module
    return _MODULE_CACHE[filename]


def _seed_sessions(root: str, count: int) -> list[str]:
    """Create ``count`` session directories that sort before any real one."""
    names = [f"2601{index:02d}_1200" for index in range(count)]
    for name in names:
        os.makedirs(os.path.join(root, name), exist_ok=True)
    return names


def _sessions_in(root: str) -> list[str]:
    return sorted(name for name in os.listdir(root) if is_session_dir_name(name))


def _walk(entities, depth: int = 0):
    """Yield every entity: the RT node hides behind an ``OnProcessExit`` handler."""
    for entity in entities:
        yield entity
        if depth >= 8:
            continue
        sub: list = []
        with contextlib.suppress(Exception):  # not every action describes children
            sub += list(entity.describe_sub_entities())
        try:
            for _, conditional in entity.describe_conditional_sub_entities():
                sub += list(conditional)
        except Exception:  # noqa: BLE001
            pass
        yield from _walk(sub, depth + 1)


def _evaluate_in_order(
    description: LaunchDescription, overrides: dict[str, str] | None = None
) -> tuple[LaunchContext, list]:
    """Replay as the launch service does: what an ``OpaqueFunction`` returns is applied
    before the next sibling (how ``$RTC_SESSION_DIR`` reaches later entities)."""
    context = LaunchContext()
    context.launch_configurations.update(overrides or {})
    produced: list = []

    def apply(entity) -> None:
        if isinstance(
            entity, (DeclareLaunchArgument, SetLaunchConfiguration, SetEnvironmentVariable)
        ):
            entity.execute(context)
        elif isinstance(entity, OpaqueFunction):
            for returned in entity.execute(context) or []:
                produced.append(returned)
                apply(returned)
        elif isinstance(entity, RegisterEventHandler):
            # #405: the UR-driver OpaqueFunction (writes controller_manager_rt.yaml)
            # sits behind the shield's OnProcessExit; skipping it would make that
            # assertion vacuous. describe_sub_entities() returns [] here.
            for _, conditional in entity.describe_conditional_sub_entities():
                for sub in conditional:
                    apply(sub)

    for entity in description.entities:
        apply(entity)
    return context, produced


def _resolved_rt_controller_parameters(description, context, produced) -> dict:
    """The RT node's parameters as it would be started: ``_perform_substitutions`` writes
    them to YAML files, later ones winning. Robot launches build the node in the
    description, sim launches return it from ``launch_setup``: search both."""
    nodes = [
        entity
        for entity in _walk(list(description.entities) + list(produced))
        if isinstance(entity, LifecycleNode) and entity.node_executable == RT_CONTROLLER_EXECUTABLE
    ]
    assert len(nodes) == 1, (
        f"expected exactly one {RT_CONTROLLER_EXECUTABLE} node, found {len(nodes)}; "
        "the traversal or the launch structure changed"
    )
    node = nodes[0]
    node._perform_substitutions(context)

    expanded = getattr(node, "_Node__expanded_parameter_arguments", None)
    assert expanded, (
        "launch_ros no longer exposes _Node__expanded_parameter_arguments, so "
        "this test can no longer see the resolved parameters and must be rewired "
        "— it must not silently assert nothing"
    )

    merged: dict = {}
    for argument, is_file in expanded:
        if not is_file or not os.path.isfile(argument):
            continue
        with open(argument) as handle:
            merged.update(_flatten_ros_parameters(yaml.safe_load(handle) or {}))
    return merged


def _describe(filename: str, overrides: dict[str, str] | None = None):
    """(description, context, produced) of one evaluated launch file."""
    description = _load(filename).generate_launch_description()
    return description, *_evaluate_in_order(description, overrides)


def _flatten_ros_parameters(document: dict) -> dict:
    """Collect ``ros__parameters`` blocks from a parameter file, any node key."""
    collected: dict = {}
    for value in document.values():
        if isinstance(value, dict) and "ros__parameters" in value:
            collected.update(value["ros__parameters"] or {})
    return collected


@pytest.mark.parametrize("filename", LAUNCH_FILES)
def test_building_a_description_creates_and_deletes_nothing(filename, isolated_logging_root):
    """The #402 regression; 14 is what #397's evaluation sensor nearly truncated."""
    before = _seed_sessions(isolated_logging_root, 14)

    _load(filename).generate_launch_description()

    assert _sessions_in(isolated_logging_root) == sorted(before), (
        f"{filename} mutated the session tree while merely building its "
        "description; the session must be opened from a launch action"
    )


@pytest.mark.parametrize("filename", LAUNCH_FILES)
def test_the_session_path_reaches_every_consumer(filename, isolated_logging_root):
    """One session per run: ``$RTC_SESSION_DIR`` and (robot launches) the CM RT file agree;
    the node gets no ``log_dir`` (#933: it refuses to configure with one)."""
    description, context, produced = _describe(filename)

    sessions = _sessions_in(isolated_logging_root)
    assert len(sessions) == 1, f"expected one session per run, got {sessions}"
    session_dir = os.path.join(isolated_logging_root, sessions[0])

    assert context.environment["RTC_SESSION_DIR"] == session_dir
    assert context.environment["RTC_RUN_ID"].isdigit()

    parameters = _resolved_rt_controller_parameters(description, context, produced)
    assert "log_dir" not in parameters, (
        "the RT node refuses to configure with a log_dir; it logs into $RTC_SESSION_DIR"
    )

    if filename in CM_RT_LAUNCH_FILES:
        # _launch_setup reads the session path from the context since #402.
        assert os.path.isfile(os.path.join(session_dir, CM_RT_PARAM_FILENAME)), (
            "the controller_manager RT parameter file left this run's session"
        )


@pytest.mark.parametrize("filename", LAUNCH_FILES)
def test_the_trace_output_stays_inside_the_session(filename, isolated_logging_root):
    """The fourth consumer, which only exists when tracing is on."""
    pytest.importorskip(
        "tracetools_launch.action",
        reason="ros2_tracing is not installed; make_trace_action declines and "
        "there is no Trace action whose base_path could be checked",
    )
    _, context, produced = _describe(filename, {"enable_tracing": "true"})

    session_dir = os.path.join(isolated_logging_root, _sessions_in(isolated_logging_root)[0])
    traces = [action for action in produced if type(action).__name__ == "Trace"]
    assert traces, f"{filename} produced no Trace action with enable_tracing:=true"
    for trace in traces:
        # Trace normalises base_path to substitutions; resolve as launch does.
        assert perform_substitutions(context, trace.base_path) == os.path.join(
            session_dir, "tracing"
        )


@pytest.mark.parametrize("filename", LAUNCH_FILES)
def test_retention_default_comes_from_the_node_yaml(filename, isolated_logging_root):
    """Launch default == the node YAML's value, else retention is ``min()`` again. It
    stays green without the node override (both 10): the next test pins the wiring."""
    description, context, produced = _describe(filename)

    declared = context.launch_configurations["max_log_sessions"]
    parameters = _resolved_rt_controller_parameters(description, context, produced)
    assert parameters["max_log_sessions"] == int(declared)


@pytest.mark.parametrize("filename", LAUNCH_FILES)
def test_an_override_moves_both_the_launch_and_the_node(filename, isolated_logging_root):
    """``max_log_sessions:=3`` prunes to 3 *and* reaches the node (before #402 the robot
    launches ignored it, the sim ones honoured their own side only)."""
    _seed_sessions(isolated_logging_root, 6)
    description, context, produced = _describe(filename, {"max_log_sessions": "3"})

    assert len(_sessions_in(isolated_logging_root)) == 3, "the launch ignored the override"

    parameters = _resolved_rt_controller_parameters(description, context, produced)
    assert parameters["max_log_sessions"] == 3, (
        "the node would prune with its YAML value instead, restoring min()"
    )
