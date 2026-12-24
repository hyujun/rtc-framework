"""Every bringup launch uses the shared shield wiring (#344).

The cset-aware probe (#151), the sudo diagnostic (#233) and adopt-before-activate each landed in
``robot_ur5e_p1b`` alone, because nothing asserted the other launches were wired.
``rtc_tools/test/test_cpu_shield_actions.py`` tests the helpers; this asserts the launches call
them (AST: what drifted was which helper a file called). ``test_launch_description_evaluates``
is the behavioural complement (#397).
"""

from __future__ import annotations

import ast
import os

import pytest
from ament_index_python.packages import get_package_share_directory

# Every launch of integrated_rt_controller under a possible shield (--sim shields the same
# CM-spanning range as --robot).
LAUNCH_FILES = [
    "robot_ur5e_p1a.launch.py",
    "robot_ur5e_p1b.launch.py",
    "robot_p2.launch.py",
    "sim_ur5e_p1a.launch.py",
    "sim_ur5e_p1b.launch.py",
    "sim_iiwa7_leap.launch.py",
    "sim_g1_p1b.launch.py",
    "sim_g1_loco.launch.py",
    "sim_b7_loco.launch.py",
    "sim_p2.launch.py",
]


def _source(filename: str) -> str:
    path = os.path.join(get_package_share_directory("integrated_bringup"), "launch", filename)
    with open(path) as handle:
        return handle.read()


def _called_functions(source: str) -> set[str]:
    """Names of every function called, including ``a.b()`` as ``b``."""
    tree = ast.parse(source)
    names = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            func = node.func
            if isinstance(func, ast.Attribute):
                names.add(func.attr)
            elif isinstance(func, ast.Name):
                names.add(func.id)
    return names


@pytest.mark.parametrize("filename", LAUNCH_FILES)
def test_uses_shared_shield_probe(filename):
    """No hand-rolled probe: a cset shield writes nothing to /sys/devices/system/cpu/isolated, so
    an isolcpus-only check re-runs `on` every launch (#151).
    """
    source = _source(filename)
    assert "enable_cpu_shield" in _called_functions(source)
    # The give-away that a local copy came back.
    assert "/sys/devices/system/cpu/isolated" not in source


@pytest.mark.parametrize("filename", LAUNCH_FILES)
def test_shield_probe_receives_the_mpc_profile(filename):
    """The shield is built for the profile the launch runs (#350); omitting ``layout_profile`` is
    silent (the helper defaults to reserving the MPC cores).
    """
    tree = ast.parse(_source(filename))
    called = _called_functions(_source(filename))
    # Sims also take the profile by name (`layout_profile:=`); robot launches only enable_mpc.
    resolver = "resolve_layout_profile" if filename.startswith("sim_") else "mpc_layout_profile"
    assert resolver in called, (
        f"{filename}: the profile must come from cpu_shield.{resolver} — deriving "
        "it locally is how the shield and the controller gate drift apart"
    )
    if filename.startswith("robot_"):
        assert "resolve_layout_profile" not in called, (
            f"{filename}: robot launches do not take a profile by name until the "
            "control-PC soak decides the worker layout"
        )
    else:
        assert "layout_profile_argument" in called, (
            f"{filename}: declare layout_profile with cpu_shield.layout_profile_argument "
            "so the help text follows the manifest"
        )
    calls = [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr == "enable_cpu_shield"
    ]
    assert calls, "no enable_cpu_shield call found"
    for call in calls:
        assert "layout_profile" in {kw.arg for kw in call.keywords}, (
            f"{filename}: enable_cpu_shield must be passed layout_profile, otherwise the "
            "shield keeps reserving the MPC cores regardless of the launch argument"
        )
    # A shrunk shield the controller does not hear of puts mpc_main on an unshielded core.
    assert "rt_layout_profile" in _source(filename), (
        f"{filename}: the resolved profile must reach the controller as the "
        "rt_layout_profile parameter, not only the cset shield"
    )


@pytest.mark.parametrize("filename", LAUNCH_FILES)
def test_activate_is_gated_on_shield_adopt(filename):
    """RT threads spawn in on_activate and inherit the shielded cpuset only if adopted first;
    activating directly left the controller unpinned and off SCHED_FIFO (#151, #344).
    """
    source = _source(filename)
    assert "shield_adopt_then_activate" in _called_functions(source)
    # The pre-#344 bare ACTIVATE handler; its absence makes the assertion above load-bearing.
    assert "rt_auto_activate" not in source


@pytest.mark.parametrize("filename", LAUNCH_FILES)
def test_imports_the_shared_module(filename):
    """The call must resolve to rtc_tools.launch.cpu_shield, not a local shim."""
    tree = ast.parse(_source(filename))
    imported = any(
        isinstance(node, ast.ImportFrom)
        and node.module == "rtc_tools.launch"
        and any(alias.name == "cpu_shield" for alias in node.names)
        for node in ast.walk(tree)
    )
    assert imported, "expected `from rtc_tools.launch import cpu_shield`"


@pytest.mark.parametrize("filename", LAUNCH_FILES)
def test_no_direct_adopt_call(filename):
    """A direct ``adopt_process_into_shield`` drops the ordering and fail-closed exit-code check
    that live in shield_adopt_then_activate.
    """
    assert "adopt_process_into_shield" not in _called_functions(_source(filename))
