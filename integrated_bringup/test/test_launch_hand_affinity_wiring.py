"""The robot launches forward hand ``use_cpu_affinity`` and the tier slots to udp_hand_node.

The hand process pins its own threads, so the launch switch reaches it only as a
node parameter: forget the forward and everything launches while
``use_cpu_affinity:=false`` quietly keeps pinning (the silent drift of #344).

AST checks, as in ``test_launch_shield_wiring``: what drifts is which arguments a
launch file passes. ``test_launch_description_evaluates`` evaluates the launches (#397).
"""

from __future__ import annotations

import ast
import os
import re
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory

# Only the robot launches own the hand driver process.
HAND_LAUNCH_FILES = [
    "robot_ur5e_p1a.launch.py",
    "robot_ur5e_p1b.launch.py",
    "robot_p2.launch.py",
]

SIM_LAUNCH_FILES = [
    "sim_ur5e_p1a.launch.py",
    "sim_ur5e_p1b.launch.py",
    "sim_iiwa7_leap.launch.py",
    "sim_g1_p1b.launch.py",
    "sim_g1_loco.launch.py",
    "sim_b7_loco.launch.py",
    "sim_p2.launch.py",
]


_REPO_ROOT = Path(__file__).resolve().parents[2]
_UDP_HAND_NODE_HPP = (
    _REPO_ROOT / "udp_hand_driver" / "include" / "udp_hand_driver" / "udp_hand_node.hpp"
)


def _aux_thread_name() -> str:
    """The aux-lane thread name as C++ spells it (``kHandAuxIoConfig.name``).

    The launch files hand the same literal to pin_dds_threads_to_slot; hand_aux_io is
    package-local (outside the RTC_OWNED_THREAD_NAMES mirror), so only this test couples
    them: a one-sided rename drags the aux lane onto the hand_driver core (#345).
    """
    text = _UDP_HAND_NODE_HPP.read_text()
    block = re.search(r"kHandAuxIoConfig\s*\{(.*?)\}", text, re.DOTALL)
    assert block, f"kHandAuxIoConfig not found in {_UDP_HAND_NODE_HPP}"
    name = re.search(r'\.name\s*=\s*"([^"]+)"', block.group(1))
    assert name, f"kHandAuxIoConfig has no .name initializer: {block.group(1)!r}"
    return name.group(1)


def _source(filename: str) -> str:
    path = os.path.join(get_package_share_directory("integrated_bringup"), "launch", filename)
    with open(path) as handle:
        return handle.read()


def _hand_node_call(source: str) -> ast.Call | None:
    """The ``LifecycleNode(...)``/``Node(...)`` call whose executable is udp_hand_node."""
    for node in ast.walk(ast.parse(source)):
        if not isinstance(node, ast.Call):
            continue
        for kw in node.keywords:
            if (
                kw.arg == "executable"
                and isinstance(kw.value, ast.Constant)
                and kw.value.value == "udp_hand_node"
            ):
                return node
    return None


def _parameter_dicts(call: ast.Call):
    """Every dict literal inside the call's ``parameters=[...]``."""
    for kw in call.keywords:
        if kw.arg == "parameters":
            yield from (e for e in ast.walk(kw.value) if isinstance(e, ast.Dict))


def _parameter_keys(call: ast.Call) -> set[str]:
    return {
        key.value
        for element in _parameter_dicts(call)
        for key in element.keys
        if isinstance(key, ast.Constant) and isinstance(key.value, str)
    }


@pytest.mark.parametrize("filename", HAND_LAUNCH_FILES)
def test_robot_launch_declares_a_hand_node(filename: str) -> None:
    assert _hand_node_call(_source(filename)) is not None, (
        f"{filename} no longer launches udp_hand_node — the affinity forwarding "
        "tests below would pass vacuously"
    )


@pytest.mark.parametrize("filename", HAND_LAUNCH_FILES)
def test_hand_node_receives_use_cpu_affinity(filename: str) -> None:
    call = _hand_node_call(_source(filename))
    assert call is not None
    assert "use_cpu_affinity" in _parameter_keys(call), (
        f"{filename} does not forward use_cpu_affinity to udp_hand_node; the "
        "process would keep pinning its own threads with the switch off"
    )


def _parameter_expr(call: ast.Call, key: str) -> ast.expr | None:
    """The value expression bound to ``key`` inside the call's ``parameters=[...]``."""
    for element in _parameter_dicts(call):
        for dict_key, dict_value in zip(element.keys, element.values, strict=True):
            if isinstance(dict_key, ast.Constant) and dict_key.value == key:
                return dict_value
    return None


@pytest.mark.parametrize("filename", HAND_LAUNCH_FILES)
def test_use_cpu_affinity_is_forwarded_as_a_bool(filename: str) -> None:
    """An unqualified LaunchConfiguration reaches the node as a *string*, which clashes
    with its bool declaration and fails the transition. Asserted on the AST: a source-text
    search matched the ``value_type=bool`` in a comment and passed without the conversion.
    """
    call = _hand_node_call(_source(filename))
    assert call is not None
    value = _parameter_expr(call, "use_cpu_affinity")
    assert isinstance(value, ast.Call), (
        f"{filename}: use_cpu_affinity is not wrapped in ParameterValue(...)"
    )
    assert isinstance(value.func, ast.Name) and value.func.id == "ParameterValue"
    value_types = [
        kw.value.id
        for kw in value.keywords
        if kw.arg == "value_type" and isinstance(kw.value, ast.Name)
    ]
    assert value_types == ["bool"], (
        f"{filename} forwards use_cpu_affinity without value_type=bool "
        f"(found {value_types or 'nothing'}); the node would receive a string"
    )


# A robot hand yaml's `hand_cpu_slot` would override the node's tier default and move
# hand_comm (SCHED_FIFO) off the slot the DDS co-pin aims at. So the launches pass both
# slots from the Python tier mirror, *after* the YAML file: value and order are asserted.

_SLOT_GETTERS = {"hand_cpu_slot": "get_hand_driver_core", "aux_cpu_slot": "get_os_slot"}


def _parameters_list(call: ast.Call) -> list[ast.expr]:
    for kw in call.keywords:
        if kw.arg == "parameters":
            assert isinstance(kw.value, ast.List), "parameters= is not a list literal"
            return kw.value.elts
    return []


def _callee_name(value: ast.expr) -> str | None:
    """``f(...)`` -> ``f``; ``mod.f(...)`` -> ``f``; anything else -> None."""
    if not isinstance(value, ast.Call):
        return None
    if isinstance(value.func, ast.Name):
        return value.func.id
    if isinstance(value.func, ast.Attribute):
        return value.func.attr
    return None


def _slot_source_name(value: ast.expr, tree: ast.Module) -> str | None:
    """The getter a slot value traces back to: a direct call, or a Name bound to one."""
    if (name := _callee_name(value)) is not None:
        return name
    if isinstance(value, ast.Name):
        for node in ast.walk(tree):
            if (
                isinstance(node, ast.Assign)
                and len(node.targets) == 1
                and isinstance(node.targets[0], ast.Name)
                and node.targets[0].id == value.id
            ):
                return _callee_name(node.value)
    return None


@pytest.mark.parametrize("filename", HAND_LAUNCH_FILES)
@pytest.mark.parametrize(("key", "getter"), sorted(_SLOT_GETTERS.items()))
def test_hand_slots_are_passed_from_the_tier_table(filename: str, key: str, getter: str) -> None:
    source = _source(filename)
    call = _hand_node_call(source)
    assert call is not None
    value = _parameter_expr(call, key)
    assert value is not None, (
        f"{filename} does not pass {key} to udp_hand_node; a value in the hand yaml "
        "would move the lane off the tier slot under the robot launch"
    )
    assert _slot_source_name(value, ast.parse(source)) == getter, (
        f"{filename}: {key} is not {getter}(...) (got {ast.dump(value)}); a literal or a "
        "different source can drift from the tier table the DDS co-pin uses"
    )


@pytest.mark.parametrize("filename", HAND_LAUNCH_FILES)
def test_hand_slots_come_after_the_yaml_file(filename: str) -> None:
    """Later entries win in launch_ros ``parameters=[...]``; before the YAML they lose."""
    call = _hand_node_call(_source(filename))
    assert call is not None
    elements = _parameters_list(call)
    yaml_positions = [i for i, e in enumerate(elements) if not isinstance(e, ast.Dict)]
    assert yaml_positions, f"{filename}: no YAML file entry in the hand node's parameters"
    for key in _SLOT_GETTERS:
        slot_positions = [
            i
            for i, e in enumerate(elements)
            if isinstance(e, ast.Dict)
            and any(isinstance(k, ast.Constant) and k.value == key for k in e.keys)
        ]
        assert slot_positions, f"{filename}: {key} not in the hand node's parameters"
        assert min(slot_positions) > max(yaml_positions), (
            f"{filename}: {key} dict precedes the YAML file, so the YAML would override it"
        )


@pytest.mark.parametrize("filename", SIM_LAUNCH_FILES)
def test_sim_launches_have_no_hand_driver_process(filename: str) -> None:
    assert _hand_node_call(_source(filename)) is None


def _hand_pin_call(source: str) -> ast.Call | None:
    """The pinning call labelled with the hand node (a DDS co-pin, #345)."""
    for node in ast.walk(ast.parse(source)):
        if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Name):
            continue
        if not node.func.id.startswith("pin_"):
            continue
        if (
            node.args
            and isinstance(node.args[0], ast.Constant)
            and node.args[0].value == "udp_hand_node"
        ):
            return node
    return None


@pytest.mark.parametrize("filename", HAND_LAUNCH_FILES)
def test_hand_pin_uses_the_dds_helper(filename: str) -> None:
    """An all-thread pin would put the aux lane on the hand_driver core; the launch
    only has to place the DDS threads rclcpp::init() creates before the node exists."""
    call = _hand_pin_call(_source(filename))
    assert call is not None, f"{filename} no longer pins udp_hand_node at all"
    assert isinstance(call.func, ast.Name)
    assert call.func.id == "pin_dds_threads_to_slot", (
        f"{filename} pins the hand process with {call.func.id}; an all-thread "
        "sweep would drag hand_aux_io back onto the hand_driver core"
    )


@pytest.mark.parametrize("filename", HAND_LAUNCH_FILES)
def test_hand_pin_protects_the_aux_thread(filename: str) -> None:
    """The aux lane (SCHED_OTHER, not in thread_config.hpp) passes both default filters
    of the helper, so it must be named. Read from C++, not spelled here: the
    cross-language drift lock (#353)."""
    call = _hand_pin_call(_source(filename))
    assert call is not None
    protected: set[str] = set()
    for kw in call.keywords:
        if kw.arg != "extra_protected_names":
            continue
        for element in ast.walk(kw.value):
            if isinstance(element, ast.Constant) and isinstance(element.value, str):
                protected.add(element.value)
    aux_name = _aux_thread_name()
    assert aux_name in protected, (
        f"{filename} does not protect {aux_name} (kHandAuxIoConfig.name) from the "
        f"DDS sweep (found {protected or 'none'})"
    )


@pytest.mark.parametrize("filename", HAND_LAUNCH_FILES)
def test_no_launch_requests_an_all_thread_sweep(filename: str) -> None:
    """Belt-and-suspenders against the flag returning under any caller."""
    source = _source(filename)
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, ast.Call):
            for kw in node.keywords:
                assert kw.arg != "all_threads", f"{filename} still requests an all-thread sweep"
