"""Shipped ``robot_response.<group>.initial_qpos``: size, type, and keyframe agreement.

Structural lane (PyYAML, the commit gate): one float per ``command_joint_names`` entry. A wrong
length or an integer literal aborts the simulator while the node is constructed, and the YAML
parse gate in ``verify-changes.sh`` checks neither.

Keyframe lane (``mujoco``): ``initial_qpos`` duplicates the MJCF's first keyframe and the YAML
wins, so an unmirrored keyframe edit would silently do nothing. Only ``robot_descriptions``
scenes (#952); a scene without keyframe is skipped. Values compare by joint name — the LEAP
hand's qpos order (8, 7, 9, 10, 12, 11, ...) differs from ``command_joint_names``.

The keyframe lane runs only by hand: colcon's /usr/bin/python3 has no ``mujoco`` and there is
no build/test CI. After touching either copy of a pose::

    .venv/bin/python -m pytest \
        src/rtc-framework/integrated_bringup/test/test_shipped_initial_qpos.py
"""

from __future__ import annotations

import os

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from robot_descriptions_scenes import is_scene_case, not_a_case_reason, scene_file

PROFILES = [
    "ur5e_p1a",
    "ur5e_p1b",
    "iiwa7_leap",
    "g1_p1b",
    "g1_loco",
    "b7_loco",
    "p2",
    "p2_left",
]


def _config_path(profile: str) -> str:
    share = get_package_share_directory("integrated_bringup")
    return os.path.join(share, "config", profile, "mujoco_simulator.yaml")


def _sim_params(profile: str) -> dict:
    with open(_config_path(profile)) as handle:
        return yaml.safe_load(handle)["mujoco_simulator"]["ros__parameters"]


def _robot_response(profile: str) -> dict:
    return _sim_params(profile)["robot_response"]


def _model_path(profile: str) -> str:
    return str(_sim_params(profile)["model_path"])


# Structural lane (PyYAML only).


@pytest.mark.parametrize("profile", PROFILES)
def test_initial_qpos_length_matches_command_joints(profile: str) -> None:
    response = _robot_response(profile)
    checked = 0
    for group in response["groups"]:
        block = response[group]
        if "initial_qpos" not in block:
            continue
        names = block.get("command_joint_names") or block.get("joint_names")
        assert names, f"{profile}/{group}: no command_joint_names to size against"
        assert len(block["initial_qpos"]) == len(names), (
            f"{profile}/{group}: initial_qpos has {len(block['initial_qpos'])} entries "
            f"but the group has {len(names)} command joints — Initialize would fail"
        )
        checked += 1
    assert checked, f"{profile}: no initial_qpos found — this test would be vacuous"


@pytest.mark.parametrize("profile", PROFILES)
def test_initial_qpos_entries_are_floats(profile: str) -> None:
    response = _robot_response(profile)
    for group in response["groups"]:
        block = response[group]
        for i, value in enumerate(block.get("initial_qpos", [])):
            # bool first: a subclass of int, otherwise a confusing "not a float".
            assert not isinstance(value, bool) and isinstance(value, float), (
                f"{profile}/{group}: initial_qpos[{i}] is {value!r} ({type(value).__name__}). "
                "A ROS 2 params sequence takes its type from its entries, so one integer "
                "literal makes the whole array an integer array and the node throws at "
                "construction. Write 0.0, not 0."
            )


# Keyframe agreement lane (needs mujoco).


def test_the_keyframe_lane_has_cases() -> None:
    # Without this a rule that matched nothing would leave the lane vacuous.
    cases = {p for p in PROFILES if is_scene_case(_model_path(p))}
    # g1_loco left the lane with its model (hand_description, #1244).
    assert cases >= {"ur5e_p1a", "iiwa7_leap"}


@pytest.mark.parametrize("profile", PROFILES)
def test_initial_qpos_matches_mjcf_keyframe(profile: str) -> None:
    model_path = _model_path(profile)
    if not is_scene_case(model_path):
        pytest.skip(not_a_case_reason(model_path))
    mujoco = pytest.importorskip(
        "mujoco",
        reason=(
            "mujoco absent — this lane is manual-only: local colcon runs pytest under "
            "/usr/bin/python3, and CI's python-test job does not build this package. "
            "Run: .venv/bin/python -m pytest <this file>"
        ),
    )

    response = _robot_response(profile)
    path = scene_file(model_path)

    model = mujoco.MjModel.from_xml_path(path)
    if model.nkey == 0:
        # Nothing to agree with: the profile's initial_qpos is its only home pose.
        pytest.skip(f"{profile}: scene has no keyframe")

    for group in response["groups"]:
        block = response[group]
        if "initial_qpos" not in block:
            continue
        names = block.get("command_joint_names") or block.get("joint_names")
        for i, joint in enumerate(names):
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, str(joint))
            assert jid >= 0, f"{profile}/{group}: joint {joint!r} not in {path}"
            expected = float(model.key_qpos[0][model.jnt_qposadr[jid]])
            assert block["initial_qpos"][i] == pytest.approx(expected, abs=1e-4), (
                f"{profile}/{group}: initial_qpos[{i}] (joint {joint!r}) is "
                f"{block['initial_qpos'][i]} but the MJCF keyframe says {expected}. "
                "The YAML wins at runtime, so this drift would make the keyframe edit "
                "silently ineffective — mirror it here or drop the YAML key."
            )
