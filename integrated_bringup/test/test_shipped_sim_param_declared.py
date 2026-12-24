"""Every shipped ``mujoco_simulator.yaml`` key must be one the node DECLARES.

An undeclared key fails silently: the node keeps the compiled default (p1b's
``contact_wrench.reference_frame: "site"`` ran as ``"body"``, every fingertip wrench
rotated 90 degrees, because ``DeclareGroupParams`` lacked it). The C++ is read as
text (no export without a ROS node, MuJoCo and DDS), so comments are stripped and
canary keys make a broken regex fail loudly instead of passing vacuously.
"""

from __future__ import annotations

import os
import re

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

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

# Checked blocks: nested in YAML, flat dotted names in declare_parameter.
GROUP_BLOCKS = ["contact_wrench", "imu_noise"]
TOPLEVEL_BLOCKS = ["object_state", "object_pool"]

# Nodes a sim overlay is layered onto; a section under any other name is silently dropped
# (and would be skipped below as "controller-only").
OVERLAY_NODES = {"mujoco_simulator", "integrated_rt_controller"}

# Long-shipped keys: their absence means the scanner broke, not a regression.
SCANNER_CANARIES = {
    "contact_wrench.enabled",
    "contact_wrench.topic_prefix",
    "object_pool.enabled",
    "model_path",
}


def _node_source() -> str:
    """``mujoco_simulator_node.cpp`` (from the repo, not the install tree), comments stripped."""
    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.dirname(os.path.dirname(here))
    path = os.path.join(repo, "rtc_mujoco_sim", "src", "mujoco_simulator_node.cpp")
    with open(path) as handle:
        text = handle.read()
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.DOTALL)
    return "\n".join(re.sub(r"//.*$", "", line) for line in text.splitlines())


def _declared_keys() -> set[str]:
    """Names in ``declare_parameter("...")``; for ``prefix + "<name>"`` the suffix,
    which is what a YAML key contributes."""
    return set(re.findall(r'declare_parameter\(\s*(?:prefix\s*\+\s*)?"([^"]+)"', _node_source()))


@pytest.fixture(scope="module")
def declared() -> set[str]:
    keys = _declared_keys()
    missing = SCANNER_CANARIES - keys
    assert not missing, (
        "declare_parameter scan found neither of "
        f"{sorted(missing)} — the scanner is broken, not the config. "
        f"Found {len(keys)} keys."
    )
    return keys


def _config_path(profile: str, name: str) -> str:
    return os.path.join(get_package_share_directory("integrated_bringup"), "config", profile, name)


def _params(profile: str) -> dict:
    with open(_config_path(profile, "mujoco_simulator.yaml")) as handle:
        return yaml.safe_load(handle)["mujoco_simulator"]["ros__parameters"]


@pytest.mark.parametrize("profile", PROFILES)
def test_group_block_keys_are_declared(profile: str, declared: set[str]) -> None:
    response = _params(profile).get("robot_response", {})
    checked = 0
    for group in response.get("groups", []):
        for block in GROUP_BLOCKS:
            # Flattened: imu_noise nests a level deeper (gyro.white_sigma).
            for key in _flatten(response.get(group, {}).get(block, {})):
                name = f"{block}.{key}"
                assert name in declared, (
                    f"{profile}/{group}: '{name}' is in the shipped YAML but "
                    "mujoco_simulator_node never declares it — the value is "
                    "silently ignored and the compiled default is used instead"
                )
                checked += 1
    if profile == "ur5e_p1b":
        # The reason this test exists: an emptied contact_wrench block loses the coverage.
        assert checked, f"{profile}: no group block keys checked — test is vacuous"


@pytest.mark.parametrize("profile", PROFILES)
def test_toplevel_block_keys_are_declared(profile: str, declared: set[str]) -> None:
    params = _params(profile)
    for block in TOPLEVEL_BLOCKS:
        for key in params.get(block, {}):
            name = f"{block}.{key}"
            assert name in declared, (
                f"{profile}: '{name}' is in the shipped YAML but "
                "mujoco_simulator_node never declares it — the value is "
                "silently ignored and the compiled default is used instead"
            )


LOCO_PROFILES = ["g1_loco", "b7_loco"]


def _imu_noise_blocks(profile: str) -> list[dict]:
    response = _params(profile).get("robot_response", {})
    return [
        response[group]["imu_noise"]
        for group in response.get("groups", [])
        if "imu_noise" in response.get(group, {})
    ]


def test_loco_profiles_share_one_imu_noise_block() -> None:
    """One simulation test condition for both: a value edited in one file only would
    silently compare the robots under different conditions."""
    blocks = {profile: _imu_noise_blocks(profile) for profile in LOCO_PROFILES}
    for profile, found in blocks.items():
        assert len(found) == 1, (
            f"{profile}: expected one robot group with imu_noise, got {len(found)}"
        )
        assert isinstance(found[0].get("enabled"), bool), (
            f"{profile}: imu_noise.enabled is no bool"
        )
    first, second = (blocks[p][0] for p in LOCO_PROFILES)
    assert first == second, (
        f"imu_noise differs: {LOCO_PROFILES[0]} {first} vs {LOCO_PROFILES[1]} {second}"
    )
    # The block test above checks spelling; here, that no leaf was left out.
    assert sorted(_flatten(first)) == sorted(
        [
            "enabled",
            "seed",
            "gyro.white_sigma",
            "gyro.bias_sigma",
            "gyro.bias_walk_sigma",
            "accel.white_sigma",
            "accel.bias_sigma",
            "accel.bias_walk_sigma",
        ]
    )


def test_loco_profiles_export_the_imu_tick_mean() -> None:
    """A shared test condition like imu_noise, but a group-level scalar the block scan
    does not see."""
    assert "imu_rate_export" in _declared_keys()
    for profile in LOCO_PROFILES:
        response = _params(profile).get("robot_response", {})
        modes = [
            response[group]["imu_rate_export"]
            for group in response.get("groups", [])
            if "imu_rate_export" in response.get(group, {})
        ]
        assert modes == ["tick_mean"], f"{profile}: imu_rate_export {modes}"


def _overlay_paths(profile: str) -> list[str]:
    directory = _config_path(profile, "sim_overlays")
    if not os.path.isdir(directory):
        return []
    return sorted(
        os.path.join(directory, name) for name in os.listdir(directory) if name.endswith(".yaml")
    )


def _flatten(block: dict, prefix: str = "") -> list[str]:
    names: list[str] = []
    for key, value in block.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            names.extend(_flatten(value, name + "."))
        else:
            names.append(name)
    return names


@pytest.mark.parametrize("profile", PROFILES)
def test_sim_overlay_keys_are_declared(profile: str, declared: set[str]) -> None:
    """Overlays are shipped config too: every key is checked. Group keys
    (``robot_response.<group>.<key>``) are compared by suffix, as declared."""
    paths = _overlay_paths(profile)
    if profile == "ur5e_p1b":
        # This profile ships overlays: an empty list means the directory moved.
        assert paths, f"{profile}: no sim_overlays/*.yaml found — test is vacuous"
    for path in paths:
        with open(path) as handle:
            sections = yaml.safe_load(handle)
        unknown = set(sections) - OVERLAY_NODES
        assert not unknown, (
            f"{os.path.basename(path)}: section(s) {sorted(unknown)} name no node the "
            f"overlay is layered onto ({sorted(OVERLAY_NODES)}) — silently ignored"
        )
        section = sections.get("mujoco_simulator")
        if section is None:
            # Controller-only overlay (none ships since #821); its keys are
            # test_catch_lead_overlays.py's leaf rule's job.
            continue
        params = section["ros__parameters"]
        for name in _flatten(params):
            parts = name.split(".")
            grouped = parts[0] in ("robot_response", "fake_response") and len(parts) > 2
            key = ".".join(parts[2:]) if grouped else name
            assert key in declared, (
                f"{os.path.basename(path)}: '{name}' is in a shipped sim overlay but "
                "mujoco_simulator_node never declares it — the overlay's value is "
                "silently ignored"
            )


def test_p1b_fingertip_wrench_frame_is_the_bracket_frame() -> None:
    """Separate from the declare check: a value flipped back to ``"body"`` is honoured
    and wrong (the same 90-degree force rotation, with no error)."""
    p1b = _params("ur5e_p1b")["robot_response"]["p1b"]
    block = p1b.get("contact_wrench", {})
    assert isinstance(block.get("enabled"), bool), "p1b contact_wrench.enabled is no bool"
    # A correctness contract, not a tuning value.
    assert block.get("reference_frame") == "site", (
        "p1b fingertip wrenches must be published in the ft-site frame: the "
        "URDF fingertip frames consumers apply R_link(q) for are the "
        "l_*_tip_bracket links, which are rotated relative to the "
        "l_*_tip_link bodies the sites hang under"
    )
    # Resolves sensor -> site; the defaults don't match this MJCF, so a dropped
    # override silently unresolves every sensor.
    assert block.get("sensor_name_suffixes") == ["_contact"]
    assert block.get("reference_site_suffixes") == ["_bracket"]
