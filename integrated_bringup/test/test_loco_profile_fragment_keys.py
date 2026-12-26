"""The locomotion profiles' controller fragments carry the same keys.

b7_loco's model lives outside the repo, so no test configures it: a key g1_loco gained and
b7_loco did not would surface only at configure on a machine with the model. A one-sided key
must be listed in ``ONLY_IN`` with its reason; name-keyed maps (joints, device groups) must
name the profile's own roster.
"""

from __future__ import annotations

import os

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

SHARE = get_package_share_directory("integrated_bringup")
PROFILES = ("g1_loco", "b7_loco")
CONTROLLER = "locomotion_controller"

# Maps keyed by a joint name: every one must name exactly the body roster.
BODY_JOINT_MAPS = (
    "mpc.kinodynamic.state_weights.joints",
    "mpc.kinodynamic.state_weights.joint_velocities",
    "mpc.kinodynamic.terminal_weights.joints",
    "mpc.kinodynamic.terminal_weights.joint_velocities",
    "mpc.kinodynamic.input_weights.joint_accelerations",
)
# Keyed by every actuated joint (body, then the hands) and by device group.
ALL_JOINT_MAP = "reference.q_default"
GROUP_MAP = "topics"
NAME_KEYED = (*BODY_JOINT_MAPS, ALL_JOINT_MAP, GROUP_MAP)

# Key subtrees one profile ships and the other does not, with the reason. A
# prefix covers everything under it.
ONLY_IN: dict[str, dict[str, str]] = {
    "g1_loco": {
        "estimator.inekf": "the base estimator is configured per robot (IMU frame, noise); "
        "b7_loco runs on the simulator's base lane until its own is fitted",
        "whole_body_qp.constraints.friction_cone.zero_torsion_equality": "optional (absent = "
        "the inequality pair); b7_loco's whole-body QP is an earlier set, not retuned yet",
        # #1300 A: measured on g1_loco only; absent = hard six-axis contact rows and
        # the one-tick joint box, which b7_loco keeps until it is measured
        "whole_body_qp.constraints.contact.soft_axes": "optional (absent = hard rows); "
        "soft roll / pitch contact rows were evaluated on g1_loco only (#1300)",
        "whole_body_qp.tasks.contact_soft": "the cost the soft contact rows move to; "
        "set with constraints.contact.soft_axes (g1_loco only, #1300)",
        "whole_body_qp.constraints.joint_limit.viability_acceleration": "optional (absent = "
        "the one-tick joint box); evaluated on g1_loco only (#1300)",
        "mpc.kinodynamic.constraints.self_collision.groups.arm_torso": "b7's capsule spec "
        "has the foot and knee groups only; no arm shapes are fitted for it (#1312)",
        "mpc.kinodynamic.constraints.self_collision.groups.arm_leg": "as arm_torso (#1312)",
        "mpc.kinodynamic.constraints.self_collision.groups.leg_leg": "b7's capsule spec has "
        "no thigh or shank shapes (#1329)",
        "contact_observation.support_hold": "optional (absent = off); the support hold "
        "needs contact_observation.late, which b7_loco keeps off (#1300)",
        "step_timing": "optional (absent = off); the rule needs every gait event on the "
        "MPC node grid and was measured on g1_loco only (#1322)",
        "stand_step": "optional (absent = off); the support region and the step's timing "
        "were measured on g1_loco only (#1325)",
    },
    "b7_loco": {
        "mpc.kinodynamic.constraints.self_collision.groups.knee_knee": "the knees are leg_leg's on "
        "g1_loco; b7's spec has no such group (#1332)",
    },
}


def _load(profile: str) -> tuple[list[str], dict]:
    """The include list and the merged controller map of a profile."""
    root = os.path.join(SHARE, "config", profile, "controllers")
    with open(os.path.join(root, CONTROLLER + ".yaml")) as stream:
        main = yaml.safe_load(stream)
    merged: dict = {}

    def merge(into: dict, other: dict, where: str) -> None:
        for key, value in other.items():
            if isinstance(value, dict) and isinstance(into.get(key), dict):
                merge(into[key], value, f"{where}.{key}")
            else:
                assert key not in into, f"{profile}: {where}.{key} is set by two fragments"
                into[key] = value

    for fragment in main["include"]:
        with open(os.path.join(root, fragment)) as stream:
            merge(merged, yaml.safe_load(stream)[CONTROLLER], CONTROLLER)
    return main["include"], merged


def _paths(node, prefix: str = "") -> set[str]:
    """Dotted key paths of a tree. A name-keyed map's children collapse into
    `<name>`; a list of maps into `[]` (the union of its entries' keys)."""
    out: set[str] = set()
    if isinstance(node, dict):
        named = prefix in NAME_KEYED
        for key, value in node.items():
            path = f"{prefix}.{'<name>' if named else key}" if prefix else str(key)
            out.add(path)
            out |= _paths(value, path)
    elif isinstance(node, list) and node and all(isinstance(e, dict) for e in node):
        for entry in node:
            out |= _paths(entry, prefix + "[]")
    return out


def _at(tree: dict, dotted: str):
    for part in dotted.split("."):
        tree = tree[part]
    return tree


def _devices(profile: str) -> dict:
    with open(os.path.join(SHARE, "config", profile, "_base.yaml")) as stream:
        return yaml.safe_load(stream)["/**"]["ros__parameters"]["devices"]


def _covered(path: str, allowed: dict[str, str]) -> bool:
    return any(path == prefix or path.startswith(prefix + ".") for prefix in allowed)


def test_both_profiles_include_the_same_fragments():
    includes = {profile: _load(profile)[0] for profile in PROFILES}
    assert includes["g1_loco"] == includes["b7_loco"]


@pytest.mark.parametrize(("profile", "other"), [PROFILES, PROFILES[::-1]])
def test_a_key_of_one_profile_is_in_the_other_or_listed(profile, other):
    mine = _paths(_load(profile)[1])
    theirs = _paths(_load(other)[1])
    unlisted = sorted(p for p in mine - theirs if not _covered(p, ONLY_IN[profile]))
    assert not unlisted, (
        f"{profile} sets keys {other} does not: {unlisted} — add them to {other}'s "
        "fragments, or list the difference in ONLY_IN with its reason"
    )
    # the list does not outlive its differences
    stale = [p for p in ONLY_IN[profile] if p not in mine or p in theirs]
    assert not stale, f"ONLY_IN[{profile}] lists {stale}, which is no longer a difference"


@pytest.mark.parametrize("profile", PROFILES)
def test_the_name_keyed_maps_name_the_profiles_own_roster(profile):
    _, tree = _load(profile)
    devices = _devices(profile)
    body_group = tree["model"]["body_group"]
    groups = [body_group, *tree["model"]["hand_groups"]]
    body = devices[body_group]["joint_state_names"]
    for path in BODY_JOINT_MAPS:
        assert sorted(_at(tree, path)) == sorted(body), path
    everything = [j for g in groups for j in devices[g]["joint_state_names"]]
    assert sorted(_at(tree, ALL_JOINT_MAP)) == sorted(everything), ALL_JOINT_MAP
    assert list(_at(tree, GROUP_MAP)) == groups, GROUP_MAP
    # the per-joint rows of the body servo
    for path in (
        "pd_feedforward.kp",
        "pd_feedforward.kd",
        "fault.damping_kd",
    ):
        assert len(_at(tree, path)) == len(body), path
    # the joints the plan may move by name exist in the body
    for entry in tree["reference"]["arm_swing"]["joints"]:
        assert entry["name"] in body, entry


def _self_collision(profile: str) -> tuple[dict, dict]:
    """The profile's self_collision section and the capsule spec it names."""
    section = _load(profile)[1]["mpc"]["kinodynamic"]["constraints"]["self_collision"]
    with open(os.path.join(SHARE, "config", section["capsules_file"])) as stream:
        return section, yaml.safe_load(stream)["collision_capsules"]


def _assert_released_and_mirrored(section: dict, spec: dict, groups: list[str]) -> None:
    shapes = {c["name"]: c for c in spec["capsules"]}
    for group in groups:
        assert section["groups"][group]["enabled"] is True, group
        assert section["groups"][group]["activation"] == "contact_released", group
        for name in {n for pair in spec["pair_groups"][group] for n in pair}:
            shape = shapes[name]
            stem, side = name.rsplit("_", 1)
            assert shape["link"].startswith({"l": "left_", "r": "right_"}[side]), name
            other = shapes[stem + {"l": "_r", "r": "_l"}[side]]
            for end in ("p0", "p1"):
                x, y, z = shape[end]
                assert other[end] == [x, -y, z], name
            assert other["radius"] == shape["radius"], name


def test_g1_feet_are_one_mirrored_capsule_each():
    section, spec = _self_collision("g1_loco")
    assert spec["pair_groups"]["foot_foot"] == [["foot_l", "foot_r"]]
    _assert_released_and_mirrored(section, spec, ["foot_foot"])
    # the knees are the leg_leg group's, which holds each foot off the other shank too
    assert "knee_knee" not in section["groups"]
    legs = set(map(frozenset, spec["pair_groups"]["leg_leg"]))
    assert {frozenset(("foot_l", "shank_r")), frozenset(("foot_r", "shank_l"))} <= legs


def test_g1_landing_targets_hold_the_feet_apart():
    # The foot capsules only stop a contact, so the landing target must space the feet, and the
    # swing foot must follow it: either key alone leaves the side step's feet touching (#1343).
    tree = _load("g1_loco")[1]
    _, spec = _self_collision("g1_loco")
    radius = next(c["radius"] for c in spec["capsules"] if c["name"] == "foot_l")
    foothold = tree["reference"]["foothold"]
    assert foothold["enabled"] is True
    assert foothold["min_lateral_spacing"] > 2.0 * radius
    swing = tree["mpc"]["kinodynamic"]["contact_tracking"]["swing"]["position"]
    assert min(swing[:2]) > 0.0


def test_b7_foot_and_knee_groups_are_mirrored_balls():
    # No test has b7_loco's model, so its spec is checked here: every shape a ball (p0 == p1), the
    # right side the left one's mirror image, and exactly the pairs that hold the feet apart.
    section, spec = _self_collision("b7_loco")
    shapes = {c["name"]: c for c in spec["capsules"]}
    sole = ("foot_front", "foot_mid", "foot_back")
    expected = {frozenset((f"{a}_l", f"{b}_r")) for a in sole for b in sole}
    expected |= {frozenset((f"{a}_{s}", f"ankle_{o}")) for a in sole for s, o in ("lr", "rl")}
    pairs = spec["pair_groups"]["foot_foot"]
    assert len(pairs) == len(expected)
    assert set(map(frozenset, pairs)) == expected
    # a spec without a leg_leg group needs the knees' ball pair
    assert "leg_leg" not in section["groups"]
    assert spec["pair_groups"]["knee_knee"] == [["knee_l", "knee_r"]]
    groups = ["foot_foot", "knee_knee"]
    _assert_released_and_mirrored(section, spec, groups)
    for name in {n for g in groups for pair in spec["pair_groups"][g] for n in pair}:
        assert shapes[name]["p0"] == shapes[name]["p1"], name
    front, mid, back = (shapes[f"{a}_l"]["p0"][0] for a in sole)
    assert back < mid < front


@pytest.mark.parametrize("profile", PROFILES)
def test_the_contact_rectangle_is_inside_the_qp_patch_and_holds_the_origin(profile):
    # A CoP rectangle outside the QP's patch plans what the QP cannot do; the OCP refuses one
    # that does not hold the contact frame's origin.
    _, tree = _load(profile)
    rect = tree["mpc"]["kinodynamic"]["constraints"]["contact_rectangle"]
    patch = tree["whole_body_qp"]["contact"]
    assert rect["x_min"] < 0.0 < rect["x_max"]
    assert rect["y_min"] < 0.0 < rect["y_max"]
    assert max(-rect["x_min"], rect["x_max"]) <= patch["patch_half_length_x"]
    assert max(-rect["y_min"], rect["y_max"]) <= patch["patch_half_length_y"]


@pytest.mark.parametrize("profile", PROFILES)
def test_the_command_starts_at_the_stand_height_inside_its_range(profile):
    _, tree = _load(profile)
    command = tree["command"]
    assert command["h_min"] < command["base_height"] <= command["h_max"]
    # the plan's base speed bound is above what the command may ask for
    assert tree["mpc"]["sanity"]["base_speed"] > max(command["v_max"][:2])


@pytest.mark.parametrize("profile", PROFILES)
def test_the_lockstep_tick_ratios_are_whole(profile):
    # The MPC period (and, lock-step, the command step) must be whole control ticks; the
    # controller refuses otherwise only at configure, with a model.
    _, tree = _load(profile)
    with open(os.path.join(SHARE, "config", profile, "_base.yaml")) as stream:
        rate = yaml.safe_load(stream)["/**"]["ros__parameters"]["control_rate"]
    ticks = tree["mpc"]["period_nodes"] * tree["mpc"]["kinodynamic"]["dt"] * rate
    assert abs(ticks - round(ticks)) < 1e-6 and round(ticks) >= 1, ticks
    step = rate / tree["command"]["sample_rate_hz"]
    assert abs(step - round(step)) < 1e-6 and round(step) >= 1, step
    # and one period is the publish deadline
    period_ms = tree["mpc"]["period_nodes"] * tree["mpc"]["kinodynamic"]["dt"] * 1e3
    assert tree["mpc"]["solver"]["publish_deadline_ms"] == pytest.approx(period_ms)
