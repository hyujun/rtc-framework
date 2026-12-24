"""Unit tests for the demo_controller_gui static robot profiles.

Pure-Python (no rclpy / Tk): exercises RobotShape.default_iiwa7_leap /
default_ur5e_p1b and the RobotProfile.for_robot registry that backs the GUI's
--robot selection.
"""

import os
import types

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

from integrated_bringup.demo_gui.discovery import (
    ROBOT_PROFILES,
    RobotProfile,
    RobotShape,
    short_joint_labels,
)


def test_iiwa7_leap_shape_dof():
    shape = RobotShape.default_iiwa7_leap()
    assert shape.arm_dof == 7
    assert shape.hand_dof == 16
    assert shape.arm_joint_names == ("A1", "A2", "A3", "A4", "A5", "A6", "A7")
    # hand order matches the live /rtc_cm/leap/joint_states wire order
    # (thumb 12-15 first, then index/middle/ring 0-11), so matches_message
    # passes without a spurious mismatch warning.
    assert shape.hand_motor_names == (
        "12",
        "13",
        "14",
        "15",
        "0",
        "1",
        "2",
        "3",
        "4",
        "5",
        "6",
        "7",
        "8",
        "9",
        "10",
        "11",
    )
    # all 16 motor ids "0".."15" present exactly once, regardless of order
    assert set(shape.hand_motor_names) == {str(i) for i in range(16)}


def test_iiwa7_leap_finger_groups_cover_all_motors():
    shape = RobotShape.default_iiwa7_leap()
    labels = [label for label, _ in shape.hand_finger_groups]
    assert labels == ["Thumb", "Index", "Middle", "Ring"]
    flat = [m for _, motors in shape.hand_finger_groups for m in motors]
    # every motor appears exactly once, no "Other" bucket, order preserved
    assert flat == list(shape.hand_motor_names)
    assert len(set(flat)) == 16


def test_iiwa7_leap_name_to_idx_complete():
    shape = RobotShape.default_iiwa7_leap()
    for i in range(7):
        assert shape.arm_name_to_idx[f"A{i + 1}"] == i
    # every motor id is a key, and the index round-trips to its own name
    assert set(shape.hand_name_to_idx) == {str(i) for i in range(16)}
    for name, idx in shape.hand_name_to_idx.items():
        assert shape.hand_motor_names[idx] == name


def _hand_state_after(names, positions):
    """``DemoControllerGUI._hand_joint_cb`` on a bare object: what the GUI stores."""
    from integrated_bringup.demo_gui.app import DemoControllerGUI

    gui = types.SimpleNamespace(
        _shape=RobotShape.default_iiwa7_leap(),
        _warn_shape_mismatch_once=lambda *_: None,
        current_hand_positions=None,
        _hand_state_stamp=None,
    )
    DemoControllerGUI._hand_joint_cb(gui, types.SimpleNamespace(name=names, position=positions))
    return gui


def test_hand_feedback_is_stored_by_name_not_by_wire_order():
    """A wire order unlike the profile's (ascending ids against thumb-first):
    each value still lands in the profile slot of its name."""
    wire_names = [str(i) for i in range(16)]  # value == motor id
    gui = _hand_state_after(wire_names, [float(n) for n in wire_names])
    assert gui.current_hand_positions == [float(n) for n in gui._shape.hand_motor_names]
    assert gui._hand_state_stamp is not None


def test_hand_feedback_without_names_is_stored_in_wire_order():
    positions = [0.1 * i for i in range(16)]
    gui = _hand_state_after([], positions)
    assert gui.current_hand_positions == positions
    assert gui._hand_state_stamp is not None


# p1b hand roster the controller republishes on /rtc_cm/p1b/joint_states,
# in wire order — SSoT is config/ur5e_p1b/_base.yaml p1b joint_state_names.
# The profile names must match this exactly or name-based hand feedback
# reordering reads zero (see default_ur5e_p1b docstring).
UR5E_P1B_HAND = (
    "thumb_cmc_aa_joint",
    "thumb_cmc_fe_joint",
    "thumb_mcp_joint",
    "thumb_dip_fe_joint",
    "index_mcp_aa_joint",
    "index_mcp_fe_joint",
    "index_dip_fe_joint",
    "middle_mcp_fe_joint",
    "middle_dip_fe_joint",
    "ring_mcp_fe_joint",
)


def test_ur5e_p1b_shape_dof():
    shape = RobotShape.default_ur5e_p1b()
    assert shape.arm_dof == 6
    assert shape.hand_dof == 10
    assert shape.arm_joint_names == (
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    )
    # exact match (names + order) with the wire roster — the correctness
    # invariant behind the whole profile.
    assert shape.hand_motor_names == UR5E_P1B_HAND


def test_ur5e_p1b_finger_groups_cover_all_motors():
    shape = RobotShape.default_ur5e_p1b()
    labels = [label for label, _ in shape.hand_finger_groups]
    assert labels == ["Thumb", "Index", "Middle", "Ring"]
    # p1b splits 4/3/2/1 across the fingers (unlike assm_v1's 3/3/3/1).
    counts = [len(motors) for _, motors in shape.hand_finger_groups]
    assert counts == [4, 3, 2, 1]
    flat = [m for _, motors in shape.hand_finger_groups for m in motors]
    # every motor appears exactly once, no "Other" bucket, order preserved
    assert flat == list(shape.hand_motor_names)
    assert len(set(flat)) == 10


def test_ur5e_p1b_name_to_idx_complete():
    shape = RobotShape.default_ur5e_p1b()
    assert set(shape.hand_name_to_idx) == set(UR5E_P1B_HAND)
    for name, idx in shape.hand_name_to_idx.items():
        assert shape.hand_motor_names[idx] == name


def test_for_robot_known_keys():
    iiwa = RobotProfile.for_robot("iiwa7_leap")
    assert iiwa.shape.arm_dof == 7
    # Controllers broadcast the arm-tip TF with the "_actual" suffix
    # (owned_topics MakeActualChildFrame), matching the ur5e profile below.
    assert (iiwa.tcp_parent, iiwa.tcp_child) == ("link_0", "ee_link_actual")
    # hand_group namespaces the driver's hand topics (e.g. calibration).
    assert iiwa.hand_group == "leap"

    ur5e = RobotProfile.for_robot("ur5e_p1a")
    assert ur5e.shape.arm_dof == 6
    assert ur5e.shape.hand_dof == 10
    assert (ur5e.tcp_parent, ur5e.tcp_child) == ("base", "tool0_actual")
    assert ur5e.hand_group == "p1a"

    # p1b shares the UR5e arm and TCP frames; only the hand roster differs.
    p1b = RobotProfile.for_robot("ur5e_p1b")
    assert p1b.shape.arm_dof == 6
    assert p1b.shape.hand_dof == 10
    assert p1b.shape.hand_motor_names == UR5E_P1B_HAND
    assert (p1b.tcp_parent, p1b.tcp_child) == ("base", "tool0_actual")
    assert p1b.hand_group == "p1b"


def test_for_robot_unknown_raises():
    try:
        RobotProfile.for_robot("bogus")
    except ValueError as e:
        assert "bogus" in str(e)
        assert "iiwa7_leap" in str(e) and "ur5e_p1a" in str(e)
    else:
        raise AssertionError("expected ValueError for unknown robot key")


def _config_dirs():
    config = os.path.join(get_package_share_directory("integrated_bringup"), "config")
    return {
        d: os.path.join(config, d)
        for d in os.listdir(config)
        if os.path.isdir(os.path.join(config, d))
    }


def test_registry_keys_match_config_dirs():
    """--robot keys mirror the config/<key>/ bringup directory names, in both
    directions: a profile with no bringup behind it, and a bringup the GUI has
    no profile for. Read from the installed tree rather than listed here — a
    list is a third copy, and the one that was here could only say which robots
    existed when it was written.

    A bringup is a directory with ``controllers/`` — the same rule the C++
    DiscoverProfiles in test_registered_controllers_have_shipped_config uses.
    A hand-only config (one ``udp_hand_node_*.yaml`` run through
    udp_hand.launch.py ``params_file``) has no controller for the GUI to drive."""
    shipped = {
        d for d, path in _config_dirs().items() if os.path.isdir(os.path.join(path, "controllers"))
    }
    assert set(ROBOT_PROFILES) == shipped


_LAUNCH_ENTRY_CONFIGS = ("_base.yaml", "robot.yaml", "sim.yaml")


def test_config_dirs_without_controllers_are_not_bringups():
    """Canary for the filter above: a directory it skips must not be a robot
    bringup that merely lost its ``controllers/``. Every robot / sim launch
    loads one of ``_LAUNCH_ENTRY_CONFIGS`` from its profile directory, so a
    skipped directory carrying one would drop a real robot out of the registry
    check without failing it."""
    leaked = {
        d
        for d, path in _config_dirs().items()
        if not os.path.isdir(os.path.join(path, "controllers"))
        and any(os.path.exists(os.path.join(path, f)) for f in _LAUNCH_ENTRY_CONFIGS)
    }
    assert not leaked


# issue #137 finding 2: the GUI's pre-catalog fallback groups must come from
# the selected profile, not the hard-coded ur5e_p1a default — otherwise
# --robot ur5e_p1b / iiwa7_leap bind to p1a topics before catalog discovery.
def test_fallback_groups_are_profile_derived():
    assert RobotProfile.for_robot("ur5e_p1a").fallback_groups() == ("ur5e", "p1a")
    assert RobotProfile.for_robot("ur5e_p1b").fallback_groups() == ("ur5e", "p1b")
    assert RobotProfile.for_robot("iiwa7_leap").fallback_groups() == ("iiwa7", "leap")


def test_fallback_groups_never_default_to_p1a_for_non_p1a():
    # explicit guard: no non-p1a robot's fallback should mention p1a
    for key in ("ur5e_p1b", "iiwa7_leap"):
        arm, hand = RobotProfile.for_robot(key).fallback_groups()
        assert hand != "p1a"
        assert (arm, hand) != ("ur5e", "p1a")


# ── Switchable controllers (profile-scoped radio list) ─────────────────────
#
# The GUI's radio list used to be GAIN_DEFS, which answers "is it tunable from
# here". demo_inference_controller is switchable but has no gain panel, so the
# two questions came apart and the extras live on the profile.


def _shipped_controller_keys(profile: str) -> set[str]:
    """config_keys with a shipped controller YAML under config/<profile>/."""
    share = get_package_share_directory("integrated_bringup")
    ctrl_dir = os.path.join(share, "config", profile, "controllers")
    return {os.path.splitext(f)[0] for f in os.listdir(ctrl_dir) if f.endswith(".yaml")} - {
        "demo_shared"
    }


def test_switchable_is_gain_keys_plus_profile_extras():
    gain_keys = ("demo_joint_controller", "demo_task_controller")
    p1b = RobotProfile.for_robot("ur5e_p1b").switchable_controllers(gain_keys)
    # gain keys keep their order and come first; extras follow
    assert p1b == (*gain_keys, "demo_inference_controller", "demo_catching_controller")
    # a profile with no extras is exactly the gain keys — unchanged behaviour
    assert RobotProfile.for_robot("ur5e_p1a").switchable_controllers(gain_keys) == gain_keys


def test_switchable_does_not_duplicate_a_key_already_in_the_gain_tables():
    """If demo_inference_controller ever gains a GUI gain panel, its key would be
    in BOTH lists and the radio row would render two identical buttons bound to
    the same variable."""
    gain_keys = ("demo_joint_controller", "demo_inference_controller")
    got = RobotProfile.for_robot("ur5e_p1b").switchable_controllers(gain_keys)
    # demo_inference_controller is in BOTH lists here and must appear once;
    # demo_catching_controller is only in the extras and must still appear.
    assert got == (*gain_keys, "demo_catching_controller")
    assert len(got) == len(set(got))


def test_extras_are_only_offered_where_the_bringup_ships_their_yaml():
    """The radio may only offer a controller this profile can actually configure.

    A controller with no YAML for the selected variant is not instantiated at
    all when it is registered config_required (the CM skips it), and runs on
    built-in defaults otherwise — either way, offering its radio would point the
    operator at a switch that cannot do what the label says. Checked against the
    installed config tree in both directions, because either half drifting alone
    is silent: the GUI says nothing when it hides a shipped controller, and the
    CM says nothing to the GUI when a YAML is added.

    This docstring used to say the CM refuses the whole bring-up over a missing
    YAML. It did, and that was the defect — one unconfigured controller took
    down every other controller on ur5e_p1a and iiwa7_leap. The registry-side
    gate for it is test_registered_controllers_have_shipped_config.cpp.
    """
    for key, profile in ROBOT_PROFILES.items():
        shipped = _shipped_controller_keys(key)
        for extra in profile.extra_switchable_controllers:
            assert extra in shipped, f"{key} offers {extra} with no config/{key}/controllers YAML"

    # Converse: demo_inference_controller is offered on exactly the profiles that
    # ship it. Today that is ur5e_p1b alone.
    offered = {
        k
        for k, p in ROBOT_PROFILES.items()
        if "demo_inference_controller" in p.switchable_controllers(())
    }
    ships = {
        k for k in ROBOT_PROFILES if "demo_inference_controller" in _shipped_controller_keys(k)
    }
    assert offered == ships == {"ur5e_p1b"}


# ── Joint groups (a primary device group laid out as several limbs) ─────────


def _base_joint_state_names(profile: str, group: str) -> tuple[str, ...]:
    """A device group's ``joint_state_names`` from the installed _base.yaml —
    the roster the controller manager republishes on /rtc_cm/<group>/joint_states."""
    share = get_package_share_directory("integrated_bringup")
    with open(os.path.join(share, "config", profile, "_base.yaml")) as f:
        doc = yaml.safe_load(f)
    return tuple(doc["/**"]["ros__parameters"]["devices"][group]["joint_state_names"])


def test_g1_p1b_shape_matches_the_wire_rosters():
    """Both rosters are name-reordered on receipt and name-tagged on publish, so
    a profile that drifts from the YAML reads zeros and commands the wrong
    joint without any error."""
    profile = RobotProfile.for_robot("g1_p1b")
    shape = profile.shape
    assert (shape.arm_dof, shape.hand_dof) == (17, 10)
    assert shape.arm_joint_names == _base_joint_state_names("g1_p1b", profile.arm_group)
    assert shape.hand_motor_names == _base_joint_state_names("g1_p1b", profile.hand_group)
    # Same hand as ur5e_p1b, so the same finger columns.
    assert shape.hand_finger_groups == RobotShape.default_ur5e_p1b().hand_finger_groups


def test_g1_p1b_joint_groups_are_the_three_limbs_in_wire_order():
    shape = RobotShape.default_g1_p1b()
    assert [(label, len(joints)) for label, joints in shape.arm_joint_groups] == [
        ("Waist", 3),
        ("Left arm", 7),
        ("Right arm", 7),
    ]
    flat = tuple(j for _, joints in shape.arm_joint_groups for j in joints)
    assert flat == shape.arm_joint_names


def test_g1_p1b_profile_frames_and_groups():
    g1 = RobotProfile.for_robot("g1_p1b")
    assert g1.fallback_groups() == ("g1", "p1b")
    assert (g1.tcp_parent, g1.tcp_child) == ("pelvis", "base_adapter_actual")
    assert g1.extra_switchable_controllers == ("demo_dualarm_controller",)


def test_g1_loco_shape_matches_the_wire_rosters():
    """Same failure mode as g1_p1b's: a roster that drifts from the YAML reads
    zeros and commands the wrong joint without any error."""
    profile = RobotProfile.for_robot("g1_loco")
    shape = profile.shape
    assert (shape.arm_dof, shape.hand_dof) == (23, 10)
    assert shape.arm_joint_names == _base_joint_state_names("g1_loco", profile.arm_group)
    assert shape.hand_motor_names == _base_joint_state_names("g1_loco", profile.hand_group)
    # Same hand layout as g1_p1b, so the same finger columns.
    assert shape.hand_finger_groups == RobotShape.default_g1_p1b().hand_finger_groups


def test_g1_loco_joint_groups_are_the_five_limbs_in_wire_order():
    shape = RobotShape.default_g1_loco()
    assert [(label, len(joints)) for label, joints in shape.arm_joint_groups] == [
        ("Left leg", 6),
        ("Right leg", 6),
        ("Waist", 3),
        ("Left arm", 4),
        ("Right arm", 4),
    ]
    flat = tuple(j for _, joints in shape.arm_joint_groups for j in joints)
    assert flat == shape.arm_joint_names


def test_g1_loco_profile_frames_and_groups():
    g1 = RobotProfile.for_robot("g1_loco")
    assert g1.fallback_groups() == ("g1", "p1b")
    assert (g1.tcp_parent, g1.tcp_child) == ("pelvis", "base_adapter_actual")
    assert g1.extra_switchable_controllers == ()
    # Another body on the same hand group as g1_p1b: its presets are its own.
    assert g1.preset_token() == "g1_loco"


def test_b7_loco_shape_matches_the_wire_rosters():
    """Same failure mode as g1_loco's: a roster that drifts from the YAML reads
    zeros and commands the wrong joint without any error. The GUI's hand is the
    FIRST hand of the three device groups (p2_right); the left hand is the
    controller's third group and has no GUI."""
    profile = RobotProfile.for_robot("b7_loco")
    shape = profile.shape
    assert (shape.arm_dof, shape.hand_dof) == (26, 10)
    assert shape.arm_joint_names == _base_joint_state_names("b7_loco", profile.arm_group)
    assert shape.hand_motor_names == _base_joint_state_names("b7_loco", profile.hand_group)
    # The proto2 hand has proto_1b's 4/3/2/1 finger layout under other names.
    assert [(label, len(m)) for label, m in shape.hand_finger_groups] == [
        ("Thumb", 4),
        ("Index", 3),
        ("Middle", 2),
        ("Ring", 1),
    ]


def test_b7_loco_joint_groups_are_the_four_limbs_in_wire_order():
    shape = RobotShape.default_b7_loco()
    assert [(label, len(joints)) for label, joints in shape.arm_joint_groups] == [
        ("Left leg", 6),
        ("Right leg", 6),
        ("Left arm", 7),
        ("Right arm", 7),
    ]
    flat = tuple(j for _, joints in shape.arm_joint_groups for j in joints)
    assert flat == shape.arm_joint_names


def test_b7_loco_profile_frames_and_groups():
    b7 = RobotProfile.for_robot("b7_loco")
    assert b7.fallback_groups() == ("b7", "p2_right")
    assert (b7.tcp_parent, b7.tcp_child) == ("pelvis", "right_hand_palm_actual")
    assert b7.extra_switchable_controllers == ()
    assert b7.preset_token() == "b7_loco"


# ── p2: the proto2 hand alone (one device group, no arm) ────────────────────


@pytest.mark.parametrize("robot", ["p2", "p2_left"])
def test_p2_shape_matches_the_wire_roster(robot):
    """Same failure mode as b7_loco's hand: a roster that drifts from the YAML
    reads zeros and commands the wrong motor without any error. The names are
    the hand description's own (unprefixed) — not the right_* spelling b7_loco
    mounts it under — so the two rosters are checked against their own YAML
    and asserted disjoint, not shared."""
    profile = RobotProfile.for_robot(robot)
    shape = profile.shape
    assert (shape.arm_dof, shape.hand_dof) == (0, 10)
    assert shape.arm_joint_names == ()
    assert shape.hand_motor_names == _base_joint_state_names(robot, profile.hand_group)
    assert [(label, len(m)) for label, m in shape.hand_finger_groups] == [
        ("Thumb", 4),
        ("Index", 3),
        ("Middle", 2),
        ("Ring", 1),
    ]
    assert not set(shape.hand_motor_names) & set(RobotShape.default_b7_loco().hand_motor_names)
    assert set(shape.hand_name_to_idx) == set(shape.hand_motor_names)


@pytest.mark.parametrize("shape_of", [RobotShape.default_p2, RobotShape.default_p2_left])
def test_p2_has_an_empty_unlabelled_joint_column(shape_of):
    """What keeps the joint widgets from failing on a shape with no arm: one
    unlabelled group with no joints, the same layout a serial arm gets, so the
    builders loop zero times instead of taking the labelled-limb branch."""
    shape = shape_of()
    assert shape.arm_joint_groups == (("", ()),)
    assert shape.arm_name_to_idx == {}


def test_p2_profile_frames_and_groups():
    p2 = RobotProfile.for_robot("p2")
    # arm_group is the hand group on purpose: the GUI builds topic names from
    # both tokens, and an empty one would yield "/<ctrl>//joint_goal".
    assert p2.fallback_groups() == ("p2_right", "p2_right")
    assert (p2.tcp_parent, p2.tcp_child) == ("palm", "index_virtual_axis_actual")
    assert p2.extra_switchable_controllers == ("hand_joint_controller",)
    # Same hand group token as b7_loco; the preset files must still be its own.
    assert p2.preset_token() == "p2"
    assert p2.preset_token() != RobotProfile.for_robot("b7_loco").preset_token()


def test_p2_left_is_p2_on_the_left_hands_group():
    """The same bringup on the other hand: frames, extras and layout as p2, its
    own device group, roster spelling and preset files."""
    p2, left = RobotProfile.for_robot("p2"), RobotProfile.for_robot("p2_left")
    assert left.fallback_groups() == ("p2_left", "p2_left")
    assert (left.tcp_parent, left.tcp_child) == (p2.tcp_parent, p2.tcp_child)
    assert left.extra_switchable_controllers == p2.extra_switchable_controllers
    assert left.preset_token() == "p2_left"
    assert [(g, len(m)) for g, m in left.shape.hand_finger_groups] == [
        (g, len(m)) for g, m in p2.shape.hand_finger_groups
    ]
    # Same slot order; the two pip joints of index and middle carry the left
    # description's names.
    renamed = [
        (right, other)
        for right, other in zip(
            p2.shape.hand_motor_names, left.shape.hand_motor_names, strict=True
        )
        if right != other
    ]
    assert renamed == [
        ("index_pip_joint", "index_pip_link02_joint"),
        ("middle_pip_joint", "middle_pip_link02_joint"),
    ]


def test_preset_files_are_not_shared_between_different_robots():
    """A preset stores a robot target and a controller name beside the hand
    pose. Two profiles with the same hand on different bodies would otherwise
    read each other's file: a 6-joint target against 17 joints, and a switch
    request for a controller the other bringup never instantiated."""
    tokens = {key: profile.preset_token() for key, profile in ROBOT_PROFILES.items()}
    assert len(set(tokens.values())) == len(tokens), tokens
    # The three older profiles keep the file names they have always had.
    assert {k: tokens[k] for k in ("ur5e_p1a", "ur5e_p1b", "iiwa7_leap")} == {
        "ur5e_p1a": "p1a",
        "ur5e_p1b": "p1b",
        "iiwa7_leap": "leap",
    }


@pytest.mark.parametrize("key", ["ur5e_p1a", "ur5e_p1b", "iiwa7_leap"])
def test_a_serial_arm_is_one_unlabelled_group(key):
    """What keeps those three profiles' screens as they were: one group, no
    label, the whole arm in it."""
    shape = RobotProfile.for_robot(key).shape
    assert shape.arm_joint_groups == (("", shape.arm_joint_names),)


def test_joint_groups_that_do_not_spell_out_the_wire_order_are_refused():
    """The widgets are built group by group and read back as one flat list. A
    group layout in another order would publish each value under its
    neighbour's joint name."""
    base = RobotShape.default_ur5e_assm()
    names = base.arm_joint_names
    for groups in (
        (("A", names[:3]), ("B", names[4:])),  # one joint missing
        (("A", names[3:]), ("B", names[:3])),  # reordered
        (("A", names), ("B", names[:1])),  # one joint twice
    ):
        with pytest.raises(ValueError, match="arm_joint_groups"):
            RobotShape(
                arm_joint_names=names,
                hand_motor_names=base.hand_motor_names,
                hand_finger_groups=base.hand_finger_groups,
                arm_joint_groups=groups,
            )


def test_short_joint_labels_drop_the_shared_words_and_the_suffix():
    shape = RobotShape.default_g1_p1b()
    waist, left, right = (joints for _, joints in shape.arm_joint_groups)
    assert short_joint_labels(waist) == ("yaw", "roll", "pitch")
    assert short_joint_labels(left) == short_joint_labels(right)
    assert short_joint_labels(left)[:4] == (
        "shoulder_pitch",
        "shoulder_roll",
        "shoulder_yaw",
        "elbow",
    )
    # Never shortened to nothing, and names without the pattern pass through.
    assert short_joint_labels(("wrist_joint",)) == ("wrist",)
    assert short_joint_labels(("arm_joint", "arm_roll_joint")) == ("arm", "arm_roll")
    assert short_joint_labels(("A1", "A2")) == ("A1", "A2")
