"""teleop:= of the humanoid sims: integrated_bringup.teleop_launch and the
shipped config/<profile>/teleop_input.yaml files.

The files must start the teleop node (the teleop launch's params_file check and
the node's own validation), clear only the controller manager's operator
E-STOP reason, and agree with the Joy overlay the controller reads: every
labelled axis is one the controller maps, and the help combination's axes are
ones it does not (pressing it must not move the robot).
"""

from __future__ import annotations

import os
import re

import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory

from integrated_bringup.teleop_launch import (
    TELEOP_MODES,
    joy_topic,
    resolve_command_input,
    teleop_launch_arguments,
    teleop_mode,
)
from rtc_teleop_input.launch_params import check_params_file
from rtc_teleop_input.layout import load_layout
from rtc_teleop_input.model import TeleopConfig, help_entries, validate_config

SHARE = get_package_share_directory("integrated_bringup")
PROFILES = {"g1_loco": "g1", "b7_loco": "b7"}


def _params(profile: str) -> dict:
    path = os.path.join(SHARE, "config", profile, "teleop_input.yaml")
    with open(path) as stream:
        return yaml.safe_load(stream)["teleop_input"]["ros__parameters"]


def _config(profile: str) -> TeleopConfig:
    values = {k: tuple(v) if isinstance(v, list) else v for k, v in _params(profile).items()}
    return TeleopConfig(output_topic=joy_topic(PROFILES[profile]), **values)


def test_teleop_mode():
    assert all(teleop_mode(mode) == mode for mode in TELEOP_MODES)
    assert teleop_mode("") == "none"
    with pytest.raises(ValueError, match="teleop"):
        teleop_mode("keyboard")


@pytest.mark.parametrize(
    ("command_input", "teleop", "expected"),
    [
        ("auto", "none", "twist"),
        ("", "", "twist"),
        ("auto", "virtual", "joy"),
        ("auto", "pad", "joy"),
        ("joy", "none", "joy"),
        ("twist", "none", "twist"),
        ("joy", "pad", "joy"),
    ],
)
def test_command_input_resolution(command_input, teleop, expected):
    assert resolve_command_input(command_input, teleop) == expected


def test_twist_with_a_teleop_is_refused():
    with pytest.raises(ValueError, match="command_input:=twist"):
        resolve_command_input("twist", "virtual")


def test_launch_arguments():
    assert teleop_launch_arguments("none", SHARE, "g1_loco", "g1") == {}
    assert teleop_launch_arguments("pad", SHARE, "g1_loco", "g1") == {
        "input": "pad",
        "joy_topic": "/locomotion_controller/g1/joy",
        "params_file": os.path.join(SHARE, "config", "g1_loco", "teleop_input.yaml"),
    }


@pytest.mark.parametrize("profile", PROFILES)
def test_profile_starts_the_teleop_node(profile):
    path = os.path.join(SHARE, "config", profile, "teleop_input.yaml")
    check_params_file(path)  # no launch-owned parameter
    config = _config(profile)
    validate_config(config, load_layout())
    # the operation loop: both switches, the clear, the recover trigger
    with open(os.path.join(SHARE, "config", profile, "sim.yaml")) as stream:
        initial = yaml.safe_load(stream)["/**"]["ros__parameters"]["initial_controller"]
    switches = [entry.split(":", 1) for entry in config.switch_buttons]
    # one button each way: to the controller the sim starts in, and to the one
    # the Joy overlay drives (which is also the one BACK resets)
    assert len({button for button, _ in switches}) == len(switches) == 2
    assert {target for _, target in switches} == {initial, config.reset_controller_name}
    assert initial != config.reset_controller_name
    with open(os.path.join(SHARE, "config", profile, "sim_overlays", "joy_command.yaml")) as f:
        driven = yaml.safe_load(f)["integrated_rt_controller"]["ros__parameters"]
    assert config.reset_controller_name in driven
    assert config.clear_estop_button
    assert config.trigger_buttons == ("x:/sim_recover/recover",)


def _operator_estop_reason() -> str:
    header = os.path.join(
        get_package_prefix("rtc_controller_manager"),
        "include",
        "rtc_controller_manager",
        "rt_controller_node.hpp",
    )
    with open(header) as stream:
        found = re.findall(r'kOperatorEstopReason\s*=\s*"([^"]*)"', stream.read())
    assert len(found) == 1, header
    return found[0]


@pytest.mark.parametrize("profile", PROFILES)
def test_the_pad_clears_only_the_operator_estop(profile):
    assert _params(profile)["clear_estop_reason"] == _operator_estop_reason()


def _joy_map(profile: str) -> dict:
    path = os.path.join(SHARE, "config", profile, "sim_overlays", "joy_command.yaml")
    with open(path) as stream:
        data = yaml.safe_load(stream)
    return data["integrated_rt_controller"]["ros__parameters"]["locomotion_controller"][
        "velocity_command"
    ]["joy"]


def _velocity_command(profile: str, overlay: str | None = None) -> dict:
    """The shipped velocity_command section, or the one a shipped overlay sets."""
    if overlay is None:
        path = os.path.join(SHARE, "config", profile, "controllers", "locomotion", "runtime.yaml")
        with open(path) as stream:
            return yaml.safe_load(stream)["locomotion_controller"]["velocity_command"]
    path = os.path.join(SHARE, "config", profile, "sim_overlays", overlay + ".yaml")
    with open(path) as stream:
        data = yaml.safe_load(stream)
    return data["integrated_rt_controller"]["ros__parameters"]["locomotion_controller"][
        "velocity_command"
    ]


@pytest.mark.parametrize("profile", PROFILES)
def test_the_command_topics_are_the_body_groups(profile):
    # both command paths live under the profile's body group, and the Joy one is
    # the topic the teleop launch publishes on
    group = PROFILES[profile]
    assert _velocity_command(profile)["topic"] == f"{group}/cmd_vel"
    joy = _velocity_command(profile, "joy_command")
    assert joy["type"] == "joy"
    assert joy_topic(group) == f"/locomotion_controller/{joy['topic']}"


@pytest.mark.parametrize("profile", PROFILES)
def test_the_help_matches_the_joy_overlay(profile):
    joy = _joy_map(profile)
    axes = [v for k, v in joy.items() if k != "deadman"]
    mapped = set(axes)
    assert len(mapped) == len(axes), "every command has a stick axis of its own"
    config = _config(profile)
    assert joy["deadman"] == config.deadman_button
    # the combination's axes are not commands
    assert config.help_combo and not set(config.help_combo) & mapped
    # every mapped axis is labelled, and nothing else is
    labelled = {e.split(":", 1)[0] for e in config.help_labels}
    assert labelled == mapped
    # and each one has keys in the virtual pad
    rows = {e.controls[0]: e for e in help_entries(config) if len(e.controls) == 1}
    assert all(rows[axis].keys for axis in mapped)
