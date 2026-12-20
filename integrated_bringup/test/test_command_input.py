"""The locomotion sims' controller parameter layers and ``command_input:=``.

The default (twist) must build the list the launch built before the argument
existed; joy inserts the shipped overlay after the enable_mpc mapping and
before the user's sim_overlay.
"""

from __future__ import annotations

import ast
import os

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

from integrated_bringup.command_input import (
    COMMAND_INPUTS,
    command_input_overlay,
    controller_param_layers,
)

BASE, CTRL, SIM, OVERLAY = "base.yaml", "sim.yaml", "mujoco_simulator.yaml", "user.yaml"


def test_twist_is_the_default_and_adds_nothing():
    assert COMMAND_INPUTS == ("twist", "joy")
    assert command_input_overlay("twist", "g1_loco") is None
    assert command_input_overlay("", "g1_loco") is None


def test_default_layers_are_the_previous_list():
    # the composition the launch had before command_input, written out
    assert controller_param_layers(BASE, CTRL, SIM, None, None, None) == [BASE, CTRL, SIM]
    assert controller_param_layers(BASE, CTRL, SIM, True, None, OVERLAY) == [
        BASE,
        CTRL,
        SIM,
        {"locomotion_controller.mpc.enabled": True},
        OVERLAY,
    ]
    # enable_mpc:=false also turns the observed contact off (it needs the MPC)
    assert controller_param_layers(BASE, CTRL, SIM, False, None, None) == [
        BASE,
        CTRL,
        SIM,
        {
            "locomotion_controller.mpc.enabled": False,
            "locomotion_controller.contact_observation.source": "none",
        },
    ]


@pytest.mark.parametrize("profile", ["g1_loco", "b7_loco"])
def test_joy_goes_after_the_mpc_mapping_and_before_the_user_overlay(profile):
    joy = command_input_overlay("joy", profile)
    expected = os.path.join(
        get_package_share_directory("integrated_bringup"),
        "config",
        profile,
        "sim_overlays",
        "joy_command.yaml",
    )
    assert joy == expected
    assert os.path.isfile(joy)
    assert controller_param_layers(BASE, CTRL, SIM, True, joy, OVERLAY) == [
        BASE,
        CTRL,
        SIM,
        {"locomotion_controller.mpc.enabled": True},
        joy,
        OVERLAY,
    ]
    assert controller_param_layers(BASE, CTRL, SIM, None, joy, None) == [BASE, CTRL, SIM, joy]


def test_an_unknown_input_is_refused():
    with pytest.raises(ValueError, match="command_input"):
        command_input_overlay("keyboard", "g1_loco")


def _launch_source(name: str) -> str:
    path = os.path.join(get_package_share_directory("integrated_bringup"), "launch", name)
    with open(path) as stream:
        return stream.read()


@pytest.mark.parametrize("launch_file", ["sim_g1_loco.launch.py", "sim_b7_loco.launch.py"])
def test_a_locomotion_sim_builds_its_layers_with_these_functions(launch_file):
    # every sim whose profile ships the planner: one composition, not a copy
    tree = ast.parse(_launch_source(launch_file))
    called = {
        node.func.id
        for node in ast.walk(tree)
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
    }
    assert {"controller_param_layers", "command_input_overlay", "apply_mpc_sync"} <= called


@pytest.mark.parametrize("profile", ["g1_loco", "b7_loco"])
def test_the_mpc_off_paths_turn_the_observed_contact_off(profile):
    # The observation works on the plan's contact schedule and configure refuses it
    # without the MPC: enable_mpc:=false and the mpc_off overlay take it off with the MPC.
    off = controller_param_layers(BASE, CTRL, SIM, False, None, None)[-1]
    assert off["locomotion_controller.mpc.enabled"] is False
    assert off["locomotion_controller.contact_observation.source"] == "none"
    on = controller_param_layers(BASE, CTRL, SIM, True, None, None)[-1]
    assert not [k for k in on if "contact_observation" in k], on
    share = get_package_share_directory("integrated_bringup")
    with open(os.path.join(share, "config", profile, "sim_overlays", "mpc_off.yaml")) as f:
        loco = yaml.safe_load(f)["integrated_rt_controller"]["ros__parameters"][
            "locomotion_controller"
        ]
    assert loco["mpc"]["enabled"] is False
    assert loco["contact_observation"]["source"] == "none"
