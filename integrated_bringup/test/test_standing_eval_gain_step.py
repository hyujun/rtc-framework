"""tools/standing_eval/gain_step.py (not installed — read from the source tree).

How a gain list in a device group's roster order reaches the scene's actuators
by joint name. The hanging step itself needs mujoco and a scene and is not run
here.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

_PATH = Path(__file__).resolve().parents[1] / "tools" / "standing_eval" / "gain_step.py"
_SPEC = importlib.util.spec_from_file_location("standing_eval_gain_step", _PATH)
gain_step = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(gain_step)


def test_roster_gains_go_to_the_actuator_of_the_named_joint():
    # the scene orders its actuators its own way and has two the group does not own
    driven = ["finger_a", "knee", "hip", "finger_b", "ankle"]
    got = gain_step.roster_gains(driven, ["hip", "knee", "ankle"], [60, 80, 20], [2, 3, 1])
    assert got == {2: (60, 2), 1: (80, 3), 4: (20, 1)}
    assert 0 not in got and 3 not in got  # the other actuators keep the scene's gains


@pytest.mark.parametrize(
    "roster, kp, match",
    [
        (["hip", "knee"], [60.0], "gains for 2 roster joints"),
        (["hip", "toe"], [60.0, 60.0], "'toe' is driven by 0 actuators"),
        (["hip", "hip"], [60.0, 60.0], "twice"),
    ],
)
def test_a_roster_the_scene_cannot_seat_is_refused(roster, kp, match):
    with pytest.raises(ValueError, match=match):
        gain_step.roster_gains(["hip", "knee"], roster, kp, kp)


def test_a_joint_two_actuators_drive_is_refused():
    with pytest.raises(ValueError, match="driven by 2 actuators"):
        gain_step.roster_gains(["hip", "hip"], ["hip"], [60.0], [2.0])
