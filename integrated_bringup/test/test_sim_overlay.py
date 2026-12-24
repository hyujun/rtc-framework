"""``sim_overlay:=`` resolution. What is pinned is the refusal: a skipped unresolvable overlay
runs the SHIPPED scene under a command line naming another, so "unset" (None) and
"unresolvable" (raise) must stay apart.
"""

import os

import pytest

from integrated_bringup.sim_overlay import resolve_sim_overlay, sim_overlay_argument_description


def test_unset_is_not_an_error():
    assert resolve_sim_overlay("", "ur5e_p1b") is None
    assert resolve_sim_overlay("   ", "ur5e_p1b") is None


def test_a_bare_name_resolves_against_the_profiles_shipped_overlays():
    path = resolve_sim_overlay("inference_pole", "ur5e_p1b")
    assert path is not None
    assert os.path.isfile(path)
    assert path.endswith(os.path.join("ur5e_p1b", "sim_overlays", "inference_pole.yaml"))


def test_the_lookup_is_profile_scoped():
    """Another profile's overlay changes to another robot's scene: not a fallback."""
    with pytest.raises(RuntimeError):
        resolve_sim_overlay("inference_pole", "iiwa7_leap")


def test_an_unresolvable_name_raises_rather_than_returning_none():
    with pytest.raises(RuntimeError) as excinfo:
        resolve_sim_overlay("no_such_overlay", "ur5e_p1b")
    message = str(excinfo.value)
    # Usually a typo: the message names it and what IS shipped.
    assert "no_such_overlay" in message
    assert "inference_pole" in message


def test_an_explicit_path_is_taken_as_a_path(tmp_path):
    overlay = tmp_path / "scratch_overlay.yaml"
    overlay.write_text("mujoco_simulator:\n  ros__parameters:\n    max_rtf: 2.0\n")
    assert resolve_sim_overlay(str(overlay), "iiwa7_leap") == str(overlay)


def test_a_missing_explicit_path_still_raises(tmp_path):
    with pytest.raises(RuntimeError):
        resolve_sim_overlay(str(tmp_path / "absent.yaml"), "ur5e_p1b")


def test_the_argument_description_names_the_profile():
    # Each launch must show the operator its OWN overlay directory.
    assert "config/iiwa7_leap/sim_overlays" in sim_overlay_argument_description("iiwa7_leap")
    assert "config/ur5e_p1b/sim_overlays" in sim_overlay_argument_description("ur5e_p1b")
