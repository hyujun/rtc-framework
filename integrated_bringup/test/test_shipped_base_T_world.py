"""Shipped ``urdf.extra_frames.scene_world`` (#779, ``p_root = R(rpy) p_world + xyz``) puts the
arm root where each shipped scene does.

The simulator's scene and the RT node's frame state one fact and nothing at runtime compares
them: a moved base gives plausible, uniformly displaced poses. Params are read through the
``rtc_tools`` ``catching_trials`` merge (``_base.yaml`` + ``sim.yaml`` + overlay), so a tool that
stops merging fails here. Frame shape: ``test_shipped_scene_world``.

The structural lane always runs (the retired ``catching.io`` frame keys stay gone). The scene
lane compiles each bring-up's scene and compares body ``scene_world.parent`` with ``-R^T xyz`` —
positions only (MJCF body and URDF frame may differ in orientation; rotation is pinned by
``test_catching_planner_lane`` / ``test_catching_trials``). Scenes outside
``robot_descriptions`` are skipped (#952) and checked by hand.

The scene lane is manual (colcon's /usr/bin/python3 has no ``mujoco``). After touching a scene,
``sim.yaml`` or an overlay::

    .venv/bin/python -m pytest \
        src/rtc-framework/integrated_bringup/test/test_shipped_base_T_world.py
"""

from __future__ import annotations

import math
import os
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from robot_descriptions_scenes import is_scene_case, not_a_case_reason, scene_file

from rtc_tools.analysis.catching_trials import (
    RETIRED_IO_FRAME_KEYS,
    robot_config_params,
    vision_frame_from_params,
)

# The profiles that define the scene's world (test_shipped_scene_world.PROFILES).
PROFILES = ["ur5e_p1a", "ur5e_p1b", "iiwa7_leap"]
# The profiles that ship a catching controller.
CATCHING_PROFILES = ["ur5e_p1b", "iiwa7_leap"]
CONTROLLER = "demo_catching_controller"
SIMULATOR = "mujoco_simulator"


def _config_dir(profile: str) -> Path:
    return Path(get_package_share_directory("integrated_bringup")) / "config" / profile


def _bring_ups() -> list[tuple[str, str | None]]:
    """``(profile, overlay file name or None for sim.yaml alone)`` of every shipped sim bring-up."""
    cases: list[tuple[str, str | None]] = []
    for profile in PROFILES:
        cases.append((profile, None))
        overlays = _config_dir(profile) / "sim_overlays"
        cases.extend((profile, p.name) for p in sorted(overlays.glob("*.yaml")))
    return cases


def _layered(profile: str, overlay: str | None) -> list[Path]:
    config_dir = _config_dir(profile)
    overlays = [config_dir / "sim_overlays" / overlay] if overlay else []
    return [config_dir / f"{SIMULATOR}.yaml", *overlays]


def _model_path(files: list[Path]) -> str:
    """The simulator's ``model_path`` after the files are layered (later wins)."""
    model_path = None
    for path in files:
        with open(path) as handle:
            doc = yaml.safe_load(handle) or {}
        value = ((doc.get(SIMULATOR) or {}).get("ros__parameters") or {}).get("model_path")
        if value is not None:
            model_path = value
    assert model_path is not None, f"no {SIMULATOR} model_path in {[p.name for p in files]}"
    return str(model_path)


def test_the_scene_lane_has_cases() -> None:
    # Without this a rule that matched nothing would leave the lane vacuous.
    cases = {p for p, o in _bring_ups() if is_scene_case(_model_path(_layered(p, o)))}
    assert cases >= {"ur5e_p1a", "iiwa7_leap"}


@pytest.mark.parametrize("profile", CATCHING_PROFILES)
def test_no_catching_config_carries_the_retired_frame_keys(profile: str) -> None:
    path = _config_dir(profile) / "controllers" / f"{CONTROLLER}.yaml"
    with open(path) as handle:
        io = yaml.safe_load(handle)[CONTROLLER]["catching"].get("io") or {}
    for key in RETIRED_IO_FRAME_KEYS:
        assert key not in io, (
            f"{profile}: catching.io.{key} is gone (#779) — the controller refuses it; the "
            "vision world is urdf.extra_frames.scene_world"
        )


@pytest.mark.parametrize(("profile", "overlay"), _bring_ups())
def test_scene_world_puts_the_arm_root_where_the_scene_does(
    profile: str, overlay: str | None
) -> None:
    model_path = _model_path(_layered(profile, overlay))
    if not is_scene_case(model_path):
        pytest.skip(not_a_case_reason(model_path))
    mujoco = pytest.importorskip(
        "mujoco",
        reason=(
            "mujoco absent — this lane is manual-only (colcon runs pytest under "
            "/usr/bin/python3). Run: .venv/bin/python -m pytest <this file>"
        ),
    )
    config_dir = _config_dir(profile)
    overlays = _layered(profile, overlay)[1:]
    where = f"{profile}/{overlay or 'sim.yaml'}"
    scene = scene_file(model_path)

    params = robot_config_params(config_dir, overlays)
    parent, parent_t_world = vision_frame_from_params(params, where)
    model = mujoco.MjModel.from_xml_path(scene)
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, parent)
    assert body >= 0, f"{where}: no body {parent!r} in {scene}"

    # p_root = R p_world + t, so the root origin (p_root = 0) is at -R^T t.
    rotation = parent_t_world[:3, :3]
    translation = parent_t_world[:3, 3]
    expected = -(rotation.T @ translation)
    actual = data.xpos[body]
    gap = math.dist(actual, expected)
    assert gap < 1e-6, (
        f"{where}: the scene {os.path.basename(scene)} has the arm root {parent!r} at world "
        f"{actual.round(4).tolist()}, but urdf.extra_frames.scene_world places it at "
        f"{expected.round(4).tolist()} ({gap:.3f} m apart). Every world pose would be read "
        "that far off — move the frame with the scene."
    )
