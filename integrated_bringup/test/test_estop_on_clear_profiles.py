"""A shipped ``estop_on_clear`` is a policy the CM accepts and reaches a controller.

Default ``resume``; which profiles opt into ``initial_controller`` is a deployment decision and
not pinned. An ``initial_controller`` policy must name a controller the profile ships, else
the CM refuses to configure at launch rather than here.
"""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

CONFIG_DIR = Path(__file__).resolve().parents[1] / "config"

KEY = "estop_on_clear"


def _parameter_files() -> list[tuple[str, str, dict]]:
    """(profile, relative path, params) of every profile YAML with a ``/**/ros__parameters`` block —
    ``_base.yaml`` and overlay fragments merge into the same set at launch.
    """
    files = []
    for profile_dir in sorted(p for p in CONFIG_DIR.iterdir() if p.is_dir()):
        for path in sorted(profile_dir.rglob("*.yaml")):
            doc = yaml.safe_load(path.read_text(encoding="utf-8"))
            params = doc.get("/**", {}).get("ros__parameters") if isinstance(doc, dict) else None
            if isinstance(params, dict):
                files.append((profile_dir.name, str(path.relative_to(profile_dir)), params))
    return files


PARAMETER_FILES = _parameter_files()
PARAMS = {(profile, mode): params for profile, mode, params in PARAMETER_FILES}


POLICIES = {"resume", "initial_controller"}
INITIAL = [(p, m) for p, m, params in PARAMETER_FILES if params.get(KEY) == "initial_controller"]


@pytest.mark.parametrize(
    "profile,mode,params", PARAMETER_FILES, ids=[f"{p}/{m}" for p, m, _ in PARAMETER_FILES]
)
def test_estop_on_clear_is_a_policy_the_cm_accepts(profile, mode, params):
    if KEY in params:
        assert params[KEY] in POLICIES, (
            f"{profile}/{mode}: {KEY} is {params[KEY]!r}; the CM accepts {sorted(POLICIES)}"
        )


@pytest.mark.parametrize("profile,mode", INITIAL, ids=[f"{p}/{m}" for p, m in INITIAL])
def test_the_switch_target_is_a_controller_the_profile_ships(profile, mode):
    params = PARAMS[(profile, mode)]
    initial = params.get("initial_controller")
    assert isinstance(initial, str) and initial, (
        f"{profile}/{mode}: initial_controller must name the post-clear target"
    )
    # REQUIRING_CONFIG controllers: the config_key is the file stem under controllers/.
    shipped = CONFIG_DIR / profile / "controllers" / f"{initial}.yaml"
    assert shipped.exists(), f"{profile}: initial_controller {initial!r} has no {shipped}"
