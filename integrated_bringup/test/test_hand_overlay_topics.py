"""Every topic ``udp_hand_node`` declares is set, absolutely, in each robot overlay.

The failure is silent: the robot launches use ``namespace=""`` and the node declares relative
names, so a key an overlay leaves out resolves to a global topic (``/estop``, not
``/p1b/estop``) wired to nothing — ``estop_topic`` shipped that way. So the key list comes from
the node's ``"*_topic"`` declarations (``declare_parameter`` / ``declare_once``), scanned as
text with comments stripped and known keys required before the result is trusted.

A config run through ``udp_hand.launch.py`` (``namespace:=``) is the opposite: every topic
stays relative, and with two hands an absolute one is refused at configure.
"""

from __future__ import annotations

import os
import re

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

# Profile → (overlay a robot launch gives udp_hand_node, the robot's namespace; p2_left is p2).
OVERLAYS = {
    "ur5e_p1a": ("udp_hand_node_p1a.yaml", "/p1a/"),
    "ur5e_p1b": ("udp_hand_node_p1b.yaml", "/p1b/"),
    "p2": ("udp_hand_node_p2.yaml", "/p2/"),
    "p2_left": ("udp_hand_node_p2.yaml", "/p2/"),
}

# Profile → hand config run through udp_hand.launch.py params_file with namespace:=.
NAMESPACED_CONFIGS = {
    "b7_p2": "udp_hand_node_p2.yaml",
}

# Long-shipped keys: a scan that misses them is broken.
SCANNER_CANARIES = {"command_topic", "joint_state_topic"}


def _node_source() -> str:
    """``udp_hand_node_lifecycle.cpp`` with comments stripped (repo source, not install)."""
    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.dirname(os.path.dirname(here))
    path = os.path.join(repo, "udp_hand_driver", "src", "udp_hand_node_lifecycle.cpp")
    with open(path) as handle:
        text = handle.read()
    # One pass over strings and both comment kinds: block-first stripping would take the `/*` in
    # a line comment's "/hand/*" as an opener.
    token = re.compile(r'"(?:\\.|[^"\\\n])*"|//[^\n]*|/\*.*?\*/', re.DOTALL)
    return token.sub(lambda m: m.group(0) if m.group(0).startswith('"') else "", text)


@pytest.fixture(scope="module")
def declared_topics() -> set[str]:
    keys = set(re.findall(r'declare_(?:parameter|once)\(\s*"([^"]+_topic)"', _node_source()))
    missing = SCANNER_CANARIES - keys
    assert not missing, (
        f"declare_parameter scan found none of {sorted(missing)} — the scanner is "
        f"broken, not the config. Found {sorted(keys)}."
    )
    # The key this test exists for.
    assert "estop_topic" in keys, f"scan no longer finds estop_topic — test is vacuous: {keys}"
    return keys


def _params(profile: str, filename: str) -> dict:
    share = get_package_share_directory("integrated_bringup")
    with open(os.path.join(share, "config", profile, filename)) as handle:
        return yaml.safe_load(handle)["/**"]["ros__parameters"]


@pytest.mark.parametrize("profile", sorted(OVERLAYS))
def test_every_declared_topic_is_set_under_the_robot_namespace(
    profile: str, declared_topics: set[str]
) -> None:
    filename, prefix = OVERLAYS[profile]
    params = _params(profile, filename)
    for key in sorted(declared_topics):
        assert key in params, (
            f"{filename}: '{key}' is not set — under namespace=\"\" the "
            "node's relative default resolves to a global topic nothing on this "
            "robot uses"
        )
        value = params[key]
        assert isinstance(value, str) and value.startswith(prefix), (
            f"{filename}: '{key}' = {value!r} must be an absolute name under {prefix}"
        )


@pytest.mark.parametrize("profile", sorted(NAMESPACED_CONFIGS))
def test_namespaced_config_leaves_every_topic_relative(
    profile: str, declared_topics: set[str]
) -> None:
    filename = NAMESPACED_CONFIGS[profile]
    params = _params(profile, filename)
    absolute = {
        key: params[key]
        for key in sorted(declared_topics)
        if isinstance(params.get(key), str) and params[key].startswith("/")
    }
    assert not absolute, (
        f"{filename}: {absolute} — this file runs under namespace:=, where an absolute "
        "topic escapes the namespace (and two hands refuse it at configure)"
    )


def test_p2_sides_agree_on_the_launch_build_time_values() -> None:
    """robot_p2 / sim_p2 ``side:=`` picks the profile at run time, but launch-argument defaults come
    from the right hand's files (``sil_mode``, ``max_log_sessions``, the fake firmware's
    ``protocol_version`` / ``cmd_ack``), so the two must agree; each driver names its own side.
    """
    right = _params("p2", "udp_hand_node_p2.yaml")
    left = _params("p2_left", "udp_hand_node_p2.yaml")
    for key in ("sil_mode", "protocol_version", "cmd_ack"):
        assert right[key] == left[key], key
    assert right["hand_sides"] == ["right"]
    assert left["hand_sides"] == ["left"]
    assert (
        _params("p2", "_base.yaml")["max_log_sessions"]
        == _params("p2_left", "_base.yaml")["max_log_sessions"]
    )
