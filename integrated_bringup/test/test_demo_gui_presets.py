"""demo GUI hand presets (pure Python, no Tk).

#137 finding 3: a preset whose positions_deg length differs from the hand DoF is refused,
not published as a RobotTarget with mismatched joint_names / joint_target.
"""

import json
import math
import types
from pathlib import Path

import pytest
import yaml

from integrated_bringup.demo_gui import config
from integrated_bringup.demo_gui.config import (
    default_presets_for,
    preset_hand_targets,
    read_only_gain_rows,
    superseded_default_presets,
)
from integrated_bringup.demo_gui.discovery import (
    P2_MIRROR_SIGNS,
    ROBOT_PROFILES,
    RobotProfile,
)

_CONFIG = Path(__file__).resolve().parents[1] / "config"


@pytest.mark.parametrize("dof", [10, 16], ids=["10dof", "16dof"])
def test_default_presets_lengths(dof):
    presets = default_presets_for(dof)
    assert presets  # non-empty
    for name, data in presets.items():
        assert len(data["positions_deg"]) == dof, name


def test_default_presets_returns_deep_copy():
    a = default_presets_for(10)
    a["open_flat"]["positions_deg"][0] = 99.0
    b = default_presets_for(10)
    # must not leak into the module constant
    assert b["open_flat"]["positions_deg"][0] == 0.0


def test_preset_hand_targets_rejects_length_mismatch():
    preset = {"positions_deg": [0.0] * 10}
    # 10-DoF preset against a 16-DoF hand → rejected
    assert preset_hand_targets(preset, 16) is None
    # matching length → radians-ready float list of the right size
    result = preset_hand_targets(preset, 10)
    assert result is not None
    assert len(result) == 10
    assert all(isinstance(v, float) for v in result)


def test_preset_hand_targets_missing_positions_rejected():
    assert preset_hand_targets({}, 10) is None
    assert preset_hand_targets({"grasp_time": 1.0}, 16) is None


def test_default_presets_pass_their_own_guard():
    # every shipped default must survive the publish guard for its target hand
    for hand_dof in (10, 16):
        for name, data in default_presets_for(hand_dof).items():
            assert preset_hand_targets(data, hand_dof) is not None, name


# p2: a 10-joint hand that is not the 10-DoF roster's hand. p2 = the right hand.
@pytest.fixture(params=["p2", "p2_left"])
def p2_robot(request) -> str:
    return request.param


def _p2(robot: str):
    profile = RobotProfile.for_robot(robot)
    return profile.preset_token(), profile.shape.hand_dof


def test_p2_has_its_own_roster_of_the_right_length(p2_robot):
    scope, hand_dof = _p2(p2_robot)
    presets = default_presets_for(hand_dof, scope)
    assert presets != default_presets_for(hand_dof)
    assert {data["type"] for data in presets.values()} == {"open", "close"}
    for name, data in presets.items():
        assert preset_hand_targets(data, hand_dof) is not None, name


def test_p2_mid_pose_is_the_simulators_initial_qpos(p2_robot):
    """The flexed pose is one this hand is known to reach, not another hand's numbers."""
    scope, hand_dof = _p2(p2_robot)
    sim = yaml.safe_load((_CONFIG / p2_robot / "mujoco_simulator.yaml").read_text())
    found = []

    def _walk(node):
        if isinstance(node, dict):
            for key, value in node.items():
                if key == "initial_qpos":
                    found.append(value)
                _walk(value)
        elif isinstance(node, list):
            for value in node:
                _walk(value)

    _walk(sim)
    assert len(found) == 1
    mid = default_presets_for(hand_dof, scope)["mid_pose"]["positions_deg"]
    assert [math.radians(d) for d in mid] == [pytest.approx(q, abs=1e-3) for q in found[0]]


def test_p2_roster_never_asks_a_joint_past_the_side_it_flexes_toward(p2_robot):
    """Per joint, the sign of the sim's mid pose (0 = either). The 10-DoF roster fails
    this on negative-flexing joints, so p2 may not inherit it."""
    scope, hand_dof = _p2(p2_robot)
    presets = default_presets_for(hand_dof, scope)
    mid = presets["mid_pose"]["positions_deg"]
    for name, data in presets.items():
        for value, reference in zip(data["positions_deg"], mid, strict=True):
            assert value * reference >= 0.0, name
    generic = default_presets_for(hand_dof)["power_grasp"]["positions_deg"]
    assert any(v * r < 0.0 for v, r in zip(generic, mid, strict=True))


def test_scope_roster_is_a_deep_copy_and_unknown_scope_falls_back_to_dof(p2_robot):
    scope, hand_dof = _p2(p2_robot)
    a = default_presets_for(hand_dof, scope)
    a["open_flat"]["positions_deg"][0] = 99.0
    assert default_presets_for(hand_dof, scope)["open_flat"]["positions_deg"][0] == 0.0
    assert default_presets_for(10, "ur5e_p1b") == default_presets_for(10)
    assert default_presets_for(16, "") == default_presets_for(16)


def test_only_an_untouched_generic_file_is_replaced(p2_robot):
    scope, hand_dof = _p2(p2_robot)
    generic = default_presets_for(hand_dof)
    assert superseded_default_presets(generic, hand_dof, scope) == default_presets_for(
        hand_dof, scope
    )
    edited = default_presets_for(hand_dof)
    edited["power_grasp"]["grasp_time"] = 3.0
    assert superseded_default_presets(edited, hand_dof, scope) is None
    added = default_presets_for(hand_dof)
    added["mine"] = {"type": "close", "positions_deg": [0.0] * 10, "grasp_time": 1.0}
    assert superseded_default_presets(added, hand_dof, scope) is None
    # The scope's own roster, and any other profile's file, are left alone.
    assert (
        superseded_default_presets(default_presets_for(hand_dof, scope), hand_dof, scope) is None
    )
    assert superseded_default_presets(generic, hand_dof, "ur5e_p1b") is None


def test_each_p2_side_mirrors_from_the_other():
    right, left = RobotProfile.for_robot("p2"), RobotProfile.for_robot("p2_left")
    assert (right.side, left.side) == ("right", "left")
    assert (right.mirror_robot, left.mirror_robot) == ("p2_left", "p2")
    assert right.mirror_signs == left.mirror_signs == P2_MIRROR_SIGNS
    assert len(P2_MIRROR_SIGNS) == right.shape.hand_dof == left.shape.hand_dof
    assert set(P2_MIRROR_SIGNS) == {-1.0, 1.0}
    # Every other profile has neither a side nor a mirror.
    for key, profile in ROBOT_PROFILES.items():
        if key not in ("p2", "p2_left"):
            assert (profile.side, profile.mirror_robot, profile.mirror_signs) == ("", "", ())
        elif profile.mirror_robot:
            assert ROBOT_PROFILES[profile.mirror_robot].mirror_robot == key


def _shipped_presets(robot):
    path = _CONFIG / robot / "demo_gui" / "hand_presets.json"
    return json.loads(path.read_text()) if path.exists() else None


def test_the_mirror_follows_the_hardware_postures():
    """The sign vector against the shipped postures: an exact-magnitude pair is reproduced,
    otherwise each joint clear of zero (near zero cannot tell) agrees in sign."""
    right, left = _shipped_presets("p2"), _shipped_presets("p2_left")
    if right is None or left is None:
        pytest.skip("a p2 hand ships no postures")
    mirrored, skipped = config.mirror_presets(right, P2_MIRROR_SIGNS, "right", "left")
    assert not skipped
    pairs = sorted(set(right) & set(left))
    assert pairs, "the two hands ship no preset of the same name"
    for name in pairs:
        src, rec, mir = (p[name]["positions_deg"] for p in (right, left, mirrored))
        if all(abs(abs(a) - abs(b)) <= 0.01 for a, b in zip(src, rec, strict=True)):
            assert mir == pytest.approx(rec, abs=0.01), name
        for joint, (a, b) in enumerate(zip(mir, rec, strict=True)):
            if abs(a) >= 0.5 and abs(b) >= 0.5:
                assert a * b > 0, f"{name} joint {joint}: mirrored {a} vs recorded {b}"


def test_mirror_presets_tags_copies_and_round_trips():
    source = {
        "pose": {
            "type": "close",
            "positions_deg": [10.0, -20.0, 0.0, 5.0, 0.0, 30.0, -1.5, 2.0, 3.0, 4.0],
            "grasp_time": 1.5,
            "controller": "hand_joint_controller",
        }
    }
    mirrored, skipped = config.mirror_presets(source, P2_MIRROR_SIGNS, "right", "left")
    assert not skipped
    pose = mirrored["pose"]
    src = source["pose"]["positions_deg"]
    assert pose["positions_deg"] == [s * v for s, v in zip(P2_MIRROR_SIGNS, src, strict=True)]
    # no -0.0 in the file
    assert all(math.copysign(1.0, v) > 0 for v in pose["positions_deg"] if v == 0.0)
    assert pose[config.PRESET_SIDE_KEY] == "left"
    assert {k: v for k, v in pose.items() if k not in ("positions_deg", "side")} == {
        k: v for k, v in source["pose"].items() if k != "positions_deg"
    }
    assert config.PRESET_SIDE_KEY not in source["pose"]  # the source is untouched
    back, _ = config.mirror_presets(mirrored, P2_MIRROR_SIGNS, "left", "right")
    assert back["pose"]["positions_deg"] == source["pose"]["positions_deg"]
    assert back["pose"][config.PRESET_SIDE_KEY] == "right"


@pytest.mark.parametrize(
    "preset",
    [
        {"positions_deg": [0.0] * 9},
        {"positions_deg": [0.0] * 9 + [float("nan")]},
        {"positions_deg": [0.0] * 9 + [True]},
        {"positions_deg": [0.0] * 9 + ["1"]},
        {"positions_deg": [0.0] * 10, "side": "left"},  # already the target hand's
        {"grasp_time": 1.0},
        "not a preset",
    ],
)
def test_mirror_presets_skips_what_it_cannot_mirror(preset):
    mirrored, skipped = config.mirror_presets(
        {"bad": preset, "ok": {"positions_deg": [1.0] * 10}}, P2_MIRROR_SIGNS, "right", "left"
    )
    assert skipped == ["bad"]
    assert list(mirrored) == ["ok"]


def test_presets_tagged_for_the_other_hand_are_refused():
    presets = {
        "legacy": {"positions_deg": [0.0] * 10},
        "mine": {"positions_deg": [0.0] * 10, "side": "left"},
        "theirs": {"positions_deg": [0.0] * 10, "side": "right"},
    }
    assert config.presets_refused_for_side(presets, "left") == ["theirs"]
    assert config.presets_refused_for_side(presets, "right") == ["mine"]
    # A profile that is not one side of a pair compares nothing.
    assert config.presets_refused_for_side(presets, "") == []
    # The shipped rosters are untagged: accepted on either side.
    for robot in ("p2", "p2_left"):
        scope, hand_dof = _p2(robot)
        assert config.presets_refused_for_side(default_presets_for(hand_dof, scope), "left") == []


def test_a_second_refusal_does_not_overwrite_the_first_set_aside_file(tmp_path):
    path = str(tmp_path / "hand_presets_p2_left.json")
    assert config.refused_preset_path(path) == path + ".refused"
    (tmp_path / "hand_presets_p2_left.json.refused").write_text("{}")
    assert config.refused_preset_path(path) == path + ".refused.1"
    (tmp_path / "hand_presets_p2_left.json.refused.1").write_text("{}")
    assert config.refused_preset_path(path) == path + ".refused.2"


# Gains panel: read-only rows. app imports Tk, so it is imported inside the tests.
def _gui():
    from integrated_bringup.demo_gui.app import DemoControllerGUI

    return DemoControllerGUI


class _Var:
    def __init__(self, value=""):
        self.value = value

    def get(self):
        return self.value

    def set(self, value):
        self.value = value


class _Entry(_Var):
    """The Entry / Label surface the preset and gain paths use."""

    def __init__(self, value=""):
        super().__init__(value)
        self.options = {"state": "normal", "text": value}

    def cget(self, key):
        return self.options[key]

    def config(self, **kwargs):
        self.options.update(kwargs)

    def delete(self, *_args):
        self.value = ""

    def insert(self, _index, text):
        self.value += text


def _bind(state, *names):
    for name in names:
        setattr(state, name, types.MethodType(getattr(_gui(), name), state))


def _logger(lines=None):
    record = (lambda _m: None) if lines is None else lines.append
    return lambda: types.SimpleNamespace(info=record, warn=record, error=record)


def _preset_gui(tmp_path, robot="p2_left"):
    """The preset store of one p2 hand, saving for real into ``tmp_path``."""
    profile = RobotProfile.for_robot(robot)
    sent = []
    publisher = types.SimpleNamespace(publish=sent.append)
    gui = types.SimpleNamespace(
        _profile=profile,
        _shape=profile.shape,
        _presets={},
        _preset_path=str(tmp_path / "hand_presets.json"),
        _shipped_presets=None,
        _refresh_preset_tree=lambda: None,
        get_logger=_logger(),
        hand_cmd_pub=publisher,
        robot_cmd_pub=publisher,
        sent=sent,
    )
    _bind(gui, "_save_presets_to_file", "_confirm_preset_overwrite", "_mirror_profile")
    return gui


@pytest.mark.parametrize("handler", ["_save_current_as_preset", "_save_target_as_preset"])
def test_a_saved_preset_is_tagged_with_this_hand(tmp_path, handler):
    """Untagged, the other hand's GUI would accept and play it unmirrored."""
    gui = _preset_gui(tmp_path)
    dof = gui._shape.hand_dof
    gui._preset_name_entry = _Var("mine")
    gui._preset_time_entry = _Var("1.0")
    gui._preset_type_var = _Var("close")
    gui._preset_include_robot_var = _Var(False)
    gui._hand_target_entries = [_Var("1.0")] * dof
    gui.current_hand_positions = [0.0] * dof

    getattr(_gui(), handler)(gui)

    saved = json.loads(Path(gui._preset_path).read_text())
    assert saved["mine"][config.PRESET_SIDE_KEY] == "left"


def test_import_mirrors_into_this_hand_and_publishes_nothing(tmp_path, monkeypatch):
    """Import edits the store only: a mirrored posture moves the hand when sent, not before."""
    from integrated_bringup.demo_gui import app

    source = {"pose": {"positions_deg": [10.0] * 10, "grasp_time": 1.0, "side": "right"}}
    source_path = tmp_path / "other_hand.json"
    source_path.write_text(json.dumps(source))
    monkeypatch.setattr(app, "_resolve_preset_path", lambda _token: str(source_path))
    gui = _preset_gui(tmp_path)

    _gui()._import_mirrored_presets(gui)

    pose = json.loads(Path(gui._preset_path).read_text())["pose"]
    assert pose["positions_deg"] == [10.0 * s for s in P2_MIRROR_SIGNS]
    assert pose[config.PRESET_SIDE_KEY] == "left"
    assert gui.sent == []


def test_loading_the_other_hands_file_refuses_it_and_sets_it_aside(tmp_path):
    gui = _preset_gui(tmp_path)
    theirs = json.dumps({"theirs": {"positions_deg": [0.0] * 10, "side": "right"}})
    Path(gui._preset_path).write_text(theirs)

    loaded = _gui()._load_presets(gui)

    assert "theirs" not in loaded
    assert Path(gui._preset_path + ".refused").read_text() == theirs
    assert json.loads(Path(gui._preset_path).read_text()) == loaded


def test_read_only_rows_follow_the_dispatch_row_by_row():
    for ctrl, defs in config.GAIN_DEFS.items():
        flags = read_only_gain_rows(ctrl)
        assert len(flags) == len(defs), ctrl
        expected = [
            config.GAIN_PARAM_DISPATCH[ctrl][label][1] is config._read_only for label, *_ in defs
        ]
        assert flags == expected, ctrl
    caps = [
        label
        for (label, *_), flag in zip(
            config.GAIN_DEFS["demo_joint_controller"],
            read_only_gain_rows("demo_joint_controller"),
            strict=True,
        )
        if flag
    ]
    assert caps == ["robot_max_traj_vel", "hand_max_traj_vel"]
    assert read_only_gain_rows("no_such_controller") == []


_CTRL = "demo_joint_controller"  # has read-only cap rows between writable ones


def _gains_gui(client):
    defs = config.GAIN_DEFS[_CTRL]
    panel = {
        "entries": [[_Entry("1") for _ in range(size)] for _l, size, *_ in defs],
        "applied_labels": [[_Entry("old") for _ in range(size)] for _l, size, *_ in defs],
        "is_bool": [is_bool for _l, _s, _d, is_bool, _g in defs],
    }
    gui = types.SimpleNamespace(
        selected_ctrl=_Var(_CTRL),
        _gain_entries=panel["entries"],
        _gain_is_bool=panel["is_bool"],
        _gains_panels={_CTRL: panel},
        _tauff_source_combos={},
        _gains_result_var=_Var(),
        _gains_result_label=_Entry(),
        _catalog=types.SimpleNamespace(display_label=lambda _k: "Joint"),
        _get_param_client=lambda _c: client,
        root=types.SimpleNamespace(after=lambda _ms, fn, *args: fn(*args)),
        get_logger=_logger(),
    )
    _bind(gui, "_show_applied_gains", "_set_gains_result", "_fill_gains_from_data")
    return gui


def _answered(response):
    """A future that is already done; ``response`` may be the exception it raises."""

    def _result():
        if isinstance(response, Exception):
            raise response
        return response

    future = types.SimpleNamespace(result=_result)
    future.add_done_callback = lambda cb: cb(future)
    return future


def _applied_texts(gui):
    return [
        [label.cget("text") for label in row] for row in gui._gains_panels[_CTRL]["applied_labels"]
    ]


@pytest.mark.parametrize(
    ("answer", "shown"),
    [
        (types.SimpleNamespace(successful=True, reason=""), "applied "),
        (types.SimpleNamespace(successful=False, reason="too big"), "nothing applied: too big"),
        (RuntimeError("cm died"), "apply failed: cm died"),
        (None, "unavailable"),  # parameter services not up
    ],
    ids=["accepted", "refused", "failed", "unavailable"],
)
def test_apply_reports_on_the_panel_and_mirrors_only_what_was_accepted(answer, shown):
    """The mirror must not show a refused value, nor a read-only cap that was not sent."""
    response = answer if isinstance(answer, Exception) else types.SimpleNamespace(result=answer)
    client = types.SimpleNamespace(
        services_are_ready=lambda: answer is not None,
        set_parameters_atomically=lambda _params: _answered(response),
    )
    gui = _gains_gui(client)

    _gui()._publish_gains(gui)

    assert shown in gui._gains_result_var.get()
    accepted = getattr(answer, "successful", False)
    for texts, read_only in zip(_applied_texts(gui), read_only_gain_rows(_CTRL), strict=True):
        assert all((t == "old") is (read_only or not accepted) for t in texts), texts


def test_load_gain_fills_the_panel_it_asked_for_and_its_mirror():
    """The answer is late: it must land in the asked controller's panel even after the
    selection moved on, read-only caps included."""
    dispatch = config.GAIN_PARAM_DISPATCH[_CTRL]
    sizes = [size for _l, size, *_ in config.GAIN_DEFS[_CTRL]]
    values = [
        types.SimpleNamespace(
            double_value=2.0,
            double_array_value=[2.0] * size,
            integer_value=2,
            bool_value=True,
            string_value="",
        )
        for size in sizes
    ]
    assert len(values) == len(dispatch)
    replies = []
    future = types.SimpleNamespace(
        result=lambda: types.SimpleNamespace(values=values), add_done_callback=replies.append
    )
    client = types.SimpleNamespace(
        services_are_ready=lambda: True, get_parameters=lambda _names: future
    )
    gui = _gains_gui(client)

    _gui()._request_load_gains(gui)
    gui.selected_ctrl.set("demo_task_controller")
    replies[0](future)

    panel = gui._gains_panels[_CTRL]
    for row, texts, is_bool in zip(
        panel["entries"], _applied_texts(gui), panel["is_bool"], strict=True
    ):
        assert [e.get() for e in row] == ([1] if is_bool else ["2.0000"] * len(row))
        assert texts == (["ON"] if is_bool else ["2.0000"] * len(row))
