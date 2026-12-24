"""Unit tests for the demo GUI's Hand Joint panel.

``hand_joint_controller`` (profile p2) declares a ``mode`` parameter —
``tracking`` / ``damping`` / ``damping_feedforward`` — and refuses every
``joint_goal`` while it is not ``tracking``. What these tests hold:

- the pure decisions in ``demo_gui.hand_joint`` (answer parsing, readout text,
  the fail-open send guard) and that the mode tuple agrees with the C++ header,
  read from its source rather than copied,
- the Gains rows (``dynamics_feedforward.*``, ``trajectory_speed``) and that they reach
  GAIN_DEFS only through the profile-scoped registration, bool row included,
- the ``app.py`` methods driven over a duck-typed state: no hand publish path
  sends while goals are refused, the Hand Joint / Virtual TCP / Grasp gates are
  repainted on selection, poll and active change, Set Mode is one atomic set
  whose refusal is shown verbatim.

Tk layout is checked at runtime (verify skill), as for every other panel.
"""

from __future__ import annotations

import inspect
import re
import threading
import types
from pathlib import Path

import pytest
from rcl_interfaces.msg import ParameterType

from integrated_bringup.demo_gui import config
from integrated_bringup.demo_gui.catching import CATCHING_CONFIG_KEY
from integrated_bringup.demo_gui.discovery import RobotProfile
from integrated_bringup.demo_gui.hand_joint import (
    HAND_JOINT_FF_BLOCK,
    HAND_JOINT_FF_LEAVES,
    HAND_JOINT_GAIN_LAYOUT,
    HAND_JOINT_MODE_PARAM,
    HAND_JOINT_MODES,
    HAND_JOINT_OWNERS,
    HAND_JOINT_READOUT,
    format_mode_readout,
    goal_block_reason,
    hand_joint_gain_rows,
    parse_mode,
)
from integrated_bringup.demo_gui.param_readout import CachedParamReadout
from integrated_bringup.demo_gui.preset_speed import HAND_JOINT_SPEED_PARAMS
from integrated_bringup.demo_gui.preset_toggle import PresetToggleState

_HEADER = (
    Path(__file__).resolve().parents[1]
    / "include"
    / "integrated_bringup"
    / "controllers"
    / "hand_joint_controller.hpp"
)
_PARAMETERS_CPP = (
    Path(__file__).resolve().parents[1] / "src" / "controllers" / "hand_joint" / "parameters.cpp"
)

_STRING = ParameterType.PARAMETER_STRING


def _value(type_: int, string_value: str = ""):
    return types.SimpleNamespace(type=type_, string_value=string_value)


# ── the C++ side is the owner ────────────────────────────────────────────────


def test_modes_are_the_literals_of_the_cpp_header():
    """ParseHandJointMode / HandJointModeName own the names. Pending on the
    header while it does not spell all three literals."""
    src = _HEADER.read_text()
    for mode in HAND_JOINT_MODES:
        assert f'"{mode}"' in src, f"{_HEADER.name} does not spell the mode '{mode}'"
    assert HAND_JOINT_MODES[0] == "tracking"  # the default and the only goal-accepting mode


def test_ff_names_are_the_literals_of_the_cpp_sources():
    """kHandJointFfBlockKey owns the block name, parameters.cpp the leaves (it
    declares and accepts each as ``key + ".<leaf>"``). The constant is matched,
    not searched for: the header's comments spell the block name too."""
    m = re.search(r'kHandJointFfBlockKey\s*=\s*"([^"]+)"', _HEADER.read_text())
    assert m, f"{_HEADER.name} does not define kHandJointFfBlockKey"
    assert m.group(1) == HAND_JOINT_FF_BLOCK
    src = _PARAMETERS_CPP.read_text()
    for leaf in HAND_JOINT_FF_LEAVES:
        assert f'declare(key + ".{leaf}"' in src, f"parameters.cpp does not declare '{leaf}'"
        assert f'name == key + ".{leaf}"' in src, f"parameters.cpp does not accept '{leaf}'"
    params = {r.param for r in hand_joint_gain_rows()}
    assert {f"{HAND_JOINT_FF_BLOCK}.{leaf}" for leaf in HAND_JOINT_FF_LEAVES} <= params


def test_the_owners_are_the_controllers_that_declare_the_mode():
    """The GUI reads and sets ``mode`` only on an owner; the C++ says who declares it."""
    declaring = {
        "hand_joint_controller" if d.name == "hand_joint" else f"demo_{d.name}_controller"
        for d in _PARAMETERS_CPP.parents[1].iterdir()
        if (d / "parameters.cpp").is_file()
        and re.search(
            rf'declare[\w<>:]*\(\s*"{HAND_JOINT_MODE_PARAM}"', (d / "parameters.cpp").read_text()
        )
    }
    assert declaring == HAND_JOINT_OWNERS
    assert set(RobotProfile.for_robot("p2").extra_switchable_controllers) >= HAND_JOINT_OWNERS


# ── pure decisions ───────────────────────────────────────────────────────────


@pytest.mark.parametrize("mode", HAND_JOINT_MODES)
def test_parse_mode_reads_each_whitelisted_mode(mode):
    assert parse_mode([_value(_STRING, mode)]) == mode


@pytest.mark.parametrize(
    "answer",
    [
        [],
        [_value(0)],  # PARAMETER_NOT_SET: read before configure
        [_value(_STRING, "fixed")],  # off-whitelist
        [_value(ParameterType.PARAMETER_BOOL, "tracking")],  # wrong type
        [_value(_STRING, "tracking"), _value(_STRING, "tracking")],
    ],
)
def test_parse_mode_returns_unknown_instead_of_a_guess(answer):
    assert parse_mode(answer) is None


def test_readout_spec_reads_mode_from_owners_only():
    assert HAND_JOINT_READOUT.params == (HAND_JOINT_MODE_PARAM,)
    assert HAND_JOINT_READOUT.owners == HAND_JOINT_OWNERS
    assert HAND_JOINT_READOUT.unknown is None


def test_readout_text_names_each_mode_and_unknown():
    assert format_mode_readout(None) == "current: unknown"
    for mode in HAND_JOINT_MODES:
        assert mode in format_mode_readout(mode)


def test_goal_guard_blocks_only_the_damping_modes():
    assert goal_block_reason("damping") == "mode is damping: joint goals are refused"
    assert "damping_feedforward" in goal_block_reason("damping_feedforward")
    assert goal_block_reason("tracking") == ""


def test_goal_guard_fails_open_on_unknown():
    assert goal_block_reason(None) == ""


# ── Gains rows ───────────────────────────────────────────────────────────────


def test_gain_rows_match_what_the_controller_declares_and_accepts():
    """A row the node does not declare fails Load/Apply; a wrong kind is refused as a type
    error; a read-only mismatch either drops a writable value or sends a cap."""
    src = _PARAMETERS_CPP.read_text()
    block = re.search(r'kHandJointFfBlockKey\s*=\s*"([^"]+)"', _HEADER.read_text()).group(1)

    def full(key_prefix: str, name: str) -> str:
        return block + name if key_prefix else name

    declared = {
        full(m.group(1), m.group(2)): "/*read_only=*/true" in m.group(3)
        for m in re.finditer(r'declare\(\s*(key \+ )?"([^"]+)"(.*?)\);', src, re.S)
    }
    kinds = {
        full(m.group(1), m.group(2)): m.group(3)
        for m in re.finditer(r'name == (key \+ )?"([^"]+)"\)\s*\{[^;]*?p\.as_(\w+)\(\)', src, re.S)
    }
    rows = {r.param: r for r in hand_joint_gain_rows()}
    assert set(rows) >= {f"{block}.{leaf}" for leaf in HAND_JOINT_FF_LEAVES}
    assert set(rows) >= set(HAND_JOINT_SPEED_PARAMS)
    for param, row in rows.items():
        assert param in declared, f"parameters.cpp does not declare '{param}'"
        assert row.read_only == declared[param], param
        if not row.read_only:
            assert row.is_bool == (kinds[param] == "bool"), param
    assert {r.group for r in rows.values()} == {g for row in HAND_JOINT_GAIN_LAYOUT for g in row}


def test_no_static_gain_entry_leaks_the_controller_into_every_profile():
    assert "hand_joint_controller" not in config.GAIN_DEFS


def test_registration_builds_the_bool_row_and_setters():
    ctrl = "hand_joint_controller_test_only"
    try:
        config.register_scalar_gain_schema(ctrl, hand_joint_gain_rows(), HAND_JOINT_GAIN_LAYOUT)
        defs = {label: is_bool for label, _n, _d, is_bool, _g in config.GAIN_DEFS[ctrl]}
        assert defs["enabled"] is True
        assert defs["gravity_gain [0-2]"] is False
        dispatch = config.GAIN_PARAM_DISPATCH[ctrl]
        name, setter = dispatch["enabled"]
        assert name == "dynamics_feedforward.enabled"
        assert setter([1.0]) == (config.Parameter.Type.BOOL, True)
        assert setter([0.0]) == (config.Parameter.Type.BOOL, False)
        assert dispatch["gravity_gain [0-2]"] == (
            "dynamics_feedforward.gravity_gain",
            config._set_double,
        )
        assert dispatch["inertia_gain [0-2]"] == (
            "dynamics_feedforward.inertia_gain",
            config._set_double,
        )
        assert dispatch["max_traj_velocity [rad/s]"][1] is config._read_only
    finally:
        for table in (
            config.GAIN_DEFS,
            config.GAIN_ROW_NAMES,
            config.GAIN_PARAM_DISPATCH,
            config.GAIN_GROUP_LAYOUT,
        ):
            table.pop(ctrl, None)


# ── app.py wiring ────────────────────────────────────────────────────────────

_OWNER = "hand_joint_controller"
_TASK = "demo_task_controller"
_JOINT = "demo_joint_controller"


class _Var:
    def __init__(self, value=""):
        self.value = value

    def get(self):
        return self.value

    def set(self, value):
        self.value = value


class _Widget(_Var):
    def __init__(self, state="normal"):
        super().__init__()
        self.kwargs = {"state": state}

    def config(self, **kwargs):
        self.kwargs.update(kwargs)


class _Publisher:
    def __init__(self):
        self.published = []

    def publish(self, msg):
        self.published.append(msg)

    def get_subscription_count(self):
        return 1


def _gui():
    from integrated_bringup.demo_gui.app import DemoControllerGUI

    return DemoControllerGUI


def _bind(state, *names):
    for name in names:
        setattr(state, name, types.MethodType(getattr(_gui(), name), state))


def _logger():
    return types.SimpleNamespace(
        info=lambda _m: None, warn=lambda _m: None, error=lambda _m: None, debug=lambda _m: None
    )


def _hand_panel(selected: str, active: str, mode: str | None = None):
    """The widgets _apply_hand_joint_state drives, in a state it has to overwrite."""
    state = types.SimpleNamespace(
        selected_ctrl=_Var(selected),
        _active_ctrl=active,
        _hand_joint_modes={} if mode is None else {active: mode},
        _hand_joint_set_btn=_Widget("stale"),
        _hand_joint_load_btn=_Widget("stale"),
        _hand_joint_mode_combo=_Widget("stale"),
        _hand_joint_result_ctrl="",
        _hand_joint_result_var=_Var(),
        _hand_joint_result_label=_Widget(),
        _send_cmd_btn=_Widget("normal"),
        _send_block_var=_Var(),
        get_logger=_logger,
    )
    _bind(state, "_apply_hand_joint_state", "_hand_goal_block")
    return state


def test_the_module_publishes_a_hand_goal_from_one_place():
    """Lint: a second `hand_cmd_pub.publish` would be a path around the guard."""
    from integrated_bringup.demo_gui import app as app_module

    assert inspect.getsource(app_module).count("hand_cmd_pub.publish(") == 1


def _sender_state(mode: str, *, arm_dof: int):
    """What the hand senders read. The guard reads the ACTIVE controller's cached mode."""
    preset = {"type": "close", "positions_deg": [10.0, 20.0], "grasp_time": 1.0}
    if arm_dof:
        preset.update(controller=_JOINT, robot_target=[0.0] * arm_dof)
    state = types.SimpleNamespace(
        selected_ctrl=_Var(_JOINT),
        _active_ctrl=_JOINT,
        _hand_joint_modes={_JOINT: mode},
        _shape=types.SimpleNamespace(
            arm_dof=arm_dof,
            arm_joint_names=("a1", "a2")[:arm_dof],
            hand_dof=2,
            hand_motor_names=("thumb", "index"),
        ),
        _presets={"p": preset},
        estop_active=False,
        current_hand_positions=[0.0, 0.0],
        hand_cmd_pub=_Publisher(),
        robot_cmd_pub=_Publisher(),
        _owned_topics_lock=threading.Lock(),
        _owned_topics_ns="/" + _JOINT,
        _task_space_ready=lambda _ctrl: False,
        _hand_target_entries=[_Var("10.0"), _Var("20.0")],
        _set_hand_target_entries=lambda _v: None,
        _set_joint_target_entries=lambda _v: None,
        _get_param_client=lambda _c: types.SimpleNamespace(services_are_ready=lambda: False),
        _hand_step=types.SimpleNamespace(step_target=lambda _pose: [0.1, 0.2], last_error=""),
        _refresh_hand_step_panel=lambda: None,
        _toggle_in_flight=True,
        _preset_toggle=PresetToggleState(),
        get_logger=_logger,
    )
    _bind(
        state,
        "_hand_goal_block",
        "_publish_hand",
        "_send_preset",
        "_set_hand_speed_then",
        "_toggle_publishers_matched",
        "_toggle_complete",
    )
    return state


def _press(sender: str, mode: str):
    state = _sender_state(mode, arm_dof=2 if sender == "toggle" else 0)
    if sender == "send_command":
        _gui()._publish_target(state)
    elif sender == "preset":
        state._send_preset(preset_name="p")
    elif sender == "toggle":
        _gui()._wait_for_toggle_controller(state, "close", "p", _JOINT, float("inf"))
    else:
        # The step is only offered on the catching controller's publisher.
        state._owned_topics_ns = "/" + CATCHING_CONFIG_KEY
        _gui()._send_hand_step(state, None)
    return state


@pytest.mark.parametrize("sender", ["send_command", "preset", "hand_step", "toggle"])
@pytest.mark.parametrize(("mode", "sent"), [("tracking", 1), ("damping", 0)])
def test_no_hand_sender_publishes_while_goals_are_refused(sender, mode, sent):
    state = _press(sender, mode)

    assert len(state.hand_cmd_pub.published) == sent
    if sender == "toggle":
        # One-press toggle is all or nothing: a refused hand takes the arm with it.
        assert len(state.robot_cmd_pub.published) == sent


def _repaint_gui(selected: str, active: str):
    """All three gated panels, each still painted as before the event."""
    state = _hand_panel(selected, active, mode=None)
    state._hand_joint_modes = {_OWNER: "damping"}
    vars(state).update(
        _vtcp_load_btn=_Widget("stale"),
        _vtcp_apply_btn=_Widget("normal"),
        _vtcp_mode_combo=_Widget("readonly"),
        _vtcp_hint_var=_Var(),
        _vtcp_hint_label=_Widget(),
        _vtcp_result_ctrl="",
        _vtcp_result_var=_Var(),
        _grasp_mode_var=_Var(),
        _grasp_mode_label=_Widget(),
        _grasp_btn=_Widget("normal"),
        _release_btn=_Widget("normal"),
        _grasp_modes={_TASK: "contact_stop"},
        _grasp_mode_combo=_Widget(),
        _grasp_mode_apply_btn=_Widget(),
        _grasp_mode_seeded=None,
        _catalog=types.SimpleNamespace(latest=list, is_offline=lambda: False),
        _switchable_keys=(),  # no radio buttons to build: that part needs Tk
        _ctrl_btn_row=types.SimpleNamespace(winfo_children=list),
        _ctrl_status=_Var(),
        root=types.SimpleNamespace(after=lambda _ms, fn, *args: fn(*args)),
        _scene_world_known=True,
        _scene_world_gen=0,
        _dualarm_poses=types.SimpleNamespace(clear=lambda: None),
        _wired_groups=("", ""),
        _rewire_if_groups_changed=lambda: None,
        _on_active_reported=lambda _ctrl: None,
        _paint_active_status=lambda: None,
        _show_gains_panel=lambda _ctrl: None,
        _update_target_inputs_state=lambda _ctrl: None,
        _refresh_vtcp=lambda _ctrl: None,
        _refresh_hand_joint=lambda _ctrl: None,
    )
    state._vtcp_input_widgets = lambda: [state._vtcp_mode_combo, _Widget()]
    _bind(
        state,
        "_apply_vtcp_state",
        "_apply_grasp_mode",
        "_refresh_grasp_mode",
        "_on_ctrl_radio_change",
        "_refresh_controller_widgets",
        "_on_active_controller",
        "_sync_selected_to_active_controller",
    )
    state._grasp_mode_reader = CachedParamReadout(
        config.GRASP_MODE_READOUT,
        state._grasp_modes,
        get_client=lambda _c: None,  # cached: no round trip
        paint=state._apply_grasp_mode,
        defer=lambda fn, *args: fn(*args),
        logger=_logger,
    )
    return state


@pytest.mark.parametrize(
    ("event", "panel"),
    [
        ("selection", "hand_joint"),
        ("poll", "hand_joint"),
        ("active", "hand_joint"),
        ("selection", "vtcp"),
        ("poll", "vtcp"),
        ("active", "vtcp"),
        # The grasp mode follows the selection, not the active controller.
        ("selection", "grasp"),
        ("poll", "grasp"),
    ],
)
def test_the_gates_are_repainted_on_selection_poll_and_active_change(event, panel):
    """``active``: the newly active controller is the one already selected (select, then
    Switch), so the selection sync returns early and must not be what repaints."""
    selected = _OWNER if panel == "hand_joint" else _TASK
    state = _repaint_gui(selected, active=_JOINT if event == "active" else selected)

    if event == "selection":
        state._on_ctrl_radio_change()
    elif event == "poll":
        state._refresh_controller_widgets()
    else:
        state._on_active_controller(types.SimpleNamespace(data=selected))

    if panel == "hand_joint":
        assert state._send_cmd_btn.kwargs["state"] == "disabled"
        assert "damping" in state._send_block_var.get()
    elif panel == "vtcp":
        assert state._vtcp_apply_btn.kwargs["state"] == "disabled"
    else:
        assert state._grasp_btn.kwargs["state"] == "disabled"
        assert state._release_btn.kwargs["state"] == "disabled"


@pytest.mark.parametrize(
    ("selected", "active", "expected"),
    [
        # `mode` is accepted active or not, so the running owner stays open.
        (_OWNER, _OWNER, "normal"),
        (_TASK, _OWNER, "disabled"),
    ],
)
def test_the_gate_is_owner_only_not_inactive_only(selected, active, expected):
    state = _hand_panel(selected, active)
    state._apply_hand_joint_state()

    assert state._hand_joint_set_btn.kwargs["state"] == expected
    assert state._hand_joint_load_btn.kwargs["state"] == expected


@pytest.mark.parametrize(
    ("successful", "shown"),
    [(True, "mode set: damping"), (False, "refused: hand is mid-motion (reason 7)")],
)
def test_set_mode_is_one_atomic_set_with_the_refusal_verbatim(successful, shown):
    """The re-read is forced: a cached mode would keep the send guard on the old one."""
    sets, reads = [], []

    def _set(params):
        sets.append([(p.name, p.value) for p in params])
        result = types.SimpleNamespace(
            successful=successful, reason="hand is mid-motion (reason 7)"
        )
        done = types.SimpleNamespace(result=lambda: types.SimpleNamespace(result=result))
        done.add_done_callback = lambda cb: cb(done)
        return done

    def _get(names):
        reads.append(names)
        return types.SimpleNamespace(add_done_callback=lambda _cb: None)  # still in flight

    client = types.SimpleNamespace(
        services_are_ready=lambda: True, set_parameters_atomically=_set, get_parameters=_get
    )
    state = _hand_panel(_OWNER, _OWNER, mode="tracking")
    state.root = types.SimpleNamespace(after=lambda _ms, fn, *args: fn(*args))
    state._hand_joint_mode_combo.set("damping")
    state._get_param_client = lambda _c: client
    _bind(
        state,
        "_send_hand_joint_mode",
        "_after_hand_joint_set",
        "_set_hand_joint_result",
        "_refresh_hand_joint",
    )
    state._hand_joint_reader = CachedParamReadout(
        HAND_JOINT_READOUT,
        state._hand_joint_modes,
        get_client=state._get_param_client,
        paint=lambda _c, _m: None,
        defer=lambda fn, *args: fn(*args),
        logger=_logger,
    )

    state._send_hand_joint_mode()

    assert sets == [[(HAND_JOINT_MODE_PARAM, "damping")]]
    assert state._hand_joint_result_var.get() == shown
    assert reads == [[HAND_JOINT_MODE_PARAM]]
