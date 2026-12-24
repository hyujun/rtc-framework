"""Demo GUI grasp-mode readout, mode switch and Grasp/Release gating.

``~/grasp_command`` only reaches a GraspController under
``grasp_controller_type: "force_pi"``; in the other modes the GUI used to offer a
live-looking button whose press did nothing but a throttled WARN. The decision is
a pure function in ``demo_gui.config``; the ``app.py`` halves are driven as unbound
methods over a duck-typed state (the ``test_demo_gui_task_frame`` pattern).
"""

from __future__ import annotations

import inspect
import re
import types
from pathlib import Path

import pytest
from rclpy.parameter import Parameter

from integrated_bringup.demo_gui.config import (
    GRASP_MODE_FG_ACTIVE,
    GRASP_MODE_FG_BLOCKED,
    GRASP_MODE_FG_UNKNOWN,
    GRASP_MODE_OWNERS,
    GRASP_MODE_PARAM,
    GRASP_MODE_READOUT,
    GRASP_MODE_UNKNOWN,
    GRASP_MODES,
    NO_EXTERNAL_COMMAND_CONTROLLERS,
    grasp_command_enabled,
    grasp_mode_fg,
)
from integrated_bringup.demo_gui.param_readout import CachedParamReadout

JOINT = "demo_joint_controller"
TASK = "demo_task_controller"
WBC = "demo_wbc_controller"
# Policy-driven: no joint_goal subscription and no grasp_command srv.
INFERENCE = "demo_inference_controller"
# #469 S2: duplicates the task controller's hand lane, so gated the same way.
COMPLIANCE = "demo_compliance_controller"

# Literal, not derived from GRASP_MODE_OWNERS / the GUI whitelist: a list read from
# where the GUI reads it would agree with the GUI whatever either one did.
MODE_GATED = [JOINT, TASK, COMPLIANCE]
# The non-force_pi part of ParseGraspHandMode's whitelist (demo_shared_config.cpp).
BLOCKED_MODES = ["contact_stop", "none"]

_PACKAGE = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("ctrl", MODE_GATED)
def test_force_pi_enables_the_buttons(ctrl):
    enabled, text = grasp_command_enabled(ctrl, "force_pi")
    assert enabled is True
    assert "force_pi" in text


@pytest.mark.parametrize("ctrl", MODE_GATED)
@pytest.mark.parametrize("mode", BLOCKED_MODES)
def test_non_force_pi_disables_the_buttons(ctrl, mode):
    """The srv is inert here, and the label must name the mode actually running."""
    enabled, text = grasp_command_enabled(ctrl, mode)
    assert enabled is False
    assert mode in text


def test_the_mode_owners_are_the_controllers_that_declare_the_parameter():
    """An owner that does not declare it can never be read; a declarer that is not an
    owner gets live Grasp/Release buttons in an inert mode. MODE_GATED must cover them."""
    declaring = {
        f"demo_{d.name}_controller"
        for d in (_PACKAGE / "src" / "controllers").iterdir()
        if (d / "parameters.cpp").is_file()
        and re.search(
            rf'declare[\w<>:]*\(\s*"{GRASP_MODE_PARAM}"', (d / "parameters.cpp").read_text()
        )
    }
    assert declaring == GRASP_MODE_OWNERS
    assert set(MODE_GATED) == declaring


def test_wbc_is_not_gated_by_the_mode():
    """WBC handles GraspCommand in its own FSM and never declares the parameter."""
    assert WBC not in GRASP_MODE_OWNERS
    for mode in [GRASP_MODE_UNKNOWN, "force_pi", *BLOCKED_MODES]:
        enabled, _ = grasp_command_enabled(WBC, mode)
        assert enabled is True, f"WBC gated on mode={mode!r}"


def test_inference_has_no_grasp_path_and_does_not_fail_open():
    """No ``grasp_command`` srv at all: the absence is structural, not a failed
    query, so unlike test_unknown_mode_fails_open UNKNOWN must not reopen it."""
    assert INFERENCE not in GRASP_MODE_OWNERS
    for mode in [GRASP_MODE_UNKNOWN, "force_pi", *BLOCKED_MODES]:
        enabled, text = grasp_command_enabled(INFERENCE, mode)
        assert enabled is False, f"inference Grasp/Release enabled on mode={mode!r}"
        assert text, "a disabled button must carry its reason"
    # painted as inert rather than as an unresolved fetch
    assert grasp_mode_fg(INFERENCE, GRASP_MODE_UNKNOWN) == GRASP_MODE_FG_BLOCKED


def test_no_external_command_set_is_disjoint_from_the_mode_owners():
    """Overlap would let grasp_command_enabled's first branch shadow the second."""
    assert not (NO_EXTERNAL_COMMAND_CONTROLLERS & GRASP_MODE_OWNERS)


@pytest.mark.parametrize("ctrl", MODE_GATED)
def test_unknown_mode_fails_open(ctrl):
    """An unreachable parameter service must not make the GUI a second gate."""
    enabled, text = grasp_command_enabled(ctrl, GRASP_MODE_UNKNOWN)
    assert enabled is True
    assert "unknown" in text.lower()


def test_mode_colours_separate_the_three_states():
    assert grasp_mode_fg(JOINT, "force_pi") == GRASP_MODE_FG_ACTIVE
    assert grasp_mode_fg(JOINT, "contact_stop") == GRASP_MODE_FG_BLOCKED
    assert grasp_mode_fg(JOINT, "none") == GRASP_MODE_FG_BLOCKED
    # fail-open must not *look* like a confirmed force_pi
    assert grasp_mode_fg(JOINT, GRASP_MODE_UNKNOWN) == GRASP_MODE_FG_UNKNOWN
    assert grasp_mode_fg(WBC, GRASP_MODE_UNKNOWN) == GRASP_MODE_FG_ACTIVE


class _FakeVar:
    def __init__(self):
        self.value = None

    def set(self, v):
        self.value = v

    def get(self):
        return self.value


class _FakeWidget:
    def __init__(self):
        self.kwargs = {}

    def config(self, **kwargs):
        self.kwargs.update(kwargs)


class _FakeCombo(_FakeWidget, _FakeVar):
    """A widget that also carries a selection."""

    def __init__(self):
        super().__init__()
        self.value = GRASP_MODE_UNKNOWN


class _FakeLogger:
    def __init__(self):
        self.lines = []
        for level in ("info", "warn", "error", "debug"):
            setattr(self, level, lambda msg, level=level: self.lines.append((level, msg)))


def _gui():
    """Imported on use: app.py imports tkinter, which the config tests must not need."""
    from integrated_bringup.demo_gui.app import DemoControllerGUI

    return DemoControllerGUI


def _bind(state, *names):
    for name in names:
        setattr(state, name, types.MethodType(getattr(_gui(), name), state))


def _gui_state(selected: str):
    """Duck-typed stand-in for the Tk widgets _apply_grasp_mode drives."""
    state = types.SimpleNamespace(
        selected_ctrl=_FakeVar(),
        _grasp_mode_var=_FakeVar(),
        _grasp_mode_label=_FakeWidget(),
        _grasp_btn=_FakeWidget(),
        _release_btn=_FakeWidget(),
        _grasp_modes={},
        _grasp_mode_combo=_FakeCombo(),
        _grasp_mode_apply_btn=_FakeWidget(),
        _grasp_mode_result_var=_FakeVar(),
        _grasp_mode_result_label=_FakeWidget(),
        _grasp_mode_seeded=None,
    )
    state.selected_ctrl.set(selected)
    return state


@pytest.mark.parametrize("mode", BLOCKED_MODES)
def test_apply_disables_both_buttons(mode):
    state = _gui_state(JOINT)
    _gui()._apply_grasp_mode(state, JOINT, mode)

    assert state._grasp_btn.kwargs["state"] == "disabled"
    assert state._release_btn.kwargs["state"] == "disabled", "Release left live"
    assert mode in state._grasp_mode_var.get()
    assert state._grasp_mode_label.kwargs["fg"] == GRASP_MODE_FG_BLOCKED


def test_apply_enables_both_buttons_on_force_pi():
    state = _gui_state(TASK)
    _gui()._apply_grasp_mode(state, TASK, "force_pi")

    assert state._grasp_btn.kwargs["state"] == "normal"
    assert state._release_btn.kwargs["state"] == "normal"


def test_apply_ignores_a_result_for_a_deselected_controller():
    """The fetch is async: a late result must not paint over another controller."""
    state = _gui_state(TASK)
    _gui()._apply_grasp_mode(state, TASK, "contact_stop")
    assert state._grasp_btn.kwargs["state"] == "disabled"

    _gui()._apply_grasp_mode(state, JOINT, "force_pi")  # late, navigated away
    assert state._grasp_btn.kwargs["state"] == "disabled", "stale result re-enabled the button"
    assert "contact_stop" in state._grasp_mode_var.get()


def test_the_offered_modes_are_the_whitelist_in_enum_order():
    """A sequence, not a set: GraspHandMode declaration order is what the operator
    reads, and a reorder or duplicate must not pass."""
    header = (_PACKAGE / "include/integrated_bringup/support/demo_shared_config.hpp").read_text()
    source = (_PACKAGE / "src/support/demo_shared_config.cpp").read_text()
    enum = re.search(r"enum class GraspHandMode \{([^}]*)\}", header).group(1)
    names = dict(re.findall(r'case GraspHandMode::(\w+):\s*return "(\w+)";', source))
    whitelist = [names[e.strip()] for e in enum.split(",") if e.strip()]

    assert list(GRASP_MODES) == whitelist
    # the modes parametrised above as blocked are all of the others
    assert set(BLOCKED_MODES) == set(whitelist) - {"force_pi"}


@pytest.mark.parametrize("ctrl", MODE_GATED)
def test_apply_seeds_the_combobox_and_enables_the_switch(ctrl):
    state = _gui_state(ctrl)
    _gui()._apply_grasp_mode(state, ctrl, "contact_stop")

    assert state._grasp_mode_combo.get() == "contact_stop"
    # contact_stop is also the mode you switch out of: gating the switch locks you in
    assert state._grasp_btn.kwargs["state"] == "disabled"
    assert state._grasp_mode_combo.kwargs["state"] == "readonly"
    assert state._grasp_mode_apply_btn.kwargs["state"] == "normal"


@pytest.mark.parametrize(
    ("ctrl", "mode", "expected"),
    [
        # The 5 s catalog poll repeats an unchanged mode and must keep the pick.
        pytest.param(JOINT, "force_pi", "none", id="leaves_an_unapplied_pick_on_repeat_poll"),
        # Someone else's `ros2 param set`: the box has to show where the world moved.
        pytest.param(JOINT, "contact_stop", "contact_stop", id="reseeds_when_mode_changed"),
        # Keyed by (controller, mode): else Set Mode sends one's pick to another.
        pytest.param(TASK, "force_pi", "force_pi", id="reseeds_when_selection_moves"),
    ],
)
def test_apply_over_an_unapplied_pick(ctrl, mode, expected):
    state = _gui_state(JOINT)
    _gui()._apply_grasp_mode(state, JOINT, "force_pi")
    state._grasp_mode_combo.set("none")  # operator picks, does not apply yet

    state.selected_ctrl.set(ctrl)
    _gui()._apply_grasp_mode(state, ctrl, mode)

    assert state._grasp_mode_combo.get() == expected


def test_apply_kills_the_switch_for_a_non_owner():
    """WBC has no parameter to set, yet its Grasp/Release buttons work."""
    state = _gui_state(WBC)
    _gui()._apply_grasp_mode(state, WBC, GRASP_MODE_UNKNOWN)

    assert state._grasp_mode_combo.kwargs["state"] == "disabled"
    assert state._grasp_mode_apply_btn.kwargs["state"] == "disabled"
    assert state._grasp_mode_combo.get() == GRASP_MODE_UNKNOWN
    assert state._grasp_btn.kwargs["state"] == "normal", "WBC grasp button disabled"


@pytest.mark.parametrize("mode", [GRASP_MODE_UNKNOWN, "quantum_grip"])
def test_apply_blanks_the_combobox_for_a_mode_it_cannot_name(mode):
    """Unknown or off-whitelist: propose no value, but keep an owner's switch live."""
    state = _gui_state(JOINT)
    state._grasp_mode_combo.set("force_pi")
    _gui()._apply_grasp_mode(state, JOINT, mode)

    assert state._grasp_mode_combo.get() == GRASP_MODE_UNKNOWN
    assert state._grasp_mode_apply_btn.kwargs["state"] == "normal"


def _send_state(
    selected: str,
    *,
    successful: bool = True,
    reason: str = "",
    services_ready: bool = True,
    pick: str = "force_pi",
    defer: bool = False,
    raises: Exception | None = None,
):
    """State for the Set Mode path, with the request → done-callback → outcome
    chain bound for real and only its collaborators faked. The done-callback runs
    synchronously unless ``defer``, which holds it for ``state.fire()`` so the
    selection can change between request and outcome."""
    state = _gui_state(selected)
    _bind(state, "_send_grasp_mode", "_after_grasp_mode_set", "_set_grasp_mode_result")
    state._grasp_mode_combo.set(pick)
    state.root = types.SimpleNamespace(after=lambda _delay, fn, *args: fn(*args))
    state._logger = _FakeLogger()
    state.get_logger = lambda: state._logger
    state.sent_params, state.reads = [], []
    state.refreshes, state.refresh_kwargs, state.pending = [], [], []

    # Records the cache *as seen by the refetch* (bypassed vs dropped) and the kwargs.
    def _fake_refresh(c, **kwargs):
        state.refreshes.append((c, dict(state._grasp_modes)))
        state.refresh_kwargs.append(kwargs)

    state._refresh_grasp_mode = _fake_refresh

    class _Future:
        def __init__(self, resp):
            self._resp = resp

        def result(self):
            if raises is not None:
                raise raises
            return self._resp

        def add_done_callback(self, cb):
            if defer:
                state.pending.append(lambda: cb(self))
            else:
                cb(self)

    state.fire = lambda: [cb() for cb in state.pending]

    class _Client:
        def services_are_ready(self):
            return services_ready

        def wait_for_services(self, timeout_sec=0.0):
            raise AssertionError("blocks the Tk thread for up to the timeout")

        def get_parameters(self, names):
            state.reads.append(names)
            # a read still in flight, for a test that binds the real refetch
            return types.SimpleNamespace(add_done_callback=lambda cb: None)

        def set_parameters_atomically(self, params):
            state.sent_params.append(params)
            res = types.SimpleNamespace(successful=successful, reason=reason)
            return _Future(types.SimpleNamespace(result=res))

    state._get_param_client = lambda c: _Client()
    return state


def _send(selected: str, *, cached: str | None = None, **kwargs):
    """Press Set Mode once, optionally with a mode already cached."""
    state = _send_state(selected, **kwargs)
    if cached is not None:
        state._grasp_modes[selected] = cached
    _gui()._send_grasp_mode(state)
    return state


def _reply_after_navigating_away(**kwargs):
    """Send for JOINT, move to TASK, then let the reply land."""
    state = _send(JOINT, cached="contact_stop", defer=True, **kwargs)
    state._grasp_mode_result_var.set("")  # drop the in-flight line
    state.selected_ctrl.set(TASK)
    state.fire()
    return state


def test_send_refuses_a_non_owner_without_a_round_trip():
    state = _send(WBC)

    assert state.sent_params == []
    assert GRASP_MODE_PARAM in state._grasp_mode_result_var.get()
    assert state._grasp_mode_result_label.kwargs["fg"] == GRASP_MODE_FG_BLOCKED


def test_send_refuses_a_blank_selection_without_a_round_trip():
    """Sending a guessed default would switch the hand's control law unasked."""
    state = _send(JOINT, pick=GRASP_MODE_UNKNOWN)

    assert state.sent_params == []
    assert "select a mode" in state._grasp_mode_result_var.get()


def test_send_reports_unreachable_parameter_services():
    state = _send(JOINT, services_ready=False)

    assert state.sent_params == []
    assert state.refreshes == [], "a dropped request must not repaint from a refetch"
    assert "unavailable" in state._grasp_mode_result_var.get()


@pytest.mark.parametrize("ctrl", MODE_GATED)
def test_send_transmits_the_selected_mode_as_a_string_parameter(ctrl):
    state = _send(ctrl, pick="contact_stop")

    assert len(state.sent_params) == 1
    (param,) = state.sent_params[0]
    assert param.name == GRASP_MODE_PARAM
    assert param.type_ == Parameter.Type.STRING
    assert param.value == "contact_stop"


def test_a_successful_set_rereads_past_the_cache():
    """Readout repaints from a fresh read, not the request: the refetch bypasses
    the cache without dropping it, so the old mode stays up until the answer."""
    state = _send(JOINT, cached="contact_stop", pick="force_pi")

    assert state.refreshes == [(JOINT, {JOINT: "contact_stop"})]
    assert state.refresh_kwargs == [{"force": True}]
    assert "force_pi" in state._grasp_mode_result_var.get()
    assert state._grasp_mode_result_label.kwargs["fg"] == GRASP_MODE_FG_ACTIVE


def test_a_refusal_shows_the_controller_reason_verbatim_and_still_refetches():
    """The reason says what to do next; the refetch is needed because the gate
    judged the controller's current mode, not necessarily the cached one."""
    reason = "hand is holding (contact_stop latch engaged) — release it first"
    state = _send(JOINT, cached="contact_stop", successful=False, reason=reason)

    assert reason in state._grasp_mode_result_var.get()
    assert state._grasp_mode_result_label.kwargs["fg"] == GRASP_MODE_FG_BLOCKED
    assert state.refreshes == [(JOINT, {JOINT: "contact_stop"})]
    assert state.refresh_kwargs == [{"force": True}]


def test_a_refusal_keeps_the_operators_pick_in_the_combobox():
    """An unknown paint would blank the pick the operator is about to re-apply."""
    state = _send(JOINT, successful=False, reason="hand is holding", pick="contact_stop")

    assert state._grasp_mode_combo.get() == "contact_stop"
    assert state.refresh_kwargs == [{"force": True}], (
        "the refetch is not forced, so it repaints unknown, which blanks the combobox"
    )


def test_an_outcome_for_a_deselected_controller_is_not_painted():
    """A late refusal stays off screen, but that controller is still re-read."""
    state = _reply_after_navigating_away(successful=False, reason="hand is holding")

    assert state._grasp_mode_result_var.get() == "", "painted another controller's refusal"
    assert state.refreshes == [(JOINT, {JOINT: "contact_stop"})], (
        "re-read skipped for the deselected controller"
    )
    assert state.refresh_kwargs == [{"force": True}]


def test_the_apply_guard_names_a_widget_the_method_drives():
    """Guarding on _grasp_mode_var alone would pass, after a builder reorder,
    while the combobox does not exist yet."""
    source = inspect.getsource(_gui()._apply_grasp_mode)
    guarded = source.split('hasattr(self, "')[1].split('"')[0]
    assert guarded == "_grasp_mode_apply_btn"
    assert f"self.{guarded}.config" in source, "guard names a widget the method never drives"


def test_the_refusal_reason_survives_a_catalog_poll_repaint():
    """It has its own label: the 5 s poll repaints the mode readout."""
    reason = "force_pi grasp is in progress — release it first"
    state = _send(JOINT, successful=False, reason=reason)

    _gui()._apply_grasp_mode(state, JOINT, "contact_stop")  # poll

    assert reason in state._grasp_mode_result_var.get()


def test_a_failed_call_is_reported_only_for_its_controller_and_still_rereads():
    """The exception path used to paint under the newly selected controller and
    skip the re-read, though a failed call may or may not have landed."""
    state = _reply_after_navigating_away(raises=RuntimeError("service died"))

    assert state._grasp_mode_result_var.get() == "", "JOINT's failure painted under TASK"
    assert state.refreshes == [(JOINT, {JOINT: "contact_stop"})]
    assert state.refresh_kwargs == [{"force": True}]
    assert any("service died" in msg for _, msg in state._logger.lines)


def test_a_failed_call_for_the_selected_controller_says_so():
    state = _send(JOINT, raises=RuntimeError("service died"))

    assert state._grasp_mode_result_var.get() == "set failed: service died"
    assert state._grasp_mode_result_label.kwargs["fg"] == GRASP_MODE_FG_BLOCKED


def test_a_poll_before_the_reread_lands_keeps_the_pick():
    """#852 race: a refused set dropped the cache, so a catalog poll before the
    answer painted unknown and blanked the pick. Real refetch, unanswered read."""
    state = _send_state(JOINT, successful=False, reason="hand is holding")
    _bind(state, "_refresh_grasp_mode", "_apply_grasp_mode")
    state._grasp_mode_reader = CachedParamReadout(
        GRASP_MODE_READOUT,
        state._grasp_modes,
        get_client=state._get_param_client,
        paint=state._apply_grasp_mode,
        defer=lambda fn, *args: state.root.after(0, fn, *args),
        logger=state.get_logger,
    )
    state._grasp_modes[JOINT] = "contact_stop"
    state._apply_grasp_mode(JOINT, "contact_stop")
    state._grasp_mode_combo.set("force_pi")  # the operator's pick

    _gui()._send_grasp_mode(state)
    assert state.reads == [[GRASP_MODE_PARAM]], "the refused set must still re-read"

    state._refresh_grasp_mode(JOINT)  # the poll, while that read is in flight
    assert state._grasp_mode_combo.get() == "force_pi"


def test_no_service_wait_blocks_the_tk_thread():
    """A timed wait on the Tk thread freezes the window whenever the CM is down."""
    from integrated_bringup.demo_gui import app

    assert "wait_for_services" not in inspect.getsource(app)


def test_an_in_flight_request_is_not_painted_as_accepted():
    """The pending line cannot wear the accepted colour."""
    state = _send_state(JOINT)
    pending = []
    real = state._set_grasp_mode_result

    # Watch the sequence: the done-callback fires synchronously, so the end state
    # already shows the final outcome.
    def _capture(text, ok):
        pending.append((text, ok))
        real(text, ok)

    state._set_grasp_mode_result = _capture
    _gui()._send_grasp_mode(state)

    assert pending[0][1] is None, f"in-flight state painted with ok={pending[0][1]!r}"
    assert "setting" in pending[0][0]
