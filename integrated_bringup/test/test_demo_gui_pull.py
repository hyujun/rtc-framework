"""demo_gui pull-estimate panel state machine (``demo_gui.pull``), no Tk / rclpy Node.

Acceptance criteria are #234 PR-C 1..6 (the AC-n references below): immutable snapshot, badge
priority, ``valid`` gating, every PullEstimate field stored, rewire reset, peak-hold.
"""

import dataclasses
import inspect
import re
import threading

import pytest

from integrated_bringup.demo_gui.pull import (
    BADGE_DETAIL_NO_ESTIMATOR,
    BADGE_NO_SLIP,
    BADGE_SLIP,
    BADGE_STALE,
    BADGE_UNAVAILABLE,
    BADGE_UNKNOWN,
    DIAGNOSTIC_FIELDS,
    PLACEHOLDER,
    PULL_STALE_AFTER_S,
    PULL_UNAVAILABLE,
    SOURCE_FIELDS,
    SOURCE_GRASP,
    SOURCE_WBC,
    VECTOR_FIELDS,
    PullPeakHold,
    PullSnapshot,
    badge_state,
    basis_label,
    build_render,
    format_vec,
    invalid_reason_label,
    mask_label,
)
from integrated_bringup.demo_gui.task_frame import TaskFrameSelector
from rtc_msgs.msg import GraspState, PullEstimate, WbcState

# Fields the GUI adds on top of the wire message.
_GUI_ONLY_FIELDS = {"source", "recv_monotonic", "frame_id"}

_INVALID_REASONS = (
    PullEstimate.INVALID_NOT_INITIALIZED,
    PullEstimate.INVALID_DEGENERATE_NORMAL,
    PullEstimate.INVALID_REQUIRED_CONTACT,
    PullEstimate.INVALID_INSUFFICIENT_CONTACTS,
)


def _app():
    """Lazy: app.py imports tkinter at module level."""
    from integrated_bringup.demo_gui import app

    return app


def _msg(parent=GraspState, *, frame_id="base_link", **pull_kwargs):
    """Build a parent message carrying a PullEstimate with the given overrides."""
    msg = parent()
    msg.header.frame_id = frame_id
    for key, value in pull_kwargs.items():
        setattr(msg.pull, key, value)
    return msg


def _snap(*, now=100.0, source=SOURCE_GRASP, frame_id="base_link", **pull_kwargs):
    return PullSnapshot.from_message(_msg(frame_id=frame_id, **pull_kwargs), source, now)


def test_snapshot_is_frozen():
    """The renderer holds a reference across a whole frame."""
    snap = _snap(magnitude=1.0)
    with pytest.raises(dataclasses.FrozenInstanceError):
        snap.magnitude = 2.0


def test_snapshot_never_mixes_two_ticks():
    """Guards the pre-PR-C loose attributes, where a render mid-write mixed two ticks."""
    tick_a = _snap(now=10.0, magnitude=5.0, valid=True, valid_contact_count=3)
    tick_b = _snap(now=11.0, magnitude=0.0, valid=False, valid_contact_count=0)

    assert (tick_a.magnitude, tick_a.valid, tick_a.valid_contact_count) == (5.0, True, 3)
    assert (tick_b.magnitude, tick_b.valid, tick_b.valid_contact_count) == (0.0, False, 0)
    assert tick_a.recv_monotonic != tick_b.recv_monotonic


def test_unavailable_is_a_shared_never_received_sentinel():
    assert PullSnapshot.unavailable() is PULL_UNAVAILABLE
    assert PULL_UNAVAILABLE.received is False
    assert PULL_UNAVAILABLE.age_s(123.0) is None
    assert PULL_UNAVAILABLE.is_stale(123.0) is True


def test_snapshot_covers_every_pull_estimate_field():
    """Asserted against the message definition, so a new field fails here instead of being
    silently dropped (#234 P-8)."""
    wire_fields = set(PullEstimate.get_fields_and_field_types())
    stored = {f.name for f in dataclasses.fields(PullSnapshot)}
    assert wire_fields <= stored, f"not stored by the GUI: {sorted(wire_fields - stored)}"
    assert stored - wire_fields == _GUI_ONLY_FIELDS


def test_from_message_round_trips_every_field():
    """A copy/paste slip wiring two fields to one source survives the coverage test above."""
    msg = _msg(
        force=[1.0, 2.0, 3.0],
        force_inplane=[4.0, 5.0],
        plane_normal=[0.0, 0.0, 1.0],
        basis_x=[1.0, 0.0, 0.0],
        basis_source=PullEstimate.BASIS_CARRY,
        invalid_reason=PullEstimate.INVALID_REQUIRED_CONTACT,
        contact_mask=0b0101,
        touch_mask=0b1111,
        magnitude=6.0,
        directional=7.0,
        friction_utilization=0.75,
        leakage_bound=8.0,
        valid_contact_count=2,
        valid=True,
        slip_risk=True,
        any_saturated=True,
        baseline_applied=True,
    )
    snap = PullSnapshot.from_message(msg, SOURCE_WBC, now=42.0)

    assert snap.force == (1.0, 2.0, 3.0)
    assert snap.force_inplane == (4.0, 5.0)
    assert snap.plane_normal == (0.0, 0.0, 1.0)
    assert snap.basis_x == (1.0, 0.0, 0.0)
    assert snap.basis_source == PullEstimate.BASIS_CARRY
    assert snap.invalid_reason == PullEstimate.INVALID_REQUIRED_CONTACT
    assert (snap.contact_mask, snap.touch_mask) == (0b0101, 0b1111)
    assert (snap.magnitude, snap.directional) == (6.0, 7.0)
    assert (snap.friction_utilization, snap.leakage_bound) == (0.75, 8.0)
    assert snap.valid_contact_count == 2
    assert (snap.valid, snap.slip_risk, snap.any_saturated, snap.baseline_applied) == (
        True,
        True,
        True,
        True,
    )
    # GUI-side provenance
    assert (snap.source, snap.recv_monotonic, snap.frame_id) == (SOURCE_WBC, 42.0, "base_link")


def test_both_parent_messages_are_read_identically():
    """GraspState and WbcState embed the same PullEstimate, so one helper serves both."""
    kwargs = {"magnitude": 3.0, "valid": True, "contact_mask": 0b0011}
    from_grasp = PullSnapshot.from_message(_msg(GraspState, **kwargs), SOURCE_GRASP, 1.0)
    from_wbc = PullSnapshot.from_message(_msg(WbcState, **kwargs), SOURCE_WBC, 1.0)
    assert dataclasses.replace(from_grasp, source=SOURCE_WBC) == from_wbc


def test_age_and_frame_are_rendered():
    snap = _snap(now=100.0, frame_id="ur5e_base_link", valid=True)
    render = build_render(snap, 100.25)
    assert render.values["frame"] == "ur5e_base_link"
    assert "0.25 s" in render.values["source"]
    assert "GraspState" in render.values["source"]

    never = build_render(PULL_UNAVAILABLE, 100.0)
    assert never.values["frame"] == PLACEHOLDER
    assert PLACEHOLDER in never.values["source"]


def test_age_uses_receive_time_and_never_goes_negative():
    """Age is receiver-side; the clamp covers a caller passing an earlier `now`."""
    snap = _snap(now=100.0)
    assert snap.age_s(100.5) == pytest.approx(0.5)
    assert snap.age_s(99.0) == 0.0


_FRESH = 100.0


@pytest.mark.parametrize(
    ("kwargs", "expected"),
    [
        # Slip is evaluated outside the `valid` gate (P-7). Invalid rows carry a reason because
        # the wire contract is "INVALID_NONE iff valid"; NONE would mean no estimator ran.
        ({"slip_risk": True, "valid": True}, BADGE_SLIP),
        (
            {
                "slip_risk": True,
                "valid": False,
                "invalid_reason": PullEstimate.INVALID_REQUIRED_CONTACT,
            },
            BADGE_SLIP,
        ),
        ({"slip_risk": False, "valid": True}, BADGE_NO_SLIP),
        (
            {
                "slip_risk": False,
                "valid": False,
                "invalid_reason": PullEstimate.INVALID_REQUIRED_CONTACT,
            },
            BADGE_UNKNOWN,
        ),
    ],
)
def test_badge_priority_on_fresh_ticks(kwargs, expected):
    badge = badge_state(_snap(now=_FRESH, **kwargs), _FRESH)
    assert badge.text == expected


def test_badge_stale_outranks_every_fresh_state():
    """A quiet publisher's slip must not keep alarming, nor its `valid` read as healthy."""
    for kwargs in ({"slip_risk": True}, {"valid": True}, {}):
        snap = _snap(now=_FRESH, **kwargs)
        badge = badge_state(snap, _FRESH + PULL_STALE_AFTER_S + 0.01)
        assert badge.text == BADGE_STALE
        assert "ago" in badge.detail


def test_badge_boundary_is_inclusive_of_the_threshold():
    snap = _snap(now=_FRESH, valid=True)
    assert badge_state(snap, _FRESH + PULL_STALE_AFTER_S).text == BADGE_NO_SLIP
    assert badge_state(snap, _FRESH + PULL_STALE_AFTER_S * 1.001).text == BADGE_STALE


def test_badge_unavailable_when_nothing_received():
    badge = badge_state(PULL_UNAVAILABLE, _FRESH)
    assert badge.text == BADGE_UNAVAILABLE
    assert badge.detail == "no estimate received"


def test_badge_estop_overrides_a_fresh_tick():
    """E-STOP ticks carry INVALID_DEGENERATE_NORMAL (#234 P-1); showing that cause would
    name a geometry failure that never happened."""
    snap = _snap(now=_FRESH, valid=False, invalid_reason=PullEstimate.INVALID_DEGENERATE_NORMAL)
    badge = badge_state(snap, _FRESH, estop_active=True)
    assert badge.text == BADGE_UNAVAILABLE
    assert badge.detail == "E-STOP active"


def test_badge_unknown_carries_the_wire_cause():
    """The UNKNOWN badge must not collapse every failure into a bare valid=False."""
    for reason in _INVALID_REASONS:
        badge = badge_state(_snap(now=_FRESH, valid=False, invalid_reason=reason), _FRESH)
        assert badge.text == BADGE_UNKNOWN
        assert badge.detail == invalid_reason_label(reason)
        assert not badge.detail.startswith("?"), "unlabelled invalid_reason"


def test_badge_reports_a_message_with_no_estimator_behind_it():
    """An unwired estimator still publishes a fresh, all-default block (valid=False,
    INVALID_NONE), which used to read as "UNKNOWN: valid"."""
    snap = PullSnapshot.from_message(GraspState(), SOURCE_GRASP, _FRESH)
    assert snap.estimated is False

    badge = badge_state(snap, _FRESH)
    assert badge.text == BADGE_UNAVAILABLE
    assert badge.detail == BADGE_DETAIL_NO_ESTIMATOR


def test_no_estimator_blanks_the_all_zero_block():
    """The all-zero never-written block must not render as "0.00 N" (#234 P-3); provenance
    still renders because the controller is alive."""
    render = build_render(PullSnapshot.from_message(GraspState(), SOURCE_GRASP, _FRESH), _FRESH)
    assert render.trusted is False
    for key in set(VECTOR_FIELDS) | set(DIAGNOSTIC_FIELDS):
        assert render.values[key] == PLACEHOLDER, key
    # And in particular the field that used to read the nonsense label.
    assert render.values["valid"] != invalid_reason_label(PullEstimate.INVALID_NONE)
    assert "GraspState" in render.values["source"]


def test_estimated_accepts_every_contract_valid_tick():
    """Only the off-contract (valid=False, INVALID_NONE) pair is rejected."""
    assert _snap(now=_FRESH, valid=True, invalid_reason=PullEstimate.INVALID_NONE).estimated
    for reason in _INVALID_REASONS:
        assert _snap(now=_FRESH, valid=False, invalid_reason=reason).estimated, reason


def test_badge_key_covers_detail():
    """The Tk dirty-check uses `key`: a detail-only change must repaint."""
    a = badge_state(
        _snap(now=_FRESH, invalid_reason=PullEstimate.INVALID_REQUIRED_CONTACT), _FRESH
    )
    b = badge_state(
        _snap(now=_FRESH, invalid_reason=PullEstimate.INVALID_INSUFFICIENT_CONTACTS), _FRESH
    )
    assert a.text == b.text
    assert a.key != b.key


def _all_keys():
    return set(VECTOR_FIELDS) | set(DIAGNOSTIC_FIELDS) | set(SOURCE_FIELDS)


def test_render_emits_exactly_the_declared_fields():
    """One widget per emitted key: an extra key is a KeyError at 5 Hz."""
    render = build_render(_snap(now=_FRESH), _FRESH)
    assert set(render.values) == _all_keys()


def test_invalid_tick_blanks_the_vector_but_keeps_diagnostics():
    """A required-role dropout invalidates the vector while holding tips can still slip."""
    snap = _snap(
        now=_FRESH,
        valid=False,
        invalid_reason=PullEstimate.INVALID_REQUIRED_CONTACT,
        magnitude=9.0,
        directional=9.0,
        leakage_bound=9.0,
        force=[9.0, 9.0, 9.0],
        force_inplane=[9.0, 9.0],
        basis_x=[1.0, 0.0, 0.0],
        basis_source=PullEstimate.BASIS_REFERENCE,
        friction_utilization=0.9,
        contact_mask=0b0110,
        touch_mask=0b1110,
        valid_contact_count=2,
        any_saturated=True,
        baseline_applied=True,
        plane_normal=[0.0, 0.0, 1.0],
    )
    render = build_render(snap, _FRESH)

    # Vector fields blank — except `valid` itself, which reports the cause.
    for key in VECTOR_FIELDS:
        if key == "valid":
            continue
        assert render.values[key] == PLACEHOLDER, key
    assert render.values["valid"] == invalid_reason_label(PullEstimate.INVALID_REQUIRED_CONTACT)

    # Diagnostics still rendered, none of them the placeholder.
    for key in DIAGNOSTIC_FIELDS:
        assert render.values[key] != PLACEHOLDER, key
    assert render.values["friction_util"] == "0.90"
    assert render.values["contact_set"].endswith("(2)")
    assert render.values["saturated"] == "YES"


def test_valid_tick_renders_the_vector():
    snap = _snap(
        now=_FRESH,
        valid=True,
        magnitude=1.5,
        directional=-0.25,
        leakage_bound=0.125,
        force=[1.0, 0.0, -1.0],
        force_inplane=[1.0, 0.5],
        basis_x=[1.0, 0.0, 0.0],
        basis_source=PullEstimate.BASIS_REFERENCE,
    )
    render = build_render(snap, _FRESH)
    assert render.vector_ok is True
    assert render.values["magnitude"] == "1.50 N"
    assert render.values["directional"] == "-0.25 N"
    assert render.values["leakage"] == "0.12 N"
    assert render.values["force"] == "(1.00, 0.00, -1.00)"
    assert render.values["inplane"] == "(1.00, 0.50)"
    assert render.values["valid"] == "OK"
    for key in _all_keys():
        assert render.values[key] != PLACEHOLDER, key


def test_plane_normal_survives_an_invalid_tick_but_basis_x_does_not():
    """basis_x is zero on any invalid tick but the normal may be usable (PullEstimate.msg)."""
    snap = _snap(
        now=_FRESH,
        valid=False,
        invalid_reason=PullEstimate.INVALID_REQUIRED_CONTACT,
        plane_normal=[0.0, 0.0, 1.0],
        basis_x=[0.0, 0.0, 0.0],
    )
    render = build_render(snap, _FRESH)
    assert render.values["plane_normal"] == "(0.00, 0.00, 1.00)"
    assert render.values["basis_x"] == PLACEHOLDER


def test_stale_blanks_everything_except_provenance():
    """STALE blanks the numbers but keeps which controller went quiet and when."""
    snap = _snap(now=_FRESH, valid=True, magnitude=1.0, friction_utilization=0.5)
    render = build_render(snap, _FRESH + PULL_STALE_AFTER_S + 1.0)
    assert render.trusted is False
    for key in set(VECTOR_FIELDS) | set(DIAGNOSTIC_FIELDS):
        assert render.values[key] == PLACEHOLDER, key
    assert render.values["frame"] == "base_link"
    assert "GraspState" in render.values["source"]


def test_estop_blanks_diagnostics_too():
    """The E-STOP badge and field gates come from one decision."""
    render = build_render(_snap(now=_FRESH, friction_utilization=0.4), _FRESH, estop_active=True)
    assert render.trusted is False
    assert render.values["friction_util"] == PLACEHOLDER


def test_gate_is_derived_from_the_badge():
    """`trusted` is exactly 'the badge is not STALE/UNAVAILABLE'."""
    cases = [
        (PULL_UNAVAILABLE, _FRESH, False),
        (_snap(now=_FRESH), _FRESH, False),
        (_snap(now=_FRESH), _FRESH + 10.0, False),
        (_snap(now=_FRESH, valid=True), _FRESH, False),
        (_snap(now=_FRESH, slip_risk=True), _FRESH, True),
    ]
    for snap, now, estop in cases:
        render = build_render(snap, now, estop_active=estop)
        blanked = render.badge.text in (BADGE_STALE, BADGE_UNAVAILABLE)
        assert render.trusted is not blanked
        assert render.vector_ok == (render.trusted and snap.valid)


def test_basis_labels_cover_every_wire_value():
    for value in (
        PullEstimate.BASIS_NONE,
        PullEstimate.BASIS_REFERENCE,
        PullEstimate.BASIS_CARRY,
        PullEstimate.BASIS_SEED,
    ):
        assert not basis_label(value).startswith("?"), value
    # An unmapped value is surfaced, never silently rendered as a known rule.
    assert basis_label(99).startswith("?")


def test_basis_is_shown_as_the_rule_not_an_axis_name():
    """Only BASIS_REFERENCE names an axis (#234 P-11)."""
    for value, expected in (
        (PullEstimate.BASIS_REFERENCE, "reference"),
        (PullEstimate.BASIS_CARRY, "carry"),
        (PullEstimate.BASIS_SEED, "seed"),
    ):
        render = build_render(_snap(now=_FRESH, valid=True, basis_source=value), _FRESH)
        assert render.values["basis"] == expected


def test_mask_label_is_lsb_first():
    """Bit k is contact k in tip order — the opposite of a binary literal."""
    assert mask_label(0b0001, 4) == "#..."
    assert mask_label(0b1000, 4) == "...#"
    assert mask_label(0b0000, 4) == "...."
    assert mask_label(0b11111111, 8) == "########"


def test_mask_label_flags_contacts_past_the_panel_slots():
    """A wider estimator's contacts must not silently vanish from the uint8 masks."""
    assert mask_label(0b10000, 4) == "....+"
    assert mask_label(0b10001, 4) == "#...+"
    assert mask_label(0b1111, 4) == "####"


def test_contact_and_touch_masks_render_independently():
    """Touch includes the thumb, so a thumb-only grasp differs from no touch."""
    render = build_render(
        _snap(
            now=_FRESH,
            contact_mask=0b0010,
            touch_mask=0b1011,
            valid_contact_count=1,
            # A real invalid tick: diagnostics render only if something estimated them.
            invalid_reason=PullEstimate.INVALID_INSUFFICIENT_CONTACTS,
        ),
        _FRESH,
    )
    assert render.values["contact_set"] == ".#.. (1)"
    assert render.values["touch_set"] == "##.#"


def test_format_vec_precision():
    assert format_vec((0.0, -0.005, 1.2345)) == "(0.00, -0.01, 1.23)"


def test_peak_hold_reports_the_frame_peak_not_the_last_sample():
    """Sampling the newest snapshot at 5 Hz would miss transient slip spikes."""
    hold = PullPeakHold()
    spike = _snap(now=_FRESH, friction_utilization=0.95, slip_risk=True)
    for snap in (
        _snap(now=_FRESH, friction_utilization=0.1),
        spike,
        _snap(now=_FRESH, friction_utilization=0.2),
    ):
        hold.observe(snap)
    latest = _snap(now=_FRESH, friction_utilization=0.2)

    merged = hold.merge_into(latest)
    assert merged.friction_utilization == pytest.approx(0.95)
    assert merged.slip_risk is True
    # Everything else stays tick-coherent with the newest snapshot.
    assert merged.magnitude == latest.magnitude
    assert merged.recv_monotonic == latest.recv_monotonic


def test_peak_hold_is_consumed_each_frame():
    """Not a decaying hold: a spike shows for one frame only."""
    hold = PullPeakHold()
    hold.observe(_snap(now=_FRESH, friction_utilization=0.9, slip_risk=True))
    quiet = _snap(now=_FRESH, friction_utilization=0.1)

    first = hold.merge_into(quiet)
    assert first.friction_utilization == pytest.approx(0.9)
    assert first.slip_risk is True

    hold.observe(quiet)
    second = hold.merge_into(quiet)
    assert second.friction_utilization == pytest.approx(0.1)
    assert second.slip_risk is False


def test_peak_hold_with_no_samples_returns_the_snapshot_unchanged():
    """An empty frame reporting a zero peak would read as 'no slip'."""
    hold = PullPeakHold()
    snap = _snap(now=_FRESH, friction_utilization=0.6, slip_risk=True)
    assert hold.merge_into(snap) is snap


def test_peak_hold_never_downgrades_the_snapshot():
    """A frame of quieter samples cannot mask the newest tick's value (max / OR)."""
    hold = PullPeakHold()
    hold.observe(_snap(now=_FRESH, friction_utilization=0.1, slip_risk=False))
    latest = _snap(now=_FRESH, friction_utilization=0.7, slip_risk=True)
    merged = hold.merge_into(latest)
    assert merged.friction_utilization == pytest.approx(0.7)
    assert merged.slip_risk is True


def test_peak_hold_serialises_observe_against_the_drain():
    """`observe` (executor thread) vs `consume` (Tk thread): the read-modify-writes are not
    atomic, so a spike could leak into the next frame or be lost.

    Asserted structurally (observe blocks during a drain): a thread-hammering race does not
    reproduce under CPython, so it would pass without the lock.
    """
    hold = PullPeakHold()
    spike = _snap(now=_FRESH, friction_utilization=0.9, slip_risk=True)
    observed = threading.Event()
    worker = threading.Thread(target=lambda: (hold.observe(spike), observed.set()))

    with hold._lock:  # stands in for a drain in flight on the Tk thread
        worker.start()
        assert not observed.wait(0.2), "observe mutated the accumulator mid-drain"

    worker.join(timeout=5.0)
    assert observed.is_set(), "observe never completed after the drain released"
    assert hold.samples == 1
    assert hold.friction_utilization == pytest.approx(0.9)


def test_peak_hold_reset_drops_the_previous_source():
    """A rewire must not carry one controller's peak into the next."""
    hold = PullPeakHold()
    hold.observe(_snap(now=_FRESH, friction_utilization=0.99, slip_risk=True))
    hold.reset()
    assert hold.merge_into(PULL_UNAVAILABLE) is PULL_UNAVAILABLE
    fresh = _snap(now=_FRESH, friction_utilization=0.0)
    hold.observe(fresh)
    merged = hold.merge_into(fresh)
    assert merged.friction_utilization == 0.0
    assert merged.slip_risk is False


def test_peak_hold_is_not_applied_to_an_unavailable_snapshot():
    """Post-rewire the panel must be blank, not blank-with-a-slip-flag."""
    hold = PullPeakHold()
    hold.observe(_snap(now=_FRESH, friction_utilization=0.8, slip_risk=True))
    assert hold.merge_into(PULL_UNAVAILABLE) is PULL_UNAVAILABLE


def test_rewire_resets_controller_sourced_state():
    """A controller switch must not show the previous controller's values as live (#234 P-10).
    Driven against the reset helper: the surrounding method needs a live node."""

    class _State:
        pass

    state = _State()
    state._pull = _snap(now=_FRESH, magnitude=7.0, valid=True, slip_risk=True)
    state._pull_peak = PullPeakHold()
    state._pull_peak.observe(state._pull)
    state._wbc_active = True
    # Task-frame state is also reset (#292, covered by test_demo_gui_task_frame).
    state._tf_buffer = None
    state._task_frame = TaskFrameSelector("tool0_actual")
    state._task_pose_valid = True

    _app().DemoControllerGUI._reset_controller_sourced_state(state)

    assert state._pull is PULL_UNAVAILABLE
    assert state._pull_peak.samples == 0
    assert state._pull_peak.slip_risk is False
    assert state._pull_peak.friction_utilization == 0.0
    # A stale True would decode the next controller's phase against the WBC enum.
    assert state._wbc_active is False

    # And the panel renders as never-received.
    render = build_render(state._pull_peak.merge_into(state._pull), _FRESH)
    assert render.badge.text == BADGE_UNAVAILABLE
    for key in set(VECTOR_FIELDS) | set(DIAGNOSTIC_FIELDS):
        assert render.values[key] == PLACEHOLDER, key


def test_rewire_reset_is_called_by_rewire_owned_topics():
    """A rewire that skips the reset leaves the old controller's estimate on screen."""
    methods = _app().DemoControllerGUI

    class _State:
        _arm_joint_cb = _hand_joint_cb = _grasp_state_cb = None
        _wbc_state_cb = _transforms_cb = None

        def create_publisher(self, *_args):
            return object()

        create_subscription = create_publisher

        def get_logger(self):
            return type("L", (), {"info": lambda _self, _msg: None})()

    state = _State()
    state._pull = _snap(now=_FRESH, magnitude=7.0, valid=True)
    state._pull_peak = PullPeakHold()
    state._wbc_active = True
    state._task_frame = TaskFrameSelector("tool0_actual")
    state._tf_buffer = None
    state._task_pose_valid = True
    state._owned_topics_lock = threading.Lock()
    state._active_ctrl = "demo_joint_controller"
    for name in ("_reset_controller_sourced_state", "_recreate_owned_topics"):
        setattr(state, name, getattr(methods, name).__get__(state))

    methods._rewire_owned_topics(state, "/demo_joint_controller", "arm", "hand")

    assert state._pull is PULL_UNAVAILABLE
    assert state._wbc_active is False
    assert state._owned_topics_ns == "/demo_joint_controller"


def test_panel_declares_a_widget_for_every_rendered_field():
    """``_refresh_pull_panel`` indexes a widget per ``build_render`` key. Checked against the
    builder's source so it holds headless, where the Tk smoke test skips."""
    source = inspect.getsource(_app().DemoControllerGUI._build_pull_panel)
    declared = set(re.findall(r'\("[^"]+:",\s*"([a-z_]+)"\)', source))
    emitted = set(build_render(_snap(now=_FRESH), _FRESH).values)
    assert declared == emitted, (
        f"widgets without a render value: {sorted(declared - emitted)}; "
        f"render values without a widget: {sorted(emitted - declared)}"
    )


def test_panel_renders_every_state_against_real_widgets():
    """Drive the real widgets through every badge state; skips without a display."""
    tk = pytest.importorskip("tkinter")
    from tkinter import font as tkfont

    DemoControllerGUI = _app().DemoControllerGUI

    try:
        root = tk.Tk()
    except tk.TclError:
        pytest.skip("no display available")
    root.withdraw()
    try:
        gui = DemoControllerGUI.__new__(DemoControllerGUI)
        gui._pull_labels = {}
        gui._prev_pull = {}
        gui._pull = PULL_UNAVAILABLE
        gui._pull_peak = PullPeakHold()
        gui.estop_active = False
        # _reset_controller_sourced_state also drops the task-frame state (#292).
        gui._tf_buffer = None
        gui._task_frame = TaskFrameSelector("tool0_actual")
        gui._task_pose_valid = True
        DemoControllerGUI._build_pull_panel(
            gui, tk.Frame(root), tkfont.Font(family="Courier", size=9)
        )

        def texts():
            return {key: widget.cget("text") for key, widget in gui._pull_labels.items()}

        def badge_text():
            return gui._pull_slip_label.cget("text").strip()

        msg = _msg(
            valid=True,
            magnitude=1.25,
            friction_utilization=0.42,
            contact_mask=0b0101,
            touch_mask=0b1101,
            valid_contact_count=2,
            basis_source=PullEstimate.BASIS_REFERENCE,
            plane_normal=[0.0, 0.0, 1.0],
            basis_x=[1.0, 0.0, 0.0],
            force=[0.1, 0.2, 0.3],
            force_inplane=[0.1, 0.2],
        )

        # Before the first message: blank, and explicitly so.
        DemoControllerGUI._refresh_pull_panel(gui)
        assert badge_text() == BADGE_UNAVAILABLE
        assert set(texts().values()) <= {PLACEHOLDER, f"{PLACEHOLDER} · {PLACEHOLDER}"}

        # A live valid tick.
        DemoControllerGUI._store_pull_fields(gui, msg, SOURCE_GRASP)
        DemoControllerGUI._refresh_pull_panel(gui)
        live = texts()
        assert badge_text() == BADGE_NO_SLIP
        assert live["magnitude"] == "1.25 N"
        assert live["contact_set"] == "#.#. (2)"
        assert live["basis"] == "reference"
        assert live["frame"] == "base_link"
        assert PLACEHOLDER not in live.values()

        # The same tick gone stale.
        gui._pull = PullSnapshot.from_message(msg, SOURCE_GRASP, -1.0e6)
        DemoControllerGUI._refresh_pull_panel(gui)
        stale = texts()
        assert badge_text() == BADGE_STALE
        assert stale["magnitude"] == PLACEHOLDER
        assert stale["friction_util"] == PLACEHOLDER
        assert stale["frame"] == "base_link"  # provenance survives

        # E-STOP over a fresh tick.
        gui.estop_active = True
        DemoControllerGUI._store_pull_fields(gui, msg, SOURCE_GRASP)
        DemoControllerGUI._refresh_pull_panel(gui)
        assert badge_text() == BADGE_UNAVAILABLE
        assert gui._pull_badge_detail.cget("text") == "E-STOP active"
        assert texts()["magnitude"] == PLACEHOLDER

        # Rewire wipes provenance too — the frame belonged to the old source.
        gui.estop_active = False
        DemoControllerGUI._reset_controller_sourced_state(gui)
        DemoControllerGUI._refresh_pull_panel(gui)
        assert badge_text() == BADGE_UNAVAILABLE
        assert texts()["frame"] == PLACEHOLDER
    finally:
        root.destroy()
