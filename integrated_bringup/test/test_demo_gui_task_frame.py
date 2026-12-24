"""demo_gui.task_frame — active-controller task-frame selection (#292).

A profile-fixed ``tool0_actual`` with a controller on a virtual TCP put the shown pose
and the published goal in different frames: copying the pose commanded a real motion.
``TaskFrameSelector`` is pure Python; the last group drives ``app.py`` methods over a
duck-typed state (wiring).
"""

from __future__ import annotations

import math
import types

import pytest

from integrated_bringup.demo_gui.task_frame import (
    DEFAULT_SETTLE_MSGS,
    VIRTUAL_TCP_FRAME,
    TaskFrameSelector,
)

FALLBACK = "tool0_actual"

# One tick's TFMessage by phase: during a closed-chain hand's FK walk-in there is no
# virtual TCP (owned_topics.cpp gates it on virtual_tcp_pose_valid) — hence the window.
WALKIN_FRAMES = [FALLBACK, "thumb_tip_link_actual", "index_tip_link_actual"]
SETTLED_FRAMES = [*WALKIN_FRAMES, VIRTUAL_TCP_FRAME]


def _observe_n(sel: TaskFrameSelector, frames: list[str], n: int) -> None:
    for _ in range(n):
        sel.observe(frames)


def test_virtual_tcp_latches_on_first_sighting():
    """The controller broadcasts it only while controlling it: one sighting suffices."""
    sel = TaskFrameSelector(FALLBACK)
    assert sel.selection() is None

    sel.observe(SETTLED_FRAMES)
    assert sel.selection() == VIRTUAL_TCP_FRAME


def test_fallback_latches_only_after_the_settle_window():
    """No virtual TCP ever → tool0, but not before the window (the walk-in case)."""
    sel = TaskFrameSelector(FALLBACK, settle_msgs=5)

    _observe_n(sel, WALKIN_FRAMES, 4)
    assert sel.selection() is None, "latched before the window elapsed"

    sel.observe(WALKIN_FRAMES)
    assert sel.selection() == FALLBACK


def test_virtual_tcp_arriving_inside_the_window_wins():
    """The walk-in case: a vtcp controller publishes only tool0 while the hand FK
    converges, so latching on the first message would pick the wrong frame."""
    sel = TaskFrameSelector(FALLBACK, settle_msgs=15)

    _observe_n(sel, WALKIN_FRAMES, 14)
    assert sel.selection() is None

    sel.observe(SETTLED_FRAMES)
    assert sel.selection() == VIRTUAL_TCP_FRAME


def test_selection_is_frozen_once_latched():
    """A one-tick drop-out (the C++ side holds the arm through it) must not move the
    readout to another control point and report motion that is not happening."""
    sel = TaskFrameSelector(FALLBACK, settle_msgs=2)
    sel.observe(SETTLED_FRAMES)
    assert sel.selection() == VIRTUAL_TCP_FRAME

    _observe_n(sel, WALKIN_FRAMES, 50)
    assert sel.selection() == VIRTUAL_TCP_FRAME

    # And the converse: a settled fallback is not upgraded mid-session either.
    sel2 = TaskFrameSelector(FALLBACK, settle_msgs=2)
    _observe_n(sel2, WALKIN_FRAMES, 2)
    assert sel2.selection() == FALLBACK
    sel2.observe(SETTLED_FRAMES)
    assert sel2.selection() == FALLBACK


def test_default_settle_window_outlasts_the_walk_in():
    """The default must outlast p1b's measured ~93-tick FK walk-in (at most one
    TFMessage per tick, so N messages span at least N ticks)."""
    observed_walk_in_ticks = 93
    assert observed_walk_in_ticks < DEFAULT_SETTLE_MSGS

    sel = TaskFrameSelector(FALLBACK)
    _observe_n(sel, WALKIN_FRAMES, observed_walk_in_ticks)
    assert sel.selection() is None, "fallback latched inside a walk-in-length window"
    sel.observe(SETTLED_FRAMES)
    assert sel.selection() == VIRTUAL_TCP_FRAME


def test_messages_carrying_neither_frame_are_not_evidence():
    """They must not advance the window toward a fallback never published."""
    sel = TaskFrameSelector(FALLBACK, settle_msgs=3)
    _observe_n(sel, ["some_other_link_actual"], 10)
    assert sel.selection() is None


def test_on_rewire_invalidates_everything():
    """The next controller may control a different point entirely."""
    sel = TaskFrameSelector(FALLBACK, settle_msgs=2)
    sel.observe(SETTLED_FRAMES)
    sel.mark_seeded()
    assert sel.selection() == VIRTUAL_TCP_FRAME
    assert sel.seeded() is True

    sel.on_rewire()
    assert sel.selection() is None
    assert sel.seeded() is False

    # The window restarts too — a partially-elapsed count does not carry over.
    sel.observe(WALKIN_FRAMES)
    assert sel.selection() is None
    sel.observe(WALKIN_FRAMES)
    assert sel.selection() == FALLBACK


def test_seeded_flag_is_one_shot_per_rewire():
    """Re-seeding the target panel every frame would fight the operator's typing."""
    sel = TaskFrameSelector(FALLBACK)
    assert sel.seeded() is False
    sel.mark_seeded()
    assert sel.seeded() is True
    sel.mark_seeded()
    assert sel.seeded() is True


def test_rewire_replaces_the_tf_buffer_and_invalidates_the_frame():
    """The previous controller's frame and pose must stop reading as live. The buffer
    swap is defence in depth (tf2 would resolve its transforms for 10 s). Driven on the
    reset helper: the full rewire needs a live node (test_demo_gui_pull's AC-5)."""
    from integrated_bringup.demo_gui.app import DemoControllerGUI
    from integrated_bringup.demo_gui.pull import PULL_UNAVAILABLE, PullPeakHold, PullSnapshot

    class _State:
        pass

    state = _State()
    state._pull = PullSnapshot.unavailable()
    state._pull_peak = PullPeakHold()
    state._wbc_active = False
    state._task_frame = TaskFrameSelector(FALLBACK)
    state._task_frame.observe(SETTLED_FRAMES)
    state._task_frame.mark_seeded()
    state._task_pose_valid = True
    old_buffer = object()
    state._tf_buffer = old_buffer

    DemoControllerGUI._reset_controller_sourced_state(state)

    assert state._tf_buffer is not old_buffer, "stale tf cache survived the rewire"
    assert state._task_frame.selection() is None
    assert state._task_frame.seeded() is False
    assert state._task_pose_valid is False
    assert state._pull is PULL_UNAVAILABLE


@pytest.mark.parametrize(
    ("ctrl", "joint_seeds"),
    [("demo_task_controller", []), ("demo_wbc_controller", [[0.5] * 6])],
    ids=["task", "dual-space"],
)
def test_switch_controller_does_not_seed_the_task_panel(ctrl, joint_seeds):
    """At switch time current_task_positions still holds the PREVIOUS controller's
    pose; the Tk refresh seeds the box once the frame settles instead. The joint
    panel has no frame ambiguity and is seeded at the click."""
    from integrated_bringup.demo_gui.app import DemoControllerGUI

    seeds = {"joint": [], "task": []}
    nothing = lambda *_args: None  # noqa: E731
    gui = types.SimpleNamespace(
        selected_ctrl=types.SimpleNamespace(get=lambda: ctrl),
        switch_controller_client=types.SimpleNamespace(
            service_is_ready=lambda: True,
            call_async=lambda _req: types.SimpleNamespace(add_done_callback=nothing),
        ),
        current_positions=[0.5] * 6,
        current_task_positions=[9.0] * 6,  # the previous controller's pose
        current_hand_positions=[],
        _status_labels_names=[],
        _status_joint_label_texts=[],
        _paint_active_status=nothing,
        _show_gains_panel=nothing,
        _update_target_inputs_state=nothing,
        _set_joint_target_entries=seeds["joint"].append,
        _set_task_target_entries=seeds["task"].append,
        _set_hand_target_entries=nothing,
    )

    DemoControllerGUI._on_switch_controller(gui)

    assert seeds == {"joint": joint_seeds, "task": []}


def _seed_once(gui, task_live):
    from integrated_bringup.demo_gui.app import DemoControllerGUI

    DemoControllerGUI._seed_task_target_once(gui, task_live)


def _unseeded_gui(selected="demo_task_controller"):
    seeded = []
    frame = types.SimpleNamespace(
        seeded=lambda: bool(seeded), mark_seeded=lambda: seeded.append(True)
    )
    gui = types.SimpleNamespace(
        selected_ctrl=types.SimpleNamespace(get=lambda: selected),
        _task_frame=frame,
        _task_space_ready=lambda idx: True,
        _task_pose_in_goal_frame=lambda: [0.1, 0.2, 0.3, 0.0, 0.0, 0.5],
        seeds=[],
        _update_target_inputs_state=lambda idx: None,
    )
    gui._set_task_target_entries = gui.seeds.append
    return gui


def test_the_refresh_seeds_the_task_panel_once_from_the_live_pose():
    gui = _unseeded_gui()
    _seed_once(gui, task_live=True)
    _seed_once(gui, task_live=True)
    assert gui.seeds == [[0.1, 0.2, 0.3, 0.0, 0.0, 0.5]]


@pytest.mark.parametrize(
    ("selected", "task_live"),
    [("demo_task_controller", False), ("", True)],
    ids=["no-live-pose", "no-controller"],
)
def test_the_refresh_waits_for_a_live_pose_and_a_controller(selected, task_live):
    """Without either there is nothing honest to seed, and the one seed is still owed."""
    gui = _unseeded_gui(selected)
    _seed_once(gui, task_live=task_live)
    assert gui.seeds == []
    assert not gui._task_frame.seeded()


def _egress(route: str, *, settled: bool) -> list:
    """Drive one route to a task goal; return what it sent or filled in."""
    from integrated_bringup.demo_gui.app import DemoControllerGUI

    ctrl = "demo_task_controller"
    out = []
    nothing = lambda *_args: None  # noqa: E731
    selector = TaskFrameSelector(FALLBACK)
    if settled:
        selector.observe(SETTLED_FRAMES)

    def _publish(msg):
        if msg.goal_type == "task":
            out.append(list(msg.task_target))

    gui = types.SimpleNamespace(
        selected_ctrl=types.SimpleNamespace(get=lambda: ctrl),
        _task_frame=selector,
        _task_pose_valid=True,
        _task_pose_in_goal_frame=lambda: [0.1] * 6,
        _set_task_target_entries=out.append,
        _set_joint_target_entries=nothing,
        _set_hand_target_entries=nothing,
        _show_root_task_goal=nothing,
        _task_target_entries=[types.SimpleNamespace(get=lambda: "0.1")] * 6,
        _hand_target_entries=[],
        _entries_world=None,
        _scene_world=None,
        _profile=types.SimpleNamespace(tcp_parent="base"),
        _shape=types.SimpleNamespace(
            arm_dof=6, arm_joint_names=["j"] * 6, hand_dof=1, hand_motor_names=["h"]
        ),
        _presets={
            "p": {
                "controller": ctrl,
                "robot_goal_type": "task",
                "robot_target": [0.1] * 6,
                "positions_deg": [0.0],
            }
        },
        _active_ctrl=ctrl,
        estop_active=False,
        current_positions=[0.0] * 6,
        current_hand_positions=[0.0],
        robot_cmd_pub=types.SimpleNamespace(publish=_publish),
        hand_cmd_pub=types.SimpleNamespace(publish=nothing),
        _hand_goal_block=lambda: "",
        _publish_hand=lambda _msg, _what: "",
        _set_hand_speed_then=lambda _ctrl, _dist, _time, _what, then: then(),
        get_logger=lambda: types.SimpleNamespace(info=nothing, warn=nothing, error=nothing),
    )
    for name in ("_task_space_ready", "_selected_world", "_task_goal_frame_id"):
        setattr(gui, name, types.MethodType(getattr(DemoControllerGUI, name), gui))

    if route == "send":
        DemoControllerGUI._publish_target(gui)
    elif route == "copy":
        DemoControllerGUI._copy_current_to_target(gui)
    else:
        DemoControllerGUI._send_preset(gui, preset_name="p", atomic=route == "toggle")
    return out


@pytest.mark.parametrize("route", ["send", "preset", "toggle", "copy"])
@pytest.mark.parametrize(("settled", "count"), [(True, 1), (False, 0)])
def test_every_task_goal_egress_passes_the_frame_gate(route, settled, count):
    """All routes to a task goal; _send_preset publishes right after a switch,
    inside the window the gate closes."""
    assert len(_egress(route, settled=settled)) == count


@pytest.mark.parametrize(
    ("frames", "lookup_fails", "pose_x"),
    [
        (SETTLED_FRAMES, False, 2.0),  # the virtual TCP, not the profile's tool0
        (WALKIN_FRAMES, False, None),  # unsettled: no frame to read
        (SETTLED_FRAMES, True, None),  # settled, but tf cannot resolve it
    ],
    ids=["selected-frame", "unsettled", "lookup-failed"],
)
def test_task_pose_lookup_uses_the_selected_frame(frames, lookup_fails, pose_x):
    """Follow the selector, not the profile's child frame; a pose that cannot be read
    in that frame must stop reading as live."""
    from integrated_bringup.demo_gui.app import DemoControllerGUI, TransformException

    x_of = {FALLBACK: 1.0, VIRTUAL_TCP_FRAME: 2.0}

    def _lookup(_parent, child, _time):
        if lookup_fails:
            raise TransformException("no such frame")
        return types.SimpleNamespace(
            transform=types.SimpleNamespace(
                translation=types.SimpleNamespace(x=x_of[child], y=0.0, z=0.0),
                rotation=types.SimpleNamespace(w=1.0, x=0.0, y=0.0, z=0.0),
            )
        )

    selector = TaskFrameSelector(FALLBACK)
    selector.observe(frames)
    gui = types.SimpleNamespace(
        _shape=types.SimpleNamespace(arm_dof=6),
        _task_frame=selector,
        _tf_parent_frame="base",
        _tf_child_frame=FALLBACK,
        _tf_buffer=types.SimpleNamespace(lookup_transform=_lookup),
        _task_pose_valid=True,
        current_task_positions=[0.0] * 6,
    )

    DemoControllerGUI._arm_joint_cb(gui, types.SimpleNamespace(position=[], name=[]))

    assert gui._task_pose_valid is (pose_x is not None)
    assert gui.current_task_positions[0] == (pose_x or 0.0)


def test_task_entry_degree_round_trip_is_identity():
    """Entries are written in degrees and read back with math.radians (#292 moved when,
    not how); a regression would silently scale every orientation goal."""
    for rad in (0.0, 0.5, -1.5708, 3.0, -3.14159):
        text = f"{math.degrees(rad):.4f}"  # what _set_task_target_entries writes
        assert math.radians(float(text)) == pytest.approx(rad, abs=1e-6)

    for metres in (0.0, 0.4137, -0.0866):
        text = f"{metres:.4f}"  # translation entries are metres on both sides
        assert float(text) == pytest.approx(metres, abs=1e-6)
