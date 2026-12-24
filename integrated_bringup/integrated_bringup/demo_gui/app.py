"""DemoControllerGUI Tk app + main entrypoint.

Split out of scripts/demo_controller_gui.py (Phase 0a). Behavior delta = 0:
all module-level constants and value-builders moved to .config; the class
body is unchanged. Future phases may break panel-builder methods out into
their own modules.

- Select between Demo Joint / Demo Task and tune their runtime gains
- Controller switch  → /rtc_cm/switch_controller srv (single-active, D-A1)
- Gain Apply / Load  → AsyncParameterClient on the active controller's
                       LifecycleNode (params declared in DeclareGainParameters
                       in each demo's source file). Read-only caps
                       (*_max_traj_velocity) take no typing and are skipped on
                       Apply; a refusal's reason is shown in the panel.
- Force-PI grasp     → /<active>/grasp_command srv (rtc_msgs/GraspCommand)
- Grasp mode         → `grasp_controller_type` parameter, read back for the
                       Grasp tab readout and writable via Set Mode; the
                       controller refuses the switch unless the hand is quiet
                       and the reason is shown verbatim
- Virtual TCP        → `virtual_tcp_{mode,offset,orientation}` parameters,
                       read for the Control tab's Virtual TCP panel and
                       writable there while the selected controller is
                       inactive; a refusal's reason is shown verbatim
- E-STOP status      → /system/estop_status (subscribe)
- Clear E-STOP       → /rtc_cm/clear_estop srv, two calls: an empty ack to learn
                       the latched reason, then the operator-confirmed echo
- Reset fault        → /rtc_cm/reset_fault srv on the active controller's Name()
- Robot/hand target  → /<active>/<group>/joint_goal (RobotTarget pub); the arm
                       and hand group names come from the active controller's
                       claimed_groups (_active_groups), not hard-coded
- Live joint state   → /rtc_cm/<group>/joint_states (sensor_msgs/JointState),
                       rewired per active controller's claimed_groups
- Live TCP pose      → tf2 lookup tcp_parent→tcp_child; the active
                       controller's <config_key>/transforms is fed into the
                       tf buffer by _transforms_cb (no /tf publisher exists)
- Task goal frame    → the Task Target panel's Frame selector: tcp_parent or
                       scene_world (header.frame_id, #779); the world is read
                       from the CM's urdf.extra_frames.scene_world.* params
                       (demo_gui.goal_frame) and the pose shown and seeded in it
- Posture sequence   → the Sequence tab plays a list of hand presets in order
                       (demo_gui.sequence): per-step move time and dwell on a
                       0.01 s grid, once or looped, hand targets only — the arm
                       is not commanded
- Multi-frame CLIK   → on a profile that ships demo_dualarm_controller: gain
                       rows built from its YAML, one <task>/task_goal publisher
                       per task, and a status readout from the tail of its
                       per-tick CSV log (demo_gui.dualarm)
"""

import argparse
import contextlib
import copy
import functools
import json
import math
import os
import sys
import threading
import time
import tkinter as tk
from tkinter import font as tkfont, messagebox, ttk

import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from rtc_msgs.msg import (
    CalibrationCommand,
    CalibrationStatus,
    CatchingState,
    GraspState,
    RobotTarget,
    WbcState,
)
from rtc_msgs.srv import ClearEstop, GraspCommand, LaunchBall, ResetFault, SwitchController

from ..demo_sequence.files import FileProblem
from .ball_launch import (
    BALL_PREDICTION_TOPIC,
    BALL_TRUTH_TOPIC,
    BallStatus,
    parse_launch_condition,
)
from .catalog import ControllerCatalog
from .catching import (
    CATCHING_ENABLE_PARAM,
    CATCHING_SEARCH_MODE_PARAM,
    CATCHING_SEGMENT_MODE_PARAM,
    CATCHING_STATE_TOPIC,
    CatchingStatus,
    budget_param_names,
    search_budget_query_due,
    search_mode_query_due,
    segment_budget_query_due,
    segment_mode_query_due,
)
from .config import (
    _CALIB_STATE_COLORS,
    _CALIB_STATE_NAMES,
    ANGLE_INDICES,  # noqa: F401  (preserved for downstream compat)
    FINGERTIP_NAMES,
    FORCE_PI_FINGER_NAMES,
    GAIN_DEFS,
    GAIN_GROUP_LAYOUT,
    GAIN_GROUP_PARENT_GRASP,
    GAIN_PARAM_DISPATCH,
    GAIN_ROW_NAMES,
    GRASP_MODE_FG_ACTIVE,
    GRASP_MODE_FG_BLOCKED,
    GRASP_MODE_FG_UNKNOWN,
    GRASP_MODE_OWNERS,
    GRASP_MODE_PARAM,
    GRASP_MODE_READOUT,
    GRASP_MODE_UNKNOWN,
    GRASP_MODES,
    GRASP_PHASE_NAMES,
    GROUP_SCALARS_PER_ROW,
    HAND_TAUFF_GROUP,
    HAND_TAUFF_SOURCE_PARAM,
    HAND_TAUFF_SOURCES,
    JOINT_SPACE,
    NO_EXTERNAL_COMMAND_CONTROLLERS,
    PRESET_SIDE_KEY,
    SENSOR_CALIBRATIONS,
    TARGET_LABELS,  # noqa: F401  (preserved for downstream compat)
    WBC_PHASE_NAMES,
    _read_only,
    _resolve_preset_path,
    _set_bool,
    _set_double,
    _set_double_array,
    _set_int,
    default_presets_for,
    grasp_command_enabled,
    grasp_mode_fg,
    mirror_presets,
    preset_hand_targets,
    presets_refused_for_side,
    read_only_gain_rows,
    refused_preset_path,
    register_scalar_gain_schema,
    superseded_default_presets,
    target_panel_states,
)
from .discovery import ROBOT_PROFILES, RobotProfile, RobotShape, short_joint_labels
from .dualarm import (
    DUALARM_CONFIG_KEY,
    GOAL_AXIS_LABELS,
    LEVEL_BAD,
    LEVEL_IDLE,
    LEVEL_OK,
    LEVEL_WARN,
    STATUS_KEYS,
    STATUS_LABELS,
    TASK_STATUS_COLUMNS,
    CmView,
    DiagTail,
    DualArmSpec,
    MeasuredPose,
    MeasuredPoses,
    TaskSpec,
    build_status,
    copy_allowed,
    diag_csv_path,
    dualarm_config_path,
    euler_note,
    format_goal_entries,
    frame_choices,
    frame_note,
    gain_group_layout,
    gain_rows,
    goal_frame_id,
    goal_topic,
    load_dualarm_spec,
    measured_child_frame,
    parse_goal_entries,
    resolve_session_dir,
    status_keys,
    task_status_key,
)
from .goal_frame import (
    CM_NODE,
    SCENE_WORLD_PREFIX,
    WORLD_LABEL,
    SceneWorld,
    answer_in_request_order,
    convert_pose,
    frame_id_for,
    frame_labels,
    parse_scene_world,
)
from .hand_joint import (
    HAND_JOINT_GAIN_LAYOUT,
    HAND_JOINT_MODE_PARAM,
    HAND_JOINT_MODES,
    HAND_JOINT_OWNERS,
    HAND_JOINT_READOUT,
    format_mode_readout,
    goal_block_reason,
    hand_joint_gain_rows,
)
from .hand_step import (
    CATCHING_CONFIG_KEY,
    PROFILE_PARAMETERS,
    HandStepPanel,
    StepPose,
)
from .latch_clear import (
    CLEAR_ESTOP_SERVICE,
    RESET_FAULT_LOST_S,
    RESET_FAULT_SERVICE,
    EstopClearFlow,
    ReplySummary,
    reset_fault_target,
    summarize_reply,
)
from .param_readout import CachedParamReadout
from .preset_speed import describe_plan, hand_speed_params, plan_hand_speed
from .preset_toggle import (
    PresetToggleState,
    atomic_write_json,
    format_keysym,
    is_text_input_widget,
    load_toggle_settings,
    normalize_keysym,
    resolve_preset_pair,
    save_toggle_settings,
    toggle_mapping_warning,
)
from .pull import (
    PLACEHOLDER,
    SOURCE_GRASP,
    SOURCE_WBC,
    VALUE_FG,
    PullPeakHold,
    PullSnapshot,
    build_render,
)
from .sequence import (
    MAX_NEXT_AT_PCT,
    MAX_TIME_S,
    MAX_TOLERANCE_DEG,
    MIN_NEXT_AT_PCT,
    MIN_TIME_S,
    MIN_TOLERANCE_DEG,
    MODE_LOOP,
    MODE_ONCE,
    SequenceFile,
    SequenceRunner,
    SequenceStep,
    clamp_dwell,
    clamp_next_at_pct,
    clamp_time,
    clamp_tolerance,
    load_sequence_file,
    moved,
    normalize_sequence_file,
    resolve_steps,
    save_sequence_file,
    settle_problem,
    step_problem,
    with_all_times,
)
from .shipped import (
    REFUSED,
    SEED,
    Choice,
    ShippedProfile,
    check_calibration,
    choose,
    load_shipped,
    read_seed_hash,
    read_working,
    validate_sequence,
    write_seed_hash,
)
from .task_frame import TaskFrameSelector
from .vtcp import (
    VTCP_MODE_PARAM,
    VTCP_MODES,
    VTCP_OFFSET_PARAM,
    VTCP_ORIENTATION_PARAM,
    VTCP_OWNERS,
    VTCP_READOUT,
    VtcpConfigView,
    apply_enabled,
    format_readout,
    format_value,
    parse_inputs,
    seed_due,
)


def _quat_to_rpy(qw: float, qx: float, qy: float, qz: float) -> tuple[float, float, float]:
    """Hamilton quaternion (w,x,y,z) → ZYX RPY (roll,pitch,yaw).

    Mirrors `pinocchio::rpy::matrixToRpy` so values match what the demo
    controllers used to publish in `GuiPosition.task_positions`.
    """
    roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    sinp = 2.0 * (qw * qy - qz * qx)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return roll, pitch, yaw


def _toggle_stage(method):
    """Release the hotkey if a preset-toggle stage raises.

    Each stage runs from its own Tk callback (key press, switch-controller
    response, ``after`` poll), so an exception would unwind past the stage that
    owns ``_toggle_in_flight`` and leave the hotkey dead until restart.
    """

    @functools.wraps(method)
    def wrapper(self, role, *args, **kwargs):
        try:
            return method(self, role, *args, **kwargs)
        except Exception as exc:
            self._toggle_in_flight = False
            self.get_logger().error(f"Preset toggle ({role}) aborted: {exc!r}")
            raise

    return wrapper


# Period of the Sequence tab's run loop. Step times are set on a 0.01 s grid, so
# the loop that decides "this step is over" may not be coarser than that.
SEQUENCE_TICK_MS = 10

# A preset's hand goal waits for the speed set this long before it is sent
# anyway — a parameter service that never answers must not hold the goal (or the
# toggle shortcut, which is released by the send's completion) for ever.
PRESET_SPEED_TIMEOUT_MS = 1000


def _set_entry_text(entry, text: str) -> None:
    """Replace an Entry's text whatever its state — a read-only Entry ignores
    insert/delete, so it is opened for the write and put back."""
    state = str(entry.cget("state"))
    entry.config(state="normal")
    entry.delete(0, tk.END)
    entry.insert(0, text)
    entry.config(state=state)


def _result_fg(ok: bool | None) -> str:
    """Colour of a panel's outcome line. ``None`` is in flight: a request that
    has left the GUI is not a change that happened, so it gets the unknown
    colour rather than the accepted one."""
    if ok is None:
        return GRASP_MODE_FG_UNKNOWN
    return GRASP_MODE_FG_ACTIVE if ok else GRASP_MODE_FG_BLOCKED


class DemoControllerGUI(Node):
    def __init__(self, robot: str = "ur5e_p1a", session_dir: str | None = None):
        super().__init__("demo_controller_gui")

        # --robot selects the static joint/frame profile (see discovery.py).
        # Raises ValueError on an unknown key — main() reports + exits rather
        # than sizing widgets for the wrong arm/hand.
        self._profile: RobotProfile = RobotProfile.for_robot(robot)

        # Multi-frame CLIK controller (demo_gui.dualarm). None on a profile
        # whose bringup ships no YAML for it: no tab, no publishers, no gain
        # rows — the GUI is then exactly what it was without this controller.
        # Read before the controller catalog is built, because its gain rows
        # are what makes the catalog count it as tunable.
        self._dualarm_spec: DualArmSpec | None = self._load_dualarm_spec(robot)
        self._register_hand_joint_gains()
        self._dualarm_goal_pubs: dict[str, rclpy.publisher.Publisher] = {}
        # TF child frame -> the task whose measured pose it carries.
        self._dualarm_children: dict[str, TaskSpec] = {}
        self._dualarm_poses = MeasuredPoses()
        self._dualarm_tail = DiagTail()
        self._dualarm_session_arg = session_dir
        self._dualarm_status_due_s = 0.0  # monotonic; next read of the log tail
        self._dualarm_was_active = False  # Tk thread: was it active last frame?
        self._prev_dualarm: dict[str, str] = {}
        if self._dualarm_spec is not None:
            for task in self._dualarm_spec.tasks:
                # Created once and kept: a goal is sent ONCE, and a publisher
                # made at the click would publish before discovery matched it.
                self._dualarm_goal_pubs[task.name] = self.create_publisher(
                    RobotTarget, goal_topic(task.name), 1
                )
                self._dualarm_children[measured_child_frame(task)] = task

        # Phase 4: target / grasp_state / wbc_state / tof are owned by the
        # active controller (/<config_key>/...). We defer creating them until
        # /rtc_cm/active_controller_name tells us the namespace, and re-create
        # them whenever the name changes (controller switch). joint_states는
        # ctrl-agnostic /rtc_cm/<group>/joint_states 로 처리되나, TCP pose 의
        # {ns}/transforms 는 controller-owned 이라 rewire 대상 (_transforms_sub).
        self._active_ctrl: str = ""
        # Controller a Switch click asked for, until the switch is settled: the
        # Active line says "switching" meanwhile, whatever repaints it.
        self._switch_pending: str = ""
        # (arm_group, hand_group) the controller-owned topics are currently
        # wired to. Resolved from the active controller's claimed_groups
        # (see _active_groups); ("", "") means "not yet wired". Tracked so a
        # later catalog response carrying the real groups re-wires once.
        self._wired_groups: tuple[str, str] = ("", "")
        self.robot_cmd_pub = None
        self.hand_cmd_pub = None
        # Namespace the command publishers are bound to, set only once
        # _rewire_owned_topics has recreated them. _active_ctrl changes BEFORE
        # the rewire runs (executor thread), so it cannot tell the Tk thread
        # that the publishers already point at the new controller. The lock
        # spans the whole rewire so a sender never sees a half-destroyed pair.
        self._owned_topics_lock = threading.Lock()
        self._owned_topics_ns = ""
        self._arm_gui_sub = None
        self._hand_gui_sub = None
        self._grasp_state_sub = None
        # Phase 3: WBC controllers publish wbc_state instead of grasp_state.
        # Subscribed alongside grasp_state — only the controller currently
        # active publishes anything, so both subs coexisting is harmless.
        self._wbc_state_sub = None
        # The arm-tip TF is broadcast on the active controller's
        # {ns}/transforms topic (there is NO /tf publisher in the bringup),
        # so it is rebound on controller switch like the other owned topics.
        self._transforms_sub = None

        # /rtc_cm/switch_controller srv client (single-CM scope per D-A2)
        self.switch_controller_client = self.create_client(
            SwitchController, "/rtc_cm/switch_controller"
        )

        # The two latch clears — separate services for separate
        # latches (E-8); see demo_gui.latch_clear. The flow object is touched on
        # the Tk thread only: service replies are marshalled there.
        self._clear_estop_client = self.create_client(ClearEstop, CLEAR_ESTOP_SERVICE)
        self._reset_fault_client = self.create_client(ResetFault, RESET_FAULT_SERVICE)
        self._estop_clear = EstopClearFlow()
        self._reset_fault_sent_at: float | None = None  # monotonic; None = no call pending

        # Projectile ball. Sim-only lanes: on hardware
        # nothing serves them and the panel stays on "never received", which is
        # the honest readout rather than a hidden error.
        self._ball_status = BallStatus()

        # Hand step. The panel holds only what the
        # CATCHING controller reported; with no such controller configured it
        # stays empty and says so, which is the honest readout on a profile
        # that ships no catching YAML.
        self._hand_step = HandStepPanel()

        # Catching controller state. Subscribed on the
        # CATCHING controller's own namespace, not on the active one: the topic
        # is lifecycle-gated, so a profile that never runs this controller sees
        # "never received" — which is the honest readout — and switching away
        # from it lets the feed go stale rather than silently reusing whatever
        # the active controller happens to publish.
        self._catching = CatchingStatus()
        # Throttle state of the segment-mode parameter read (Tk thread only).
        self._segment_mode_last_query_s: float | None = None
        self._segment_mode_in_flight = False
        # Same for the search-mode read (a second, independent throttle).
        self._search_mode_last_query_s: float | None = None
        self._search_mode_in_flight = False
        # Budget reads of the selected planners: kind -> [last_query_s, in_flight].
        self._budget_throttle: dict[str, list] = {
            "segment": [None, False],
            "search": [None, False],
        }
        self.create_subscription(
            CatchingState,
            f"/{CATCHING_CONFIG_KEY}/{CATCHING_STATE_TOPIC}",
            self._catching_state_cb,
            1,
        )
        self._launch_ball_client = self.create_client(LaunchBall, "/sim/launch_ball_at")
        self._reset_ball_client = self.create_client(Trigger, "/sim/reset_ball")
        self.create_subscription(
            Odometry, BALL_TRUTH_TOPIC, self._ball_truth_cb, qos_profile_sensor_data
        )
        # The publisher of the prediction lane is hardcoded RELIABLE in
        # ball_perception, so this subscriber has to be reliable too — a
        # best-effort subscriber is incompatible and would receive nothing
        # while looking perfectly healthy.
        self.create_subscription(PointCloud2, BALL_PREDICTION_TOPIC, self._ball_prediction_cb, 10)

        # AsyncParameterClient + grasp_command client per controller. Created
        # lazily (and rebound on /rtc_cm/active_controller_name change) so we
        # don't pin clients against controllers that may not have come up yet.
        # Param services live on the LifecycleNode FQN /<config_key>/<config_key>;
        # grasp_command is a relative srv under /<config_key>/grasp_command.
        self._param_clients: dict[str, AsyncParameterClient] = {}
        self._grasp_clients: dict[str, rclpy.client.Client] = {}

        # config_key -> the controller's `grasp_controller_type`. Cached to keep
        # the 5 s catalog poll and every radio click off the parameter service;
        # controller switching only activates/deactivates, never re-configures,
        # so nothing changes this value except a `set_parameters` — and the one
        # writer the GUI knows about is its own Set Mode button, which re-reads
        # past it (_after_grasp_mode_set). A mode set from elsewhere
        # (`ros2 param set`) is therefore not observed until the next forced
        # read; the readout can lag, and the controller — not this cache — is
        # what gates the command.
        # A *failed* read is never cached, which is what makes the fetch retry
        # after a CM restart or a query issued before the controller finished
        # configuring. param_readout.py holds these read rules for both panels.
        self._grasp_modes: dict[str, str] = {}
        self._grasp_mode_reader = self._make_reader(
            GRASP_MODE_READOUT, self._grasp_modes, self._apply_grasp_mode
        )

        # (config_key, mode) last seeded into the Grasp tab's mode combobox.
        # The combobox is a *request* widget: it is seeded from the live mode
        # when that changes (or when the selection moves to another controller)
        # and otherwise left alone, so the 5 s poll cannot wipe a pick the
        # operator has made but not yet applied.
        self._grasp_mode_seeded: tuple[str, str] | None = None

        # config_key -> the controller's virtual_tcp_* values (#847), cached on
        # the same terms as _grasp_modes (the same reader): a failed read is
        # never cached, and the GUI's own Apply re-reads past it. Unlike the
        # grasp mode, Load VTCP re-reads past it too — the values also change
        # through `ros2 param set` and through a re-configure that keeps a value
        # set earlier, and Load is the operator asking what is there now.
        self._vtcp_configs: dict[str, VtcpConfigView] = {}
        self._vtcp_reader = self._make_reader(VTCP_READOUT, self._vtcp_configs, self._paint_vtcp)
        # (config_key, values) last written into the panel's input widgets; see
        # vtcp.seed_due.
        self._vtcp_seeded: tuple[str, VtcpConfigView | None] | None = None
        # config_key -> hand_joint_controller's `mode`, cached like the VTCP
        # values. The send guard reads it (_hand_goal_block), the panel paints it.
        self._hand_joint_modes: dict[str, str] = {}
        self._hand_joint_reader = self._make_reader(
            HAND_JOINT_READOUT, self._hand_joint_modes, self._paint_hand_joint
        )
        self._hand_joint_seeded: tuple[str, str | None] | None = None
        # #779: the frame the Task Target panel states its goal in. The world is
        # not in TF, so the CM's scene_world parameters are read (goal_frame)
        # and carry the live base-frame pose into it. None until read, and
        # whenever the bring-up has no usable world; re-read after a switch
        # (a restarted CM may run another scene).
        self._scene_world: SceneWorld | None = None
        self._scene_world_why = "the CM's scene_world has not been read yet"
        self._scene_world_known = False
        self._scene_world_in_flight = False
        self._scene_world_last_query_s = 0.0
        # Bumped on every switch: an answer to a query sent before it is dropped.
        self._scene_world_gen = 0
        self._cm_param_client: AsyncParameterClient | None = None
        # The world the Task Target entries' numbers are stated in (None = the
        # arm root) — kept apart from the selector, so a frame change without a
        # live pose to re-seed from converts the numbers instead of relabelling them.
        self._entries_world: SceneWorld | None = None

        # Sensor calibration (Control tab). The driver namespaces these under the
        # hand device group (/<hand_group>/calibration/*), so derive the prefix
        # from the --robot profile — hard-wiring /p1a/ here would send p1b's GUI
        # calibration to the wrong namespace.
        calib_ns = self._profile.hand_group
        self.calib_cmd_pub = self.create_publisher(
            CalibrationCommand, f"/{calib_ns}/calibration/command", 1
        )
        # sensor_type -> latest CalibrationStatus snapshot
        self._calib_status: dict[int, CalibrationStatus] = {}
        # sensor_type -> Tk StringVar (status label text)
        self._calib_status_vars: dict[int, tk.StringVar] = {}
        # sensor_type -> tk.Label widget (for colour updates)
        self._calib_status_labels: dict[int, tk.Label] = {}
        self.create_subscription(
            CalibrationStatus, f"/{calib_ns}/calibration/status", self._calib_status_cb, 1
        )

        # Robot shape comes from the --robot profile so widgets size to the
        # right arm/hand at launch (ur5e_p1a 6+10, iiwa7_leap 7+16).
        # ``_shape_mismatch_warned`` keeps joint-state callbacks from spamming
        # /rosout — one WARN per (side, observed-name-tuple) if the live
        # controller's joint span still disagrees with the chosen profile.
        self._shape: RobotShape = self._profile.shape
        self._shape_mismatch_warned: set[tuple[str, tuple[str, ...]]] = set()

        # Subscriptions (Phase 4: arm/hand state는 ctrl-agnostic /rtc_cm/<group>/
        # joint_states; TCP pose는 tf2 listener `base → tool0_actual`).
        self.current_positions = [0.0] * self._shape.arm_dof
        self.current_task_positions = [0.0] * 6
        self.current_hand_positions = [0.0] * self._shape.hand_dof

        self.estop_active = False
        # transient_local, like the CM writer (#588): the status is published on
        # change only, and a volatile reader never receives a transient_local
        # writer's history — a GUI started after the latch read NORMAL until the
        # next transition.
        from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

        estop_qos = QoSProfile(depth=1)
        estop_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        estop_qos.reliability = QoSReliabilityPolicy.RELIABLE
        self.create_subscription(Bool, "/system/estop_status", self._estop_cb, estop_qos)

        # Per-group JointState lives on /rtc_cm/<group>/joint_states. The group
        # names are robot-specific (iiwa7/leap vs ur5e/p1a), so these subs are
        # created in the rewire (_rewire_owned_topics) against the active
        # controller's claimed_groups — not hard-wired here.

        # TCP pose: the controller broadcasts its arm-tip TF on the
        # {ns}/transforms topic (not /tf — no /tf publisher exists), so
        # _transforms_cb feeds this buffer manually (bound per active
        # controller in _rewire_owned_topics); _arm_joint_cb reads
        # tcp_parent→tcp_child back out via lookup_transform.
        self._tf_buffer = Buffer()
        self._tf_parent_frame = self._profile.tcp_parent
        # #292: the child frame is NOT fixed by the profile. A task controller
        # with virtual_tcp_mode enabled controls a virtual TCP, and reading
        # tool0 while it does that puts the displayed pose and the published
        # goal in different frames. TaskFrameSelector picks the frame from what
        # the active controller actually broadcasts; profile.tcp_child is only
        # the fallback for controllers that never broadcast a virtual TCP.
        self._task_frame = TaskFrameSelector(self._profile.tcp_child)
        # Is current_task_positions a live reading in the selected frame? False
        # before the frame settles and whenever the lookup fails, so the readout
        # can say so instead of showing the previous controller's numbers.
        self._task_pose_valid = False

        # _pending_load_gains carries a tk-thread callback to fire after
        # AsyncParameterClient.get_parameters resolves on the executor.
        self._pending_load_gains = False

        # Grasp state subscription
        self._grasp_detected = False
        self._grasp_num_active = 0
        self._grasp_max_force = 0.0
        self._grasp_force_threshold = 1.0
        self._grasp_min_fingertips = 2
        self._grasp_force_mag = [0.0] * len(FINGERTIP_NAMES)
        self._grasp_contact_flag = [0.0] * len(FINGERTIP_NAMES)
        self._grasp_inference_valid = [False] * len(FINGERTIP_NAMES)
        # Force-PI grasp controller state
        self._grasp_phase = 0
        self._grasp_target_force_val = 0.0
        # Phase 3: tracks whether the latest phase update came from a WBC
        # publisher (8-state FSM) versus a Force-PI grasp publisher
        # (6-state FSM); the phase widget picks the matching label table.
        self._wbc_active = False
        self._fp_finger_s = [0.0] * len(FORCE_PI_FINGER_NAMES)
        self._fp_filtered_force = [0.0] * len(FORCE_PI_FINGER_NAMES)
        self._fp_force_error = [0.0] * len(FORCE_PI_FINGER_NAMES)
        self._fp_stiffness_est = [0.0] * len(FORCE_PI_FINGER_NAMES)
        # Pull-force estimate (#167) — GraspState/WbcState 의 pull 블록은 동일한
        # PullEstimate 이므로 _store_pull_fields 하나로 양쪽 콜백을 커버.
        #
        # 개별 필드 6개가 아니라 immutable snapshot 하나를 통째로 재바인딩한다
        # (#234 P-2/P-8/P-10): 콜백(rclpy executor)과 렌더(Tk)가 서로 다른 tick
        # 의 필드를 섞어 볼 수 없고, 도착 시각·source·frame 이 데이터와 함께
        # 실려 freshness 판정이 렌더 시점의 추측이 아니라 데이터의 성질이 된다.
        self._pull: PullSnapshot = PullSnapshot.unavailable()
        # Pull-panel value widgets, keyed by the field names build_render emits
        # (populated by the panel builder on the Tk thread).
        self._pull_labels: dict[str, tk.Label] = {}
        # 5 Hz 렌더 사이를 지나가는 수백 tick 의 slip 진단 극값 (#234 P-20).
        self._pull_peak = PullPeakHold()

        # Phase 4: subscribe to the active controller name and rebind
        # controller-owned topics on each change.
        from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

        latched_qos = QoSProfile(depth=1)
        latched_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        latched_qos.reliability = QoSReliabilityPolicy.RELIABLE
        self.create_subscription(
            String, "/rtc_cm/active_controller_name", self._on_active_controller, latched_qos
        )

        # Hand presets (loaded from JSON). Path + defaults are hand-scoped so a
        # 10-DoF roster saved for one hand can't be loaded against a 16-DoF hand
        # (issue #137 finding 3).
        # The robot's shipped postures (demo_gui.shipped) seed the working copy
        # below; a copy the operator has edited is kept. None = none ships.
        self._shipped_notes: list[str] = []
        self._shipped_presets, self._shipped_sequence = self._load_shipped(robot)
        self._preset_path = _resolve_preset_path(self._profile.preset_token())
        self._presets = self._load_presets()
        self._toggle_settings_path = os.path.join(
            os.path.dirname(self._preset_path),
            f"demo_gui_settings_{self._profile.preset_token()}.json",
        )
        self._toggle_settings = load_toggle_settings(self._toggle_settings_path)
        toggle = self._toggle_settings["preset_toggle"]
        stored = (toggle["close_preset"], toggle["open_preset"])
        toggle["close_preset"], toggle["open_preset"] = resolve_preset_pair(
            self._presets, toggle["close_preset"], toggle["open_preset"]
        )
        for which, before, after in zip(
            ("close", "open"), stored, (toggle["close_preset"], toggle["open_preset"]), strict=True
        ):
            if before and before != after:
                self.get_logger().warn(
                    f"preset toggle: {which} preset '{before}' is not in the preset file — "
                    f"using '{after or '(none)'}'"
                )
        self._preset_toggle = PresetToggleState()
        self._toggle_in_flight = False
        self._toggle_rearm_after = None
        self._toggle_capture_window = None
        self._toggle_bindtag = f"PresetToggle{id(self)}"

        # Posture sequence (demo_gui.sequence), one list per preset scope. The
        # runner and everything below are touched on the Tk thread only, except
        # _hand_state_stamp, which the joint-state callback writes.
        self._sequence_path = os.path.join(
            os.path.dirname(self._preset_path),
            f"demo_gui_sequences_{self._profile.preset_token()}.json",
        )
        self._sequence: SequenceFile = self._load_sequence()
        self._sequence_runner = SequenceRunner()
        self._sequence_ctrl = ""  # controller the playing run sends to
        self._sequence_after = None
        self._sequence_message = ""  # outcome line while nothing is playing
        self._sequence_note = ""  # caveat of the playing run, shown beside its status
        self._sequence_toggle_warned = False  # the shortcut's refusal, once per run
        self._sequence_editor_row: int | None = None  # row last loaded into the editor
        self._sequence_painted: tuple[str, str, int] | None = None
        # monotonic arrival time of the last hand joint state (None = never):
        # a sequence step is not "reached" on a measurement that stopped coming.
        self._hand_state_stamp: float | None = None

        # Dirty-check caches for GUI refresh (avoid redundant Tk redraws)
        self._prev_status = [""] * self._shape.arm_dof
        self._prev_task = [""] * 6  # task-space is always 6-D (X,Y,Z,R,P,Y)
        self._prev_hand = [""] * self._shape.hand_dof
        self._prev_estop = ""
        self._prev_grasp_detected = ""
        self._prev_grasp_agg = ["", "", "", ""]
        self._prev_ft = [["", "", ""] for _ in range(len(FINGERTIP_NAMES))]
        self._prev_fp_phase = ""
        self._prev_fp_target = ""
        self._prev_fp_fingers = [[""] * 5 for _ in range(len(FORCE_PI_FINGER_NAMES))]
        # Pull panel dirty-check cache, keyed by the same field names as
        # _pull_labels — the panel grew past the positional-list pattern the
        # other caches use, and a key-addressed cache keeps adding a row from
        # silently reindexing the rest.
        self._prev_pull: dict[str, str] = {}

        # Phase 2: dynamic controller catalog. Built before the Tk thread
        # starts so the rclpy executor sees the timer/service-client
        # immediately. ``start()`` is deferred until the radio widgets
        # exist so the on-update callback never fires against a half-
        # built UI; see _run_gui where we call self._catalog.start().
        self._catalog: ControllerCatalog = ControllerCatalog(
            self,
            schema_keys=tuple(GAIN_DEFS.keys()),
            on_update_callback=self._on_catalog_update,
        )

        # GUI in a daemon thread
        self._gui_ready = threading.Event()
        self._gui_thread = threading.Thread(target=self._run_gui, daemon=True)
        self._gui_thread.start()
        self._gui_ready.wait()

    # ---- ROS callbacks -------------------------------------------------------

    def _on_active_controller(self, msg: String):
        """Rewire controller-owned pubs/subs whenever the active controller
        changes (Phase 4 dynamic remapping)."""
        name = (msg.data or "").strip()
        if not name or name == self._active_ctrl:
            return
        self._active_ctrl = name
        # Re-read: the CM may have restarted. An answer in flight is stale.
        self._scene_world_known = False
        self._scene_world_gen += 1
        # The multi-frame controller's measured poses belong to the activation
        # that broadcast them. Dropped here rather than left to age out: a
        # switch away and back inside that age would offer the pose from before
        # the switch as the current one.
        self._dualarm_poses.clear()
        # Force a rewire for the new controller even when its groups happen to
        # match the previous ones. _active_groups may still return the fallback
        # until the catalog learns this controller's claimed_groups, at which
        # point _on_catalog_update re-wires to the real group names.
        self._wired_groups = ("", "")
        self._rewire_if_groups_changed()

        def _on_tk(ctrl: str = name) -> None:
            # Separately from the sync for the same reason as the gate below: the
            # sync returns early when the selection already is `ctrl`.
            self._on_active_reported(ctrl)
            self._sync_selected_to_active_controller(ctrl)
            # Separately from the sync: it returns early when the selection
            # already IS the newly active controller (select X, then Switch), and
            # that is exactly the case whose Virtual TCP Apply must now close.
            self._apply_vtcp_state()
            self._apply_hand_joint_state()

        self.root.after(0, _on_tk)

    def _active_groups(self) -> tuple[str, str]:
        """(arm_group, hand_group) for the active controller, taken from the
        CM's per-controller ``claimed_groups`` (ordered [arm, hand] by device /
        YAML order — ``TopicConfig::groups`` is an ordered vector). Falls back
        to the selected ``--robot`` profile's groups until the catalog carries
        the entry, so an old CM that does not populate ``claimed_groups`` — and
        the pre-catalog startup window — bind to *this* robot's topics rather
        than the ur5e_p1a default (issue #137 finding 2).

        Selection is by the CM's ``is_active`` flag, NOT a name match: the
        active controller is published as its config_key (snake_case, e.g.
        ``demo_wbc_controller``) on ``active_controller_name``, whereas
        ``ControllerState.name`` carries the controller's ``Name()`` (e.g.
        ``DemoWbcController``). Those never compare equal, so matching
        ``config_key == self._active_ctrl`` would stay on the fallback forever.
        ``is_active`` is set by controller index in the CM, independent of the
        name spelling."""
        _, profile_hand = self._profile.fallback_groups()
        for e in self._catalog.latest():
            if e.is_active and e.claimed_groups:
                arm = e.claimed_groups[0]
                hand = e.claimed_groups[1] if len(e.claimed_groups) >= 2 else profile_hand
                return arm, hand
        return self._profile.fallback_groups()

    def _rewire_if_groups_changed(self) -> None:
        """Re-wire controller-owned topics when the active controller's resolved
        (arm, hand) group names change. Idempotent — a no-op when the groups
        already match what is wired. Called from both the active-controller and
        catalog-update callbacks (both on the rclpy executor thread)."""
        if not self._active_ctrl:
            return
        groups = self._active_groups()
        if groups == self._wired_groups:
            return
        self._wired_groups = groups
        self._rewire_owned_topics("/" + self._active_ctrl, groups[0], groups[1])

    def _reset_controller_sourced_state(self) -> None:
        """Drop state that belongs to the controller being rewired away from
        (#234 P-10).

        Anything sourced from a controller-owned topic has to die with the
        subscription that fed it, because the *next* controller may never
        republish it. The pull estimate is the sharp case: a controller with the
        estimator disabled publishes no pull block at all, so values left here
        would sit on screen indistinguishable from live data belonging to the
        new controller. The peak-hold goes with it — a spike belongs to the
        source that produced it.

        ``_wbc_active`` is the same problem in a different shape: it selects the
        WBC (8-state) versus Force-PI (6-state) phase-label table, so a stale
        ``True`` decodes the next controller's phase against the wrong enum
        until its first message lands.

        Called on the rclpy executor thread (from ``_rewire_owned_topics``); the
        Tk side re-reads all of it on its next frame.
        """
        self._pull = PullSnapshot.unavailable()
        self._pull_peak.reset()
        self._wbc_active = False

        # #292: the task frame and the pose validity are controller-sourced too.
        # Nothing the previous controller broadcast is evidence about what the
        # next one controls, and its pose must stop reading as live.
        #
        # The tf buffer goes with them. That is defence in depth rather than the
        # primary guard: the frame selection is driven by observed TFMessages,
        # not by what resolves through lookup_transform, so a stale buffer
        # cannot by itself mis-select a frame. What it would leave behind is the
        # rewired-away controller's transforms still resolvable for 10 s (tf2's
        # default cache) — unreachable while the selection stays message-driven,
        # but a trap the moment anything reads the buffer without asking first.
        self._tf_buffer = Buffer()
        self._task_frame.on_rewire()
        self._task_pose_valid = False

    def _rewire_owned_topics(self, ns: str, arm_group: str, hand_group: str) -> None:
        """(Re)create the controller-owned + per-group pubs/subs against ``ns``
        and the given group names, destroying any prior handles first."""
        with self._owned_topics_lock:
            self._owned_topics_ns = ""
            self._reset_controller_sourced_state()
            self._recreate_owned_topics(ns, arm_group, hand_group)
            self._owned_topics_ns = ns

    def _recreate_owned_topics(self, ns: str, arm_group: str, hand_group: str) -> None:
        """Handle swap for ``_rewire_owned_topics``; caller holds the lock."""
        # Reset old sub handles by dropping references; rclpy will unsubscribe.
        for sub_attr in (
            "_arm_gui_sub",
            "_hand_gui_sub",
            "_grasp_state_sub",
            "_wbc_state_sub",
            "_transforms_sub",
        ):
            sub = getattr(self, sub_attr, None)
            if sub is not None:
                with contextlib.suppress(Exception):
                    self.destroy_subscription(sub)
                setattr(self, sub_attr, None)
        for pub_attr in ("robot_cmd_pub", "hand_cmd_pub"):
            pub = getattr(self, pub_attr, None)
            if pub is not None:
                with contextlib.suppress(Exception):
                    self.destroy_publisher(pub)
                setattr(self, pub_attr, None)

        self.robot_cmd_pub = self.create_publisher(RobotTarget, f"{ns}/{arm_group}/joint_goal", 1)
        self.hand_cmd_pub = self.create_publisher(RobotTarget, f"{ns}/{hand_group}/joint_goal", 1)
        # Per-group JointState: the topic ROLE is controller-agnostic but the
        # group segment is robot-specific, so (re)bind against the discovered
        # group names here. TCP pose comes from the tf2 listener (__init__).
        self._arm_gui_sub = self.create_subscription(
            JointState, f"/rtc_cm/{arm_group}/joint_states", self._arm_joint_cb, 1
        )
        self._hand_gui_sub = self.create_subscription(
            JointState, f"/rtc_cm/{hand_group}/joint_states", self._hand_joint_cb, 1
        )
        self._grasp_state_sub = self.create_subscription(
            GraspState, f"{ns}/{hand_group}/grasp_state", self._grasp_state_cb, 1
        )
        # Phase 3: subscribe to wbc_state regardless of active controller —
        # only the WBC publisher actually emits, so the joint/task case
        # silently no-ops. Topic path mirrors demo_wbc_controller.yaml.
        self._wbc_state_sub = self.create_subscription(
            WbcState, f"{ns}/{hand_group}/wbc_state", self._wbc_state_cb, 1
        )
        # TCP pose: the controller broadcasts its arm-tip TF on {ns}/transforms
        # (tf2_msgs/TFMessage). There is no /tf publisher in the bringup, so a
        # bare TransformListener never sees it — feed the frames into the tf
        # buffer manually here so _arm_joint_cb's lookup_transform resolves.
        self._transforms_sub = self.create_subscription(
            TFMessage, f"{ns}/transforms", self._transforms_cb, 1
        )
        self.get_logger().info(
            f"rewired controller-owned topics to '{self._active_ctrl}' "
            f"(arm='{arm_group}', hand='{hand_group}')"
        )

    def _warn_shape_mismatch_once(self, side: str, observed_names: list[str]) -> None:
        """Emit a one-shot WARN per side when the active controller's
        joint_names span doesn't match the GUI's RobotShape.

        Tk widgets are sized once from the ``--robot`` profile, so this is a
        cross-check: it fires when the live controller's joint span disagrees
        with the chosen profile (e.g. ``--robot iiwa7_leap`` against a ur5e
        bringup, or a profile whose motor order differs from the wire order).
        Relaunch the GUI with the matching ``--robot`` value to clear it.
        """
        key = (side, tuple(observed_names))
        if key in self._shape_mismatch_warned:
            return
        self._shape_mismatch_warned.add(key)
        expected = self._shape.arm_joint_names if side == "arm" else self._shape.hand_motor_names
        self.get_logger().warn(
            f"{side} joint_names mismatch: GUI is wired for {list(expected)} "
            f"but controller publishes {observed_names}. Relaunch the GUI with "
            "the matching --robot value to pick up the right robot/hand schema."
        )

    def _transforms_cb(self, msg: "TFMessage"):
        """Feed the active controller's broadcast TF into the tf buffer.

        The controller publishes its arm-tip transform on {ns}/transforms,
        not /tf (no /tf publisher exists in the bringup), so a bare
        TransformListener never receives it. Pushing each frame into the
        buffer here lets _arm_joint_cb resolve tcp_parent→tcp_child via the
        normal lookup_transform path.

        The same message is the evidence TaskFrameSelector runs on (#292): the
        controller only broadcasts virtual_tcp_actual on ticks it is actually
        controlling that point, so which frames appear here is what decides
        which one the GUI reads.
        """
        self._task_frame.observe(tf.child_frame_id for tf in msg.transforms)
        for tf in msg.transforms:
            self._tf_buffer.set_transform(tf, "demo_gui")
        # The multi-frame controller's task frames ride the same message. They
        # are kept apart from the tf buffer on purpose: the goal panel needs to
        # know which frame a pose is EXPRESSED in (it only lets a pose be copied
        # into a goal stated in that frame), and that is the header of the
        # message, not something to look up afterwards.
        if self._dualarm_children and self._active_ctrl == DUALARM_CONFIG_KEY:
            now_s = time.monotonic()
            for tf in msg.transforms:
                if tf.child_frame_id not in self._dualarm_children:
                    continue
                t = tf.transform.translation
                r = tf.transform.rotation
                self._dualarm_poses.observe(
                    tf.child_frame_id,
                    MeasuredPose(
                        parent=tf.header.frame_id,
                        xyz=(t.x, t.y, t.z),
                        rpy=_quat_to_rpy(r.w, r.x, r.y, r.z),
                        stamp_s=now_s,
                    ),
                )

    def _arm_joint_cb(self, msg: JointState):
        """Phase 4: /rtc_cm/<arm_group>/joint_states 구독 콜백 (replaces _gui_pos_cb).

        TCP pose는 {ns}/transforms 를 _transforms_cb 가 버퍼에 넣고, 여기서
        lookup 으로 읽는다 — 이 콜백은 joint state 만 다룬다.
        """
        arm_dof = self._shape.arm_dof
        if len(msg.position) >= arm_dof:
            if msg.name and len(msg.name) >= arm_dof:
                names = list(msg.name[:arm_dof])
                if not self._shape.matches_message(names, arm_dof):
                    self._warn_shape_mismatch_once("arm", names)
                idx = self._shape.arm_name_to_idx
                reordered = [0.0] * arm_dof
                for mi, name in enumerate(names):
                    if name in idx:
                        reordered[idx[name]] = msg.position[mi]
                self.current_positions = reordered
            else:
                self.current_positions = list(msg.position[:arm_dof])
        # TCP pose: tf2 lookup of the frames fed by _transforms_cb (failures
        # are silent — e.g. before the first transforms message arrives).
        # #292: the child frame is whichever one the active controller turned
        # out to be controlling. Until that settles there is no frame to read,
        # and a lookup against a guessed one would produce a pose in the wrong
        # frame — worse than no pose, because it looks live.
        child = self._task_frame.selection()
        if child is None:
            self._task_pose_valid = False
            return
        try:
            tfs = self._tf_buffer.lookup_transform(
                self._tf_parent_frame,
                child,
                rclpy.time.Time(),
            )
            t = tfs.transform.translation
            r = tfs.transform.rotation
            roll, pitch, yaw = _quat_to_rpy(r.w, r.x, r.y, r.z)
            self.current_task_positions = [t.x, t.y, t.z, roll, pitch, yaw]
            self._task_pose_valid = True
        except TransformException:
            self._task_pose_valid = False

    def _hand_joint_cb(self, msg: JointState):
        """Phase 4: /rtc_cm/<hand_group>/joint_states 구독 콜백 (replaces _hand_gui_pos_cb)."""
        hand_dof = self._shape.hand_dof
        if len(msg.position) >= hand_dof:
            if msg.name and len(msg.name) >= hand_dof:
                names = list(msg.name[:hand_dof])
                if not self._shape.matches_message(names, hand_dof):
                    self._warn_shape_mismatch_once("hand", names)
                idx = self._shape.hand_name_to_idx
                reordered = [0.0] * hand_dof
                for mi, name in enumerate(names):
                    if name in idx:
                        reordered[idx[name]] = msg.position[mi]
                self.current_hand_positions = reordered
            else:
                self.current_hand_positions = list(msg.position[:hand_dof])
            self._hand_state_stamp = time.monotonic()

    def _estop_cb(self, msg: Bool):
        self.estop_active = msg.data

    def _grasp_state_cb(self, msg: GraspState):
        # Receiving grasp_state means a Force-PI grasp controller is the
        # active publisher; clear the WBC-active flag so the phase widget
        # re-renders against GRASP_PHASE_NAMES.
        self._wbc_active = False
        self._grasp_detected = msg.grasp_detected
        self._grasp_num_active = msg.num_active_contacts
        self._grasp_max_force = msg.max_force
        self._grasp_force_threshold = msg.force_threshold
        self._grasp_min_fingertips = msg.min_fingertips
        n = min(len(msg.force_magnitude), len(FINGERTIP_NAMES))
        for i in range(n):
            self._grasp_force_mag[i] = msg.force_magnitude[i]
            self._grasp_contact_flag[i] = msg.contact_flag[i]
            self._grasp_inference_valid[i] = msg.inference_valid[i]
        # Force-PI fields
        self._grasp_phase = msg.grasp_phase
        self._grasp_target_force_val = msg.grasp_target_force
        n_fp = min(len(msg.finger_s), len(FORCE_PI_FINGER_NAMES))
        for i in range(n_fp):
            self._fp_finger_s[i] = msg.finger_s[i]
            self._fp_filtered_force[i] = msg.finger_filtered_force[i]
            self._fp_force_error[i] = msg.finger_force_error[i]
            self._fp_stiffness_est[i] = msg.finger_stiffness_est[i]
        self._store_pull_fields(msg, SOURCE_GRASP)

    def _store_pull_fields(self, msg, source: str) -> None:
        """GraspState/WbcState 공용 pull 저장 (#167, #234 P-8) — 두 msg 는 동일한
        PullEstimate 를 embed 하므로 하나의 헬퍼로 커버한다.

        rclpy executor 스레드에서 호출된다. 스냅샷을 통째로 만들어 ``self._pull``
        을 한 번에 재바인딩하므로 (GIL 하 원자적 rebind) Tk 렌더 스레드는 반쯤
        갱신된 tick 을 관측할 수 없다. peak-hold 는 재바인딩 *전에* 접어 넣어,
        렌더가 이 스냅샷을 보게 되는 프레임에는 그 tick 이 반드시 포함되도록
        한다 (반대 순서면 두 연산 사이에 낀 렌더가 tick 을 통째로 놓친다).
        """
        snap = PullSnapshot.from_message(msg, source, time.monotonic())
        self._pull_peak.observe(snap)
        self._pull = snap

    def _wbc_state_cb(self, msg: WbcState):
        """WbcState handler — published by demo_wbc_controller.

        The rate is not a GUI-side constant: the CM's non-RT publish lane is
        woken per RT tick (eventfd, coalescing) and applies no decimation, so
        the wire rate tracks ``control_rate``. That is what the pull panel's
        peak-hold and 0.5 s staleness threshold are sized against — see
        ``demo_gui.pull``.

        Reuses the grasp-state display widgets (force_magnitude /
        contact_flag are per-fingertip, num_active_contacts / max_force /
        grasp_detected / min_fingertips have identical semantics). The
        phase widget switches to WBC_PHASE_NAMES via _wbc_active so the
        labels match the WbcPhase enum (8 states) instead of GraspPhase
        (6 states). Force-PI per-finger fields stay zeroed because WBC
        doesn't drive them.
        """
        self._wbc_active = True
        self._grasp_detected = msg.grasp_detected
        self._grasp_num_active = msg.num_active_contacts
        self._grasp_max_force = msg.max_force
        # WbcState carries the same target-force notion as grasp_state but
        # routes it through grasp_target_force; reuse the same widget.
        self._grasp_target_force_val = msg.grasp_target_force
        self._grasp_min_fingertips = msg.min_fingertips
        # WbcState has no separate force_threshold; reuse what we have.
        n = min(len(msg.force_magnitude), len(FINGERTIP_NAMES))
        for i in range(n):
            self._grasp_force_mag[i] = msg.force_magnitude[i]
            self._grasp_contact_flag[i] = msg.contact_flag[i]
            # WBC doesn't ship per-finger inference validity; mark as
            # valid so the OK/-- indicator stays useful.
            self._grasp_inference_valid[i] = True
        self._grasp_phase = msg.phase
        self._store_pull_fields(msg, SOURCE_WBC)

    def _on_catalog_update(self, _catalog: ControllerCatalog) -> None:
        """ControllerCatalog response handler — runs on the rclpy executor.

        Marshals onto the Tk thread to repopulate radios + preset combo.
        Only fires after a successful list_controllers response, so the
        offline-fallback path is the only thing the user sees until the
        CM is reachable.
        """
        # The catalog now carries claimed_groups for every controller. If the
        # active controller's group names just became known (or changed), this
        # re-wires its owned topics to the correct per-robot group segments —
        # the active_controller_name message may arrive before the first
        # list_controllers response, so the initial wiring can be the fallback.
        self._rewire_if_groups_changed()

        # ``root`` may not exist yet on the very first response (the Tk
        # thread builds it before kicking off the catalog, but we're
        # defensive against init-order regressions).
        root = getattr(self, "root", None)
        if root is None:
            return
        root.after(0, self._refresh_controller_widgets)

    # ---- Sensor calibration -----------------------------------------------------

    def _send_calibration(self, sensor_type: int, action: int, sample_count: int = 0):
        """Publish a CalibrationCommand for the given sensor."""
        msg = CalibrationCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.sensor_type = sensor_type
        msg.action = action
        msg.sample_count = sample_count
        self.calib_cmd_pub.publish(msg)
        self.get_logger().info(
            f"Calibration command published: sensor_type={sensor_type} "
            f"action={action} sample_count={sample_count}"
        )

    def _calib_status_cb(self, msg: CalibrationStatus):
        """Store latest status snapshot (label update happens on Tk thread)."""
        self._calib_status[msg.sensor_type] = msg

    # ---- Preset persistence -----------------------------------------------------

    def _load_presets(self) -> dict:
        if self._shipped_presets is not None:
            return self._load_presets_from_shipped(self._shipped_presets)
        scope = self._profile.preset_token()
        try:
            with open(self._preset_path) as f:
                data = json.load(f)
            refused = (
                presets_refused_for_side(data, self._profile.side)
                if isinstance(data, dict)
                else []
            )
            if refused:
                # One preset of the other hand points most joints the wrong
                # way: refuse the whole file, but keep it (set aside, not
                # overwritten by the defaults written below).
                aside = refused_preset_path(self._preset_path)
                reason = (
                    f"{self._preset_path}: presets {refused} are tagged for another hand "
                    f"than '{self._profile.side}' — file refused"
                )
                try:
                    os.replace(self._preset_path, aside)
                except OSError as exc:
                    # Could not set it aside: run on the defaults without
                    # writing them over the operator's file.
                    self.get_logger().error(f"{reason}, and left in place ({exc})")
                    return default_presets_for(self._shape.hand_dof, scope)
                self.get_logger().error(f"{reason} and moved to {aside}")
                data = None
            if isinstance(data, dict) and data:
                # A file that is exactly the DoF roster, on a profile that has
                # since got its own, was never edited: replace it. Anything the
                # operator saved differs and is kept.
                own = superseded_default_presets(data, self._shape.hand_dof, scope)
                if own is None:
                    return data
                self.get_logger().info(
                    f"{self._preset_path} held the generic default presets — "
                    f"replaced by the '{scope}' defaults"
                )
                self._save_presets_to_file(own)
                return own
        except (FileNotFoundError, json.JSONDecodeError):
            pass
        # Write robot-appropriate defaults (the profile's own roster, else by
        # hand DoF) so every robot starts with a length-matched, usable set.
        defaults = default_presets_for(self._shape.hand_dof, scope)
        self._save_presets_to_file(defaults)
        return defaults

    # ---- Shipped postures (demo_gui.shipped) -------------------------------------

    def _shipped_of(self, robot: str) -> tuple[dict | None, dict | None]:
        """(presets, sequence) ``robot`` ships in the installed package; (None,
        None) when none ships or the shipped files are unusable (logged)."""
        try:
            config_dir = os.path.join(get_package_share_directory("integrated_bringup"), "config")
        except PackageNotFoundError:
            return None, None
        try:
            return load_shipped(config_dir, ShippedProfile.for_robot(robot))
        except FileProblem as exc:
            self.get_logger().error(f"shipped postures of '{robot}' not used — {exc}")
            return None, None

    def _load_shipped(self, robot: str) -> tuple[dict | None, dict | None]:
        presets, sequence = self._shipped_of(robot)
        if presets is None:
            return None, None
        config_dir = os.path.join(get_package_share_directory("integrated_bringup"), "config")
        warning = check_calibration(config_dir, robot, self._profile.side)
        if warning:
            # The postures are joint positions after the driver's offsets: under
            # another calibration the same numbers point elsewhere.
            self.get_logger().warn(warning)
            self._shipped_notes.append("WARNING: " + warning)
        return presets, sequence

    def _apply_shipped_choice(
        self, path: str, choice: Choice, working: object, shipped: object, prefix: str
    ) -> object:
        """Carry out the load rule's ``choice`` on working file ``path``; the
        data the GUI runs on."""
        log = self.get_logger()
        if choice.action != SEED:
            if choice.seed_hash:
                with contextlib.suppress(OSError):
                    write_seed_hash(path, choice.seed_hash)
            if choice.differs:
                log.warn(
                    f"{path}: {choice.reason}. Promote it (tools/demo_postures/promote.py) "
                    "or delete it to reseed from the shipped copy"
                )
                self._shipped_notes.append(
                    f"{os.path.basename(path)}: edited, differs from shipped"
                )
            return working
        if choice.set_aside and os.path.exists(path):
            aside = refused_preset_path(path)
            try:
                os.replace(path, aside)
            except OSError as exc:
                log.error(f"{path}: {choice.reason}, and left in place ({exc})")
                return copy.deepcopy(shipped)
            log.error(f"{path}: {choice.reason} — moved to {aside}")
        try:
            atomic_write_json(path, shipped, prefix=prefix)
            write_seed_hash(path, choice.seed_hash)
        except OSError as exc:
            log.error(f"{path}: could not be seeded from the shipped copy ({exc})")
        else:
            log.info(f"{path}: {choice.reason} — seeded from the shipped copy")
        return copy.deepcopy(shipped)

    def _load_presets_from_shipped(self, shipped: dict) -> dict:
        scope = self._profile.preset_token()
        dof = self._shape.hand_dof
        state, working = read_working(self._preset_path, self._profile.side)
        if state == REFUSED:
            refused = presets_refused_for_side(working, self._profile.side)
            self.get_logger().error(
                f"{self._preset_path}: presets {refused} are tagged for another hand "
                f"than '{self._profile.side}'"
            )
        # A roster written before anything shipped was never edited.
        stale = (default_presets_for(dof), default_presets_for(dof, scope))
        choice = choose(state, working, read_seed_hash(self._preset_path), shipped, stale)
        return self._apply_shipped_choice(
            self._preset_path, choice, working, shipped, prefix=".hand_presets_"
        )

    def _load_sequence(self) -> SequenceFile:
        shipped = self._shipped_sequence
        path = self._sequence_path
        if shipped is None or self._shipped_presets is None:
            return load_sequence_file(path)
        state, working = read_working(path, sequence=True)
        choice = choose(state, working, read_seed_hash(path), shipped)
        if choice.action == SEED:
            # Seeded only when every step plays on the presets in use (an
            # edited preset file may have dropped one).
            try:
                validate_sequence(
                    shipped, "the shipped sequence", self._presets, self._shape.hand_dof
                )
            except FileProblem as exc:
                self.get_logger().warn(f"{path}: not seeded — {exc}")
                if choice.set_aside and os.path.exists(path):
                    # Unreadable either way: keep it from the next save.
                    aside = refused_preset_path(path)
                    with contextlib.suppress(OSError):
                        os.replace(path, aside)
                        self.get_logger().error(f"{path}: {choice.reason} — moved to {aside}")
                return load_sequence_file(path)
        data = self._apply_shipped_choice(path, choice, working, shipped, ".demo_gui_sequences_")
        return normalize_sequence_file(data)

    def _save_presets_to_file(self, presets: dict | None = None):
        if presets is None:
            presets = self._presets
        try:
            atomic_write_json(self._preset_path, presets, prefix=".hand_presets_")
        except (OSError, TypeError, ValueError) as e:
            self.get_logger().error(f"Failed to save presets: {e}")

    # ── /rtc_cm/* + per-controller parameter helpers ─────────────────────

    def _get_param_client(self, ctrl: str) -> AsyncParameterClient:
        """Return (lazily creating) an AsyncParameterClient targeting the
        active controller's LifecycleNode. The node FQN is /<ctrl>/<ctrl>
        because each controller's LifecycleNode is constructed with
        namespace=/<ctrl> and node-name=<ctrl> (see RtControllerNode."""
        client = self._param_clients.get(ctrl)
        if client is None:
            client = AsyncParameterClient(self, f"/{ctrl}/{ctrl}")
            self._param_clients[ctrl] = client
        return client

    def _get_grasp_client(self, ctrl: str) -> "rclpy.client.Client":
        client = self._grasp_clients.get(ctrl)
        if client is None:
            client = self.create_client(GraspCommand, f"/{ctrl}/grasp_command")
            self._grasp_clients[ctrl] = client
        return client

    def _make_reader(self, spec, cache, paint) -> CachedParamReadout:
        return CachedParamReadout(
            spec,
            cache,
            get_client=self._get_param_client,
            paint=paint,
            defer=self._defer_to_tk,
            logger=self.get_logger,
        )

    def _defer_to_tk(self, fn, *args) -> None:
        """Run ``fn(*args)`` on the Tk thread — the readers' answers arrive on
        the executor thread. Looked up per call: the readers are built before
        the Tk root exists."""
        self.root.after(0, fn, *args)

    def _refresh_grasp_mode(self, ctrl: str, *, force: bool = False) -> None:
        """Show ``ctrl``'s grasp mode, fetching it once if not already cached.

        Runs on the Tk thread (selection change and catalog poll). ``force``
        re-reads past the cache after a set attempt; the read rules are
        CachedParamReadout's, shared with the Virtual TCP panel.
        """
        self._grasp_mode_reader.refresh(ctrl, force=force)

    def _apply_grasp_mode(self, ctrl: str, mode: str) -> None:
        """Paint the Grasp tab's mode readout, button state and mode combobox.
        Tk thread only.

        Late callbacks are dropped: a fetch for a controller the user has since
        navigated away from must not repaint the label with a mode that does
        not belong to the current selection.
        """
        if ctrl != self.selected_ctrl.get():
            return
        # Guard on the LAST widget this method drives, not the first: the builder
        # creates the readout before the switch row, so a check on _grasp_mode_var
        # alone would pass in a window where the combobox does not exist yet. The
        # ordering makes that window unreachable today — this keeps it unreachable
        # if the builder is ever reordered or the tab built lazily.
        if not hasattr(self, "_grasp_mode_apply_btn"):
            return  # Grasp tab not built yet (startup ordering)

        enabled, text = grasp_command_enabled(ctrl, mode)
        self._grasp_mode_var.set(text)
        self._grasp_mode_label.config(fg=grasp_mode_fg(ctrl, mode))
        state = "normal" if enabled else "disabled"
        self._grasp_btn.config(state=state)
        self._release_btn.config(state=state)

        # The switch widgets follow whether the controller *has* the parameter,
        # which is a different question from whether Grasp/Release would act:
        # contact_stop disables the buttons above and is exactly the state you
        # switch out of, so gating the combobox on `enabled` would lock the
        # operator into the mode they want to leave. WBC has no parameter at
        # all, so there the widgets are dead.
        is_owner = ctrl in GRASP_MODE_OWNERS
        self._grasp_mode_combo.config(state="readonly" if is_owner else "disabled")
        self._grasp_mode_apply_btn.config(state="normal" if is_owner else "disabled")

        # Seed the request widget from the live mode only when that mode (or the
        # selected controller) has changed — the 5 s catalog poll lands here with
        # an unchanged mode and must not discard a pick the operator has made
        # but not yet applied. An off-whitelist value (a controller newer than
        # this GUI) blanks the box rather than proposing a mode we cannot name.
        seeded = (ctrl, mode)
        if self._grasp_mode_seeded != seeded:
            self._grasp_mode_seeded = seeded
            self._grasp_mode_combo.set(mode if mode in GRASP_MODES else GRASP_MODE_UNKNOWN)

    def _send_grasp_mode(self) -> None:
        """Ask the selected controller to switch `grasp_controller_type`.

        The controller only accepts this while the hand is quiet (no
        contact_stop latch, no force_pi grasp in progress). A refusal comes back
        as SetParametersResult.reason and is shown verbatim — it is the only
        thing that tells the operator whether to open the hand or to release the
        PI grasp first, and inventing a friendlier sentence here would decouple
        the GUI from the gate it is reporting on.
        """
        ctrl = self.selected_ctrl.get()
        requested = self._grasp_mode_combo.get()

        if ctrl not in GRASP_MODE_OWNERS:
            self._set_grasp_mode_result(f"/{ctrl} does not declare {GRASP_MODE_PARAM}", ok=False)
            return
        if requested not in GRASP_MODES:
            # Blank box: the live mode has not been read yet, so there is
            # nothing to send and no default worth guessing.
            self._set_grasp_mode_result("select a mode first", ok=False)
            return

        client = self._get_param_client(ctrl)
        # Non-blocking, like the reads: a dead controller must not freeze the window.
        if not client.services_are_ready():
            self._set_grasp_mode_result(f"parameter services for /{ctrl} unavailable", ok=False)
            return

        future = client.set_parameters_atomically(
            [Parameter(name=GRASP_MODE_PARAM, type_=Parameter.Type.STRING, value=requested)]
        )
        self._set_grasp_mode_result(f"setting {requested} …", ok=None)

        def _on_set_done(fut):
            try:
                # set_parameters_atomically answers with a single SetParametersResult.
                result = fut.result().result
                ok = bool(result.successful)
                if ok:
                    message = f"{GRASP_MODE_PARAM} → {requested}"
                    self.get_logger().info(f"/{ctrl} {GRASP_MODE_PARAM} set to {requested}")
                else:
                    message = f"refused: {result.reason}"
                    self.get_logger().warn(
                        f"/{ctrl} {GRASP_MODE_PARAM}={requested} refused: {result.reason}"
                    )
            except Exception as exc:  # noqa: BLE001 — surfaced in the label
                # A failed call goes the same way as a refusal: the set may or
                # may not have landed.
                self.get_logger().error(f"{GRASP_MODE_PARAM} set exception: {exc}")
                ok, message = False, f"set failed: {exc}"
            self.root.after(0, self._after_grasp_mode_set, ctrl, ok, message)

        future.add_done_callback(_on_set_done)

    def _after_grasp_mode_set(self, ctrl: str, ok: bool, message: str) -> None:
        """Report the outcome and re-read the mode. Tk thread only.

        The forced re-read runs on every outcome, and it is what paints the
        label. On success that is the difference between showing the mode the
        controller confirmed and showing the one the GUI asked for. On a refusal
        or a failed call it matters too: the gate decided against the
        controller's current mode, which is not necessarily the one this cache
        holds, and a failed call may or may not have landed.

        The re-read bypasses the cache instead of dropping it, so a catalog poll
        that lands before the answer repaints the cached mode — not the unknown
        state, which would blank the combobox and lose the operator's pick.
        """
        # Painted only for the current selection (logged by the done-callback) —
        # the same late-callback rule _apply_grasp_mode follows. If the user moved
        # to another controller while this set was in flight, painting would put
        # one controller's refusal next to another controller's widgets.
        if ctrl == self.selected_ctrl.get():
            self._set_grasp_mode_result(message, ok=ok)
        # Not gated on the selection: this is about `ctrl`'s state, not about
        # what is on screen; the fetch's own callback paints only if selected.
        self._refresh_grasp_mode(ctrl, force=True)

    def _set_grasp_mode_result(self, text: str, ok: bool | None) -> None:
        """Write the mode-switch outcome line. Tk thread only.

        ``ok=None`` is the in-flight state, which gets the unknown colour rather
        than the accepted one: a request that has left the GUI is not a switch
        that happened.
        """
        if not hasattr(self, "_grasp_mode_result_var"):
            return  # Grasp tab not built yet (startup ordering)
        self._grasp_mode_result_var.set(text)
        self._grasp_mode_result_label.config(fg=_result_fg(ok))

    # ── Virtual TCP panel (#847) ──────────────────────────────────────────

    def _build_vtcp_panel(self, parent) -> None:
        """Control tab: read and edit the selected controller's virtual TCP.

        Two rows so it fits the 1000 px window: mode + offset, then rpy + the
        buttons. Below them three lines: the controller's confirmed values, the
        Apply gate (why it is open or closed), and the last Apply's outcome. The
        gate and the outcome are separate lines because the gate is repainted on
        every catalog poll and would otherwise wipe a refusal before it is read.
        """
        frame = ttk.LabelFrame(parent, text="Virtual TCP", padding=4)
        frame.pack(fill="x", padx=8, pady=2)

        def _label(row, text):
            tk.Label(row, text=text, bg="#1e1e2e", fg="#cdd6f4", font=("Segoe UI", 8)).pack(
                side="left", padx=(6, 2)
            )

        def _triple(row):
            entries = []
            for _ in range(3):
                ent = ttk.Entry(row, width=9, justify="center")
                ent.pack(side="left", padx=1)
                entries.append(ent)
            return entries

        row1 = tk.Frame(frame, bg="#1e1e2e")
        row1.pack(fill="x")
        _label(row1, "Mode:")
        self._vtcp_mode_combo = ttk.Combobox(
            row1, values=list(VTCP_MODES), width=10, state="readonly"
        )
        # Blank until read, like the grasp mode box: an empty box means "not
        # read yet" rather than a mode the GUI has not seen.
        self._vtcp_mode_combo.set("")
        self._vtcp_mode_combo.pack(side="left", padx=2)
        _label(row1, "Offset x y z [m]:")
        self._vtcp_offset_entries = _triple(row1)

        row2 = tk.Frame(frame, bg="#1e1e2e")
        row2.pack(fill="x", pady=(2, 0))
        _label(row2, "RPY r p y [rad]:")
        self._vtcp_rpy_entries = _triple(row2)
        self._vtcp_apply_btn = ttk.Button(row2, text="Apply VTCP", command=self._send_vtcp)
        self._vtcp_apply_btn.pack(side="left", padx=(8, 2))
        self._vtcp_load_btn = ttk.Button(row2, text="Load VTCP", command=self._request_load_vtcp)
        self._vtcp_load_btn.pack(side="left", padx=2)

        self._vtcp_readout_var = tk.StringVar(value=format_readout(None))
        tk.Label(
            frame,
            textvariable=self._vtcp_readout_var,
            bg="#1e1e2e",
            fg="#a6e3a1",
            font=("Segoe UI", 8),
            anchor="w",
        ).pack(fill="x", padx=6, pady=(2, 0))
        self._vtcp_hint_var = tk.StringVar(value="")
        self._vtcp_hint_label = tk.Label(
            frame,
            textvariable=self._vtcp_hint_var,
            bg="#1e1e2e",
            fg=GRASP_MODE_FG_UNKNOWN,
            font=("Segoe UI", 7, "italic"),
            anchor="w",
        )
        self._vtcp_hint_label.pack(fill="x", padx=6)
        self._vtcp_result_var = tk.StringVar(value="")
        self._vtcp_result_label = tk.Label(
            frame,
            textvariable=self._vtcp_result_var,
            bg="#1e1e2e",
            fg=GRASP_MODE_FG_UNKNOWN,
            font=("Segoe UI", 7),
            anchor="w",
        )
        self._vtcp_result_label.pack(fill="x", padx=6)
        # Controller the outcome line speaks about; cleared when the selection
        # moves so one controller's refusal never sits under another's values.
        self._vtcp_result_ctrl = ""

    def _vtcp_input_widgets(self) -> list:
        return [self._vtcp_mode_combo, *self._vtcp_offset_entries, *self._vtcp_rpy_entries]

    def _apply_vtcp_state(self) -> None:
        """Open or close the panel for the selected controller. Tk thread only.

        Called on every event that can change the answer: a selection change, a
        catalog poll, and an active-controller change. The gate is a hint — the
        controller refuses a set while active whatever this shows.
        """
        if not hasattr(self, "_vtcp_load_btn"):
            return  # panel not built yet (startup ordering)
        ctrl = self.selected_ctrl.get()
        enabled, hint = apply_enabled(ctrl, self._active_ctrl, VTCP_OWNERS)
        self._vtcp_apply_btn.config(state="normal" if enabled else "disabled")
        self._vtcp_load_btn.config(state="normal" if ctrl in VTCP_OWNERS else "disabled")
        self._vtcp_mode_combo.config(state="readonly" if enabled else "disabled")
        for ent in self._vtcp_input_widgets()[1:]:
            ent.config(state="normal" if enabled else "disabled")
        self._vtcp_hint_var.set(hint)
        self._vtcp_hint_label.config(fg=GRASP_MODE_FG_ACTIVE if enabled else GRASP_MODE_FG_UNKNOWN)
        if self._vtcp_result_ctrl != ctrl:
            self._vtcp_result_ctrl = ""
            self._vtcp_result_var.set("")

    def _refresh_vtcp(self, ctrl: str, *, force: bool = False) -> None:
        """Show ``ctrl``'s virtual TCP, reading it once if not already cached.

        ``force`` re-reads past the cache (after an Apply, and for Load); the
        read rules are CachedParamReadout's, shared with the grasp mode.
        """
        self._vtcp_reader.refresh(ctrl, force=force)

    def _paint_vtcp(self, ctrl: str, view: VtcpConfigView | None) -> None:
        """Show ``view`` as ``ctrl``'s current values. Tk thread only.

        Late callbacks for a deselected controller are dropped. The input
        widgets are re-seeded only when seed_due says so, so a re-read that
        returns the same values keeps an edit the operator has not applied.
        """
        if ctrl != self.selected_ctrl.get():
            return
        if not hasattr(self, "_vtcp_readout_var"):
            return  # panel not built yet (startup ordering)
        if ctrl not in VTCP_OWNERS:
            self._vtcp_readout_var.set("current: —")
        else:
            self._vtcp_readout_var.set(format_readout(view))
        if seed_due(self._vtcp_seeded, ctrl, view):
            self._vtcp_seeded = (ctrl, view)
            self._fill_vtcp_inputs(view)

    def _fill_vtcp_inputs(self, view: VtcpConfigView | None) -> None:
        """Write ``view`` into the input widgets (None blanks them). Tk drops a
        write into a disabled widget, so they are opened for it and the gate
        then closes them again."""
        for w in self._vtcp_input_widgets():
            w.config(state="normal")
        self._vtcp_mode_combo.set(view.mode if view is not None else "")
        texts = (
            [format_value(v) for v in (*view.offset, *view.orientation)]
            if view is not None
            else [""] * 6
        )
        for ent, text in zip(
            [*self._vtcp_offset_entries, *self._vtcp_rpy_entries], texts, strict=True
        ):
            ent.delete(0, tk.END)
            ent.insert(0, text)
        self._apply_vtcp_state()

    def _request_load_vtcp(self) -> None:
        """Load VTCP: re-read the selected controller and overwrite the inputs."""
        ctrl = self.selected_ctrl.get()
        self._vtcp_seeded = None
        self._refresh_vtcp(ctrl, force=True)

    def _send_vtcp(self) -> None:
        """Apply VTCP: send all three parameters in ONE set_parameters_atomically.

        One request is one callback on the controller and one gains Store. A
        refusal comes back as SetParametersResult.reason and is shown verbatim
        — the controller's reason, not a sentence invented here.
        """
        ctrl = self.selected_ctrl.get()
        enabled, hint = apply_enabled(ctrl, self._active_ctrl, VTCP_OWNERS)
        if not enabled:
            self._set_vtcp_result(hint, ok=False)
            return
        view, why = parse_inputs(
            self._vtcp_mode_combo.get(),
            [e.get() for e in self._vtcp_offset_entries],
            [e.get() for e in self._vtcp_rpy_entries],
        )
        if view is None:
            self._set_vtcp_result(why, ok=False)
            return

        client = self._get_param_client(ctrl)
        # Non-blocking, like the reads: a dead controller must not freeze the window.
        if not client.services_are_ready():
            self._set_vtcp_result(f"parameter services for /{ctrl} unavailable", ok=False)
            return

        params = [Parameter(name=VTCP_MODE_PARAM, type_=Parameter.Type.STRING, value=view.mode)]
        for name, triple in (
            (VTCP_OFFSET_PARAM, view.offset),
            (VTCP_ORIENTATION_PARAM, view.orientation),
        ):
            type_, value = _set_double_array(list(triple))
            params.append(Parameter(name=name, type_=type_, value=value))
        future = client.set_parameters_atomically(params)
        self._set_vtcp_result("applying …", ok=None)

        def _on_set_done(fut):
            try:
                result = fut.result().result
                ok = bool(result.successful)
                message = (
                    "applied — takes effect on the next activation"
                    if ok
                    else f"refused: {result.reason}"
                )
            except Exception as exc:  # noqa: BLE001 — surfaced in the label
                # A failed call goes the same way as a refusal: the set may or
                # may not have landed.
                ok, message = False, f"set failed: {exc}"
            self.root.after(0, self._after_vtcp_set, ctrl, ok, message)

        future.add_done_callback(_on_set_done)

    def _after_vtcp_set(self, ctrl: str, ok: bool, message: str) -> None:
        """Report the outcome and re-read. Tk thread only.

        The outcome is painted only while ``ctrl`` is still selected. The forced
        re-read runs on every outcome, so the readout shows what the controller
        confirmed. A refusal also repaints the Apply gate: the likely cause is a
        switch that landed after the GUI last heard the active controller's name.
        """
        selected = ctrl == self.selected_ctrl.get()
        log = self.get_logger().info if ok else self.get_logger().warn
        log(f"/{ctrl} virtual_tcp_* {message}")
        if selected:
            self._set_vtcp_result(message, ok=ok)
        self._refresh_vtcp(ctrl, force=True)
        if selected:
            self._apply_vtcp_state()

    def _set_vtcp_result(self, text: str, ok: bool | None) -> None:
        """Write the panel's outcome line for the selected controller. Tk thread
        only. ``ok=None`` is in flight: a request that has left the GUI is not a
        change that happened."""
        if not hasattr(self, "_vtcp_result_var"):
            return  # panel not built yet (startup ordering)
        self._vtcp_result_ctrl = self.selected_ctrl.get()
        self._vtcp_result_var.set(text)
        self._vtcp_result_label.config(fg=_result_fg(ok))

    # ── Hand Joint panel ──────────────────────────────────────────────────

    def _register_hand_joint_gains(self) -> None:
        """Give hand_joint_controller its Gains panel on the profile that
        ships it. Registered here, not in GAIN_DEFS: a static entry would put the
        controller's radio on every robot. Must run before ``_known_schema_keys``
        is read."""
        for ctrl in HAND_JOINT_OWNERS & set(self._profile.extra_switchable_controllers):
            try:
                register_scalar_gain_schema(ctrl, hand_joint_gain_rows(), HAND_JOINT_GAIN_LAYOUT)
            except ValueError as exc:
                self.get_logger().warn(f"{ctrl} gain rows not registered — {exc}")

    def _build_hand_joint_panel(self, parent) -> None:
        """Control tab: read and set hand_joint_controller's ``mode``.

        Gated on the selected controller owning ``mode`` only — unlike the
        Virtual TCP panel, the controller accepts a mode set while active.
        """
        frame = ttk.LabelFrame(parent, text="Hand Joint", padding=4)
        frame.pack(fill="x", padx=8, pady=2)
        row = tk.Frame(frame, bg="#1e1e2e")
        row.pack(fill="x")
        tk.Label(row, text="Mode:", bg="#1e1e2e", fg="#cdd6f4", font=("Segoe UI", 8)).pack(
            side="left", padx=(6, 2)
        )
        self._hand_joint_mode_combo = ttk.Combobox(
            row, values=list(HAND_JOINT_MODES), width=20, state="readonly"
        )
        self._hand_joint_mode_combo.set("")
        self._hand_joint_mode_combo.pack(side="left", padx=2)
        self._hand_joint_set_btn = ttk.Button(
            row, text="Set Mode", command=self._send_hand_joint_mode
        )
        self._hand_joint_set_btn.pack(side="left", padx=(8, 2))
        self._hand_joint_load_btn = ttk.Button(
            row, text="Load Mode", command=self._request_load_hand_joint
        )
        self._hand_joint_load_btn.pack(side="left", padx=2)
        self._hand_joint_readout_var = tk.StringVar(value=format_mode_readout(None))
        tk.Label(
            frame,
            textvariable=self._hand_joint_readout_var,
            bg="#1e1e2e",
            fg="#a6e3a1",
            font=("Segoe UI", 8),
            anchor="w",
        ).pack(fill="x", padx=6, pady=(2, 0))
        self._hand_joint_result_var = tk.StringVar(value="")
        self._hand_joint_result_label = tk.Label(
            frame,
            textvariable=self._hand_joint_result_var,
            bg="#1e1e2e",
            fg=GRASP_MODE_FG_UNKNOWN,
            font=("Segoe UI", 7),
            anchor="w",
        )
        self._hand_joint_result_label.pack(fill="x", padx=6)
        # Controller the outcome line speaks about; cleared when the selection moves.
        self._hand_joint_result_ctrl = ""

    def _apply_hand_joint_state(self) -> None:
        """Open or close the panel for the selected controller, and the Send
        button for the mode of the active one. Tk thread only."""
        if not hasattr(self, "_hand_joint_load_btn") or not hasattr(self, "_send_cmd_btn"):
            return  # panel not built yet (startup ordering)
        ctrl = self.selected_ctrl.get()
        owner = ctrl in HAND_JOINT_OWNERS
        self._hand_joint_set_btn.config(state="normal" if owner else "disabled")
        self._hand_joint_load_btn.config(state="normal" if owner else "disabled")
        self._hand_joint_mode_combo.config(state="readonly" if owner else "disabled")
        if self._hand_joint_result_ctrl != ctrl:
            self._hand_joint_result_ctrl = ""
            self._hand_joint_result_var.set("")
        reason = self._hand_goal_block()
        self._send_cmd_btn.config(state="disabled" if reason else "normal")
        self._send_block_var.set(reason)

    def _hand_goal_block(self) -> str:
        """Why a hand target must not be sent now ("" = may be). The hand
        publishers serve the ACTIVE controller, so its last read mode decides;
        unknown fails open (hand_joint.goal_block_reason)."""
        return goal_block_reason(self._hand_joint_modes.get(self._active_ctrl))

    def _publish_hand(self, msg, what: str) -> str:
        """Every hand RobotTarget leaves through here: publish unless the active
        controller's mode refuses joint goals, and return why it was withheld
        ("" = published, logged by the caller)."""
        reason = self._hand_goal_block()
        if reason:
            self.get_logger().warn(f"{what} withheld — {reason}")
            return reason
        self.hand_cmd_pub.publish(msg)
        return ""

    def _refresh_hand_joint(self, ctrl: str, *, force: bool = False) -> None:
        self._hand_joint_reader.refresh(ctrl, force=force)

    def _paint_hand_joint(self, ctrl: str, mode: str | None) -> None:
        """Show ``mode`` as ``ctrl``'s current mode. Tk thread only. The
        combobox is re-seeded only when the mode (or controller) changed, so an
        unapplied pick survives a poll."""
        if not hasattr(self, "_hand_joint_readout_var"):
            return  # panel not built yet (startup ordering)
        if ctrl == self.selected_ctrl.get():
            self._hand_joint_readout_var.set(
                format_mode_readout(mode) if ctrl in HAND_JOINT_OWNERS else "current: —"
            )
            if seed_due(self._hand_joint_seeded, ctrl, mode):
                self._hand_joint_seeded = (ctrl, mode)
                self._hand_joint_mode_combo.config(state="normal")
                self._hand_joint_mode_combo.set(mode or "")
        # The send guard follows the ACTIVE controller, not the selected one;
        # this also puts the combobox back to readonly after a seed.
        self._apply_hand_joint_state()

    def _request_load_hand_joint(self) -> None:
        """Load Mode: re-read past the cache (the mode also changes through
        `ros2 param set`) and overwrite the combobox."""
        self._hand_joint_seeded = None
        self._refresh_hand_joint(self.selected_ctrl.get(), force=True)

    def _send_hand_joint_mode(self) -> None:
        """Set Mode: one set_parameters_atomically; a refusal is shown verbatim."""
        ctrl = self.selected_ctrl.get()
        mode = self._hand_joint_mode_combo.get()
        if ctrl not in HAND_JOINT_OWNERS:
            return
        if mode not in HAND_JOINT_MODES:
            self._set_hand_joint_result(
                "select a mode first (Load Mode reads the current one)", False
            )
            return
        client = self._get_param_client(ctrl)
        if not client.services_are_ready():
            self._set_hand_joint_result(f"parameter services for /{ctrl} unavailable", False)
            return
        future = client.set_parameters_atomically(
            [Parameter(name=HAND_JOINT_MODE_PARAM, type_=Parameter.Type.STRING, value=mode)]
        )
        self._set_hand_joint_result("setting …", None)

        def _on_set_done(fut):
            try:
                result = fut.result().result
                ok = bool(result.successful)
                message = f"mode set: {mode}" if ok else f"refused: {result.reason}"
            except Exception as exc:  # noqa: BLE001 — surfaced in the label
                ok, message = False, f"set failed: {exc}"
            self.root.after(0, self._after_hand_joint_set, ctrl, ok, message)

        future.add_done_callback(_on_set_done)

    def _after_hand_joint_set(self, ctrl: str, ok: bool, message: str) -> None:
        """Report the outcome and re-read past the cache. Tk thread only."""
        log = self.get_logger().info if ok else self.get_logger().warn
        log(f"/{ctrl} {HAND_JOINT_MODE_PARAM} {message}")
        if ctrl == self.selected_ctrl.get():
            self._set_hand_joint_result(message, ok)
        self._refresh_hand_joint(ctrl, force=True)

    def _set_hand_joint_result(self, text: str, ok: bool | None) -> None:
        """Write the outcome line for the selected controller. Tk thread only."""
        self._hand_joint_result_ctrl = self.selected_ctrl.get()
        self._hand_joint_result_var.set(text)
        self._hand_joint_result_label.config(fg=_result_fg(ok))

    def _schedule_refresh(self):
        """Periodic GUI refresh scheduled on the Tk event loop (thread-safe)."""
        self._refresh_current_display()
        self._refresh_ball_panel()
        self._refresh_hand_step_panel()
        self._refresh_catching_panel()
        self._query_catching_segment_mode()
        self._query_catching_search_mode()
        self._query_catching_budget("segment")
        self._query_catching_budget("search")
        self._refresh_dualarm_panel()
        self._query_scene_world()
        self.root.after(200, self._schedule_refresh)

    def _set_pull_field(self, key: str, text: str, fg: str = VALUE_FG) -> None:
        """Dirty-checked write to one pull-panel value label. The cache key
        includes the colour so a value that stays textually identical while
        changing meaning (e.g. `valid` flipping) still repaints."""
        cache_key = f"{text}\x00{fg}"
        if self._prev_pull.get(key) == cache_key:
            return
        self._prev_pull[key] = cache_key
        self._pull_labels[key].config(text=text, fg=fg)

    def _refresh_pull_panel(self) -> None:
        """Render the pull-estimate panel from a single snapshot (#234 PR-C).

        Runs on the Tk thread at the 5 Hz refresh cadence. The snapshot is read
        **once** for the whole panel — reading ``self._pull`` per field would
        reintroduce exactly the cross-tick mixing the snapshot exists to
        prevent — and the peak-hold is consumed exactly once per frame here,
        which is what makes it a per-frame extreme rather than an ever-growing
        high-water mark.

        The gate logic and every field's text live in ``demo_gui.pull``
        (``build_render``) so they are unit-testable without a display; this
        method is only the blit onto Tk widgets.
        """
        render = build_render(
            self._pull_peak.merge_into(self._pull),
            time.monotonic(),
            estop_active=self.estop_active,
            num_contacts=len(FINGERTIP_NAMES),
        )

        badge = render.badge
        if self._prev_pull.get("_badge") != badge.key:
            self._prev_pull["_badge"] = badge.key
            self._pull_slip_label.config(text=f"  {badge.text}  ", bg=badge.bg, fg=badge.fg)
            self._pull_badge_detail.config(text=badge.detail)

        for key, text in render.values.items():
            self._set_pull_field(key, text, render.colors.get(key, VALUE_FG))

    def _seed_task_target_once(self, task_live: bool) -> None:
        """Seed the task target panel once per rewire (#292).

        Called from the Tk refresh rather than _on_switch_controller: this is
        the first moment a live pose in the right frame exists. The panel's
        enabled state follows the same gate, so it also un-disables the entries
        the instant the frame settles.
        """
        idx = self.selected_ctrl.get()
        if idx and task_live and not self._task_frame.seeded():
            if self._task_space_ready(idx):
                self._set_task_target_entries(self._task_pose_in_goal_frame())
                self._update_target_inputs_state(idx)
            self._task_frame.mark_seeded()

    def _refresh_current_display(self):
        """Update display labels with dirty checking. Only redraws changed values."""
        # ── Arm Joint Positions ──
        for i in range(self._shape.arm_dof):
            val_rad = self.current_positions[i]
            text = f"{val_rad:.4f} rad  ({math.degrees(val_rad):.2f}°)"
            if self._prev_status[i] != text:
                self._prev_status[i] = text
                self._status_labels_values[i].config(text=text)

        # ── End-Effector Pose ──
        # #292: without a live reading in the settled control frame there is no
        # honest pose to show. Blanking beats leaving the last numbers up, which
        # are indistinguishable from live data and may belong to the previous
        # controller or to the wrong control point entirely.
        task_live = self._task_pose_valid
        shown = self._task_pose_in_goal_frame() if task_live else []
        for i in range(6):
            if not task_live:
                text = "—"
            else:
                val = shown[i]
                text = f"{val:.4f} m" if i < 3 else f"{val:.4f} rad  ({math.degrees(val):.2f}°)"
            if self._prev_task[i] != text:
                self._prev_task[i] = text
                self._task_state_labels_values[i].config(text=text)

        self._seed_task_target_once(task_live)

        # ── Hand state ──
        for i in range(self._shape.hand_dof):
            text = f"{math.degrees(self.current_hand_positions[i]):.2f}°"
            if self._prev_hand[i] != text:
                self._prev_hand[i] = text
                self._hand_state_labels_values[i].config(text=text)

        # ── E-STOP ──
        estop_key = "1" if self.estop_active else "0"
        if self._prev_estop != estop_key:
            self._prev_estop = estop_key
            if self.estop_active:
                self._estop_label.config(text="  E-STOP ACTIVE  ", fg="#1e1e2e", bg="#f38ba8")
            else:
                self._estop_label.config(text="  NORMAL  ", fg="#1e1e2e", bg="#a6e3a1")

        # ── Grasp state ──
        grasp_key = "1" if self._grasp_detected else "0"
        if self._prev_grasp_detected != grasp_key:
            self._prev_grasp_detected = grasp_key
            if self._grasp_detected:
                self._grasp_detected_label.config(
                    text="  GRASP DETECTED  ", bg="#a6e3a1", fg="#1e1e2e"
                )
            else:
                self._grasp_detected_label.config(text="  NO GRASP  ", bg="#585b70", fg="#cdd6f4")

        agg_texts = [
            f"{self._grasp_num_active}",
            f"{self._grasp_max_force:.2f} N",
            f"{self._grasp_force_threshold:.2f} N",
            f"{self._grasp_min_fingertips}",
        ]
        agg_labels = [
            self._grasp_active_label,
            self._grasp_maxforce_label,
            self._grasp_threshold_label,
            self._grasp_minfinger_label,
        ]
        for i, (text, lbl) in enumerate(zip(agg_texts, agg_labels, strict=False)):
            if self._prev_grasp_agg[i] != text:
                self._prev_grasp_agg[i] = text
                lbl.config(text=text)

        # ── Per-fingertip ──
        for i in range(len(FINGERTIP_NAMES)):
            force_text = f"{self._grasp_force_mag[i]:.2f} N"
            if self._prev_ft[i][0] != force_text:
                self._prev_ft[i][0] = force_text
                self._ft_force_labels[i].config(text=force_text)

            cf = self._grasp_contact_flag[i]
            contact_text = f"{cf:.2f}"
            if self._prev_ft[i][1] != contact_text:
                self._prev_ft[i][1] = contact_text
                contact_color = "#a6e3a1" if cf > 0.5 else "#585b70"
                self._ft_contact_labels[i].config(
                    text=contact_text, bg=contact_color, fg="#1e1e2e" if cf > 0.5 else "#cdd6f4"
                )

            iv = self._grasp_inference_valid[i]
            valid_text = "OK" if iv else "--"
            if self._prev_ft[i][2] != valid_text:
                self._prev_ft[i][2] = valid_text
                self._ft_valid_labels[i].config(text=valid_text, fg="#a6e3a1" if iv else "#f38ba8")

        # ── Pull force estimate (#167 · #234 P-2/P-3/P-8/P-9/P-11) ──
        self._refresh_pull_panel()

        # ── Phase indicator ──
        # WBC and Force-PI use different FSM enums. Cache key includes the
        # source flag so a controller switch redraws even if the numeric
        # phase happens to match across enums.
        table = WBC_PHASE_NAMES if self._wbc_active else GRASP_PHASE_NAMES
        phase_key = f"{int(self._wbc_active)}/{self._grasp_phase}"
        if self._prev_fp_phase != phase_key:
            self._prev_fp_phase = phase_key
            phase_info = table.get(self._grasp_phase, ("UNKNOWN", "#585b70", "#cdd6f4"))
            self._fp_phase_label.config(
                text=f"  {phase_info[0]}  ", bg=phase_info[1], fg=phase_info[2]
            )

        target_text = f"{self._grasp_target_force_val:.2f} N"
        if self._prev_fp_target != target_text:
            self._prev_fp_target = target_text
            self._fp_target_force_display.config(text=target_text)

        for i in range(len(FORCE_PI_FINGER_NAMES)):
            s_text = f"{self._fp_finger_s[i]:.3f}"
            if self._prev_fp_fingers[i][0] != s_text:
                self._prev_fp_fingers[i][0] = s_text
                self._fp_s_labels[i].config(text=s_text)

            filt_text = f"{self._fp_filtered_force[i]:.2f} N"
            if self._prev_fp_fingers[i][1] != filt_text:
                self._prev_fp_fingers[i][1] = filt_text
                self._fp_filt_labels[i].config(text=filt_text)

            err = self._fp_force_error[i]
            err_text = f"{err:+.2f} N"
            if self._prev_fp_fingers[i][2] != err_text:
                self._prev_fp_fingers[i][2] = err_text
                err_color = (
                    "#a6e3a1" if abs(err) < 0.2 else "#f9e2af" if abs(err) < 0.5 else "#f38ba8"
                )
                self._fp_err_labels[i].config(text=err_text, fg=err_color)

            f_desired = self._fp_filtered_force[i] + err
            desired_text = f"{f_desired:.2f} N"
            if self._prev_fp_fingers[i][3] != desired_text:
                self._prev_fp_fingers[i][3] = desired_text
                self._fp_desired_labels[i].config(text=desired_text)

            # Contact stiffness estimate (#424). The shipped tuning pins it at
            # its 1.0 seed (adaptation off #425, retired #426), so a steady
            # 1.000 here is the permanent expected reading, not a lane waiting
            # to be switched on; 0.000 means the
            # controller did not compute it this tick (E-STOP). Greyed while
            # pinned so a value that starts moving is what draws the eye.
            k_est = self._fp_stiffness_est[i]
            k_text = f"{k_est:.3f}"
            if self._prev_fp_fingers[i][4] != k_text:
                self._prev_fp_fingers[i][4] = k_text
                k_color = "#585b70" if k_est >= 1.0 else "#cdd6f4"
                self._fp_k_est_labels[i].config(text=k_text, fg=k_color)

        # ── Sensor calibration status ──
        for stype, var in self._calib_status_vars.items():
            snap = self._calib_status.get(stype)
            if snap is None:
                continue
            state_name = _CALIB_STATE_NAMES.get(snap.state, "?")
            if snap.state == CalibrationStatus.STATE_RUNNING:
                text = f"{state_name} {snap.progress_count}/{snap.target_count}"
            elif snap.state == CalibrationStatus.STATE_COMPLETE:
                text = f"{state_name} ({snap.target_count} samples)"
            else:
                text = state_name
            if var.get() != text:
                var.set(text)
                color = _CALIB_STATE_COLORS.get(snap.state, "#cdd6f4")
                lbl = self._calib_status_labels.get(stype)
                if lbl is not None:
                    lbl.config(fg=color)

    # ---- GUI build -----------------------------------------------------------

    def _run_gui(self):
        self.root = tk.Tk()
        side = f" — {self._profile.side} hand" if self._profile.side else ""
        self.root.title(f"Demo Controller GUI{side}")
        # One joint column fits the historical width; a shape that lays its
        # joints out as several limbs needs room for each beside the task panel.
        joint_groups = self._shape.arm_joint_groups
        self.root.geometry("1000x900" if len(joint_groups) == 1 else "1320x900")
        self.root.resizable(True, True)
        self.root.configure(bg="#1e1e2e")
        self.root.bind_class(
            self._toggle_bindtag, "<KeyPress>", self._toggle_press_unless_sequence
        )
        self.root.bind_class(self._toggle_bindtag, "<KeyRelease>", self._on_toggle_key_release)

        style = ttk.Style()
        style.theme_use("clam")
        style.configure(".", background="#1e1e2e", foreground="#cdd6f4", font=("Segoe UI", 9))
        style.configure(
            "TLabelframe", background="#1e1e2e", foreground="#89b4fa", font=("Segoe UI", 9, "bold")
        )
        style.configure("TLabelframe.Label", background="#1e1e2e", foreground="#89b4fa")
        style.configure("TRadiobutton", background="#1e1e2e", foreground="#cdd6f4")
        style.configure("TCheckbutton", background="#1e1e2e", foreground="#cdd6f4")
        style.configure("TButton", background="#313244", foreground="#cdd6f4", padding=3)
        style.map("TButton", background=[("active", "#45475a")])
        style.configure(
            "Send.TButton",
            background="#a6e3a1",
            foreground="#1e1e2e",
            font=("Segoe UI", 9, "bold"),
            padding=5,
        )
        style.map("Send.TButton", background=[("active", "#94e2d5")])
        style.configure(
            "Gains.TButton",
            background="#fab387",
            foreground="#1e1e2e",
            font=("Segoe UI", 9, "bold"),
        )
        style.map("Gains.TButton", background=[("active", "#f9e2af")])
        style.configure(
            "Switch.TButton",
            background="#89b4fa",
            foreground="#1e1e2e",
            font=("Segoe UI", 9, "bold"),
        )
        style.map("Switch.TButton", background=[("active", "#b4befe")])
        style.configure(
            "TEntry", fieldbackground="#313244", foreground="#cdd6f4", insertcolor="#cdd6f4"
        )
        style.configure("TSeparator", background="#45475a")
        style.configure("TNotebook", background="#1e1e2e", borderwidth=0)
        style.configure(
            "TNotebook.Tab",
            background="#313244",
            foreground="#cdd6f4",
            padding=[10, 4],
            font=("Segoe UI", 9, "bold"),
        )
        style.map(
            "TNotebook.Tab",
            background=[("selected", "#89b4fa")],
            foreground=[("selected", "#1e1e2e")],
        )
        style.configure(
            "Preset.TButton",
            background="#cba6f7",
            foreground="#1e1e2e",
            font=("Segoe UI", 9, "bold"),
        )
        style.map("Preset.TButton", background=[("active", "#f5c2e7")])
        style.configure(
            "Treeview",
            background="#313244",
            foreground="#cdd6f4",
            fieldbackground="#313244",
            font=("Segoe UI", 9),
        )
        style.configure(
            "Treeview.Heading",
            background="#45475a",
            foreground="#cdd6f4",
            font=("Segoe UI", 9, "bold"),
        )
        style.map(
            "Treeview", background=[("selected", "#585b70")], foreground=[("selected", "#cdd6f4")]
        )
        style.configure(
            "TCombobox", fieldbackground="#313244", background="#313244", foreground="#cdd6f4"
        )
        style.map(
            "TCombobox",
            fieldbackground=[("readonly", "#313244")],
            foreground=[("readonly", "#cdd6f4")],
        )
        # Sequence tab's time fields; greyed while a run plays.
        style.configure(
            "TSpinbox",
            fieldbackground="#313244",
            background="#313244",
            foreground="#cdd6f4",
            arrowcolor="#cdd6f4",
            insertcolor="#cdd6f4",
        )
        style.map(
            "TSpinbox",
            fieldbackground=[("disabled", "#1e1e2e")],
            foreground=[("disabled", "#6c7086")],
        )

        # Scrollable wrapper
        outer_frame = tk.Frame(self.root, bg="#1e1e2e")
        outer_frame.pack(fill="both", expand=True)

        v_scrollbar = ttk.Scrollbar(outer_frame, orient="vertical")
        v_scrollbar.pack(side="right", fill="y")
        h_scrollbar = ttk.Scrollbar(outer_frame, orient="horizontal")
        h_scrollbar.pack(side="bottom", fill="x")

        canvas = tk.Canvas(
            outer_frame,
            bg="#1e1e2e",
            yscrollcommand=v_scrollbar.set,
            xscrollcommand=h_scrollbar.set,
            highlightthickness=0,
        )
        canvas.pack(side="left", fill="both", expand=True)

        v_scrollbar.config(command=canvas.yview)
        h_scrollbar.config(command=canvas.xview)

        scrollable_frame = tk.Frame(canvas, bg="#1e1e2e")
        canvas_window = canvas.create_window((0, 0), window=scrollable_frame, anchor="nw")

        def _on_frame_configure(_event):
            canvas.configure(scrollregion=canvas.bbox("all"))

        def _on_canvas_configure(event):
            canvas.itemconfig(canvas_window, width=event.width)

        scrollable_frame.bind("<Configure>", _on_frame_configure)
        canvas.bind("<Configure>", _on_canvas_configure)

        def _on_mousewheel(event):
            if event.num == 4:
                canvas.yview_scroll(-1, "units")
            elif event.num == 5:
                canvas.yview_scroll(1, "units")
            else:
                canvas.yview_scroll(int(-1 * (event.delta / 120)), "units")

        canvas.bind_all("<MouseWheel>", _on_mousewheel)
        canvas.bind_all("<Button-4>", _on_mousewheel)
        canvas.bind_all("<Button-5>", _on_mousewheel)

        # Header
        header_frame = tk.Frame(scrollable_frame, bg="#1e1e2e")
        header_frame.pack(fill="x", padx=8, pady=(6, 2))
        tk.Label(
            header_frame,
            text="Demo Controller GUI",
            bg="#1e1e2e",
            fg="#89b4fa",
            font=("Segoe UI", 12, "bold"),
        ).pack(side="left")
        self._estop_label = tk.Label(
            header_frame,
            text="  NORMAL  ",
            bg="#a6e3a1",
            fg="#1e1e2e",
            font=("Segoe UI", 9, "bold"),
            padx=4,
            pady=2,
        )
        self._estop_label.pack(side="right")
        tk.Label(
            header_frame, text="E-STOP:", bg="#1e1e2e", fg="#cdd6f4", font=("Segoe UI", 9)
        ).pack(side="right", padx=(0, 4))
        self._build_latch_row(scrollable_frame)

        # ── Notebook (Tabs) ──────────────────────────────────────────────
        notebook = ttk.Notebook(scrollable_frame)
        notebook.pack(fill="both", expand=True, padx=8, pady=2)

        control_tab = tk.Frame(notebook, bg="#1e1e2e")
        notebook.add(control_tab, text="  Control  ")

        if self._dualarm_spec is not None:
            dualarm_tab = tk.Frame(notebook, bg="#1e1e2e")
            notebook.add(dualarm_tab, text="  Dual Arm  ")
            self._build_dualarm_tab(dualarm_tab)

        catching_tab = tk.Frame(notebook, bg="#1e1e2e")
        notebook.add(catching_tab, text="  Catching  ")

        sequence_tab = tk.Frame(notebook, bg="#1e1e2e")
        notebook.add(sequence_tab, text="  Sequence  ")
        self._build_sequence_tab(sequence_tab)

        grasp_tab = tk.Frame(notebook, bg="#1e1e2e")
        notebook.add(grasp_tab, text="  Grasp  ")

        # ══════════════════════════════════════════════════════════════════
        #  CONTROL TAB (existing UI)
        # ══════════════════════════════════════════════════════════════════

        # Controller Selection — populated dynamically from
        # /rtc_cm/list_controllers. Until the first successful response
        # we show this profile's switchable keys so the user can still
        # operate against a CM that's still coming up; the
        # ``(controllers offline)`` hint disambiguates the two states.
        ctrl_frame = ttk.LabelFrame(control_tab, text="Controller", padding=4)
        ctrl_frame.pack(fill="x", padx=8, pady=2)

        # Two different questions, kept apart since the GUI gained a controller
        # it can switch to but not tune (demo_inference_controller):
        #   _known_schema_keys — has a gain panel here. Drives the gains panels
        #     and the preset combo, because a preset stores a robot TARGET and
        #     only a controller that accepts one can be its owner.
        #   _switchable_keys   — may be selected and switched to on THIS robot.
        #     A superset, profile-scoped (RobotProfile.extra_switchable_controllers).
        # Conflating them is what would put demo_inference_controller's radio on
        # every profile, including the two whose bringup has no config for it.
        self._known_schema_keys: tuple[str, ...] = tuple(GAIN_DEFS.keys())
        self._switchable_keys: tuple[str, ...] = self._profile.switchable_controllers(
            self._known_schema_keys
        )
        # Every parameter client the GUI can use, created now rather than at the
        # first click: the buttons check readiness without waiting, and a client
        # made at the click has not discovered its services yet, so that first
        # click would always fail.
        for key in (*self._switchable_keys, CATCHING_CONFIG_KEY):
            self._get_param_client(key)

        # Pick a default selection: first GAIN_DEFS key, or empty if none.
        default_ctrl = self._known_schema_keys[0] if self._known_schema_keys else ""
        self.selected_ctrl = tk.StringVar(value=default_ctrl)

        # Row holding the radio buttons; rebuilt by _refresh_controller_widgets.
        self._ctrl_btn_row = tk.Frame(ctrl_frame, bg="#1e1e2e")
        self._ctrl_btn_row.pack(fill="x")
        # No radios placed here yet — _refresh_controller_widgets runs at
        # the end of _run_gui to seed them from the offline fallback list.

        switch_btn = ttk.Button(
            ctrl_frame,
            text="Switch Controller",
            style="Switch.TButton",
            command=self._on_switch_controller,
        )
        switch_btn.pack(pady=(3, 0))

        # Says what the CM reported as active, which is not the default
        # selection — nothing has been reported yet at this point.
        self._ctrl_status = tk.StringVar()
        self._paint_active_status()
        tk.Label(
            ctrl_frame,
            textvariable=self._ctrl_status,
            bg="#1e1e2e",
            fg="#a6e3a1",
            font=("Segoe UI", 9, "italic"),
        ).pack()

        # Gains
        self._gains_frame = ttk.LabelFrame(control_tab, text="Gains", padding=4)
        self._gains_frame.pack(fill="x", padx=8, pady=2)

        self._gain_entries: list = []
        self._gain_is_bool: list[bool] = []
        self._applied_label_widgets: list = []

        self._gains_inner = tk.Frame(self._gains_frame, bg="#1e1e2e")
        self._gains_inner.pack(fill="x")

        gains_btn_frame = tk.Frame(self._gains_frame, bg="#1e1e2e")
        gains_btn_frame.pack(pady=(3, 2))
        ttk.Button(
            gains_btn_frame, text="Apply Gains", style="Gains.TButton", command=self._publish_gains
        ).pack(side="left", padx=4)
        ttk.Button(
            gains_btn_frame,
            text="Load Gain",
            style="Switch.TButton",
            command=self._request_load_gains,
        ).pack(side="left", padx=4)
        # Outcome of the last Apply / Load: a refusal's reason is shown here,
        # not only in the log.
        self._gains_result_var = tk.StringVar(value="")
        self._gains_result_label = tk.Label(
            self._gains_frame,
            textvariable=self._gains_result_var,
            bg="#1e1e2e",
            fg=GRASP_MODE_FG_UNKNOWN,
            font=("Segoe UI", 7),
            anchor="w",
            wraplength=900,
            justify="left",
        )
        self._gains_result_label.pack(fill="x", padx=6)

        ttk.Separator(self._gains_frame, orient="horizontal").pack(fill="x", pady=(1, 2))
        tk.Label(
            self._gains_frame,
            text="Currently Applied:",
            bg="#1e1e2e",
            fg="#a6e3a1",
            font=("Segoe UI", 8, "bold"),
        ).pack(anchor="w", padx=2)
        self._gains_applied_inner = tk.Frame(self._gains_frame, bg="#1e1e2e")
        self._gains_applied_inner.pack(fill="x", padx=2, pady=(0, 2))

        self._build_vtcp_panel(control_tab)
        self._build_hand_joint_panel(control_tab)

        # Target Inputs
        pos_frame = ttk.LabelFrame(control_tab, text="Target Inputs", padding=4)
        pos_frame.pack(fill="both", expand=True, padx=8, pady=2)

        hdr_font = tkfont.Font(family="Segoe UI", size=9, weight="bold")

        # Top row: Joint + Task targets side by side
        top_target_row = tk.Frame(pos_frame, bg="#1e1e2e")
        top_target_row.pack(fill="x")

        # Left: Joint Target
        left_target_frame = tk.Frame(top_target_row, bg="#1e1e2e")
        left_target_frame.pack(side="left", fill="y", padx=(0, 2))

        tk.Label(
            left_target_frame, text="Joint Target", bg="#1e1e2e", fg="#89b4fa", font=hdr_font
        ).grid(row=0, column=0, columnspan=len(joint_groups), pady=(0, 1))

        self._joint_target_entries: list[ttk.Entry] = []
        self._joint_step_entries: list[ttk.Entry] = []
        self._joint_step_btns: list[list] = []

        # One column per joint group (RobotShape.arm_joint_groups). A serial arm
        # is a single unlabelled group and gets the q1..qN column it always had;
        # a tree gets one labelled column per limb, its rows named after the
        # joints. The entries are appended group by group, which is the flat
        # arm_joint_names order every reader of these lists assumes.
        for g_idx, (group_label, joints) in enumerate(joint_groups):
            group_frame = tk.Frame(left_target_frame, bg="#1e1e2e")
            group_frame.grid(row=1, column=g_idx, padx=(0, 6) if group_label else 0, sticky="n")
            first_row = 0
            if group_label:
                tk.Label(
                    group_frame, text=group_label, bg="#1e1e2e", fg="#f9e2af", font=hdr_font
                ).grid(row=0, column=0, columnspan=3, pady=(0, 1))
                first_row = 1
                # The unit moves to the column header: a joint name is already
                # as wide as three limbs side by side can afford.
                row_labels = list(short_joint_labels(joints))
                label_width = max(len(text) for text in row_labels)
                headers = ["Axis", "Target (deg)", "Step (±)"]
            else:
                row_labels = [f"q{i + 1} (deg)" for i in range(len(joints))]
                label_width = 10
                headers = ["Axis", "Target", "Step (±)"]
            for col, txt in enumerate(headers):
                w = label_width if col == 0 else 10 if col == 1 else 6
                tk.Label(
                    group_frame,
                    text=txt,
                    bg="#1e1e2e",
                    fg="#89b4fa",
                    font=hdr_font,
                    width=w,
                    anchor="center",
                ).grid(row=first_row, column=col, padx=2, pady=(0, 2))

            for row_idx, label in enumerate(row_labels):
                i = len(self._joint_target_entries)
                grid_row = first_row + 1 + row_idx
                tk.Label(
                    group_frame,
                    text=label,
                    bg="#1e1e2e",
                    fg="#cdd6f4",
                    width=label_width,
                    anchor="e",
                ).grid(row=grid_row, column=0, padx=2, pady=1)

                ent = ttk.Entry(group_frame, width=12 if not group_label else 9, justify="center")
                ent.insert(0, "0.0000")
                ent.grid(row=grid_row, column=1, padx=2, pady=1)
                self._joint_target_entries.append(ent)

                bf = tk.Frame(group_frame, bg="#1e1e2e")
                bf.grid(row=grid_row, column=2, padx=1, pady=1)
                btn_m = ttk.Button(
                    bf, text="-", width=2, command=lambda idx=i: self._add_joint_step(idx, -1)
                )
                btn_m.pack(side="left", padx=1)
                step_ent = ttk.Entry(bf, width=5, justify="center")
                step_ent.insert(0, "1.0")
                step_ent.pack(side="left", padx=1)
                btn_p = ttk.Button(
                    bf, text="+", width=2, command=lambda idx=i: self._add_joint_step(idx, 1)
                )
                btn_p.pack(side="left", padx=1)
                self._joint_step_entries.append(step_ent)
                self._joint_step_btns.append([btn_m, btn_p])

        # Vertical separator
        ttk.Separator(top_target_row, orient="vertical").pack(side="left", fill="y", padx=6)

        # Right: Task Target
        right_target_frame = tk.Frame(top_target_row, bg="#1e1e2e")
        right_target_frame.pack(side="left", fill="y", padx=(2, 0))

        tk.Label(
            right_target_frame, text="Task Target", bg="#1e1e2e", fg="#89b4fa", font=hdr_font
        ).grid(row=0, column=0, columnspan=3, pady=(0, 1))
        for col, txt in enumerate(["Axis", "Target", "Step (±)"]):
            w = 10 if col != 2 else 6
            tk.Label(
                right_target_frame,
                text=txt,
                bg="#1e1e2e",
                fg="#89b4fa",
                font=hdr_font,
                width=w,
                anchor="center",
            ).grid(row=1, column=col, padx=2, pady=(0, 2))

        _task_axis_labels = ["X (m)", "Y (m)", "Z (m)", "Roll (deg)", "Pitch (deg)", "Yaw (deg)"]
        self._task_target_entries: list[ttk.Entry] = []
        self._task_step_entries: list[ttk.Entry] = []
        self._task_step_btns: list[list] = []

        # Task target is always 6-D (X, Y, Z, Roll, Pitch, Yaw) regardless
        # of arm DoF — the controller resolves IK / null-space against the
        # current arm DoF on its end.
        for i in range(6):
            tk.Label(
                right_target_frame,
                text=_task_axis_labels[i],
                bg="#1e1e2e",
                fg="#cdd6f4",
                width=10,
                anchor="e",
            ).grid(row=i + 2, column=0, padx=2, pady=1)

            ent = ttk.Entry(right_target_frame, width=12, justify="center")
            ent.insert(0, "0.0000")
            ent.grid(row=i + 2, column=1, padx=2, pady=1)
            self._task_target_entries.append(ent)

            bf = tk.Frame(right_target_frame, bg="#1e1e2e")
            bf.grid(row=i + 2, column=2, padx=1, pady=1)
            btn_m = ttk.Button(
                bf, text="-", width=2, command=lambda idx=i: self._add_task_step(idx, -1)
            )
            btn_m.pack(side="left", padx=1)
            step_ent = ttk.Entry(bf, width=5, justify="center")
            step_ent.insert(0, "0.01" if i < 3 else "1.0")
            step_ent.pack(side="left", padx=1)
            btn_p = ttk.Button(
                bf, text="+", width=2, command=lambda idx=i: self._add_task_step(idx, 1)
            )
            btn_p.pack(side="left", padx=1)
            self._task_step_entries.append(step_ent)
            self._task_step_btns.append([btn_m, btn_p])

        # #779: the frame the goal is stated in. Only the arm root until the
        # CM's scene_world has been read and is usable (_apply_scene_world).
        frame_row = tk.Frame(right_target_frame, bg="#1e1e2e")
        frame_row.grid(row=8, column=0, columnspan=3, sticky="w", padx=2, pady=(3, 0))
        tk.Label(frame_row, text="Frame", bg="#1e1e2e", fg="#89b4fa", font=hdr_font).pack(
            side="left", padx=(0, 4)
        )
        labels = frame_labels(self._profile.tcp_parent, None)
        self._goal_frame_var = tk.StringVar(value=labels[0])
        self._goal_frame_combo = ttk.Combobox(
            frame_row,
            textvariable=self._goal_frame_var,
            values=labels,
            state="readonly",
            width=18,
        )
        self._goal_frame_combo.pack(side="left")
        self._goal_frame_combo.bind(
            "<<ComboboxSelected>>", lambda _e: self._on_goal_frame_changed()
        )
        self._goal_frame_note = tk.Label(
            right_target_frame,
            text=self._scene_world_why,
            bg="#1e1e2e",
            fg="#a6adc8",
            font=("Segoe UI", 8),
            wraplength=300,
            justify="left",
            anchor="w",
        )
        self._goal_frame_note.grid(row=9, column=0, columnspan=3, sticky="w", padx=2)

        # Hand Motor Target
        ttk.Separator(pos_frame, orient="horizontal").pack(fill="x", pady=4)

        hand_target_label = tk.Label(
            pos_frame, text="Hand Motor Target", bg="#1e1e2e", fg="#89b4fa", font=hdr_font
        )
        hand_target_label.pack(anchor="w", padx=4)

        hand_target_frame = tk.Frame(pos_frame, bg="#1e1e2e")
        hand_target_frame.pack(fill="x", padx=4)

        self._hand_target_entries: list[ttk.Entry] = []
        self._hand_step_entries: list[ttk.Entry] = []
        self._hand_step_btns: list[list] = []

        for col_idx, (finger_name, motors) in enumerate(self._shape.hand_finger_groups):
            col_frame = tk.Frame(hand_target_frame, bg="#1e1e2e")
            col_frame.grid(row=0, column=col_idx, padx=4, sticky="n")

            tk.Label(col_frame, text=finger_name, bg="#1e1e2e", fg="#f9e2af", font=hdr_font).grid(
                row=0, column=0, columnspan=3, pady=(0, 2)
            )

            for row_idx, motor_name in enumerate(motors):
                short_name = motor_name.split("_", 1)[1] if "_" in motor_name else motor_name
                tk.Label(
                    col_frame,
                    text=short_name,
                    bg="#1e1e2e",
                    fg="#cdd6f4",
                    width=8,
                    anchor="e",
                    font=("Segoe UI", 8),
                ).grid(row=row_idx + 1, column=0, padx=1, pady=1)

                ent = ttk.Entry(col_frame, width=8, justify="center")
                ent.insert(0, "0.00")
                ent.grid(row=row_idx + 1, column=1, padx=1, pady=1)
                self._hand_target_entries.append(ent)

                bf = tk.Frame(col_frame, bg="#1e1e2e")
                bf.grid(row=row_idx + 1, column=2, padx=1, pady=1)
                hand_idx = len(self._hand_target_entries) - 1
                btn_m = ttk.Button(
                    bf, text="-", width=2, command=lambda hi=hand_idx: self._add_hand_step(hi, -1)
                )
                btn_m.pack(side="left")
                step_ent = ttk.Entry(bf, width=4, justify="center")
                step_ent.insert(0, "1.0")
                step_ent.pack(side="left")
                btn_p = ttk.Button(
                    bf, text="+", width=2, command=lambda hi=hand_idx: self._add_hand_step(hi, 1)
                )
                btn_p.pack(side="left")
                self._hand_step_entries.append(step_ent)
                self._hand_step_btns.append([btn_m, btn_p])

        # Live Feedback: Arm Joint / End-Effector Pose / Hand Motor
        status_frame = ttk.LabelFrame(control_tab, text="Live Feedback", padding=4)
        status_frame.pack(fill="both", expand=False, padx=8, pady=2)
        # Three side-by-side columns: arm joints │ end-effector │ hand motors.
        status_frame.columnconfigure(0, weight=1)
        status_frame.columnconfigure(1, weight=1)
        status_frame.columnconfigure(2, weight=1)

        # Col 0: Arm Joint Positions. A shape with several joint groups takes
        # the whole first row instead (one sub-column per group) and pushes the
        # end-effector and hand columns to a second row — three wide blocks do
        # not fit side by side.
        grouped = len(joint_groups) > 1
        joint_frame = ttk.LabelFrame(status_frame, text="Arm Joint Positions", padding=4)
        if grouped:
            joint_frame.grid(row=0, column=0, columnspan=3, sticky="nsew", pady=(0, 2))
        else:
            joint_frame.grid(row=0, column=0, sticky="nsew", padx=(0, 2))
        feedback_row = 1 if grouped else 0

        self._status_labels_names: list[tk.Label] = []
        self._status_labels_values: list[tk.Label] = []
        # The joint-space text of each name label. _on_switch_controller writes
        # these back, so a named limb keeps its joint names across a switch.
        self._status_joint_label_texts: list[str] = []

        for g_idx, (group_label, joints) in enumerate(joint_groups):
            if group_label:
                group_frame = tk.Frame(joint_frame, bg="#1e1e2e")
                group_frame.grid(row=0, column=g_idx, padx=4, sticky="n")
                tk.Label(
                    group_frame,
                    text=group_label,
                    bg="#1e1e2e",
                    fg="#f9e2af",
                    font=("Segoe UI", 9, "bold"),
                ).grid(row=0, column=0, columnspan=2)
                first_row = 1
                row_labels = [f"{name}:" for name in short_joint_labels(joints)]
                label_width = max(len(text) for text in row_labels)
            else:
                group_frame = joint_frame
                first_row = 0
                row_labels = [f"J{i + 1}:" for i in range(len(joints))]
                label_width = 8
            for row_idx, label in enumerate(row_labels):
                name_lbl = tk.Label(
                    group_frame,
                    text=label,
                    bg="#1e1e2e",
                    fg="#cdd6f4",
                    width=label_width,
                    anchor="e",
                    font=("Segoe UI", 9, "bold"),
                )
                name_lbl.grid(row=first_row + row_idx, column=0, padx=(4, 2), pady=1)
                self._status_labels_names.append(name_lbl)
                self._status_joint_label_texts.append(label)

                val_lbl = tk.Label(
                    group_frame,
                    text="0.0000 rad  (0.00°)",
                    bg="#313244",
                    fg="#a6e3a1",
                    width=22,
                    anchor="center",
                    font=("Courier New", 9, "bold"),
                )
                val_lbl.grid(row=first_row + row_idx, column=1, padx=3, pady=1)
                self._status_labels_values.append(val_lbl)

        # Col 1: End-Effector Pose (always task-space)
        ee_frame = ttk.LabelFrame(status_frame, text="End-Effector Pose", padding=4)
        self._ee_pose_box = ee_frame  # titled with the goal frame (#779)
        if grouped:
            ee_frame.grid(row=feedback_row, column=0, sticky="nsew", padx=(0, 2))
        else:
            ee_frame.grid(row=0, column=1, sticky="nsew", padx=2)

        _task_state_row_labels = ["X (m)", "Y (m)", "Z (m)", "Roll", "Pitch", "Yaw"]
        self._task_state_labels_values: list[tk.Label] = []

        for i, label in enumerate(_task_state_row_labels):
            tk.Label(
                ee_frame,
                text=f"{label}:",
                bg="#1e1e2e",
                fg="#cdd6f4",
                width=8,
                anchor="e",
                font=("Segoe UI", 9, "bold"),
            ).grid(row=i, column=0, padx=(4, 2), pady=1)

            val_lbl = tk.Label(
                ee_frame,
                text="0.0000",
                bg="#313244",
                fg="#cba6f7",
                width=22,
                anchor="center",
                font=("Courier New", 9, "bold"),
            )
            val_lbl.grid(row=i, column=1, padx=3, pady=1)
            self._task_state_labels_values.append(val_lbl)

        # Col 2: Hand Motor Positions (one sub-column per finger group)
        hand_status_frame = ttk.LabelFrame(status_frame, text="Hand Motor Positions", padding=4)
        if grouped:
            hand_status_frame.grid(
                row=feedback_row, column=1, columnspan=2, sticky="nsew", padx=(2, 0)
            )
        else:
            hand_status_frame.grid(row=0, column=2, sticky="nsew", padx=(2, 0))

        self._hand_state_labels_values: list[tk.Label] = []

        for col_idx, (finger_name, motors) in enumerate(self._shape.hand_finger_groups):
            col_frame = tk.Frame(hand_status_frame, bg="#1e1e2e")
            col_frame.grid(row=0, column=col_idx, padx=2, sticky="n")

            tk.Label(
                col_frame,
                text=finger_name,
                bg="#1e1e2e",
                fg="#f9e2af",
                font=("Segoe UI", 8, "bold"),
            ).pack(anchor="center")

            for motor_name in motors:
                short_name = motor_name.split("_", 1)[1] if "_" in motor_name else motor_name
                row_frame = tk.Frame(col_frame, bg="#1e1e2e")
                row_frame.pack(fill="x", pady=1)
                tk.Label(
                    row_frame,
                    text=f"{short_name}:",
                    bg="#1e1e2e",
                    fg="#cdd6f4",
                    width=7,
                    anchor="e",
                    font=("Segoe UI", 8),
                ).pack(side="left")
                val_lbl = tk.Label(
                    row_frame,
                    text="0.00°",
                    bg="#313244",
                    fg="#f9e2af",
                    width=8,
                    anchor="center",
                    font=("Courier New", 8, "bold"),
                )
                val_lbl.pack(side="left", padx=2)
                self._hand_state_labels_values.append(val_lbl)

        # Action Buttons
        btn_frame = tk.Frame(control_tab, bg="#1e1e2e")
        btn_frame.pack(pady=4)
        ttk.Button(
            btn_frame, text="Copy Current → Target", command=self._copy_current_to_target
        ).pack(side="left", padx=4)
        self._send_cmd_btn = ttk.Button(
            btn_frame,
            text="Send Command",
            style="Send.TButton",
            command=self._unless_sequence(self._publish_target, "Send Command"),
        )
        self._send_cmd_btn.pack(side="left", padx=4)
        # Why Send is off, when hand_joint_controller's mode refuses goals.
        self._send_block_var = tk.StringVar(value="")
        tk.Label(
            control_tab,
            textvariable=self._send_block_var,
            bg="#1e1e2e",
            fg=GRASP_MODE_FG_BLOCKED,
            font=("Segoe UI", 8, "italic"),
        ).pack()

        # The catching controller's panels (ball launch, hand step, state)
        # have their own tab.
        self._build_ball_panel(catching_tab)
        self._build_hand_step_panel(catching_tab)
        self._build_catching_panel(catching_tab)

        # ══════════════════════════════════════════════════════════════════
        #  GRASP TAB
        # ══════════════════════════════════════════════════════════════════
        self._build_grasp_tab(grasp_tab)

        # Pre-build gains panels for all controllers (avoids destroy/recreate on switch)
        self._prebuild_gains_panels()
        default_ctrl = self.selected_ctrl.get()
        if default_ctrl:
            self._show_gains_panel(default_ctrl)
            self._update_target_inputs_state(default_ctrl)

        # Seed radios + preset combo from the offline-fallback list, then
        # arm the catalog so the first list_controllers response can swap
        # in the live data via _on_catalog_update.
        self._refresh_controller_widgets()
        self._catalog.start()

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._install_toggle_bindtag(self.root)
        self._gui_ready.set()
        self._schedule_refresh()
        self.root.mainloop()

    # ---- Multi-frame CLIK controller (demo_gui.dualarm) -----------------------

    # Status level -> text colour (the same four the other readouts use).
    _DUALARM_LEVEL_FG = {
        LEVEL_OK: "#a6e3a1",
        LEVEL_WARN: "#f9e2af",
        LEVEL_BAD: "#f38ba8",
        LEVEL_IDLE: "#9399b2",
    }

    def _load_dualarm_spec(self, robot: str) -> DualArmSpec | None:
        """Read the multi-frame controller's YAML for ``robot`` and register its
        gain rows. ``None`` when the bringup ships no such YAML, and also when
        the file is there but unusable — the controller refuses to configure
        from that file too, so there is nothing to drive."""
        try:
            share = get_package_share_directory("integrated_bringup")
        except PackageNotFoundError:
            return None
        try:
            spec = load_dualarm_spec(dualarm_config_path(share, robot))
        except ValueError as exc:
            self.get_logger().error(f"{DUALARM_CONFIG_KEY} panel disabled — {exc}")
            return None
        if spec is None:
            return None
        try:
            register_scalar_gain_schema(
                DUALARM_CONFIG_KEY, gain_rows(spec), gain_group_layout(spec)
            )
        except ValueError as exc:
            # A second GUI node in one process: the rows are already there.
            self.get_logger().warn(f"{DUALARM_CONFIG_KEY} gain rows not registered — {exc}")
        return spec

    def _build_dualarm_tab(self, parent: tk.Frame) -> None:
        """Status readout + one goal panel per configured task."""
        spec = self._dualarm_spec
        mono = ("Courier New", 9, "bold")
        idle_fg = self._DUALARM_LEVEL_FG[LEVEL_IDLE]

        # ── Status ──
        status = ttk.LabelFrame(
            parent, text="Solve status — from the controller's per-tick log", padding=4
        )
        status.pack(fill="x", padx=8, pady=2)
        self._dualarm_status_labels: dict[str, tk.Label] = {}
        for row, key in enumerate(STATUS_KEYS):
            # The controller row comes from /rtc_cm/list_controllers, which the
            # catalog polls: it can trail the log rows by one poll.
            name = STATUS_LABELS[key] + (" (5 s poll)" if key == "cm" else "")
            tk.Label(
                status,
                text=f"{name}:",
                bg="#1e1e2e",
                fg="#cdd6f4",
                anchor="e",
                width=20,
                font=("Segoe UI", 9, "bold"),
            ).grid(row=row, column=0, padx=(4, 2), pady=1, sticky="e")
            value = tk.Label(
                status, text=PLACEHOLDER, bg="#1e1e2e", fg=idle_fg, anchor="w", font=mono
            )
            value.grid(row=row, column=1, padx=3, pady=1, sticky="w")
            self._dualarm_status_labels[key] = value

        table = tk.Frame(status, bg="#1e1e2e")
        table.grid(row=len(STATUS_KEYS), column=0, columnspan=2, sticky="w", pady=(6, 0))
        column_titles = {
            "error": "Error (reference − command)",
            "goal": "Goal in force",
            "counters": "Goals since configure",
        }
        for col, title in enumerate(["Task", *(column_titles[c] for c in TASK_STATUS_COLUMNS)]):
            tk.Label(
                table,
                text=title,
                bg="#1e1e2e",
                fg="#89b4fa",
                anchor="w",
                font=("Segoe UI", 9, "bold"),
            ).grid(row=0, column=col, padx=(4, 12), sticky="w")
        for row, task in enumerate(spec.tasks, start=1):
            tk.Label(
                table,
                text=task.name,
                bg="#1e1e2e",
                fg="#f9e2af",
                anchor="w",
                font=("Segoe UI", 9, "bold"),
            ).grid(row=row, column=0, padx=(4, 12), pady=1, sticky="w")
            for col, column in enumerate(TASK_STATUS_COLUMNS, start=1):
                value = tk.Label(
                    table, text=PLACEHOLDER, bg="#1e1e2e", fg=idle_fg, anchor="w", font=mono
                )
                value.grid(row=row, column=col, padx=(4, 12), pady=1, sticky="w")
                self._dualarm_status_labels[task_status_key(task.name, column)] = value

        # ── Goals ──
        goals = ttk.LabelFrame(
            parent, text="Task goals — each is sent ONCE to <task>/task_goal", padding=4
        )
        goals.pack(fill="x", padx=8, pady=2)
        hdr_font = tkfont.Font(family="Segoe UI", size=9, weight="bold")
        self._dualarm_goal_widgets: dict[str, dict] = {}
        for col, task in enumerate(spec.tasks):
            box = ttk.LabelFrame(
                goals,
                text=f"{task.name} — {task.frame}, steered in {task.base_frame}",
                padding=4,
            )
            box.grid(row=0, column=col, padx=4, sticky="n")

            frame_row = tk.Frame(box, bg="#1e1e2e")
            frame_row.grid(row=0, column=0, columnspan=4, sticky="w", pady=(0, 3))
            tk.Label(frame_row, text="Goal stated in:", bg="#1e1e2e", fg="#cdd6f4").pack(
                side="left", padx=(0, 4)
            )
            choices = frame_choices(spec, task)
            combo = ttk.Combobox(frame_row, values=list(choices), width=14, state="readonly")
            # Start in the frame the measured pose arrives in when a goal may be
            # stated there: that is the one frame "copy the current pose" works in.
            parent_frame = self._profile.tcp_parent
            combo.set(parent_frame if parent_frame in choices else choices[0])
            combo.pack(side="left")
            combo.bind(
                "<<ComboboxSelected>>",
                lambda _event, name=task.name: self._on_dualarm_frame_change(name),
            )

            current_header = tk.Label(
                box, text="Measured", bg="#1e1e2e", fg="#89b4fa", font=hdr_font, anchor="center"
            )
            for c, title in enumerate(["Axis", "Goal", "Step (±)"]):
                tk.Label(
                    box, text=title, bg="#1e1e2e", fg="#89b4fa", font=hdr_font, anchor="center"
                ).grid(row=1, column=c, padx=2, pady=(0, 2))
            current_header.grid(row=1, column=3, padx=2, pady=(0, 2))

            entries: list[ttk.Entry] = []
            steps: list[ttk.Entry] = []
            currents: list[tk.Label] = []
            for i, axis in enumerate(GOAL_AXIS_LABELS):
                tk.Label(box, text=axis, bg="#1e1e2e", fg="#cdd6f4", width=10, anchor="e").grid(
                    row=i + 2, column=0, padx=2, pady=1
                )
                # Empty until seeded from a measured pose or typed: an entry
                # that started at 0 would be a goal at the frame's origin, one
                # click away.
                ent = ttk.Entry(box, width=12, justify="center")
                ent.grid(row=i + 2, column=1, padx=2, pady=1)
                entries.append(ent)

                bf = tk.Frame(box, bg="#1e1e2e")
                bf.grid(row=i + 2, column=2, padx=1, pady=1)
                ttk.Button(
                    bf,
                    text="-",
                    width=2,
                    command=lambda name=task.name, idx=i: self._add_dualarm_step(name, idx, -1),
                ).pack(side="left", padx=1)
                step_ent = ttk.Entry(bf, width=5, justify="center")
                step_ent.insert(0, "0.01" if i < 3 else "1.0")
                step_ent.pack(side="left", padx=1)
                ttk.Button(
                    bf,
                    text="+",
                    width=2,
                    command=lambda name=task.name, idx=i: self._add_dualarm_step(name, idx, 1),
                ).pack(side="left", padx=1)
                steps.append(step_ent)

                cur = tk.Label(
                    box,
                    text=PLACEHOLDER,
                    bg="#313244",
                    fg="#cba6f7",
                    width=12,
                    anchor="center",
                    font=mono,
                )
                cur.grid(row=i + 2, column=3, padx=3, pady=1)
                currents.append(cur)

            btn_row = tk.Frame(box, bg="#1e1e2e")
            btn_row.grid(row=8, column=0, columnspan=4, pady=(4, 2))
            copy_btn = ttk.Button(
                btn_row,
                text="Copy measured → goal",
                command=lambda name=task.name: self._copy_dualarm_current(name),
            )
            copy_btn.pack(side="left", padx=4)
            send_btn = ttk.Button(
                btn_row,
                text="Send goal",
                style="Send.TButton",
                command=lambda t=task: self._send_dualarm_goal(t),
            )
            send_btn.pack(side="left", padx=4)

            note = tk.Label(
                box,
                text="",
                bg="#1e1e2e",
                fg="#f9e2af",
                font=("Segoe UI", 8),
                wraplength=430,
                justify="left",
                anchor="w",
            )
            note.grid(row=9, column=0, columnspan=4, sticky="w")
            result = tk.Label(
                box,
                text="",
                bg="#1e1e2e",
                fg=idle_fg,
                font=("Segoe UI", 8, "italic"),
                wraplength=430,
                justify="left",
                anchor="w",
            )
            result.grid(row=10, column=0, columnspan=4, sticky="w")

            self._dualarm_goal_widgets[task.name] = {
                "frame": combo,
                "entries": entries,
                "steps": steps,
                "currents": currents,
                "current_header": current_header,
                "copy_btn": copy_btn,
                "send_btn": send_btn,
                "note": note,
                "result": result,
            }

        tk.Label(
            parent,
            text=(
                "Posture and hand goals go through the Control tab: Joint Target carries every "
                "joint of the first device group, Hand Motor Target every hand joint, and Send "
                "Command publishes both."
            ),
            bg="#1e1e2e",
            fg="#9399b2",
            font=("Segoe UI", 8),
            wraplength=900,
            justify="left",
            anchor="w",
        ).pack(fill="x", padx=12, pady=(2, 4))

    def _dualarm_set(self, key: str, widget, **config) -> None:
        """Dirty-checked ``widget.config`` for the panel's 5 Hz refresh."""
        cache = "\x00".join(f"{k}={v}" for k, v in sorted(config.items()))
        if self._prev_dualarm.get(key) == cache:
            return
        self._prev_dualarm[key] = cache
        widget.config(**config)

    def _dualarm_pose(self, task: TaskSpec) -> MeasuredPose | None:
        """The task frame's measured pose, while this controller is the one
        broadcasting. A pose received before a switch away is not current."""
        if self._active_ctrl != DUALARM_CONFIG_KEY:
            return None
        return self._dualarm_poses.get(measured_child_frame(task), time.monotonic())

    def _refresh_dualarm_panel(self) -> None:
        """Tk thread, every refresh frame: measured poses and button gates. The
        log tail is read at 2 Hz — it is a file read on the Tk thread, and the
        solve's state does not need to be redrawn faster than it can be read."""
        spec = self._dualarm_spec
        if spec is None:
            return
        active = self._active_ctrl == DUALARM_CONFIG_KEY
        if active and not self._dualarm_was_active:
            # A goal left in the entries was stated against where the hands were
            # in an earlier activation. Stepped and sent now it would be a move
            # back there, not a step from here — so every activation starts
            # from the measured pose again, as the arm panel does per rewire.
            for name in self._dualarm_goal_widgets:
                self._on_dualarm_frame_change(name)
        self._dualarm_was_active = active
        for task in spec.tasks:
            w = self._dualarm_goal_widgets[task.name]
            pose = self._dualarm_pose(task)
            selected = w["frame"].get()
            texts = format_goal_entries(pose.xyz, pose.rpy) if pose else [PLACEHOLDER] * 6
            for i, (label, text) in enumerate(zip(w["currents"], texts, strict=True)):
                self._dualarm_set(f"{task.name}/cur/{i}", label, text=text)
            header = f"Measured, in {pose.parent}" if pose else "Measured"
            self._dualarm_set(f"{task.name}/cur_hdr", w["current_header"], text=header)

            can_copy = copy_allowed(selected, pose)
            self._dualarm_set(
                f"{task.name}/copy", w["copy_btn"], state="normal" if can_copy else "disabled"
            )
            self._dualarm_set(
                f"{task.name}/send", w["send_btn"], state="normal" if active else "disabled"
            )
            if not active:
                notes = ["Switch to this controller (Control tab) to send a goal."]
            else:
                # What the chosen frame means, whether a measured pose can seed
                # it, and what the goal's own pitch does to the step buttons —
                # three independent facts, each said when it holds.
                notes = [frame_note(task, selected)]
                if pose is None:
                    notes.append("No measured pose of this frame has arrived yet.")
                elif not can_copy:
                    notes.append(
                        f"The measured pose is known in '{pose.parent}' only. A goal stated "
                        f"in '{selected}' has to be typed — nothing here converts between "
                        "the two."
                    )
                with contextlib.suppress(ValueError):
                    notes.append(euler_note(math.radians(float(w["entries"][4].get()))))
            note = "\n".join(n for n in notes if n)
            self._dualarm_set(f"{task.name}/note", w["note"], text=note)

            # Seed an untouched goal from the measured pose, once it exists in
            # the selected frame — the same "start from where it is" the task
            # panel does. Never over text the operator has put there.
            if can_copy and all(not e.get().strip() for e in w["entries"]):
                self._set_dualarm_goal_entries(task.name, pose)

        now_s = time.monotonic()
        if now_s >= self._dualarm_status_due_s:
            self._dualarm_status_due_s = now_s + 0.5
            self._render_dualarm_status()

    def _dualarm_cm_view(self) -> CmView | None:
        for entry in self._catalog.latest():
            if entry.config_key == DUALARM_CONFIG_KEY:
                return CmView(
                    state=entry.state,
                    is_active=entry.is_active,
                    has_latched_fault=entry.has_latched_fault,
                    target_reject_count=entry.target_reject_count,
                    target_drop_count=entry.target_drop_count,
                )
        return None

    def _render_dualarm_status(self) -> None:
        spec = self._dualarm_spec
        from rtc_tools.utils.session_dir import get_session_dir, resolve_logging_root

        session, how = resolve_session_dir(
            self._dualarm_session_arg,
            get_session_dir(),
            resolve_logging_root(),
            spec.diag_instance,
        )
        sample = None
        if session is None:
            source = how
        elif not spec.diag_instance:
            source = "this configuration does not write the per-tick log"
        else:
            path = diag_csv_path(session, spec.diag_instance)
            sample = self._dualarm_tail.read(path)
            source = f"{path}  ({how})" if sample else f"no row in {path} yet  ({how})"
        fields = build_status(
            [t.name for t in spec.tasks],
            sample,
            time.time(),
            self._dualarm_cm_view(),
            source,
            self._catalog.response_age_s(),
        )
        for key in status_keys(t.name for t in spec.tasks):
            field = fields[key]
            self._dualarm_set(
                f"status/{key}",
                self._dualarm_status_labels[key],
                text=field.text,
                fg=self._DUALARM_LEVEL_FG[field.level],
            )

    def _set_dualarm_goal_entries(self, task_name: str, pose: MeasuredPose) -> None:
        entries = self._dualarm_goal_widgets[task_name]["entries"]
        for ent, text in zip(entries, format_goal_entries(pose.xyz, pose.rpy), strict=True):
            ent.delete(0, tk.END)
            ent.insert(0, text)

    def _set_dualarm_result(self, task_name: str, text: str, level: str) -> None:
        self._dualarm_goal_widgets[task_name]["result"].config(
            text=text, fg=self._DUALARM_LEVEL_FG[level]
        )

    def _on_dualarm_frame_change(self, task_name: str) -> None:
        """The numbers in the entries were stated in the frame just left. Clear
        them rather than let them be sent under the new frame's name; the
        refresh re-seeds them if the measured pose is known in the new one."""
        for ent in self._dualarm_goal_widgets[task_name]["entries"]:
            ent.delete(0, tk.END)

    def _copy_dualarm_current(self, task_name: str) -> None:
        task = next(t for t in self._dualarm_spec.tasks if t.name == task_name)
        pose = self._dualarm_pose(task)
        selected = self._dualarm_goal_widgets[task_name]["frame"].get()
        if copy_allowed(selected, pose):
            self._set_dualarm_goal_entries(task_name, pose)

    def _add_dualarm_step(self, task_name: str, idx: int, sign: int) -> None:
        w = self._dualarm_goal_widgets[task_name]
        try:
            step = float(w["steps"][idx].get())
            value = float(w["entries"][idx].get()) + sign * step
        except ValueError:
            self._set_dualarm_result(
                task_name, "step ignored — the goal or the step is not a number", LEVEL_WARN
            )
            return
        w["entries"][idx].delete(0, tk.END)
        w["entries"][idx].insert(0, f"{value:.4f}")

    def _send_dualarm_goal(self, task: TaskSpec) -> None:
        """Publish one task goal. Once: the controller starts a new trajectory
        from wherever the reference is on every goal it accepts."""
        w = self._dualarm_goal_widgets[task.name]
        if self._active_ctrl != DUALARM_CONFIG_KEY:
            self._set_dualarm_result(
                task.name, "not sent — this controller is not the active one", LEVEL_WARN
            )
            return
        try:
            target = parse_goal_entries([e.get() for e in w["entries"]])
        except ValueError as exc:
            self._set_dualarm_result(task.name, f"not sent — {exc}", LEVEL_BAD)
            return
        pub = self._dualarm_goal_pubs[task.name]
        if pub.get_subscription_count() == 0:
            self._set_dualarm_result(
                task.name, f"not sent — nothing subscribes to {goal_topic(task.name)}", LEVEL_BAD
            )
            return
        selected = w["frame"].get()
        msg = RobotTarget()
        msg.header.frame_id = goal_frame_id(task, selected)
        msg.goal_type = "task"
        msg.task_target = target
        pub.publish(msg)
        self._set_dualarm_result(
            task.name,
            f"sent at {time.strftime('%H:%M:%S')}, stated in '{selected}' — whether it was "
            "accepted shows in this task's goal counters above",
            LEVEL_OK,
        )
        self.get_logger().info(
            f"Sent task goal '{task.name}' in '{selected}': {[f'{v:.4f}' for v in target]}"
        )

    # ---- Grasp tab builder -----------------------------------------------------

    # ---- Projectile ball panel ------------------------------------------------

    def _ball_truth_cb(self, _msg) -> None:
        self._ball_status.truth.mark(time.monotonic())

    def _ball_prediction_cb(self, _msg) -> None:
        self._ball_status.prediction.mark(time.monotonic())

    def _build_ball_panel(self, parent: tk.Frame) -> None:
        """Launch button, launch-condition entry, and what is arriving.

        The condition is three world-frame triples, entered as text and parsed
        by ``ball_launch.parse_launch_condition`` so a typo is refused here with
        the offending field named, instead of travelling to the simulator and
        coming back as a service message the operator has to go and read.
        """
        frame = ttk.LabelFrame(parent, text="Projectile Ball (sim)", padding=4)
        frame.pack(fill="x", padx=8, pady=(2, 2))

        entry_row = tk.Frame(frame, bg="#1e1e2e")
        entry_row.pack(fill="x")
        self._ball_entries = {}
        # Defaults are the ur5e_p1b shipped throw, so the button does something
        # sensible before anything is typed.
        for label, key, default in (
            ("p0 [m]", "position", "-0.49 -0.23 1.75"),
            ("v0 [m/s]", "velocity", "2.0 0.0 3.58"),
            ("w [rad/s]", "spin", "0.0 0.0 0.0"),
        ):
            tk.Label(entry_row, text=label, bg="#1e1e2e", fg="#a6adc8", font=("Segoe UI", 8)).pack(
                side="left", padx=(4, 2)
            )
            entry = ttk.Entry(entry_row, width=16)
            entry.insert(0, default)
            entry.pack(side="left", padx=(0, 6))
            self._ball_entries[key] = entry

        btn_row = tk.Frame(frame, bg="#1e1e2e")
        btn_row.pack(fill="x", pady=(4, 0))
        ttk.Button(btn_row, text="Launch", command=self._launch_ball).pack(side="left", padx=4)
        ttk.Button(btn_row, text="Reset ball", command=self._reset_ball).pack(side="left", padx=4)

        self._ball_status_label = tk.Label(
            frame,
            text="\n".join(self._ball_status.lines(time.monotonic())),
            bg="#1e1e2e",
            fg="#a6adc8",
            font=("Courier New", 8),
            justify="left",
            anchor="w",
        )
        self._ball_status_label.pack(fill="x", padx=4, pady=(4, 0))

    def _launch_ball(self) -> None:
        try:
            condition = parse_launch_condition(
                self._ball_entries["position"].get(),
                self._ball_entries["velocity"].get(),
                self._ball_entries["spin"].get(),
            )
        except ValueError as exc:
            self._ball_status.record_launch(False, str(exc))
            self._refresh_ball_panel()
            return

        if not self._launch_ball_client.service_is_ready():
            # Named rather than silently dropped: on hardware, or before the sim
            # is up, there is no service and a button that appears to work would
            # leave the operator believing a ball is in flight.
            self._ball_status.record_launch(False, "/sim/launch_ball_at not available")
            self._refresh_ball_panel()
            return

        request = LaunchBall.Request()
        (request.position.x, request.position.y, request.position.z) = condition.position_m
        (request.velocity.x, request.velocity.y, request.velocity.z) = condition.velocity_m_s
        (
            request.angular_velocity.x,
            request.angular_velocity.y,
            request.angular_velocity.z,
        ) = condition.spin_rad_s
        future = self._launch_ball_client.call_async(request)
        future.add_done_callback(self._on_launch_ball_done)

    def _on_launch_ball_done(self, future) -> None:
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001 - surfaced in the panel, not swallowed
            self._ball_status.record_launch(False, f"service call failed: {exc}")
        else:
            self._ball_status.record_launch(response.accepted, response.message)

    def _reset_ball(self) -> None:
        if not self._reset_ball_client.service_is_ready():
            self._ball_status.record_launch(False, "/sim/reset_ball not available")
            self._refresh_ball_panel()
            return
        self._reset_ball_client.call_async(Trigger.Request())

    def _refresh_ball_panel(self) -> None:
        label = getattr(self, "_ball_status_label", None)
        if label is None:
            return
        text = "\n".join(self._ball_status.lines(time.monotonic()))
        if getattr(self, "_prev_ball_text", None) == text:
            return
        self._prev_ball_text = text
        label.config(text=text)

    # ---- Latch clears: Clear E-STOP / Reset fault -----------------------------

    def _build_latch_row(self, parent: tk.Frame) -> None:
        """Header row shared by every tab — both latches belong to whichever
        controller is running, so neither button lives in a controller panel.
        Pure logic (reason parsing, the two-call flow, reply lines) is in
        demo_gui.latch_clear; this is only the Tk/rclpy wiring."""
        row = tk.Frame(parent, bg="#1e1e2e")
        row.pack(fill="x", padx=8, pady=(0, 2))
        ttk.Button(row, text="Clear E-STOP", command=self._on_clear_estop).pack(side="left")
        ttk.Button(row, text="Reset fault", command=self._on_reset_fault).pack(
            side="left", padx=(4, 0)
        )
        self._latch_reply_label = tk.Label(
            row,
            text="",
            bg="#1e1e2e",
            fg="#a6adc8",
            font=("Courier New", 8),
            justify="left",
            anchor="w",
            wraplength=900,
        )
        self._latch_reply_label.pack(side="left", fill="x", expand=True, padx=(8, 0))

    def _show_latch_reply(self, summary: ReplySummary | None) -> None:
        """Tk thread only."""
        if summary is None:
            return
        self._latch_reply_label.config(
            text=summary.text, fg="#f38ba8" if summary.alarm else "#a6e3a1"
        )

    def _on_clear_estop(self) -> None:
        """Step 1: an empty ack. It cannot clear anything — the refusal is what
        names the latched reason (ClearEstop.srv)."""
        if not self._clear_estop_client.service_is_ready():
            self._show_latch_reply(
                ReplySummary(f"{CLEAR_ESTOP_SERVICE} not available — nothing sent", True)
            )
            return
        generation = self._estop_clear.begin(time.monotonic())
        if generation is None:
            # A call or a confirmation is already pending. Said, not swallowed:
            # a press that does nothing visible gets pressed again.
            self._latch_reply_label.config(text="clear_estop: already in progress — wait for it")
            return
        self._latch_reply_label.config(text="clear_estop: reading the latched reason…")
        req = ClearEstop.Request()
        req.reason_ack = ""
        future = self._clear_estop_client.call_async(req)
        future.add_done_callback(
            lambda fut: self.root.after(0, self._on_clear_estop_query_done, generation, fut)
        )

    def _on_clear_estop_query_done(self, generation: int, fut) -> None:
        """Tk thread. Step 2: show the reason, and send the echo only if the
        operator confirms it."""
        try:
            resp = fut.result()
        except Exception as exc:  # noqa: BLE001 - surfaced in the header
            self._show_latch_reply(self._estop_clear.on_call_failed(generation, str(exc)))
            return
        summary = self._estop_clear.on_query_reply(generation, resp.ok, resp.message)
        if summary is not None or not self._estop_clear.awaiting_confirm(generation):
            self._show_latch_reply(summary)
            return
        try:
            confirmed = messagebox.askyesno(
                "Clear E-STOP",
                "The global E-STOP is latched with reason:\n\n"
                f"    {self._estop_clear.reason}\n\n"
                "Clear it? This does not clear a controller fault and does not re-arm "
                "anything.",
            )
        except Exception:  # noqa: BLE001 - e.g. a TclError while the window closes
            # The flow must not stay AWAITING_CONFIRM: that would refuse every
            # later press until the GUI restarts.
            confirmed = False
        if not confirmed:
            self._estop_clear.cancel()
            self._latch_reply_label.config(text="clear_estop: cancelled — nothing cleared")
            return
        ack = self._estop_clear.confirm(time.monotonic())
        if ack is None:
            return
        req = ClearEstop.Request()
        req.reason_ack = ack
        future = self._clear_estop_client.call_async(req)
        future.add_done_callback(
            lambda f: self.root.after(0, self._on_clear_estop_done, generation, f)
        )

    def _on_clear_estop_done(self, generation: int, fut) -> None:
        """Tk thread."""
        try:
            resp = fut.result()
        except Exception as exc:  # noqa: BLE001 - surfaced in the header
            self._show_latch_reply(self._estop_clear.on_call_failed(generation, str(exc)))
            return
        self._show_latch_reply(self._estop_clear.on_clear_reply(generation, resp.ok, resp.message))

    def _on_reset_fault(self) -> None:
        """Reset the ACTIVE controller's fault latch. The name sent is the
        controller's Name() from the catalog; a stale one is refused by the CM,
        never applied to another controller."""
        if not self._reset_fault_client.service_is_ready():
            self._show_latch_reply(
                ReplySummary(f"{RESET_FAULT_SERVICE} not available — nothing sent", True)
            )
            return
        name = reset_fault_target(self._catalog.latest(), self._active_ctrl)
        if name is None:
            self._show_latch_reply(
                ReplySummary(
                    "reset_fault: active controller not known yet "
                    "(/rtc_cm/list_controllers) — nothing sent",
                    True,
                )
            )
            return
        # One call at a time: each one occupies the CM's non-RT service group
        # for up to a few control periods, and replies to repeated presses
        # would overwrite each other in the one header label. A call with no
        # reply after RESET_FAULT_LOST_S is presumed lost and stops blocking.
        now = time.monotonic()
        if self._reset_fault_sent_at is not None and now - self._reset_fault_sent_at < (
            RESET_FAULT_LOST_S
        ):
            self._latch_reply_label.config(text="reset_fault: already in progress — wait for it")
            return
        self._reset_fault_sent_at = now
        req = ResetFault.Request()
        req.controller_name = name
        self._latch_reply_label.config(text=f"reset_fault: resetting '{name}'…")
        future = self._reset_fault_client.call_async(req)

        def _on_done(fut):
            # rclpy executor thread — marshal onto Tk.
            try:
                resp = fut.result()
            except Exception as exc:  # noqa: BLE001 - surfaced in the header
                summary = ReplySummary(f"reset_fault: call failed — {exc}", True)
            else:
                summary = summarize_reply(RESET_FAULT_SERVICE, resp.ok, resp.message)
            self.root.after(0, self._on_reset_fault_done, summary)

        future.add_done_callback(_on_done)

    def _on_reset_fault_done(self, summary: ReplySummary) -> None:
        """Tk thread."""
        self._reset_fault_sent_at = None
        self._show_latch_reply(summary)

    # ---- Hand step panel ------------------------------------------------------

    def _catching_state_cb(self, msg: CatchingState) -> None:
        """CatchingState handler — published by demo_catching_controller.

        Executor thread: this writes plain python attributes and never touches
        Tk, like every other subscription callback in this file. The 200 ms
        refresh is what paints.

        EVERY TICK IS A BODY (PROC-7), including the E-STOP and stale-input
        ones, so this callback does not filter: a tick that computed nothing
        still says which tick it was, and that is what tells a late publisher
        apart from a controller that repeated itself.
        """
        self._catching.update(msg, time.monotonic())

    def _query_catching_segment_mode(self) -> None:
        """Read the controller's read-only `planner.segment.mode`. Tk thread.

        Driven by the periodic refresh, not by `_refresh_catching_panel` (the
        buttons call that too). Non-blocking for the same reason as the grasp
        mode query: not-ready services must never freeze the window, so
        readiness is polled at the throttled rate and a miss just retries. A
        parked controller answers with an empty value, which is not cached.
        """
        now_s = time.monotonic()
        if not segment_mode_query_due(
            self._catching, now_s, self._segment_mode_last_query_s, self._segment_mode_in_flight
        ):
            return
        self._segment_mode_last_query_s = now_s
        client = self._get_param_client(CATCHING_CONFIG_KEY)
        if not client.services_are_ready():
            return
        self._segment_mode_in_flight = True
        future = client.get_parameters([CATCHING_SEGMENT_MODE_PARAM])

        def _on_done(fut):
            # Executor thread: extract only, never touch GUI/status state here.
            value = None
            try:
                resp = fut.result()
                if resp.values:
                    value = resp.values[0].string_value or None
            except Exception as exc:  # noqa: BLE001 — any failure = not read
                self.get_logger().debug(f"{CATCHING_SEGMENT_MODE_PARAM} query failed: {exc}")
            self.root.after(0, self._apply_catching_segment_mode, value)

        future.add_done_callback(_on_done)

    def _apply_catching_segment_mode(self, value) -> None:
        """Cache the segment mode the controller reported. Tk thread only.

        An empty or missing value (parameter undeclared: parked / unconfigured)
        is not cached, so the throttle in `segment_mode_query_due` retries.
        """
        self._segment_mode_in_flight = False
        if not isinstance(value, str) or not value:
            return
        self._catching.segment_mode = value
        self.get_logger().info(f"/{CATCHING_CONFIG_KEY} {CATCHING_SEGMENT_MODE_PARAM}={value}")
        self._refresh_catching_panel()

    def _query_catching_search_mode(self) -> None:
        """Read the controller's read-only `planner.search.mode`. Tk thread.

        The segment-mode read's twin (own throttle, own cache): a controller
        built before the key existed answers with an empty value, which is not
        cached, so the line stays `unknown` rather than guessing grid.
        """
        now_s = time.monotonic()
        if not search_mode_query_due(
            self._catching, now_s, self._search_mode_last_query_s, self._search_mode_in_flight
        ):
            return
        self._search_mode_last_query_s = now_s
        client = self._get_param_client(CATCHING_CONFIG_KEY)
        if not client.services_are_ready():
            return
        self._search_mode_in_flight = True
        future = client.get_parameters([CATCHING_SEARCH_MODE_PARAM])

        def _on_done(fut):
            # Executor thread: extract only, never touch GUI/status state here.
            value = None
            try:
                resp = fut.result()
                if resp.values:
                    value = resp.values[0].string_value or None
            except Exception as exc:  # noqa: BLE001 — any failure = not read
                self.get_logger().debug(f"{CATCHING_SEARCH_MODE_PARAM} query failed: {exc}")
            self.root.after(0, self._apply_catching_search_mode, value)

        future.add_done_callback(_on_done)

    def _apply_catching_search_mode(self, value) -> None:
        """Cache the search mode the controller reported. Tk thread only."""
        self._search_mode_in_flight = False
        if not isinstance(value, str) or not value:
            return
        self._catching.search_mode = value
        self.get_logger().info(f"/{CATCHING_CONFIG_KEY} {CATCHING_SEARCH_MODE_PARAM}={value}")
        self._refresh_catching_panel()

    def _query_catching_budget(self, kind: str) -> None:
        """Read the budget parameters of the selected `kind` (segment | search). Tk thread.

        Same mechanism as the mode reads: asked only once the mode is known, only
        for the parameters that mode declares (the others are "not set"), and a
        failed or partial read is not cached so the throttle retries.
        """
        status = self._catching
        throttle = self._budget_throttle[kind]
        due = segment_budget_query_due if kind == "segment" else search_budget_query_due
        if not due(status, time.monotonic(), throttle[0], throttle[1]):
            return
        mode = status.segment_mode if kind == "segment" else status.search_mode
        names = budget_param_names(kind, mode)
        throttle[0] = time.monotonic()
        client = self._get_param_client(CATCHING_CONFIG_KEY)
        if not client.services_are_ready():
            return
        throttle[1] = True
        future = client.get_parameters(list(names))

        def _on_done(fut):
            # Executor thread: extract only, never touch GUI/status state here.
            values = None
            try:
                resp = fut.result()
                got = []
                for v in resp.values:
                    # ParameterType: 2 = integer, 3 = double; anything else = not set.
                    if v.type == 3:
                        got.append(float(v.double_value))
                    elif v.type == 2:
                        got.append(float(v.integer_value))
                if len(got) == len(names):
                    values = tuple(got)
            except Exception as exc:  # noqa: BLE001 — any failure = not read
                self.get_logger().debug(f"{kind} budget query failed: {exc}")
            self.root.after(0, self._apply_catching_budget, kind, mode, values)

        future.add_done_callback(_on_done)

    def _apply_catching_budget(self, kind: str, mode, values) -> None:
        """Cache the budgets read for `mode`. Tk thread only.

        Dropped when the cached mode has changed since the request went out
        (a relaunch in between): the values belong to the previous controller.
        """
        self._budget_throttle[kind][1] = False
        current = self._catching.segment_mode if kind == "segment" else self._catching.search_mode
        if values is None or current != mode:
            return
        if kind == "segment":
            self._catching.segment_budget = values
        else:
            self._catching.search_budget = values
        self._refresh_catching_panel()

    def _build_catching_panel(self, parent: tk.Frame) -> None:
        """Supervisor mode, input lane, tracking error, CLIK state, arm/disarm.

        THE TWO ARMING BUTTONS ARE NOT A TOGGLE. `catching.enable` is lowered by
        the RT tick itself on E-STOP and on a latched fault, so the
        operator's request and the controller's answer can differ — and a single
        toggle would have to pick one of them to display. Two explicit buttons
        plus a line that shows both keeps the disagreement visible, which is the
        state worth noticing.
        """
        frame = ttk.LabelFrame(parent, text="Catching", padding=4)
        frame.pack(fill="x", padx=8, pady=(2, 2))

        btn_row = tk.Frame(frame, bg="#1e1e2e")
        btn_row.pack(fill="x")
        ttk.Button(btn_row, text="Arm", command=lambda: self._set_catching_enable(True)).pack(
            side="left", padx=4
        )
        ttk.Button(btn_row, text="Disarm", command=lambda: self._set_catching_enable(False)).pack(
            side="left", padx=4
        )

        self._catching_label = tk.Label(
            frame,
            text="\n".join(self._catching.lines(time.monotonic())),
            bg="#1e1e2e",
            fg="#a6adc8",
            font=("Courier New", 8),
            justify="left",
            anchor="w",
        )
        self._catching_label.pack(fill="x", padx=4, pady=(4, 0))

    def _set_catching_enable(self, value: bool) -> None:
        """Ask the catching controller to arm or disarm.

        A successful set is NOT proof the controller armed — the tick owns the
        latch and lowers it on E-STOP or a fault. So the request is recorded as
        pending and the panel keeps showing the OBSERVED latch from the state
        topic until the two agree, rather than painting what was asked for.
        """
        client = self._get_param_client(CATCHING_CONFIG_KEY)
        if not client.services_are_ready():
            self._catching.last_error = (
                f"/{CATCHING_CONFIG_KEY} parameter services unavailable — is the "
                "catching controller configured on this profile?"
            )
            self._refresh_catching_panel()
            return

        self._catching.note_request(value)
        self._refresh_catching_panel()
        future = client.set_parameters_atomically(
            [Parameter(name=CATCHING_ENABLE_PARAM, type_=Parameter.Type.BOOL, value=value)]
        )

        def _on_done(fut):
            # rclpy executor thread — marshal onto Tk, like the hand-step load.
            try:
                resp = fut.result()
            except Exception as exc:  # noqa: BLE001 - surfaced in the panel
                self.root.after(0, self._catching_request_failed, f"set failed: {exc}")
                return
            result = resp.result
            if not result.successful:
                # The controller's own reason, verbatim: inventing a friendlier
                # sentence here would decouple the panel from the gate it is
                # reporting on.
                self.root.after(0, self._catching_request_failed, str(result.reason))

        future.add_done_callback(_on_done)

    def _catching_request_failed(self, message: str) -> None:
        """Tk thread only — see ``_set_catching_enable``."""
        self._catching.request_pending = False
        self._catching.last_error = message
        self._refresh_catching_panel()

    def _refresh_catching_panel(self) -> None:
        label = getattr(self, "_catching_label", None)
        if label is None:
            return
        text = "\n".join(self._catching.lines(time.monotonic()))
        alarm = self._catching.alarm()
        if getattr(self, "_prev_catching_text", None) == text and (
            getattr(self, "_prev_catching_alarm", None) == alarm
        ):
            return
        self._prev_catching_text = text
        self._prev_catching_alarm = alarm
        label.config(text=text, fg="#f38ba8" if alarm else "#a6adc8")

    def _build_hand_step_panel(self, parent: tk.Frame) -> None:
        """Preshape/closed step buttons for the catching controller.

        The poses are NOT entered here and not read from YAML: "Load profile"
        asks the catching controller for the read-only parameters it mirrored
        from the config it actually loaded. A pose typed into this panel could
        differ from the one the run used, and the screenshot taken to confirm
        the posture would then confirm the wrong thing.
        """
        frame = ttk.LabelFrame(parent, text="Hand Step (catching, sim)", padding=4)
        frame.pack(fill="x", padx=8, pady=(2, 2))

        btn_row = tk.Frame(frame, bg="#1e1e2e")
        btn_row.pack(fill="x")
        ttk.Button(btn_row, text="Load profile", command=self._load_hand_step_profile).pack(
            side="left", padx=4
        )
        for label, pose in (
            ("Step -> open", StepPose.OPEN),
            ("Step -> preshape", StepPose.PRESHAPE),
            ("Step -> closed", StepPose.CLOSED),
        ):
            ttk.Button(
                btn_row,
                text=label,
                command=self._unless_sequence(lambda p=pose: self._send_hand_step(p), "Hand step"),
            ).pack(side="left", padx=4)

        self._hand_step_label = tk.Label(
            frame,
            text="\n".join(self._hand_step.lines()),
            bg="#1e1e2e",
            fg="#a6adc8",
            font=("Courier New", 8),
            justify="left",
            anchor="w",
        )
        self._hand_step_label.pack(fill="x", padx=4, pady=(4, 0))

    def _load_hand_step_profile(self) -> None:
        client = self._get_param_client(CATCHING_CONFIG_KEY)
        if not client.services_are_ready():
            self._hand_step.last_error = (
                f"/{CATCHING_CONFIG_KEY} parameter services unavailable — the catching "
                "controller is sim-only and is skipped where no YAML ships"
            )
            self._refresh_hand_step_panel()
            return

        future = client.get_parameters(list(PROFILE_PARAMETERS))

        def _on_done(fut):
            # rclpy executor thread. Parse here, but marshal the panel mutation
            # and the paint onto the Tk thread with root.after(0, ...) like every
            # other done-callback in this file: Tk is not thread-safe, and the
            # 200 ms _schedule_refresh is touching the same object from the Tk
            # thread. Painting from here loses repaints at best (the two threads
            # race the _prev_hand_step_text dirty-check) and corrupts Tcl state
            # at worst — and the exception would be swallowed by the executor
            # task, so it would surface as a panel that silently stops updating.
            try:
                resp = fut.result()
            except Exception as exc:  # noqa: BLE001 - surfaced in the panel
                self.root.after(0, self._hand_step_load_failed, f"get_parameters failed: {exc}")
                return
            values = {}
            for name, value in zip(PROFILE_PARAMETERS, resp.values, strict=False):
                values[name] = parameter_value_to_python(value)
            self.root.after(0, self._apply_hand_step_profile, values)

        future.add_done_callback(_on_done)

    def _hand_step_load_failed(self, message: str) -> None:
        """Tk thread only — see ``_load_hand_step_profile``."""
        self._hand_step.last_error = message
        self._refresh_hand_step_panel()

    def _apply_hand_step_profile(self, values: dict) -> None:
        """Tk thread only — see ``_load_hand_step_profile``."""
        self._hand_step.load(values, list(self._shape.hand_motor_names))
        self._refresh_hand_step_panel()

    def _send_hand_step(self, pose: StepPose) -> None:
        try:
            target = self._hand_step.step_target(pose)
        except ValueError as exc:
            self._hand_step.last_error = str(exc)
            self._refresh_hand_step_panel()
            return
        if self.hand_cmd_pub is None:
            self._hand_step.last_error = "hand_cmd_pub not bound — no active controller"
            self._refresh_hand_step_panel()
            return
        # The profile and the hand_step gate are read from the catching
        # controller unconditionally, but hand_cmd_pub is bound to whichever
        # controller is ACTIVE. Without this check a step issued while
        # demo_joint_controller is active goes to ITS joint_goal, which
        # interpolates the hand through a quintic trajectory — the panel reports
        # success, rho rises (it is fed from the controller-agnostic joint
        # states), and the closing edge measured is the controller's, not the
        # hand's. That is the exact confusion this controller exists to prevent,
        # and it fails silently, so refuse instead of publishing.
        #
        # Keyed on _owned_topics_ns, not _active_ctrl: _active_ctrl changes
        # before the rewire runs, so it can name a controller the publisher is
        # not bound to yet.
        with self._owned_topics_lock:
            bound_ns = self._owned_topics_ns
        if bound_ns != "/" + CATCHING_CONFIG_KEY:
            self._hand_step.last_error = (
                f"step refused: the hand publisher is bound to '{bound_ns or 'nothing'}', not "
                f"/{CATCHING_CONFIG_KEY}. A step sent there is SHAPED, not a step — switch to "
                f"{CATCHING_CONFIG_KEY} first"
            )
            self._refresh_hand_step_panel()
            return
        msg = RobotTarget()
        msg.goal_type = "joint"
        msg.joint_names = list(self._shape.hand_motor_names)
        msg.joint_target = [float(v) for v in target]
        if reason := self._publish_hand(msg, "Hand step"):
            self._hand_step.last_error = f"step refused: {reason}"
        self._refresh_hand_step_panel()

    def _refresh_hand_step_panel(self) -> None:
        label = getattr(self, "_hand_step_label", None)
        if label is None:
            return
        self._hand_step.update_rho(list(self.current_hand_positions))
        text = "\n".join(self._hand_step.lines())
        if getattr(self, "_prev_hand_step_text", None) == text:
            return
        self._prev_hand_step_text = text
        label.config(text=text)

    def _build_pull_panel(self, parent: tk.Frame, mono_font) -> None:
        """Build the Pull Force Estimate panel.

        Split out of ``_build_grasp_tab`` so the panel can be built and driven
        in isolation: the widget keys have to match the ones ``build_render``
        emits, and that contract is only exercised at render time.
        """
        # ── Pull Force Estimate (#167 · #234 PR-C) ─────────────────────
        # Fed by the `pull` block of GraspState/WbcState (the same embedded
        # PullEstimate in both; see _store_pull_fields) and rendered from one
        # immutable snapshot by _refresh_pull_panel.
        #
        # The two value groups below are not cosmetic. "Pull vector" is gated on
        # `valid` (pull-vector validity); "Contacts" is gated on freshness only,
        # because the estimator evaluates the slip diagnostics outside that gate
        # — a required-role dropout still has tips that can slip (#234 P-3/P-7).
        pull_frame = ttk.LabelFrame(parent, text="Pull Force Estimate", padding=4)
        pull_frame.pack(fill="x", padx=8, pady=(2, 2))

        pull_row = tk.Frame(pull_frame, bg="#1e1e2e")
        pull_row.pack(fill="x")

        self._pull_slip_label = tk.Label(
            pull_row,
            text="  UNAVAILABLE  ",
            bg="#45475a",
            fg="#a6adc8",
            font=("Segoe UI", 11, "bold"),
            padx=8,
            pady=4,
        )
        self._pull_slip_label.pack(side="left", padx=(4, 8))

        # Why the badge reads what it reads (invalid_reason / age / E-STOP).
        self._pull_badge_detail = tk.Label(
            pull_row,
            text="no estimate received",
            bg="#1e1e2e",
            fg="#a6adc8",
            font=("Segoe UI", 8, "italic"),
            anchor="w",
        )
        self._pull_badge_detail.pack(side="left", padx=(0, 8))

        pull_body = tk.Frame(pull_frame, bg="#1e1e2e")
        pull_body.pack(fill="x")

        # (group heading, [(caption, field key), ...]) — two caption/value
        # pairs per grid row. The keys are the ones `build_render` emits; the
        # panel and the render agree on that vocabulary and nothing else, so a
        # new field is one entry here plus one in pull.py.
        pull_groups = [
            (
                "Pull vector (valid-gated)",
                [
                    ("Valid:", "valid"),
                    ("Magnitude:", "magnitude"),
                    ("Directional:", "directional"),
                    ("Leakage:", "leakage"),
                    ("Force:", "force"),
                    ("In-plane:", "inplane"),
                    ("Basis:", "basis"),
                    ("Basis x̂:", "basis_x"),
                ],
            ),
            (
                "Contacts (partial-contact diagnostics)",
                [
                    ("Friction Util:", "friction_util"),
                    ("Contact set:", "contact_set"),
                    ("Touch set:", "touch_set"),
                    ("Saturated:", "saturated"),
                    ("Baseline:", "baseline"),
                    ("Plane n̂:", "plane_normal"),
                ],
            ),
            (
                "Source",
                [
                    ("Publisher · age:", "source"),
                    ("Frame:", "frame"),
                ],
            ),
        ]
        for heading, items in pull_groups:
            tk.Label(
                pull_body,
                text=heading,
                bg="#1e1e2e",
                fg="#7f849c",
                font=("Segoe UI", 8, "bold"),
                anchor="w",
            ).pack(fill="x", padx=(6, 0), pady=(3, 0))
            grid = tk.Frame(pull_body, bg="#1e1e2e")
            grid.pack(fill="x")
            for i, (caption, key) in enumerate(items):
                tk.Label(
                    grid,
                    text=caption,
                    bg="#1e1e2e",
                    fg="#cdd6f4",
                    font=("Segoe UI", 8),
                    anchor="e",
                ).grid(row=i // 2, column=(i % 2) * 2, padx=(8, 2), pady=1, sticky="e")
                lbl = tk.Label(
                    grid,
                    text=PLACEHOLDER,
                    bg="#313244",
                    fg=VALUE_FG,
                    font=mono_font,
                    width=18,
                    anchor="center",
                )
                lbl.grid(row=i // 2, column=(i % 2) * 2 + 1, padx=(0, 8), pady=1)
                self._pull_labels[key] = lbl

    def _build_grasp_tab(self, parent: tk.Frame):
        hdr_font = tkfont.Font(family="Segoe UI", size=9, weight="bold")
        mono_font = ("Courier New", 9, "bold")

        # ── Grasp State Monitor ─────────────────────────────────────────
        state_frame = ttk.LabelFrame(parent, text="Grasp State", padding=4)
        state_frame.pack(fill="x", padx=8, pady=(4, 2))

        # Top row: big indicator + aggregate values
        top_row = tk.Frame(state_frame, bg="#1e1e2e")
        top_row.pack(fill="x", pady=(0, 4))

        self._grasp_detected_label = tk.Label(
            top_row,
            text="  NO GRASP  ",
            bg="#585b70",
            fg="#cdd6f4",
            font=("Segoe UI", 11, "bold"),
            padx=8,
            pady=4,
        )
        self._grasp_detected_label.pack(side="left", padx=(4, 12))

        agg_frame = tk.Frame(top_row, bg="#1e1e2e")
        agg_frame.pack(side="left", fill="x")

        agg_items = [
            ("Active Contacts:", "_grasp_active_label", "0"),
            ("Max Force:", "_grasp_maxforce_label", "0.00 N"),
            ("Threshold:", "_grasp_threshold_label", "1.00 N"),
            ("Min Fingers:", "_grasp_minfinger_label", "2"),
        ]
        for i, (text, attr, default) in enumerate(agg_items):
            tk.Label(
                agg_frame, text=text, bg="#1e1e2e", fg="#cdd6f4", font=("Segoe UI", 8), anchor="e"
            ).grid(row=i // 2, column=(i % 2) * 2, padx=(8, 2), pady=1, sticky="e")
            lbl = tk.Label(
                agg_frame,
                text=default,
                bg="#313244",
                fg="#f9e2af",
                font=mono_font,
                width=10,
                anchor="center",
            )
            lbl.grid(row=i // 2, column=(i % 2) * 2 + 1, padx=(0, 8), pady=1)
            setattr(self, attr, lbl)

        # Top row, third column: Grasp Detection params, alongside the
        # aggregate values they gate (Active Contacts / Threshold / Min
        # Fingers are the *applied* side of exactly these entries).
        #
        # Swapped per active controller by `_show_gains_panel`. The actual
        # per-controller widgets (contact_thresh / force_thresh /
        # min_fingertips) live inside `self._gains_grasp_inner`; the flat
        # GAIN_DEFS wire order is still honoured because widgets are appended
        # to `self._gain_entries` during `_prebuild_gains_panels`.
        #
        # Plain Frame, not a titled LabelFrame: the per-controller panel inside
        # already draws a "Grasp Detection" group box, and two nested boxes with
        # the same caption read as a rendering bug.
        self._gains_grasp_inner = tk.Frame(top_row, bg="#1e1e2e")
        self._gains_grasp_inner.pack(side="left", fill="y", padx=(12, 4))

        # Per-fingertip table
        ttk.Separator(state_frame, orient="horizontal").pack(fill="x", pady=2)

        ft_frame = tk.Frame(state_frame, bg="#1e1e2e")
        ft_frame.pack(fill="x", padx=4)

        # Header row
        for c, txt in enumerate(["Finger", "Force (N)", "Contact", "Valid"]):
            tk.Label(
                ft_frame,
                text=txt,
                bg="#1e1e2e",
                fg="#89b4fa",
                font=hdr_font,
                width=10,
                anchor="center",
            ).grid(row=0, column=c, padx=2, pady=(0, 2))

        self._ft_force_labels: list[tk.Label] = []
        self._ft_contact_labels: list[tk.Label] = []
        self._ft_valid_labels: list[tk.Label] = []

        for i, name in enumerate(FINGERTIP_NAMES):
            tk.Label(
                ft_frame,
                text=name,
                bg="#1e1e2e",
                fg="#f9e2af",
                font=hdr_font,
                width=10,
                anchor="center",
            ).grid(row=i + 1, column=0, padx=2, pady=1)

            fl = tk.Label(
                ft_frame,
                text="0.00 N",
                bg="#313244",
                fg="#cdd6f4",
                font=mono_font,
                width=10,
                anchor="center",
            )
            fl.grid(row=i + 1, column=1, padx=2, pady=1)
            self._ft_force_labels.append(fl)

            cl = tk.Label(
                ft_frame,
                text="0.00",
                bg="#585b70",
                fg="#cdd6f4",
                font=mono_font,
                width=10,
                anchor="center",
            )
            cl.grid(row=i + 1, column=2, padx=2, pady=1)
            self._ft_contact_labels.append(cl)

            vl = tk.Label(
                ft_frame,
                text="--",
                bg="#1e1e2e",
                fg="#f38ba8",
                font=mono_font,
                width=10,
                anchor="center",
            )
            vl.grid(row=i + 1, column=3, padx=2, pady=1)
            self._ft_valid_labels.append(vl)

        # ── Pull Force Estimate │ Force-PI Grasp Controller ─────────────
        # One row, two columns. Both panels build into their own column
        # frame and keep packing internally, so `_build_pull_panel` stays
        # parent-agnostic (it is built standalone by the panel tests).
        panel_row = tk.Frame(parent, bg="#1e1e2e")
        panel_row.pack(fill="x")
        panel_row.columnconfigure(0, weight=1)
        panel_row.columnconfigure(1, weight=1)

        # Col 0: Pull Force Estimate (#167 · #234 PR-C)
        pull_col = tk.Frame(panel_row, bg="#1e1e2e")
        pull_col.grid(row=0, column=0, sticky="nsew")
        self._build_pull_panel(pull_col, mono_font)

        # Col 1: Force-PI Grasp Controller
        fp_col = tk.Frame(panel_row, bg="#1e1e2e")
        fp_col.grid(row=0, column=1, sticky="nsew")
        fp_frame = ttk.LabelFrame(fp_col, text="Force-PI Grasp Controller", padding=4)
        fp_frame.pack(fill="both", expand=True, padx=8, pady=(2, 2))
        # Wrap width for the two full-sentence readouts at the bottom of this
        # panel, sized to the half-tab column they now live in.
        fp_wrap_px = 480

        # Phase + target force row
        fp_top = tk.Frame(fp_frame, bg="#1e1e2e")
        fp_top.pack(fill="x", pady=(0, 4))

        tk.Label(fp_top, text="Phase:", bg="#1e1e2e", fg="#cdd6f4", font=("Segoe UI", 8)).pack(
            side="left", padx=(4, 2)
        )
        self._fp_phase_label = tk.Label(
            fp_top,
            text="  IDLE  ",
            bg="#585b70",
            fg="#cdd6f4",
            font=("Segoe UI", 10, "bold"),
            padx=6,
            pady=2,
        )
        self._fp_phase_label.pack(side="left", padx=(0, 12))

        tk.Label(fp_top, text="Target:", bg="#1e1e2e", fg="#cdd6f4", font=("Segoe UI", 8)).pack(
            side="left", padx=(0, 2)
        )
        self._fp_target_force_display = tk.Label(
            fp_top,
            text="0.00 N",
            bg="#313244",
            fg="#f9e2af",
            font=mono_font,
            width=8,
            anchor="center",
        )
        self._fp_target_force_display.pack(side="left", padx=(0, 4))

        # Per-finger table (3 fingers)
        ttk.Separator(fp_frame, orient="horizontal").pack(fill="x", pady=2)
        fp_tbl = tk.Frame(fp_frame, bg="#1e1e2e")
        fp_tbl.pack(fill="x", padx=4)

        for c, txt in enumerate(["Finger", "s", "Filtered F", "F Error", "F Desired", "K est"]):
            tk.Label(
                fp_tbl,
                text=txt,
                bg="#1e1e2e",
                fg="#89b4fa",
                font=hdr_font,
                width=10,
                anchor="center",
            ).grid(row=0, column=c, padx=2, pady=(0, 2))

        self._fp_s_labels: list[tk.Label] = []
        self._fp_filt_labels: list[tk.Label] = []
        self._fp_err_labels: list[tk.Label] = []
        self._fp_desired_labels: list[tk.Label] = []
        self._fp_k_est_labels: list[tk.Label] = []

        for i, name in enumerate(FORCE_PI_FINGER_NAMES):
            tk.Label(
                fp_tbl,
                text=name,
                bg="#1e1e2e",
                fg="#f9e2af",
                font=hdr_font,
                width=10,
                anchor="center",
            ).grid(row=i + 1, column=0, padx=2, pady=1)

            sl = tk.Label(
                fp_tbl,
                text="0.000",
                bg="#313244",
                fg="#cdd6f4",
                font=mono_font,
                width=10,
                anchor="center",
            )
            sl.grid(row=i + 1, column=1, padx=2, pady=1)
            self._fp_s_labels.append(sl)

            fl = tk.Label(
                fp_tbl,
                text="0.00 N",
                bg="#313244",
                fg="#cdd6f4",
                font=mono_font,
                width=10,
                anchor="center",
            )
            fl.grid(row=i + 1, column=2, padx=2, pady=1)
            self._fp_filt_labels.append(fl)

            el = tk.Label(
                fp_tbl,
                text="+0.00 N",
                bg="#313244",
                fg="#a6e3a1",
                font=mono_font,
                width=10,
                anchor="center",
            )
            el.grid(row=i + 1, column=3, padx=2, pady=1)
            self._fp_err_labels.append(el)

            dl = tk.Label(
                fp_tbl,
                text="0.00 N",
                bg="#313244",
                fg="#cdd6f4",
                font=mono_font,
                width=10,
                anchor="center",
            )
            dl.grid(row=i + 1, column=4, padx=2, pady=1)
            self._fp_desired_labels.append(dl)

            kl = tk.Label(
                fp_tbl,
                text="0.000",
                bg="#313244",
                fg="#585b70",
                font=mono_font,
                width=10,
                anchor="center",
            )
            kl.grid(row=i + 1, column=5, padx=2, pady=1)
            self._fp_k_est_labels.append(kl)

        # Command row: Grasp/Release buttons + target force input
        ttk.Separator(fp_frame, orient="horizontal").pack(fill="x", pady=2)
        cmd_frame = tk.Frame(fp_frame, bg="#1e1e2e")
        cmd_frame.pack(fill="x", padx=4, pady=(2, 0))

        # Handles are kept so _apply_grasp_mode can disable both when the
        # selected controller's mode makes the srv a no-op.
        self._grasp_btn = ttk.Button(
            cmd_frame,
            text="▶ Grasp",
            style="Send.TButton",
            command=lambda: self._send_grasp_command(1),
        )
        self._grasp_btn.pack(side="left", padx=4)
        self._release_btn = ttk.Button(
            cmd_frame, text="■ Release", command=lambda: self._send_grasp_command(2)
        )
        self._release_btn.pack(side="left", padx=4)

        tk.Label(
            cmd_frame, text="Target Force:", bg="#1e1e2e", fg="#cdd6f4", font=("Segoe UI", 8)
        ).pack(side="left", padx=(16, 2))
        self._grasp_target_force_entry = ttk.Entry(cmd_frame, width=6, justify="center")
        self._grasp_target_force_entry.insert(0, "2.0")
        self._grasp_target_force_entry.pack(side="left", padx=2)
        tk.Label(cmd_frame, text="N", bg="#1e1e2e", fg="#cdd6f4", font=("Segoe UI", 8)).pack(
            side="left"
        )

        # Live mode readout, replacing the fixed "requires force_pi in YAML"
        # hint this used to carry. That hint was right about the rule and
        # useless about the run: the buttons only reach a GraspController while
        # the selected controller is running grasp_controller_type: "force_pi",
        # and until the controllers exposed that as a parameter the GUI could
        # not tell the operator which side of the rule they were on.
        # _apply_grasp_mode fills this in (and disables the buttons) per
        # selected controller. Its own row rather than a trailing item on the
        # command row: this panel is half-tab-wide, and the sentence it can
        # carry ("mode: unknown (parameter service unreachable)") is exactly
        # the case where a clipped readout would mislead.
        self._grasp_mode_var = tk.StringVar(value="mode: …")
        self._grasp_mode_label = tk.Label(
            fp_frame,
            textvariable=self._grasp_mode_var,
            bg="#1e1e2e",
            fg=GRASP_MODE_FG_UNKNOWN,
            font=("Segoe UI", 7, "italic"),
            anchor="w",
            justify="left",
            wraplength=fp_wrap_px,
        )
        self._grasp_mode_label.pack(fill="x", padx=8, pady=(2, 0))

        # Mode switch row. The mode is writable at runtime, but only while the
        # hand is quiet — the controller refuses the set otherwise and hands
        # back the reason, which lands verbatim in _grasp_mode_result_var. That
        # result gets its own label rather than sharing the readout above: the
        # catalog poll repaints the readout every 5 s and would wipe the one
        # sentence explaining why nothing happened.
        mode_frame = tk.Frame(fp_frame, bg="#1e1e2e")
        mode_frame.pack(fill="x", padx=4, pady=(2, 0))

        tk.Label(
            mode_frame, text="Grasp mode:", bg="#1e1e2e", fg="#cdd6f4", font=("Segoe UI", 8)
        ).pack(side="left", padx=(0, 2))
        self._grasp_mode_combo = ttk.Combobox(
            mode_frame, values=list(GRASP_MODES), width=12, state="readonly"
        )
        # Deliberately blank: seeded from the controller's live mode by
        # _apply_grasp_mode, so an empty box means "not read yet" instead of
        # asserting a mode the GUI has not seen.
        self._grasp_mode_combo.set(GRASP_MODE_UNKNOWN)
        self._grasp_mode_combo.pack(side="left", padx=2)
        self._grasp_mode_apply_btn = ttk.Button(
            mode_frame, text="Set Mode", command=self._send_grasp_mode
        )
        self._grasp_mode_apply_btn.pack(side="left", padx=4)

        # Same reasoning as the readout above — the refusal reason is a full
        # sentence, so it gets the panel width instead of the stub left over
        # beside the combobox.
        self._grasp_mode_result_var = tk.StringVar(value="")
        self._grasp_mode_result_label = tk.Label(
            fp_frame,
            textvariable=self._grasp_mode_result_var,
            bg="#1e1e2e",
            fg=GRASP_MODE_FG_UNKNOWN,
            font=("Segoe UI", 7),
            anchor="w",
            justify="left",
            wraplength=fp_wrap_px,
        )
        self._grasp_mode_result_label.pack(fill="x", padx=8, pady=(2, 0))

        # ── Sensor Calibration ─────────────────────────────────────────
        # Triggers recalibration of hand sensors via /<hand_group>/calibration/command.
        # Status updates arrive via /<hand_group>/calibration/status subscription
        # (hand_group derived from the --robot profile, see __init__).
        calib_frame = ttk.LabelFrame(parent, text="Sensor Calibration", padding=4)
        calib_frame.pack(fill="x", padx=8, pady=2)

        for entry in SENSOR_CALIBRATIONS:
            stype = entry["sensor_type"]
            row = tk.Frame(calib_frame, bg="#1e1e2e")
            row.pack(fill="x", pady=1)

            tk.Label(
                row,
                text=entry["label"],
                bg="#1e1e2e",
                fg="#cdd6f4",
                font=("Segoe UI", 9, "bold"),
                width=16,
                anchor="w",
            ).pack(side="left", padx=(2, 4))

            ttk.Button(
                row,
                text="Calibrate",
                style="Send.TButton",
                command=lambda s=stype: self._send_calibration(s, CalibrationCommand.ACTION_START),
            ).pack(side="left", padx=2)
            ttk.Button(
                row,
                text="Abort",
                command=lambda s=stype: self._send_calibration(s, CalibrationCommand.ACTION_ABORT),
            ).pack(side="left", padx=2)

            status_var = tk.StringVar(value="IDLE")
            status_lbl = tk.Label(
                row,
                textvariable=status_var,
                bg="#1e1e2e",
                fg="#9399b2",
                font=("Segoe UI", 9),
                width=22,
                anchor="w",
            )
            status_lbl.pack(side="left", padx=(8, 2))
            self._calib_status_vars[stype] = status_var
            self._calib_status_labels[stype] = status_lbl

            tk.Label(
                row, text=entry["hint"], bg="#1e1e2e", fg="#585b70", font=("Segoe UI", 7, "italic")
            ).pack(side="left", padx=(4, 0))

        # ── Hand Posture Presets ─────────────────────────────────────────
        # Packed with expand=False so the LabelFrame shrinks to its
        # natural content height (≈1/2 of the previous expand-to-fill
        # size). The reclaimed space stays at the bottom of the tab.
        preset_frame = ttk.LabelFrame(parent, text="Hand Posture Presets", padding=4)
        preset_frame.pack(fill="x", expand=False, padx=8, pady=(2, 4))

        # Preset Treeview — fixed to a 7-row height; the vertical
        # scrollbar on the right takes over once more presets exist.
        tree_frame = tk.Frame(preset_frame, bg="#1e1e2e")
        tree_frame.pack(fill="x", expand=False, padx=4, pady=(0, 4))

        columns = ("type", "controller", "grasp_time", "robot_target", "positions")
        self._preset_tree = ttk.Treeview(
            tree_frame, columns=columns, show="tree headings", height=7, selectmode="browse"
        )
        self._preset_tree.heading("#0", text="Name", anchor="w")
        self._preset_tree.heading("type", text="Type", anchor="center")
        self._preset_tree.heading("controller", text="Controller", anchor="center")
        self._preset_tree.heading("grasp_time", text="Time (s)", anchor="center")
        self._preset_tree.heading("robot_target", text="Robot Target", anchor="w")
        self._preset_tree.heading("positions", text="Hand (deg)", anchor="w")
        self._preset_tree.column("#0", width=100, minwidth=70)
        self._preset_tree.column("type", width=50, minwidth=40, anchor="center")
        self._preset_tree.column("controller", width=80, minwidth=60, anchor="center")
        self._preset_tree.column("grasp_time", width=55, minwidth=40, anchor="center")
        self._preset_tree.column("robot_target", width=220, minwidth=120)
        self._preset_tree.column("positions", width=280, minwidth=150)

        tree_scroll = ttk.Scrollbar(tree_frame, orient="vertical", command=self._preset_tree.yview)
        self._preset_tree.configure(yscrollcommand=tree_scroll.set)
        self._preset_tree.pack(side="left", fill="x", expand=True)
        tree_scroll.pack(side="right", fill="y")

        self._refresh_preset_tree()

        # Input row for new preset
        input_frame = tk.Frame(preset_frame, bg="#1e1e2e")
        input_frame.pack(fill="x", padx=4, pady=2)

        tk.Label(input_frame, text="Name:", bg="#1e1e2e", fg="#cdd6f4", font=("Segoe UI", 8)).pack(
            side="left", padx=(0, 2)
        )
        self._preset_name_entry = ttk.Entry(input_frame, width=14, justify="center")
        self._preset_name_entry.pack(side="left", padx=2)

        tk.Label(input_frame, text="Type:", bg="#1e1e2e", fg="#cdd6f4", font=("Segoe UI", 8)).pack(
            side="left", padx=(8, 2)
        )
        self._preset_type_var = tk.StringVar(value="open")
        self._preset_type_combo = ttk.Combobox(
            input_frame,
            textvariable=self._preset_type_var,
            values=["open", "close"],
            width=6,
            state="readonly",
        )
        self._preset_type_combo.pack(side="left", padx=2)

        tk.Label(
            input_frame, text="Grasp Time (s):", bg="#1e1e2e", fg="#cdd6f4", font=("Segoe UI", 8)
        ).pack(side="left", padx=(8, 2))
        self._preset_time_entry = ttk.Entry(input_frame, width=6, justify="center")
        self._preset_time_entry.insert(0, "1.0")
        self._preset_time_entry.pack(side="left", padx=2)

        # Robot inclusion row
        robot_input_frame = tk.Frame(preset_frame, bg="#1e1e2e")
        robot_input_frame.pack(fill="x", padx=4, pady=2)

        self._preset_include_robot_var = tk.BooleanVar(value=False)
        self._preset_include_robot_cb = ttk.Checkbutton(
            robot_input_frame,
            text="Include Robot",
            variable=self._preset_include_robot_var,
            command=self._on_preset_include_robot_toggle,
        )
        self._preset_include_robot_cb.pack(side="left", padx=(0, 8))

        tk.Label(
            robot_input_frame, text="Controller:", bg="#1e1e2e", fg="#cdd6f4", font=("Segoe UI", 8)
        ).pack(side="left", padx=(0, 2))
        self._preset_ctrl_var = tk.StringVar(
            value=(self._known_schema_keys[0] if self._known_schema_keys else "")
        )
        # ``values=`` is seeded from the GUI's known schema keys; refreshed
        # to match the live catalog by _refresh_controller_widgets.
        self._preset_ctrl_combo = ttk.Combobox(
            robot_input_frame,
            textvariable=self._preset_ctrl_var,
            values=list(self._known_schema_keys),
            width=22,
            state="disabled",
        )
        self._preset_ctrl_combo.pack(side="left", padx=2)
        self._preset_ctrl_combo.bind("<<ComboboxSelected>>", self._on_preset_ctrl_combo_change)

        tk.Label(
            robot_input_frame, text="Goal:", bg="#1e1e2e", fg="#cdd6f4", font=("Segoe UI", 8)
        ).pack(side="left", padx=(8, 2))
        self._preset_goal_type_var = tk.StringVar(value="joint")
        self._preset_goal_type_combo = ttk.Combobox(
            robot_input_frame,
            textvariable=self._preset_goal_type_var,
            values=["joint", "task"],
            width=6,
            state="disabled",
        )
        self._preset_goal_type_combo.pack(side="left", padx=2)

        # Action buttons
        action_frame = tk.Frame(preset_frame, bg="#1e1e2e")
        action_frame.pack(fill="x", padx=4, pady=(2, 0))

        ttk.Button(
            action_frame,
            text="Send Preset",
            style="Send.TButton",
            command=self._unless_sequence(self._send_preset, "Send Preset"),
        ).pack(side="left", padx=4)
        ttk.Button(
            action_frame,
            text="Save Current Pos",
            style="Preset.TButton",
            command=self._save_current_as_preset,
        ).pack(side="left", padx=4)
        ttk.Button(
            action_frame,
            text="Save Target Pos",
            style="Preset.TButton",
            command=self._save_target_as_preset,
        ).pack(side="left", padx=4)
        ttk.Button(action_frame, text="Delete", command=self._delete_preset).pack(
            side="left", padx=4
        )
        if self._profile.mirror_robot:
            ttk.Button(
                action_frame,
                text=f"Import Mirrored ({self._mirror_profile().side or self._profile.mirror_robot})",
                command=self._unless_sequence(self._import_mirrored_presets, "Import Mirrored"),
            ).pack(side="left", padx=4)

        toggle_frame = tk.Frame(preset_frame, bg="#1e1e2e")
        toggle_frame.pack(fill="x", padx=4, pady=(4, 0))
        toggle = self._toggle_settings["preset_toggle"]
        self._toggle_close_var = tk.StringVar(value=toggle["close_preset"])
        self._toggle_open_var = tk.StringVar(value=toggle["open_preset"])
        self._toggle_key_var = tk.StringVar(value=format_keysym(toggle["keysym"]))

        tk.Label(toggle_frame, text="Toggle Close:", bg="#1e1e2e", fg="#cdd6f4").pack(
            side="left", padx=(0, 2)
        )
        self._toggle_close_combo = ttk.Combobox(
            toggle_frame,
            textvariable=self._toggle_close_var,
            width=14,
            state="readonly",
        )
        self._toggle_close_combo.pack(side="left", padx=2)
        tk.Label(toggle_frame, text="Open:", bg="#1e1e2e", fg="#cdd6f4").pack(
            side="left", padx=(8, 2)
        )
        self._toggle_open_combo = ttk.Combobox(
            toggle_frame,
            textvariable=self._toggle_open_var,
            width=14,
            state="readonly",
        )
        self._toggle_open_combo.pack(side="left", padx=2)
        self._toggle_close_combo.bind("<<ComboboxSelected>>", self._on_toggle_mapping_changed)
        self._toggle_open_combo.bind("<<ComboboxSelected>>", self._on_toggle_mapping_changed)
        ttk.Button(toggle_frame, text="Set Key", command=self._capture_toggle_key).pack(
            side="left", padx=(8, 2)
        )
        tk.Label(
            toggle_frame,
            textvariable=self._toggle_key_var,
            bg="#1e1e2e",
            fg="#a6e3a1",
            font=("Segoe UI", 8, "bold"),
        ).pack(side="left", padx=2)
        self._toggle_warning_var = tk.StringVar(value="")
        tk.Label(
            toggle_frame,
            textvariable=self._toggle_warning_var,
            bg="#1e1e2e",
            fg="#f9e2af",
            font=("Segoe UI", 8),
        ).pack(side="left", padx=(8, 2))
        self._refresh_toggle_controls(save=False)

        # Preset file path display
        tk.Label(
            preset_frame,
            text="\n".join([f"Preset file: {self._preset_path}", *self._shipped_notes]),
            bg="#1e1e2e",
            fg="#585b70",
            font=("Segoe UI", 7, "italic"),
        ).pack(anchor="w", padx=4, pady=(4, 0))

    def _on_preset_include_robot_toggle(self):
        state = "readonly" if self._preset_include_robot_var.get() else "disabled"
        self._preset_ctrl_combo.configure(state=state)
        self._preset_goal_type_combo.configure(state=state)
        if self._preset_include_robot_var.get():
            # Sync with currently selected controller
            ctrl = self.selected_ctrl.get()
            self._preset_ctrl_var.set(ctrl)
            self._preset_goal_type_var.set("joint" if JOINT_SPACE.get(ctrl, True) else "task")

    def _on_preset_ctrl_combo_change(self, _event=None):
        ctrl = self._preset_ctrl_var.get()
        self._preset_goal_type_var.set("joint" if JOINT_SPACE.get(ctrl, True) else "task")

    def _refresh_preset_tree(self):
        for item in self._preset_tree.get_children():
            self._preset_tree.delete(item)
        for name, data in self._presets.items():
            pos_str = ", ".join(f"{v:.1f}" for v in data.get("positions_deg", []))
            ctrl = data.get("controller")
            ctrl_short = ctrl.replace("demo_", "").replace("_controller", "") if ctrl else "—"
            robot_tgt = data.get("robot_target")
            if robot_tgt and len(robot_tgt) == self._shape.arm_dof:
                goal = data.get("robot_goal_type", "joint")
                robot_str = f"[{goal}] " + ", ".join(f"{v:.2f}" for v in robot_tgt)
            else:
                robot_str = "—"
            self._preset_tree.insert(
                "",
                "end",
                iid=name,
                text=name,
                values=(
                    data.get("type", "open"),
                    ctrl_short,
                    f"{data.get('grasp_time', 1.0):.1f}",
                    robot_str,
                    pos_str,
                ),
            )
        if hasattr(self, "_toggle_close_combo"):
            self._refresh_toggle_controls()
        if hasattr(self, "_sequence_tree"):
            self._refresh_sequence_view()

    def _refresh_toggle_controls(self, save: bool = True):
        close_name, open_name = resolve_preset_pair(
            self._presets, self._toggle_close_var.get(), self._toggle_open_var.get()
        )
        self._toggle_close_var.set(close_name)
        self._toggle_open_var.set(open_name)
        names = list(self._presets)
        self._toggle_close_combo.configure(values=names)
        self._toggle_open_combo.configure(values=names)
        self._update_toggle_warning()
        if save:
            self._save_toggle_settings()

    def _save_toggle_settings(self):
        toggle = self._toggle_settings["preset_toggle"]
        toggle["close_preset"] = self._toggle_close_var.get()
        toggle["open_preset"] = self._toggle_open_var.get()
        try:
            save_toggle_settings(self._toggle_settings_path, self._toggle_settings)
        except OSError as exc:
            self.get_logger().error(f"Failed to save toggle settings: {exc}")

    def _on_toggle_mapping_changed(self, _event=None):
        self._preset_toggle.next_role = "close"
        self._update_toggle_warning()
        self._save_toggle_settings()

    def _update_toggle_warning(self):
        warning = toggle_mapping_warning(self._toggle_close_var.get(), self._toggle_open_var.get())
        self._toggle_warning_var.set(warning or "")

    def _capture_toggle_key(self):
        if self._toggle_capture_window is not None:
            self._toggle_capture_window.lift()
            return
        dialog = tk.Toplevel(self.root)
        self._toggle_capture_window = dialog
        dialog.title("Set Preset Toggle Key")
        dialog.transient(self.root)
        dialog.resizable(False, False)
        tk.Label(dialog, text="Press one key (Esc to cancel)", padx=24, pady=16).pack()

        def finish():
            with contextlib.suppress(tk.TclError):
                dialog.grab_release()
                dialog.destroy()
            self._toggle_capture_window = None

        def capture(event):
            if event.keysym == "Escape":
                finish()
                return "break"
            keysym = normalize_keysym(event.keysym)
            if keysym is None:
                return "break"
            self._toggle_settings["preset_toggle"]["keysym"] = keysym
            self._toggle_key_var.set(format_keysym(keysym))
            self._preset_toggle.rearm()
            self._save_toggle_settings()
            finish()
            return "break"

        dialog.bind("<KeyPress>", capture)
        dialog.protocol("WM_DELETE_WINDOW", finish)
        dialog.grab_set()
        dialog.focus_force()

    def _install_toggle_bindtag(self, widget):
        tags = widget.bindtags()
        if self._toggle_bindtag not in tags:
            widget.bindtags((self._toggle_bindtag, *tags))
        for child in widget.winfo_children():
            self._install_toggle_bindtag(child)

    def _toggle_event_matches(self, event) -> bool:
        configured = self._toggle_settings["preset_toggle"]["keysym"]
        return normalize_keysym(event.keysym) == configured

    def _on_toggle_key_press(self, event):
        if self._toggle_capture_window is not None or not self._toggle_event_matches(event):
            return None
        if is_text_input_widget(event.widget.winfo_class()):
            return None
        if self._toggle_rearm_after is not None:
            self.root.after_cancel(self._toggle_rearm_after)
            self._toggle_rearm_after = None
        role = self._preset_toggle.press()
        if role is not None and not self._toggle_in_flight:
            self._toggle_in_flight = True
            self._request_toggle_preset(role)
        return "break"

    def _toggle_press_unless_sequence(self, event):
        """The bound key-press handler: the toggle shortcut is swallowed while a
        posture sequence plays (its preset would be overwritten by the next
        step), everything else goes to ``_on_toggle_key_press``."""
        if (
            self._sequence_runner.running
            and self._toggle_capture_window is None
            and self._toggle_event_matches(event)
            and not is_text_input_widget(event.widget.winfo_class())
        ):
            # Key auto-repeat: say it once per run.
            if not self._sequence_toggle_warned:
                self._sequence_toggle_warned = True
                self.get_logger().warn(
                    "Preset toggle ignored — a posture sequence is playing (Stop it first)"
                )
            return "break"
        return self._on_toggle_key_press(event)

    def _on_toggle_key_release(self, event):
        if self._toggle_capture_window is not None or not self._toggle_event_matches(event):
            return None
        if is_text_input_widget(event.widget.winfo_class()):
            return None
        if self._toggle_rearm_after is not None:
            self.root.after_cancel(self._toggle_rearm_after)
        self._toggle_rearm_after = self.root.after(30, self._rearm_toggle_key)
        return "break"

    def _rearm_toggle_key(self):
        self._toggle_rearm_after = None
        self._preset_toggle.rearm()

    @_toggle_stage
    def _request_toggle_preset(self, role: str):
        if self.estop_active:
            self.get_logger().warn("Preset toggle withheld — E-STOP is active")
            self._toggle_complete(role)(False)
            return
        name = self._toggle_settings["preset_toggle"].get(f"{role}_preset", "")
        if not name or name not in self._presets:
            self.get_logger().warn(f"Preset toggle withheld — {role} preset is not configured")
            self._toggle_complete(role)(False)
            return
        self._preset_tree.selection_set(name)
        self._preset_tree.see(name)
        data = self._presets[name]
        ctrl_name = data.get("controller")
        if ctrl_name and ctrl_name in GAIN_DEFS:
            if self.selected_ctrl.get() != ctrl_name:
                self.selected_ctrl.set(ctrl_name)
                self._on_ctrl_radio_change()
            if self._active_ctrl != ctrl_name:
                self._on_switch_controller(
                    on_complete=lambda success: self._after_toggle_controller_switch(
                        role, name, ctrl_name, success
                    )
                )
                return
        elif not ctrl_name and self._active_ctrl and self.selected_ctrl.get() != self._active_ctrl:
            self.selected_ctrl.set(self._active_ctrl)
            self._on_ctrl_radio_change()
        target_ctrl = ctrl_name or self._active_ctrl
        if not target_ctrl or target_ctrl not in GAIN_DEFS:
            # Nothing to wait for: the atomic precondition check reports why.
            self._send_preset(
                preset_name=name, atomic=True, on_complete=self._toggle_complete(role)
            )
            return
        # Even with the controller already active, a switch made elsewhere may
        # still be rewiring — go through the same readiness gate.
        self._wait_for_toggle_controller(role, name, target_ctrl, time.monotonic() + 2.0)

    @_toggle_stage
    def _after_toggle_controller_switch(self, role: str, name: str, ctrl_name: str, success: bool):
        if not success:
            self.get_logger().warn(f"Preset toggle '{name}' withheld — controller switch failed")
            self._sync_selected_to_active_controller(self._active_ctrl)
            self._toggle_complete(role)(False)
            return
        self._wait_for_toggle_controller(role, name, ctrl_name, time.monotonic() + 2.0)

    @_toggle_stage
    def _wait_for_toggle_controller(self, role: str, name: str, ctrl_name: str, deadline: float):
        if self.estop_active:
            self.get_logger().warn("Preset toggle withheld — E-STOP became active")
            self._toggle_complete(role)(False)
            return
        data = self._presets.get(name, {})
        goal_type = data.get(
            "robot_goal_type", "joint" if JOINT_SPACE.get(ctrl_name, True) else "task"
        )
        task_ready = goal_type == "joint" or self._task_space_ready(ctrl_name)
        with self._owned_topics_lock:
            if (
                self._active_ctrl == ctrl_name
                and task_ready
                and self._toggle_publishers_matched(ctrl_name, bool(data.get("robot_target")))
            ):
                self._send_preset(
                    preset_name=name, atomic=True, on_complete=self._toggle_complete(role)
                )
                return
        if time.monotonic() >= deadline:
            self.get_logger().error(
                f"Preset toggle timed out waiting for '{ctrl_name}' to rebind and "
                "subscribe to its goal topics"
            )
            self._toggle_complete(role)(False)
            return
        self.root.after(
            50, lambda: self._wait_for_toggle_controller(role, name, ctrl_name, deadline)
        )

    def _toggle_publishers_matched(self, ctrl_name: str, needs_robot: bool) -> bool:
        """Are the goal publishers bound to ``ctrl_name`` AND heard? Caller holds
        ``_owned_topics_lock``.

        Bound: ``_owned_topics_ns`` names the controller, which is only true
        after the rewire recreated the publishers. Heard: a matched
        subscription, because the goal publishers are depth-1 volatile — a
        message published before discovery completes is dropped, and the
        toggle would still count it as sent.
        """
        if self._owned_topics_ns != "/" + ctrl_name:
            return False
        hand_pub = self.hand_cmd_pub
        if hand_pub is None or hand_pub.get_subscription_count() == 0:
            return False
        if needs_robot:
            robot_pub = self.robot_cmd_pub
            if robot_pub is None or robot_pub.get_subscription_count() == 0:
                return False
        return True

    def _toggle_complete(self, role: str):
        def complete(success: bool):
            self._toggle_in_flight = False
            if success:
                self._preset_toggle.commit(role)

        return complete

    def _sync_selected_to_active_controller(self, ctrl_name: str):
        if not ctrl_name or ctrl_name == self.selected_ctrl.get():
            return
        if ctrl_name not in self._switchable_keys:
            self.get_logger().warn(
                f"Active controller '{ctrl_name}' is not available in this robot profile"
            )
            return
        self.selected_ctrl.set(ctrl_name)
        self._on_ctrl_radio_change()
        self._paint_active_status()

    def _paint_active_status(self, prefix: str = "") -> None:
        """Write the Controller frame's ``Active:`` line. Tk thread only.

        Reads only the name /rtc_cm/active_controller_name reported, never the
        radio selection: the two differ whenever the operator has picked a
        controller without switching to it, and that is when the line is read.
        """
        if self._switch_pending:
            # Not "Active:" yet — the name on the topic is what makes it so.
            self._ctrl_status.set(
                f"switching → {self._catalog.display_label(self._switch_pending)} …"
            )
            return
        name = self._active_ctrl
        label = self._catalog.display_label(name) if name else "— (not reported)"
        suffix = " (controllers offline)" if self._catalog.is_offline() else ""
        self._ctrl_status.set(f"{prefix}Active: {label}{suffix}")

    def _on_active_reported(self, ctrl: str) -> None:
        """/rtc_cm/active_controller_name named ``ctrl``. Tk thread only."""
        if self._switch_pending == ctrl:
            self._switch_pending = ""
        self._paint_active_status()

    def _on_switch_settled(self, ctrl: str, ok: bool | None) -> None:
        """The switch to ``ctrl`` was answered; ``ok`` None = the call failed.
        Tk thread only.

        An accepted switch stays "switching" until the topic names ``ctrl`` —
        unless it already has, which is also the case of switching to the
        controller that is already active (no new name ever arrives). A later
        click owns the line, so an older answer leaves it alone.
        """
        if self._switch_pending != ctrl:
            return
        prefix = ""
        if ok is None:
            prefix = "(switch failed) "
        elif not ok:
            prefix = "(switch rejected) "
        if not ok or self._active_ctrl == ctrl:
            self._switch_pending = ""
        self._paint_active_status(prefix=prefix)

    # ---- Gains UI helpers ----------------------------------------------------

    def _prebuild_gains_panels(self):
        """Pre-build gains UI for all controllers to avoid destroy/recreate on switch.

        Gains are placed into functional group boxes ("CLIK Gains",
        "Arm Trajectory", "Hand Trajectory", "Grasp Detection"). The
        widget order appended to ``self._gain_entries`` still matches
        the flat GAIN_DEFS order so ``_collect_gain_values`` /
        ``_fill_gains_from_data`` continue to produce the correct
        on-the-wire layout even when groups are interleaved. Groups
        listed in ``GAIN_GROUP_PARENT_GRASP`` are routed to the Grasp
        tab (``self._gains_grasp_inner``) instead of the Control tab
        Gains panel, and their entries get no applied mirror.
        """
        self._gains_panels = {}
        self._active_gains_ctrl = None
        # Standalone string-enum combobox per controller (hand_tauff_source),
        # rendered outside the float gain pipeline. Keyed by config_key.
        self._tauff_source_combos: dict[str, ttk.Combobox] = {}

        # Default max scalar inputs per row inside a group box.
        DEFAULT_SCALARS_PER_ROW = 2

        # Pre-build a panel for every controller that can be SELECTED, not only
        # every one with gains: _show_gains_panel is called on each radio click
        # and each switch, and a key with no panel makes it log a warning and
        # leave the previous controller's gains on screen under the new name.
        # A schema-less key takes the `if not defs:` path below and gets an empty
        # panel, which is the correct display for "nothing to tune here".
        # Controllers the CM reports that are not switchable on this profile are
        # filtered out earlier — no panel needed.
        for ctrl_idx in self._switchable_keys:
            panel_frame = tk.Frame(self._gains_inner, bg="#1e1e2e")
            applied_frame = tk.Frame(self._gains_applied_inner, bg="#1e1e2e")
            grasp_frame = tk.Frame(self._gains_grasp_inner, bg="#1e1e2e")

            entries: list = []
            is_bool_list: list[bool] = []
            applied_labels: list = []

            defs = GAIN_DEFS.get(ctrl_idx, [])
            row_names_map = GAIN_ROW_NAMES.get(ctrl_idx, {})
            if not defs:
                self._gains_panels[ctrl_idx] = {
                    "frame": panel_frame,
                    "applied_frame": applied_frame,
                    "grasp_frame": grasp_frame,
                    "entries": entries,
                    "is_bool": is_bool_list,
                    "applied_labels": applied_labels,
                }
                continue

            # Partition groups by destination parent.
            control_groups: list[str] = []
            grasp_groups: list[str] = []
            seen = set()
            for _, _, _, _, g in defs:
                if g in seen:
                    continue
                seen.add(g)
                if g in GAIN_GROUP_PARENT_GRASP:
                    grasp_groups.append(g)
                else:
                    control_groups.append(g)

            # Resolve the Control-tab row layout: honor GAIN_GROUP_LAYOUT
            # for listed groups and append any leftover control groups
            # as a fallback row. Grasp-destined groups never enter the
            # control-tab layout.
            layout = GAIN_GROUP_LAYOUT.get(ctrl_idx)
            if layout is not None:
                laid_out = {g for row in layout for g in row}
                missing = [g for g in control_groups if g not in laid_out]
                row_layout: list[list[str]] = [
                    [g for g in row if g not in GAIN_GROUP_PARENT_GRASP] for row in layout
                ]
                row_layout = [r for r in row_layout if r]
                if missing:
                    row_layout.append(missing)
            else:
                row_layout = [[g] for g in control_groups]

            # Grasp-tab row layout: each grasp group occupies a row.
            grasp_row_layout: list[list[str]] = [[g] for g in grasp_groups]

            # One LabelFrame per group (editable panel + optional
            # applied mirror). Inside each group the array_area sits to
            # the left and the scalar_area to the right, so array-form
            # gains (kp_*) and related scalars (max_damping, null_kp, …)
            # stay on one row.
            def _make_group_box(parent_row: tk.Widget, title: str) -> dict:
                box = ttk.LabelFrame(parent_row, text=title, padding=4)
                box.pack(side="left", anchor="nw", padx=(0, 4))
                array_area = tk.Frame(box, bg="#1e1e2e")
                array_area.pack(side="left", anchor="nw")
                scalar_area = tk.Frame(box, bg="#1e1e2e")
                scalar_area.pack(side="left", anchor="nw", padx=(12, 0))
                return {
                    "array_area": array_area,
                    "array_row": 0,
                    "scalar_area": scalar_area,
                    "scalar_row_frame": None,
                    "scalar_in_row": 0,
                    "scalars_per_row": GROUP_SCALARS_PER_ROW.get(title, DEFAULT_SCALARS_PER_ROW),
                }

            group_boxes: dict[str, dict] = {}
            group_boxes_a: dict[str, dict] = {}
            for row_groups in row_layout:
                row_frame = tk.Frame(panel_frame, bg="#1e1e2e")
                row_frame.pack(fill="x", anchor="w", pady=(0, 3))
                row_frame_a = tk.Frame(applied_frame, bg="#1e1e2e")
                row_frame_a.pack(fill="x", anchor="w", pady=(0, 3))
                for g in row_groups:
                    group_boxes[g] = _make_group_box(row_frame, g)
                    group_boxes_a[g] = _make_group_box(row_frame_a, g)

            # Grasp-tab rows: editable only, no applied mirror.
            for row_groups in grasp_row_layout:
                row_frame_g = tk.Frame(grasp_frame, bg="#1e1e2e")
                row_frame_g.pack(fill="x", anchor="w", pady=(0, 3))
                for g in row_groups:
                    group_boxes[g] = _make_group_box(row_frame_g, g)

            def _place_array(
                box: dict, label: str, size: int, defaults: list, editable: bool
            ) -> list:
                """Place an array row inside the group's array_area."""
                area = box["array_area"]
                row = box["array_row"]
                names = row_names_map.get(label)  # noqa: B023  (closure invoked in-place this iteration)
                name_fg = "#f9e2af" if editable else "#585b70"
                label_fg = "#cdd6f4" if editable else "#585b70"
                if names:
                    for j, name in enumerate(names):
                        tk.Label(
                            area,
                            text=name,
                            bg="#1e1e2e",
                            fg=name_fg,
                            font=("Segoe UI", 7),
                            width=7,
                            anchor="center",
                        ).grid(row=row, column=j + 1, padx=2)
                    row += 1
                tk.Label(
                    area,
                    text=label + ":",
                    bg="#1e1e2e",
                    fg=label_fg,
                    font=("Segoe UI", 8),
                    anchor="e",
                ).grid(row=row, column=0, sticky="e", padx=(8, 4), pady=1)
                widgets: list = []
                for j in range(size):
                    if editable:
                        ent = ttk.Entry(area, width=7, justify="center")
                        ent.insert(0, str(defaults[j]))
                        ent.grid(row=row, column=j + 1, padx=2, pady=1)
                        widgets.append(ent)
                    else:
                        lbl = tk.Label(
                            area,
                            text="---",
                            bg="#1e1e2e",
                            fg="#585b70",
                            font=("Courier New", 8),
                            width=7,
                            anchor="center",
                        )
                        lbl.grid(row=row, column=j + 1, padx=2, pady=1)
                        widgets.append(lbl)
                box["array_row"] = row + 1
                return widgets

            def _next_scalar_slot(box: dict) -> tk.Frame:
                """Return a new Frame slot within the group's scalar_area,
                wrapping to a new row after the group's scalars_per_row."""
                if (
                    box["scalar_row_frame"] is None
                    or box["scalar_in_row"] >= box["scalars_per_row"]
                ):
                    box["scalar_row_frame"] = tk.Frame(box["scalar_area"], bg="#1e1e2e")
                    box["scalar_row_frame"].pack(fill="x", pady=1)
                    box["scalar_in_row"] = 0
                frm = tk.Frame(box["scalar_row_frame"], bg="#1e1e2e")
                frm.pack(side="left", padx=8)
                box["scalar_in_row"] += 1
                return frm

            for (label, size, defaults, is_bool, group), row_read_only in zip(
                defs, read_only_gain_rows(ctrl_idx), strict=True
            ):
                in_grasp_tab = group in GAIN_GROUP_PARENT_GRASP

                if size > 1:
                    entries.append(
                        _place_array(group_boxes[group], label, size, defaults, editable=True)
                    )
                    is_bool_list.append(False)
                    if in_grasp_tab:
                        applied_labels.append([])
                    else:
                        applied_labels.append(
                            _place_array(
                                group_boxes_a[group], label, size, defaults, editable=False
                            )
                        )
                    continue

                # ---- Editable scalar ----
                frm = _next_scalar_slot(group_boxes[group])
                tk.Label(
                    frm,
                    text=f"{label} (read-only)" if row_read_only else label,
                    bg="#1e1e2e",
                    fg="#585b70" if row_read_only else "#cdd6f4",
                    font=("Segoe UI", 8),
                ).pack(anchor="w")
                if is_bool:
                    var = tk.IntVar(value=int(defaults[0]))
                    ttk.Checkbutton(frm, variable=var).pack(anchor="w")
                    entries.append([var])
                else:
                    ent = ttk.Entry(frm, width=8, justify="center")
                    ent.insert(0, str(defaults[0]))
                    if row_read_only:
                        # A cap the controller declares read-only: Load Gain
                        # fills it, Apply never sends it, so it takes no typing.
                        ent.config(state="readonly")
                    ent.pack()
                    entries.append([ent])
                is_bool_list.append(is_bool)

                if in_grasp_tab:
                    # Grasp-tab groups intentionally have no applied
                    # mirror; empty slot keeps list alignment for
                    # `_show_applied_gains`.
                    applied_labels.append([])
                    continue

                # ---- Applied scalar mirror ----
                frm_a = _next_scalar_slot(group_boxes_a[group])
                tk.Label(frm_a, text=label, bg="#1e1e2e", fg="#585b70", font=("Segoe UI", 8)).pack(
                    anchor="w"
                )
                lbl = tk.Label(
                    frm_a, text="---", bg="#1e1e2e", fg="#585b70", font=("Courier New", 8)
                )
                lbl.pack(anchor="w")
                applied_labels.append([lbl])

            # Standalone combobox for the one string-enum param that cannot
            # ride the float gain pipeline (hand_tauff_source). Placed in the
            # Hand τ_ff group box; set/loaded by _publish_gains /
            # _request_load_gains, no applied mirror.
            if HAND_TAUFF_GROUP in group_boxes:
                frm = _next_scalar_slot(group_boxes[HAND_TAUFF_GROUP])
                tk.Label(
                    frm, text="source", bg="#1e1e2e", fg="#cdd6f4", font=("Segoe UI", 8)
                ).pack(anchor="w")
                combo = ttk.Combobox(frm, values=HAND_TAUFF_SOURCES, width=12, state="readonly")
                combo.set(HAND_TAUFF_SOURCES[0])
                combo.pack()
                self._tauff_source_combos[ctrl_idx] = combo

            self._gains_panels[ctrl_idx] = {
                "frame": panel_frame,
                "applied_frame": applied_frame,
                "grasp_frame": grasp_frame,
                "entries": entries,
                "is_bool": is_bool_list,
                "applied_labels": applied_labels,
            }

    def _show_gains_panel(self, ctrl_idx: str):
        """Show the pre-built gains panel for the given controller (instant swap).

        Defensive: returns silently if ``ctrl_idx`` has no pre-built panel
        (e.g. catalog reports a controller without a GAIN_DEFS schema, or
        a preset references an unknown controller). The radio-button list
        already filters to schema-bearing keys, so this is belt-and-braces.
        """
        if self._active_gains_ctrl == ctrl_idx:
            return
        if ctrl_idx not in self._gains_panels:
            self.get_logger().warn(
                f"no gain panel for controller '{ctrl_idx}' — skipping panel swap"
            )
            return
        if self._active_gains_ctrl is not None:
            old = self._gains_panels[self._active_gains_ctrl]
            old["frame"].pack_forget()
            old["applied_frame"].pack_forget()
            old["grasp_frame"].pack_forget()
        panel = self._gains_panels[ctrl_idx]
        panel["frame"].pack(fill="x")
        panel["applied_frame"].pack(fill="x", padx=2, pady=(0, 2))
        panel["grasp_frame"].pack(fill="x")
        self._gain_entries = panel["entries"]
        self._gain_is_bool = panel["is_bool"]
        self._applied_label_widgets = panel["applied_labels"]
        self._active_gains_ctrl = ctrl_idx

    def _show_applied_gains(self, ctrl: str, rows: list[list | None]) -> None:
        """Write ``rows`` (one list of raw values per gain row — the entries as
        they were when Apply was clicked, or what Load Gain read) into ``ctrl``'s
        "Currently Applied" mirror. A ``None`` row was not sent (a read-only
        cap) and keeps what the mirror shows."""
        panel = self._gains_panels.get(ctrl)
        if panel is None:
            return
        for values, applied_labels, is_bool in zip(
            rows, panel["applied_labels"], panel["is_bool"], strict=False
        ):
            if values is None:
                continue
            for raw, lbl in zip(values, applied_labels, strict=False):
                if is_bool:
                    val = int(float(raw))
                    lbl.config(text="ON" if val else "OFF", fg="#a6e3a1" if val else "#f38ba8")
                else:
                    with contextlib.suppress(ValueError):
                        lbl.config(text=f"{float(raw):.4f}", fg="#a6e3a1")

    def _set_gains_result(self, text: str, ok: bool | None) -> None:
        """Write the Gains panel's outcome line. Tk thread only."""
        if not hasattr(self, "_gains_result_var"):
            return  # panel not built yet (startup ordering)
        self._gains_result_var.set(text)
        self._gains_result_label.config(fg=_result_fg(ok))

    def _show_param_value(self, ctrl: str, param: str, value: float) -> None:
        """Show a scalar ``value`` the controller is known to hold for ``param``
        — in its entry and in the applied mirror — without a re-read that would
        overwrite the other rows' unapplied edits. Tk thread only."""
        panel = getattr(self, "_gains_panels", {}).get(ctrl)
        if panel is None:
            return
        dispatch = GAIN_PARAM_DISPATCH.get(ctrl, {})
        for (label, size, _defaults, is_bool, _group), widgets, applied in zip(
            GAIN_DEFS.get(ctrl, []), panel["entries"], panel["applied_labels"], strict=False
        ):
            if size != 1 or is_bool or dispatch.get(label, ("",))[0] != param:
                continue
            _set_entry_text(widgets[0], f"{value:.4f}")
            for lbl in applied:
                lbl.config(text=f"{value:.4f}", fg="#a6e3a1")

    # ---- Button handlers -----------------------------------------------------

    def _task_space_ready(self, ctrl_idx: str) -> bool:
        """May a task goal be authored for ``ctrl_idx`` right now? (#292)

        The controller's task panel has to be enabled AND its control frame has
        to have settled. The frame half is the GUI's side of the contract the
        controller depends on: ApplyPendingTarget tags every external goal with
        the controller's *intended* frame precisely because authoring during the
        unsettled window is impossible from here. Drop this gate and that
        assumption breaks — it is not merely a panel-cosmetics rule.
        """
        return target_panel_states(ctrl_idx)[1] and self._task_frame.selection() is not None

    def _update_target_inputs_state(self, ctrl_idx: int):
        joint_on, _ = target_panel_states(ctrl_idx)
        task_on = self._task_space_ready(ctrl_idx)
        joint_state = "normal" if joint_on else "disabled"
        task_state = "normal" if task_on else "disabled"

        for ent in self._joint_target_entries:
            ent.configure(state=joint_state)
        for ent in self._joint_step_entries:
            ent.configure(state=joint_state)
        for btns in self._joint_step_btns:
            for btn in btns:
                btn.configure(state=joint_state)
        for ent in self._task_target_entries:
            ent.configure(state=task_state)
        for ent in self._task_step_entries:
            ent.configure(state=task_state)
        for btns in self._task_step_btns:
            for btn in btns:
                btn.configure(state=task_state)

    def _refresh_controller_widgets(self) -> None:
        """Rebuild the Controller radio buttons + the preset-combo values
        from the catalog. Runs on the Tk thread.

        Selection rule: if the catalog has responded we use the entries it
        reports, intersected with this profile's switchable keys; otherwise we
        fall back to that same key list so the user can still drive a CM that
        hasn't responded yet.

        The intersection reads the FULL catalog, not ``schema_entries()``: a
        controller with no gain panel is still switchable, and filtering on
        ``has_gain_schema`` here is what kept demo_inference_controller off the
        radios. ``_switchable_keys`` is the profile-scoped filter that replaces
        it — the catalog itself cannot filter by robot, because the CM
        instantiates every registered controller on every profile.
        """
        live = self._catalog.latest()
        if live:
            radio_keys: tuple[str, ...] = tuple(
                e.config_key for e in live if e.config_key in self._switchable_keys
            )
            if not radio_keys:
                radio_keys = self._switchable_keys
        else:
            radio_keys = self._switchable_keys

        # Tear down old radios and rebuild from scratch — Tk doesn't have
        # a clean "update values" path for Radiobutton variant, and the
        # radio set rarely changes (once per controller hot-swap).
        for child in self._ctrl_btn_row.winfo_children():
            child.destroy()
        for key in radio_keys:
            button = ttk.Radiobutton(
                self._ctrl_btn_row,
                text=self._catalog.display_label(key),
                value=key,
                variable=self.selected_ctrl,
                command=self._on_ctrl_radio_change,
            )
            button.pack(side="left", padx=2)
            if hasattr(self, "_toggle_bindtag"):
                self._install_toggle_bindtag(button)

        # Preset combo follows the radio set MINUS the controllers that accept no
        # target: a preset stores a robot goal, and one saved against a
        # controller that never subscribes to joint_goal could only ever be
        # replayed into a topic nobody reads.
        if hasattr(self, "_preset_ctrl_combo"):
            self._preset_ctrl_combo.configure(
                values=[k for k in radio_keys if k in self._known_schema_keys]
            )

        # If the previously-selected controller fell out of the list
        # (controller hot-swap edge case), pick the first available one.
        current = self.selected_ctrl.get()
        if radio_keys and current not in radio_keys:
            self.selected_ctrl.set(radio_keys[0])
            self._on_ctrl_radio_change()
            current = radio_keys[0]

        # Grasp mode for whatever is selected now. Driven from here (not only
        # from the radio callback) because this is the path the catalog poll
        # runs: it is what re-attempts the fetch once the CM comes up, and what
        # fills the label on startup when no radio has been clicked yet.
        if current:
            self._refresh_grasp_mode(current)
            # Same reasons, same path: retries the read once the CM is up.
            self._refresh_vtcp(current)
            self._refresh_hand_joint(current)
        self._apply_vtcp_state()
        self._apply_hand_joint_state()

        if current:
            self._paint_active_status()
        else:
            suffix = " (controllers offline)" if self._catalog.is_offline() else ""
            self._ctrl_status.set(f"(no controllers available){suffix}")

    def _on_ctrl_radio_change(self):
        idx = self.selected_ctrl.get()
        if not idx:
            return
        self._show_gains_panel(idx)
        self._update_target_inputs_state(idx)
        # The Grasp tab's buttons dispatch to the *selected* controller
        # (_send_grasp_command reads selected_ctrl), so the mode shown there has
        # to follow the same selection, not the active controller.
        self._refresh_grasp_mode(idx)
        # The Virtual TCP panel edits the *selected* controller too, and its
        # Apply depends on whether that one is the active controller.
        self._refresh_vtcp(idx)
        self._apply_vtcp_state()
        # The Hand Joint panel is gated on the selection alone (owner), and the
        # send guard follows the mode of the controller the publishers serve.
        self._refresh_hand_joint(idx)
        self._apply_hand_joint_state()

    def _on_switch_controller(self, on_complete=None):
        idx = self.selected_ctrl.get()

        # Async send via /rtc_cm/switch_controller. UI updates happen
        # immediately (the switch-back flag /rtc_cm/active_controller_name
        # subscription drives the controller-owned topic rebinding); the
        # done-callback logs success/failure and settles the Active line.
        if not self.switch_controller_client.service_is_ready():
            self.get_logger().warn("/rtc_cm/switch_controller not ready — request dropped")
            self._paint_active_status(prefix="(srv unavailable) ")
            if on_complete is not None:
                on_complete(False)
            return

        req = SwitchController.Request()
        req.activate_controllers = [idx]
        req.strictness = SwitchController.Request.STRICT
        req.timeout.sec = 1
        req.timeout.nanosec = 0
        future = self.switch_controller_client.call_async(req)

        def _on_switch_done(fut):
            try:
                resp = fut.result()
            except Exception as exc:  # pragma: no cover — rclpy executor error
                self.get_logger().error(f"switch_controller srv exception: {exc}")
                self.root.after(0, self._on_switch_settled, idx, None)
                if on_complete is not None:
                    self.root.after(0, lambda: on_complete(False))
                return
            self.root.after(0, self._on_switch_settled, idx, bool(resp.ok))
            if resp.ok:
                self.get_logger().info(
                    f"Switched to {self._catalog.display_label(idx)}: {resp.message}"
                )
            else:
                self.get_logger().error(f"switch_controller rejected: {resp.message}")
            if on_complete is not None:
                self.root.after(0, lambda: on_complete(resp.ok))

        future.add_done_callback(_on_switch_done)

        self._switch_pending = idx
        self._paint_active_status()
        self._show_gains_panel(idx)
        self._update_target_inputs_state(idx)

        # Seed every enabled target panel from current state so neither holds
        # stale values (dual-space WBC seeds both).
        #
        # The TASK panel is deliberately NOT seeded here (#292). At this instant
        # the new controller has not published a single transform, so the frame
        # is unsettled and current_task_positions still holds the previous
        # controller's pose — seeding from it is how "copy the displayed pose
        # into the target and the robot moves" happened. The Tk refresh seeds it
        # once, after the frame settles and a live pose has been read.
        joint_on, _ = target_panel_states(idx)
        if joint_on:
            self._set_joint_target_entries(self.current_positions)

        # Status readout naming follows the primary space (joint for dual/WBC).
        _task_status_names = ["X (m)", "Y (m)", "Z (m)", "Roll", "Pitch", "Yaw"]
        if JOINT_SPACE.get(idx, True):
            for name_lbl, text in zip(
                self._status_labels_names, self._status_joint_label_texts, strict=True
            ):
                name_lbl.config(text=text)
        else:
            # zip, not an index per label: an arm with more than six joints has
            # more labels than there are task axes, and indexing raised here —
            # after the switch request had gone out, and before the hand
            # target below was seeded.
            for name_lbl, task_name in zip(
                self._status_labels_names, _task_status_names, strict=False
            ):
                name_lbl.config(text=f"{task_name}:")

        # Hand target: initialize from current positions
        self._set_hand_target_entries(self.current_hand_positions)

    def _request_load_gains(self):
        ctrl = self.selected_ctrl.get()
        dispatch = GAIN_PARAM_DISPATCH.get(ctrl)
        if dispatch is None:
            self.get_logger().error(f"No parameter dispatch for {ctrl}")
            return

        # Read all parameters (read-only caps included so the user can see
        # the YAML-set values; the result fills widgets but they remain
        # disabled at apply time).
        param_names = [p[0] for p in dispatch.values()]
        # The string-enum source param has no dispatch entry; append it last
        # so the flat builder (zip over dispatch.items) ignores it, and read
        # it back into the combobox by its fixed index.
        combo = self._tauff_source_combos.get(ctrl)
        src_idx = len(param_names) if combo is not None else None
        if combo is not None:
            param_names.append(HAND_TAUFF_SOURCE_PARAM)
        client = self._get_param_client(ctrl)
        if not client.services_are_ready():
            self.get_logger().error(f"parameter services for /{ctrl} unavailable")
            self._set_gains_result(f"load: parameter services for /{ctrl} unavailable", False)
            return

        future = client.get_parameters(param_names)

        def _on_get_done(fut):
            try:
                resp = fut.result()
            except Exception as exc:
                self.get_logger().error(f"get_parameters exception: {exc}")
                self.root.after(0, self._set_gains_result, f"load failed: {exc}", False)
                return
            # resp is rcl_interfaces.srv.GetParameters.Response → values list.
            flat: list[float] = []
            for entry, p_value in zip(dispatch.items(), resp.values, strict=False):
                # entry = (gain_def_name, (param_name, value_builder)). The
                # GUI widget order matches GAIN_DEFS exactly, so we flatten
                # in dispatch-iteration order.
                _, (_, builder) = entry
                # Reverse-extract the typed scalar/array. ParameterValue
                # carries 8 type slots (NOT_SET, BOOL, INTEGER, DOUBLE,
                # STRING, BYTE_ARRAY, BOOL_ARRAY, INTEGER_ARRAY,
                # DOUBLE_ARRAY, STRING_ARRAY).
                if builder is _set_double_array:
                    flat.extend(list(p_value.double_array_value))
                elif builder is _set_double:
                    flat.append(p_value.double_value)
                elif builder is _set_int:
                    flat.append(float(p_value.integer_value))
                elif builder is _set_bool:
                    flat.append(1.0 if p_value.bool_value else 0.0)
                elif builder is _read_only:
                    flat.append(p_value.double_value)
                else:
                    flat.append(0.0)
            self.root.after(0, self._fill_gains_from_data, ctrl, flat)
            if src_idx is not None and src_idx < len(resp.values):
                src_val = resp.values[src_idx].string_value
                if src_val in HAND_TAUFF_SOURCES:
                    self.root.after(0, combo.set, src_val)
            self.get_logger().info(f"Loaded {len(param_names)} parameters from /{ctrl}")

        future.add_done_callback(_on_get_done)
        self.get_logger().info(f"Requesting current parameters from /{ctrl}")

    def _fill_gains_from_data(self, ctrl: str, data: list[float]):
        """Load Gain's answer: fill ``ctrl``'s entries (the controller the read
        was sent to, whichever panel is on screen by now) and its applied
        mirror — what was read IS what is applied, read-only caps included."""
        panel = self._gains_panels.get(ctrl)
        if panel is None:
            return
        idx = 0
        rows: list[list | None] = []
        for widgets, is_bool in zip(panel["entries"], panel["is_bool"], strict=False):
            row = []
            for w in widgets:
                if idx >= len(data):
                    break
                if is_bool:
                    w.set(1 if data[idx] > 0.5 else 0)
                else:
                    _set_entry_text(w, f"{data[idx]:.4f}")
                row.append(data[idx])
                idx += 1
            else:
                rows.append(row)
                continue
            break
        self._show_applied_gains(ctrl, rows)
        self._set_gains_result(f"loaded {len(data)} values from /{ctrl}", True)

        ctrl_name = self._catalog.display_label(ctrl)

        # Sync grasp target force entry from loaded gains.
        # Layout tail (see CLAUDE.md): [..., grasp_command, grasp_target_force].
        #   demo_joint_controller: target_force is index 8 (9 values total)
        #   demo_task_controller : target_force is index 20 (21 values total)
        #   demo_compliance_controller: same WIDTHS as the task controller, so
        #     the same index. #469 D-A13 renamed three of its rows (ik_kp_pos /
        #     ik_kp_rot / nullspace_kp) without changing any width, and
        #     test_demo_gui_catalog pins that row by row. S3 adds admittance
        #     ROWS, and that is the sprint that moves this index.
        tf_idx_map = {
            "demo_joint_controller": 8,
            "demo_task_controller": 20,
            "demo_compliance_controller": 20,
        }
        tf_idx = tf_idx_map.get(ctrl_name)
        if (
            tf_idx is not None
            and tf_idx < len(data)
            and hasattr(self, "_grasp_target_force_entry")
        ):
            self._grasp_target_force_entry.delete(0, tk.END)
            self._grasp_target_force_entry.insert(0, f"{data[tf_idx]:.2f}")

        self.get_logger().info(f"Loaded gains for {ctrl_name}: {[f'{v:.4f}' for v in data]}")

    def _collect_gain_values(self) -> list[float] | None:
        """Collect current gain values from UI widgets. Returns None on error."""
        values: list[float] = []
        for widgets, _is_bool in zip(self._gain_entries, self._gain_is_bool, strict=False):
            for w in widgets:
                try:
                    values.append(float(w.get()))
                except ValueError:
                    self.get_logger().error("Invalid gain value — check all fields.")
                    return None
        return values

    def _publish_gains(self):
        ctrl = self.selected_ctrl.get()
        dispatch = GAIN_PARAM_DISPATCH.get(ctrl)
        if dispatch is None:
            self.get_logger().error(f"No parameter dispatch for {ctrl}")
            return

        # GAIN_DEFS and dispatch are both keyed by entry name; iterate the
        # widget rows in declared order and consume `size` widgets each.
        params: list[Parameter] = []
        widget_iter = iter(zip(self._gain_entries, self._gain_is_bool, strict=False))
        for entry in GAIN_DEFS[ctrl]:
            entry_name, size, _defaults, is_bool, _grp = entry
            try:
                widgets, _is_bool = next(widget_iter)
            except StopIteration:
                self.get_logger().error("widget/gain_def out of sync")
                return
            try:
                values = [float(w.get()) for w in widgets]
            except ValueError:
                self.get_logger().error(f"Invalid value in '{entry_name}' — fix and retry")
                return
            param_name, builder = dispatch[entry_name]
            built = builder(values)
            if built is None:
                # Read-only cap — skip silently (controller would reject).
                continue
            ptype, pvalue = built
            params.append(Parameter(name=param_name, type_=ptype, value=pvalue))

        # String-enum param rides its own combobox, not the float pipeline.
        combo = self._tauff_source_combos.get(ctrl)
        if combo is not None:
            src = combo.get()
            if src in HAND_TAUFF_SOURCES:
                params.append(
                    Parameter(
                        name=HAND_TAUFF_SOURCE_PARAM,
                        type_=Parameter.Type.STRING,
                        value=src,
                    )
                )

        if not params:
            self.get_logger().warn("Nothing to apply (all entries read-only?)")
            self._set_gains_result("nothing to apply (every row is read-only)", False)
            return

        client = self._get_param_client(ctrl)
        if not client.services_are_ready():
            self.get_logger().error(f"parameter services for /{ctrl} unavailable")
            self._set_gains_result(f"apply: parameter services for /{ctrl} unavailable", False)
            return

        # What the entries hold at the click, per row. The mirror is written
        # from this once the set is accepted — not from the entries as they are
        # by then, and into THIS controller's panel whichever one is on screen.
        # A read-only row was not sent: None, so the mirror never shows a cap
        # the controller does not hold.
        sent_rows = [
            None if row_read_only else [w.get() for w in widgets]
            for widgets, row_read_only in zip(
                self._gain_entries, read_only_gain_rows(ctrl), strict=False
            )
        ]
        future = client.set_parameters_atomically(params)
        ctrl_label = self._catalog.display_label(ctrl)
        self._set_gains_result("applying …", None)

        def _on_set_done(fut):
            try:
                resp = fut.result()
            except Exception as exc:
                self.get_logger().error(f"set_parameters exception: {exc}")
                self.root.after(0, self._set_gains_result, f"apply failed: {exc}", False)
                return
            if resp.result.successful:
                self.get_logger().info(f"Applied {len(params)} gains for {ctrl_label}")
                # Only now: the set is atomic, so a refusal applied NOTHING, and
                # a mirror updated at the click would show the refused values
                # under "Currently Applied".
                self.root.after(0, self._show_applied_gains, ctrl, sent_rows)
                self.root.after(
                    0, self._set_gains_result, f"applied {len(params)} parameters", True
                )
            else:
                self.get_logger().error(
                    f"set_parameters_atomically rejected: {resp.result.reason}"
                )
                # Atomic: one refused parameter means none was applied.
                self.root.after(
                    0,
                    self._set_gains_result,
                    f"refused, nothing applied: {resp.result.reason}",
                    False,
                )

        future.add_done_callback(_on_set_done)

    def _send_grasp_command(self, cmd: int):
        """Send a one-shot Force-PI grasp command via the active controller's
        ~/grasp_command srv. cmd: 1=grasp, 2=release.
        """
        ctrl = self.selected_ctrl.get()
        try:
            target_force = float(self._grasp_target_force_entry.get())
        except (ValueError, AttributeError):
            target_force = 2.0

        client = self._get_grasp_client(ctrl)
        if not client.service_is_ready():
            self.get_logger().error(f"/{ctrl}/grasp_command srv not ready")
            return

        req = GraspCommand.Request()
        req.command = int(cmd)
        req.target_force = target_force
        future = client.call_async(req)

        cmd_name = "Grasp" if cmd == 1 else "Release"

        def _on_grasp_done(fut):
            try:
                resp = fut.result()
            except Exception as exc:
                self.get_logger().error(f"grasp_command exception: {exc}")
                return
            if resp.ok:
                self.get_logger().info(
                    f"{cmd_name} accepted (target_force={target_force:.2f} N): {resp.message}"
                )
            else:
                self.get_logger().error(f"{cmd_name} rejected: {resp.message}")

        future.add_done_callback(_on_grasp_done)
        self.get_logger().info(f"Sent {cmd_name} command (target_force={target_force:.2f} N)")

    def _copy_current_to_target(self):
        idx = self.selected_ctrl.get()
        joint_on, _ = target_panel_states(idx)
        if joint_on:
            self._set_joint_target_entries(self.current_positions)
        # #292: only copy a task pose that is a live reading in the frame the
        # goal will be interpreted in. The joint and hand halves are unaffected
        # — a task frame that has not settled says nothing about them.
        if self._task_space_ready(idx) and self._task_pose_valid:
            self._set_task_target_entries(self._task_pose_in_goal_frame())
        self._set_hand_target_entries(self.current_hand_positions)

    # ── Task goal frame (#779) ─────────────────────────────────────────

    def _query_scene_world(self) -> None:
        """Read the CM's ``urdf.extra_frames.scene_world`` parameters. Tk thread.

        Non-blocking like the catching mode reads: a CM whose parameter
        services are not up yet is retried at 1 Hz, and once an answer lands it
        is kept until the active controller changes.
        """
        if self._scene_world_known or self._scene_world_in_flight:
            return
        now_s = time.monotonic()
        if now_s - self._scene_world_last_query_s < 1.0:
            return
        self._scene_world_last_query_s = now_s
        if self._cm_param_client is None:
            self._cm_param_client = AsyncParameterClient(self, CM_NODE)
        if not self._cm_param_client.services_are_ready():
            return
        self._scene_world_in_flight = True
        client, gen = self._cm_param_client, self._scene_world_gen

        # The CM declares only what its files set, and GetParameters answers a
        # request naming an undeclared parameter with no values — so list what
        # is declared under the prefix first, then get exactly that.
        def _on_listed(fut):
            # Executor thread: extract only.
            try:
                names = list(fut.result().result.names)
            except Exception as exc:  # noqa: BLE001 — any failure = not read, retried
                self.get_logger().debug(f"scene_world list failed: {exc}")
                self.root.after(0, self._apply_scene_world, None, gen)
                return
            if not names:
                self.root.after(0, self._apply_scene_world, answer_in_request_order([], []), gen)
                return
            client.get_parameters(names).add_done_callback(
                lambda f, names=names: _on_got(f, names)
            )

        def _on_got(fut, names):
            values = None
            try:
                values = answer_in_request_order(names, list(fut.result().values))
            except Exception as exc:  # noqa: BLE001 — any failure = not read, retried
                self.get_logger().debug(f"scene_world query failed: {exc}")
            self.root.after(0, self._apply_scene_world, values, gen)

        client.list_parameters([SCENE_WORLD_PREFIX], 1).add_done_callback(_on_listed)

    def _apply_scene_world(self, values, gen: int | None = None) -> None:
        """Offer ``world (scene)`` when the CM defines a usable one. Tk thread."""
        self._scene_world_in_flight = False
        if values is None:
            return  # not read: the throttle retries
        if gen is not None and gen != self._scene_world_gen:
            return  # sent before a switch: the next query reads the CM as it is now
        world, why = parse_scene_world(values, self._profile.tcp_parent)
        self._scene_world_known = True
        changed = world != self._scene_world
        self._scene_world, self._scene_world_why = world, why
        labels = frame_labels(self._profile.tcp_parent, world)
        self._goal_frame_combo.configure(values=labels)
        if self._goal_frame_var.get() not in labels:
            self._goal_frame_var.set(labels[0])
            changed = True
        if world is not None:
            note = (
                f"world (scene) = scene_world on '{world.parent}': "
                f"xyz {[round(v, 4) for v in world.xyz]}, rpy {[round(v, 4) for v in world.rpy]}"
            )
        else:
            note = f"world (scene) unavailable — {why}"
        self._goal_frame_note.config(text=note)
        if changed:
            self.get_logger().info(f"task goal frames: {', '.join(labels)} ({note})")
            self._on_goal_frame_changed()

    def _selected_world(self) -> SceneWorld | None:
        """The world the selector states goals in, None for the arm root."""
        if self._scene_world is not None and self._goal_frame_var.get() == WORLD_LABEL:
            return self._scene_world
        return None

    def _task_goal_frame_id(self) -> str:
        """``header.frame_id`` for the panel's goal: the arm root or scene_world."""
        label = WORLD_LABEL if self._selected_world() is not None else ""
        return frame_id_for(label, self._profile.tcp_parent)

    def _task_pose_in_goal_frame(self) -> list[float]:
        """The live TCP pose (read in tcp_parent) in the selected goal frame."""
        return convert_pose(list(self.current_task_positions), None, self._selected_world())

    def _task_entries_pose(self) -> list[float]:
        """The entries as a pose (m, rad) in ``_entries_world``. Raises ValueError."""
        values = [float(e.get()) for e in self._task_target_entries]
        return [*values[:3], *(math.radians(v) for v in values[3:])]

    def _show_root_task_goal(self, pose: list[float]) -> None:
        """Show a goal stated in tcp_parent (a preset's) in the selected frame."""
        self._set_task_target_entries(convert_pose(pose, None, self._selected_world()))

    def _task_entries_as_root_preset(self) -> list[float]:
        """The entries as a preset's ``robot_target`` (m, deg) in tcp_parent —
        presets are replayed there (#779), whatever frame the panel shows.
        Raises ValueError on an unreadable entry."""
        root = convert_pose(self._task_entries_pose(), self._entries_world, None)
        return [round(v if i < 3 else math.degrees(v), 4) for i, v in enumerate(root)]

    def _on_goal_frame_changed(self) -> None:
        """Put the panel in the new frame — the old numbers belong to the other
        one, and sending them would move the arm by the placement. Re-seeded
        from the live pose when there is one; otherwise the entries' own numbers
        are converted (an unreadable entry is left for Send to refuse)."""
        self._ee_pose_box.configure(text=f"End-Effector Pose — {self._task_goal_frame_id()}")
        idx = self.selected_ctrl.get()
        if idx and self._task_space_ready(idx) and self._task_pose_valid:
            self._set_task_target_entries(self._task_pose_in_goal_frame())
            return
        target = self._selected_world()
        if self._entries_world == target:
            return
        try:
            pose = self._task_entries_pose()
        except ValueError:
            return
        self._set_task_target_entries(convert_pose(pose, self._entries_world, target))

    def _set_joint_target_entries(self, values: list[float]):
        for i, ent in enumerate(self._joint_target_entries):
            ent.delete(0, tk.END)
            ent.insert(0, f"{math.degrees(values[i]):.4f}")

    def _set_task_target_entries(self, values: list[float]):
        """Write a pose (m, rad) stated in the selected goal frame."""
        self._entries_world = self._selected_world()
        for i, ent in enumerate(self._task_target_entries):
            ent.delete(0, tk.END)
            if i < 3:
                ent.insert(0, f"{values[i]:.4f}")
            else:
                ent.insert(0, f"{math.degrees(values[i]):.4f}")

    def _set_hand_target_entries(self, values: list[float]):
        for i, ent in enumerate(self._hand_target_entries):
            if i < len(values):
                ent.delete(0, tk.END)
                ent.insert(0, f"{math.degrees(values[i]):.2f}")

    def _add_joint_step(self, idx: int, sign: int):
        try:
            step_val = float(self._joint_step_entries[idx].get())
            new_val = float(self._joint_target_entries[idx].get()) + sign * step_val
            self._joint_target_entries[idx].delete(0, tk.END)
            self._joint_target_entries[idx].insert(0, f"{new_val:.4f}")
        except ValueError:
            self.get_logger().error("Invalid numerical input for joint target or step.")

    def _add_task_step(self, idx: int, sign: int):
        try:
            step_val = float(self._task_step_entries[idx].get())
            new_val = float(self._task_target_entries[idx].get()) + sign * step_val
            self._task_target_entries[idx].delete(0, tk.END)
            self._task_target_entries[idx].insert(0, f"{new_val:.4f}")
        except ValueError:
            self.get_logger().error("Invalid numerical input for task target or step.")

    def _add_hand_step(self, idx: int, sign: int):
        try:
            step_val = float(self._hand_step_entries[idx].get())
            new_val = float(self._hand_target_entries[idx].get()) + sign * step_val
            self._hand_target_entries[idx].delete(0, tk.END)
            self._hand_target_entries[idx].insert(0, f"{new_val:.2f}")
        except ValueError:
            self.get_logger().error("Invalid numerical input for hand target or step.")

    def _publish_target(self):
        idx = self.selected_ctrl.get()

        # The arm halves below are gated by target_panel_states, but the HAND
        # publish at the end is not — it is frame- and space-independent and so
        # runs for every controller. For a controller that subscribes to no
        # joint_goal at all there is nothing to receive either half, and a
        # publish into an unsubscribed topic succeeds silently: the operator
        # would get "Sent hand cmd: [...]" in the log and no motion.
        if idx in NO_EXTERNAL_COMMAND_CONTROLLERS:
            self.get_logger().warn(
                f"{idx} accepts no external target — Send Command ignored "
                "(the policy owns arm and hand commands)"
            )
            return

        joint_on, _ = target_panel_states(idx)
        # #292: never publish a task goal while the control frame is unsettled —
        # the entries still hold whatever text was last in them, and the
        # controller would have to guess which frame authored it.
        task_on = self._task_space_ready(idx)
        # Hand-only profile (getattr: the goal-frame test stubs carry no arm_dof).
        if getattr(self._shape, "arm_dof", 1) == 0:
            # Hand-only profile: arm_group IS the hand group, so robot_cmd_pub
            # is bound to the hand's own joint_goal topic. The robot half would
            # be an empty RobotTarget sent to the hand — the hand half below is
            # the whole command.
            joint_on = task_on = False

        if self.robot_cmd_pub is None:
            self.get_logger().warn("robot_cmd_pub not yet bound — waiting for active controller")
            return

        # Dual-space controllers (WBC) publish both a joint posture goal and a
        # task SE3 goal; the controller routes each by goal_type and treats
        # them independently. Single-space controllers publish only their one.
        try:
            if joint_on:
                joint_msg = RobotTarget()
                joint_msg.goal_type = "joint"
                joint_msg.joint_names = list(self._shape.arm_joint_names)
                joint_msg.joint_target = [
                    math.radians(float(e.get())) for e in self._joint_target_entries
                ]
                self.robot_cmd_pub.publish(joint_msg)
                self.get_logger().info(
                    f"Sent robot cmd (joint): {[f'{v:.4f}' for v in joint_msg.joint_target]}"
                )
            if task_on and self._entries_world != self._selected_world():
                # Never relabel numbers: they were written in another frame.
                self.get_logger().error(
                    "Task target withheld — the entries are not in the selected frame; "
                    "re-select the frame or copy the current pose."
                )
                task_on = False
            if task_on:
                task_msg = RobotTarget()
                # The panel's numbers are in the selected frame: tcp_parent (the
                # arm's root_link, read from TF) or scene_world (#779).
                task_msg.header.frame_id = self._task_goal_frame_id()
                task_msg.goal_type = "task"
                task_msg.joint_names = list(self._shape.arm_joint_names)
                task_values = []
                for i, e in enumerate(self._task_target_entries):
                    v = float(e.get())
                    if i >= 3:
                        v = math.radians(v)
                    task_values.append(v)
                task_msg.task_target = task_values
                self.robot_cmd_pub.publish(task_msg)
                self.get_logger().info(
                    f"Sent robot cmd (task): {[f'{v:.4f}' for v in task_values]}"
                )
        except ValueError:
            self.get_logger().error("Invalid numerical input for target.")
            return

        try:
            hand_values = [math.radians(float(e.get())) for e in self._hand_target_entries]
        except ValueError:
            self.get_logger().error("Invalid numerical input for hand target.")
            return
        hand_msg = RobotTarget()
        hand_msg.goal_type = "joint"
        hand_msg.joint_names = list(self._shape.hand_motor_names)
        hand_msg.joint_target = hand_values
        if self.hand_cmd_pub is None:
            self.get_logger().warn("hand_cmd_pub not yet bound — waiting for active controller")
            return
        if self._publish_hand(hand_msg, "Send Command"):
            return
        self.get_logger().info(f"Sent hand cmd: {[f'{v:.4f}' for v in hand_values]}")

    # ---- Preset actions --------------------------------------------------------

    def _get_selected_preset(self) -> tuple[str, dict] | None:
        sel = self._preset_tree.selection()
        if not sel:
            messagebox.showwarning("No Selection", "Select a preset first.")
            return None
        name = sel[0]
        return name, self._presets[name]

    def _send_preset(self, preset_name=None, atomic: bool = False, on_complete=None):
        if preset_name is None:
            result = self._get_selected_preset()
            if result is None:
                if on_complete is not None:
                    on_complete(False)
                return
            name, data = result
        else:
            data = self._presets.get(preset_name)
            if data is None:
                self.get_logger().warn(f"Preset '{preset_name}' no longer exists")
                if on_complete is not None:
                    on_complete(False)
                return
            name = preset_name

        if atomic:
            selected_ctrl = self.selected_ctrl.get()
            ctrl_name = data.get("controller")
            goal_type = data.get(
                "robot_goal_type", "joint" if JOINT_SPACE.get(ctrl_name, True) else "task"
            )
            robot_target = data.get("robot_target", [])
            positions = preset_hand_targets(data, self._shape.hand_dof)
            failure = None
            if self.estop_active:
                failure = "E-STOP is active"
            elif reason := self._hand_goal_block():
                failure = reason
            elif ctrl_name and ctrl_name not in GAIN_DEFS:
                failure = f"unknown controller '{ctrl_name}'"
            elif selected_ctrl in NO_EXTERNAL_COMMAND_CONTROLLERS:
                failure = f"{selected_ctrl} accepts no external target"
            elif positions is None:
                failure = f"hand positions do not match active DoF {self._shape.hand_dof}"
            elif self.hand_cmd_pub is None:
                failure = "hand command publisher is not bound"
            elif robot_target and len(robot_target) != self._shape.arm_dof:
                failure = f"robot target does not match arm DoF {self._shape.arm_dof}"
            elif robot_target and self.robot_cmd_pub is None:
                failure = "robot command publisher is not bound"
            elif robot_target and goal_type != "joint" and not self._task_space_ready(ctrl_name):
                failure = "task control frame has not settled"
            if failure is not None:
                self.get_logger().warn(f"Preset toggle '{name}' withheld — {failure}")
                if on_complete is not None:
                    on_complete(False)
                return

        # ── Robot target (if present) ──────────────────────────────────
        # Only act on the preset's controller name if the GUI knows how
        # to drive it (i.e. has a GAIN_DEFS schema). Unknown names land
        # us in a state where _on_switch_controller would publish to the
        # wrong namespace, so silently skip.
        ctrl_name = data.get("controller")
        if ctrl_name and ctrl_name in GAIN_DEFS:
            # Switch controller if needed
            if self.selected_ctrl.get() != ctrl_name:
                self.selected_ctrl.set(ctrl_name)
                self._on_switch_controller()

            goal_type = data.get(
                "robot_goal_type", "joint" if JOINT_SPACE.get(ctrl_name, True) else "task"
            )
            robot_target_vals = data.get("robot_target", [])

            # #292: this path publishes a task goal AUTOMATICALLY right after
            # _on_switch_controller, so it has to pass the same frame gate as
            # the manual Send button — it is otherwise the one route that can
            # author a goal inside the very window the gate exists to close.
            # Only the robot half is withheld; the hand target below is
            # frame-independent and still goes out.
            frame_blocked = goal_type != "joint" and not self._task_space_ready(ctrl_name)
            if frame_blocked:
                self.get_logger().warn(
                    f"Preset '{name}': task goal withheld — the active controller's control "
                    "frame has not settled yet. Re-send once the task state shows a live pose."
                )

            # #779 (V5): a controller refuses the goal kind it would misread
            # (a task-space arm takes no joint goal, demo_joint no task goal).
            # The preset's kind is free text from the file, so withhold the
            # robot half instead of logging "sent" for a goal that is refused.
            joint_on, task_on = target_panel_states(ctrl_name)
            kind_blocked = not (joint_on if goal_type == "joint" else task_on)
            if kind_blocked:
                self.get_logger().warn(
                    f"Preset '{name}': robot goal withheld — {ctrl_name} takes no "
                    f"{goal_type} goal for the arm."
                )

            if (
                not frame_blocked
                and not kind_blocked
                # A hand-only profile (arm_dof 0) stores an empty robot_target
                # that would otherwise pass the length check and go out as an
                # empty RobotTarget on the hand's topic (see _publish_target).
                and getattr(self._shape, "arm_dof", 1) > 0
                and len(robot_target_vals) == self._shape.arm_dof
            ):
                robot_msg = RobotTarget()
                robot_msg.joint_names = list(self._shape.arm_joint_names)
                if goal_type == "joint":
                    robot_msg.goal_type = "joint"
                    robot_msg.joint_target = [math.radians(v) for v in robot_target_vals]
                    self._set_joint_target_entries(robot_msg.joint_target)
                else:
                    robot_msg.goal_type = "task"
                    # Presets are captured from the same base-frame panel (#779).
                    robot_msg.header.frame_id = self._profile.tcp_parent
                    task_values = [
                        math.radians(v) if i >= 3 else v for i, v in enumerate(robot_target_vals)
                    ]
                    robot_msg.task_target = task_values
                    self._show_root_task_goal(task_values)
                if self.robot_cmd_pub is None:
                    self.get_logger().warn(
                        "robot_cmd_pub not yet bound — waiting for active controller"
                    )
                else:
                    self.robot_cmd_pub.publish(robot_msg)
                    self.get_logger().info(
                        f"Preset '{name}': sent robot target ({goal_type}): "
                        f"{[f'{v:.2f}' for v in robot_target_vals]}"
                    )

        # ── Hand target ────────────────────────────────────────────────
        # The robot half above is gated on the preset naming a controller the
        # GUI can drive; the hand half runs for whatever is selected. When that
        # is a controller subscribing to no joint_goal, this is the one route
        # left that would publish into a topic nobody reads — a hand-only preset
        # never reaches the `ctrl_name in GAIN_DEFS` branch at all.
        selected_ctrl = self.selected_ctrl.get()
        if selected_ctrl in NO_EXTERNAL_COMMAND_CONTROLLERS:
            self.get_logger().warn(
                f"Preset '{name}': hand target withheld — {selected_ctrl} accepts no "
                "external target (the policy owns the hand command)."
            )
            return

        if reason := self._hand_goal_block():
            self.get_logger().warn(f"Preset '{name}' withheld — {reason}")
            if on_complete is not None:
                on_complete(False)
            return

        # Guard: a preset whose positions_deg length != the active hand DoF
        # would publish a RobotTarget with mismatched joint_names/joint_target
        # (issue #137 finding 3). Reject with a clear warning — the robot
        # target above (if any) was already sent.
        positions_deg = preset_hand_targets(data, self._shape.hand_dof)
        if positions_deg is None:
            self.get_logger().warn(
                f"Preset '{name}': hand positions "
                f"({len(data.get('positions_deg', []))}) do not match the active "
                f"hand DoF ({self._shape.hand_dof}) — skipping hand target. "
                f"Re-create this preset for the current robot."
            )
            return
        grasp_time = float(data.get("grasp_time", 1.0))
        positions_rad = [math.radians(d) for d in positions_deg]

        max_dist = 0.0
        for target, current in zip(positions_rad, self.current_hand_positions, strict=False):
            max_dist = max(max_dist, abs(target - current))

        hand_msg = RobotTarget()
        hand_msg.goal_type = "joint"
        hand_msg.joint_names = list(self._shape.hand_motor_names)
        hand_msg.joint_target = positions_rad

        # The hand publisher serves the ACTIVE controller, so that is the one
        # whose speed the goal will run at.
        ctrl = self._active_ctrl or selected_ctrl

        def _send_hand_goal() -> None:
            """Publish the hand goal. Tk thread; runs once the speed set has
            answered (or was skipped), so everything that could have changed
            while it was in flight is asked again."""
            published = False
            if self.estop_active:
                self.get_logger().warn(f"Preset '{name}' withheld — E-STOP is active")
            elif (self._active_ctrl or self.selected_ctrl.get()) != ctrl:
                self.get_logger().warn(
                    f"Preset '{name}' withheld — the active controller changed while the "
                    "hand speed was being set"
                )
            elif self.hand_cmd_pub is None:
                self.get_logger().warn(
                    "hand_cmd_pub not yet bound — waiting for active controller"
                )
            elif not self._publish_hand(hand_msg, f"Preset '{name}'"):
                published = True
                self.get_logger().info(
                    f"Sent preset '{name}' ({data.get('type', 'open')}): "
                    f"{[f'{v:.2f}' for v in positions_deg]} deg"
                )
                # Also update the hand target entries on the Control tab
                self._set_hand_target_entries(positions_rad)
            if on_complete is not None:
                on_complete(published)

        self._set_hand_speed_then(ctrl, max_dist, grasp_time, f"Preset '{name}'", _send_hand_goal)

    def _set_hand_speed_then(
        self, ctrl: str, max_dist: float, grasp_time: float, what: str, then, on_plan=None
    ) -> None:
        """Set ``ctrl``'s hand trajectory speed for a move of ``max_dist`` [rad]
        in ``grasp_time`` [s], then call ``then()`` on the Tk thread — exactly
        once, whatever the parameter services do. ``on_plan(plan)`` is called
        before it when the speed was set, and only then: a caller that times the
        move learns the plan's ``min_duration`` only when it is in force.

        The goal used to be published while the set was still in flight, so the
        trajectory could be planned at the previous speed. The cap is read
        first: every controller refuses a speed above its read-only cap, and a
        refused set leaves the previous speed in force.
        """
        names = hand_speed_params(ctrl, GAIN_PARAM_DISPATCH, HAND_JOINT_OWNERS)
        if names is None:
            then()
            return
        speed_param, cap_param = names
        client = self._get_param_client(ctrl)
        if not client.services_are_ready():
            self.get_logger().warn(
                f"{what}: parameter services for /{ctrl} unavailable — {speed_param} not "
                "updated, the goal runs at the controller's current speed"
            )
            then()
            return

        state = {"done": False, "timer": None}

        def _finish() -> None:
            if state["done"]:
                return
            state["done"] = True
            if state["timer"] is not None:
                self.root.after_cancel(state["timer"])
            then()

        def _on_timeout() -> None:
            state["timer"] = None
            if not state["done"]:
                self.get_logger().warn(
                    f"{what}: /{ctrl} did not answer the {speed_param} set within "
                    f"{PRESET_SPEED_TIMEOUT_MS} ms — the goal runs at the controller's "
                    "current speed"
                )
            _finish()

        state["timer"] = self.root.after(PRESET_SPEED_TIMEOUT_MS, _on_timeout)

        def _after_set(plan, ok: bool, reason: str) -> None:
            if state["done"]:
                return
            if ok:
                self.get_logger().info(
                    f"{what}: {speed_param} {describe_plan(plan, grasp_time, max_dist)}"
                )
                self._show_param_value(ctrl, speed_param, plan.speed)
                if on_plan is not None:
                    on_plan(plan)
            else:
                self.get_logger().error(
                    f"{what}: set {speed_param}={plan.speed:.4f} refused ({reason}) — the "
                    "goal runs at the controller's current speed"
                )
            _finish()

        def _after_cap(cap: float | None) -> None:
            if state["done"]:
                return
            if cap is None:
                self.get_logger().warn(
                    f"{what}: /{ctrl} {cap_param} could not be read — speed sent uncapped"
                )
            else:
                self._show_param_value(ctrl, cap_param, cap)
            plan = plan_hand_speed(max_dist, grasp_time, cap)
            future = client.set_parameters_atomically(
                [Parameter(name=speed_param, type_=Parameter.Type.DOUBLE, value=plan.speed)]
            )

            def _on_set_done(fut):
                try:
                    result = fut.result().result
                    ok, reason = bool(result.successful), str(result.reason)
                except Exception as exc:  # noqa: BLE001 — surfaced in the log
                    ok, reason = False, str(exc)
                self.root.after(0, _after_set, plan, ok, reason)

            future.add_done_callback(_on_set_done)

        def _on_cap_done(fut):
            cap = None
            try:
                values = fut.result().values
                # ParameterType 3 = double; an undeclared name answers empty.
                if len(values) == 1 and values[0].type == 3:
                    cap = float(values[0].double_value)
            except Exception as exc:  # noqa: BLE001 — surfaced in the log
                self.get_logger().warn(f"{what}: get {cap_param} failed: {exc}")
            self.root.after(0, _after_cap, cap)

        client.get_parameters([cap_param]).add_done_callback(_on_cap_done)

    # ---- Posture sequence (demo_gui.sequence) --------------------------------

    def _unless_sequence(self, action, what: str):
        """``action`` as a button command that is refused while a sequence
        plays: a goal sent by hand in between would be overwritten by the next
        step, and the run would go on judging "reached" against its own target."""

        def run() -> None:
            if self._sequence_runner.running:
                self.get_logger().warn(
                    f"{what} ignored — a posture sequence is playing (Stop it first)"
                )
                return
            action()

        return run

    def _build_sequence_tab(self, parent: tk.Frame) -> None:
        frame = ttk.LabelFrame(parent, text="Posture Sequence (hand)", padding=4)
        frame.pack(fill="x", expand=False, padx=8, pady=(4, 4))

        def label(row, text: str, padx=(8, 2)) -> None:
            tk.Label(row, text=text, bg="#1e1e2e", fg="#cdd6f4", font=("Segoe UI", 8)).pack(
                side="left", padx=padx
            )

        tk.Label(
            frame,
            text=(
                "Sends the listed presets' HAND targets in order to the active controller. "
                "The arm is not commanded: a preset's controller and robot target are not used.\n"
                "Time = duration of the move to the step, Dwell = rest before the next one "
                "(0.01 s steps). A step ends when its time has passed and the hand is within "
                "the tolerance."
            ),
            bg="#1e1e2e",
            fg="#a6adc8",
            font=("Segoe UI", 8),
            justify="left",
            anchor="w",
        ).pack(fill="x", padx=4, pady=(0, 4))

        tree_frame = tk.Frame(frame, bg="#1e1e2e")
        tree_frame.pack(fill="x", expand=False, padx=4, pady=(0, 4))
        columns = ("preset", "time", "dwell", "next", "note")
        self._sequence_tree = ttk.Treeview(
            tree_frame, columns=columns, show="tree headings", height=8, selectmode="browse"
        )
        self._sequence_tree.heading("#0", text="#", anchor="center")
        self._sequence_tree.heading("preset", text="Preset", anchor="w")
        self._sequence_tree.heading("time", text="Time (s)", anchor="center")
        self._sequence_tree.heading("dwell", text="Dwell (s)", anchor="center")
        self._sequence_tree.heading("next", text="Next %", anchor="center")
        self._sequence_tree.heading("note", text="", anchor="w")
        self._sequence_tree.column("#0", width=40, minwidth=30, anchor="center")
        self._sequence_tree.column("preset", width=200, minwidth=100)
        self._sequence_tree.column("time", width=70, minwidth=50, anchor="center")
        self._sequence_tree.column("dwell", width=70, minwidth=50, anchor="center")
        self._sequence_tree.column("next", width=60, minwidth=50, anchor="center")
        self._sequence_tree.column("note", width=300, minwidth=120)
        scroll = ttk.Scrollbar(tree_frame, orient="vertical", command=self._sequence_tree.yview)
        self._sequence_tree.configure(yscrollcommand=scroll.set)
        self._sequence_tree.pack(side="left", fill="x", expand=True)
        scroll.pack(side="right", fill="y")
        self._sequence_tree.bind("<<TreeviewSelect>>", self._on_sequence_select)

        # ── Step editor ──────────────────────────────────────────────────
        edit_row = tk.Frame(frame, bg="#1e1e2e")
        edit_row.pack(fill="x", padx=4, pady=2)
        label(edit_row, "Preset:", padx=(0, 2))
        self._sequence_preset_var = tk.StringVar()
        self._sequence_preset_combo = ttk.Combobox(
            edit_row, textvariable=self._sequence_preset_var, width=20, state="readonly"
        )
        self._sequence_preset_combo.pack(side="left", padx=2)
        self._sequence_preset_combo.bind("<<ComboboxSelected>>", self._on_sequence_preset_picked)
        label(edit_row, "Time (s):")
        self._sequence_time_spin = ttk.Spinbox(
            edit_row,
            from_=MIN_TIME_S,
            to=MAX_TIME_S,
            increment=0.01,
            format="%.2f",
            width=8,
            justify="center",
        )
        self._sequence_time_spin.set("1.00")
        self._sequence_time_spin.pack(side="left", padx=2)
        label(edit_row, "Dwell (s):")
        self._sequence_dwell_spin = ttk.Spinbox(
            edit_row,
            from_=0.0,
            to=MAX_TIME_S,
            increment=0.01,
            format="%.2f",
            width=8,
            justify="center",
        )
        self._sequence_dwell_spin.set("0.00")
        self._sequence_dwell_spin.pack(side="left", padx=2)
        label(edit_row, "Next %:")
        self._sequence_next_spin = ttk.Spinbox(
            edit_row,
            from_=MIN_NEXT_AT_PCT,
            to=MAX_NEXT_AT_PCT,
            increment=1,
            format="%.0f",
            width=5,
            justify="center",
        )
        self._sequence_next_spin.set(f"{MAX_NEXT_AT_PCT}")
        self._sequence_next_spin.pack(side="left", padx=2)

        self._sequence_edit_buttons = []

        def button(row, text: str, command, style: str = "Preset.TButton", padx=4):
            btn = ttk.Button(row, text=text, style=style, command=command)
            btn.pack(side="left", padx=padx)
            return btn

        # Two rows: the five buttons do not fit beside the fields at the
        # default window width.
        list_row = tk.Frame(frame, bg="#1e1e2e")
        list_row.pack(fill="x", padx=4, pady=2)
        for text, command in (
            ("Add", self._add_sequence_step),
            ("Update", self._update_sequence_step),
            ("Remove", self._remove_sequence_step),
            ("Up", lambda: self._move_sequence_step(-1)),
            ("Down", lambda: self._move_sequence_step(1)),
        ):
            self._sequence_edit_buttons.append(button(list_row, text, command))

        # ── Every step at once ───────────────────────────────────────────
        bulk_row = tk.Frame(frame, bg="#1e1e2e")
        bulk_row.pack(fill="x", padx=4, pady=2)
        label(
            bulk_row,
            "All steps — apply the Time / Dwell / Next % above to every step:",
            padx=(0, 2),
        )
        for text, command in (
            ("Set Time (all)", lambda: self._set_all_sequence_times(time=True)),
            ("Set Dwell (all)", lambda: self._set_all_sequence_times(dwell=True)),
            ("Set Next % (all)", lambda: self._set_all_sequence_times(pct=True)),
        ):
            self._sequence_edit_buttons.append(button(bulk_row, text, command))

        # ── Run ──────────────────────────────────────────────────────────
        run_row = tk.Frame(frame, bg="#1e1e2e")
        run_row.pack(fill="x", padx=4, pady=(6, 2))
        label(run_row, "Tolerance (deg):", padx=(0, 2))
        self._sequence_tolerance_spin = ttk.Spinbox(
            run_row,
            from_=MIN_TOLERANCE_DEG,
            to=MAX_TOLERANCE_DEG,
            increment=0.1,
            format="%.1f",
            width=6,
            justify="center",
        )
        self._sequence_tolerance_spin.set(f"{self._sequence.tolerance_deg:.1f}")
        self._sequence_tolerance_spin.pack(side="left", padx=2)
        self._sequence_play_buttons = [
            button(
                run_row, "Play once", lambda: self._play_sequence(MODE_ONCE), "Send.TButton", 8
            ),
            button(run_row, "Play loop", lambda: self._play_sequence(MODE_LOOP), "Send.TButton"),
        ]
        self._sequence_stop_btn = button(run_row, "Stop", self._stop_sequence)

        self._sequence_status_var = tk.StringVar(value="idle")
        self._sequence_status_label = tk.Label(
            frame,
            textvariable=self._sequence_status_var,
            bg="#1e1e2e",
            fg=GRASP_MODE_FG_UNKNOWN,
            font=("Courier New", 9),
            justify="left",
            anchor="w",
            wraplength=900,
        )
        self._sequence_status_label.pack(fill="x", padx=4, pady=(4, 0))

        self._refresh_sequence_view()
        self._apply_sequence_lock()

    def _refresh_sequence_view(self, select: int | None = None) -> None:
        """Repaint the step table and the preset choices from the model."""
        tree = self._sequence_tree
        if select is None:
            select = self._selected_sequence_index()
        tree.delete(*tree.get_children())
        for i, step in enumerate(self._sequence.steps):
            tree.insert(
                "",
                "end",
                iid=str(i),
                text=str(i + 1),
                values=(
                    step.preset,
                    f"{step.time_s:.2f}",
                    # A step that hands over early never rests.
                    f"{step.dwell_s:.2f}" if step.next_at_pct >= MAX_NEXT_AT_PCT else "—",
                    str(step.next_at_pct),
                    step_problem(step, self._presets, self._shape.hand_dof),
                ),
            )
        names = list(self._presets)
        self._sequence_preset_combo.configure(values=names)
        if self._sequence_preset_var.get() not in self._presets:
            self._sequence_preset_var.set(names[0] if names else "")
        if select is not None and 0 <= select < len(self._sequence.steps):
            tree.selection_set(str(select))
            tree.see(str(select))

    def _selected_sequence_index(self) -> int | None:
        selection = self._sequence_tree.selection()
        return int(selection[0]) if selection else None

    def _on_sequence_select(self, _event=None) -> None:
        """Show the selected row in the editor — not while playing, when the
        selection follows the run and the editor is the operator's."""
        index = self._selected_sequence_index()
        if index is None or self._sequence_runner.running:
            return
        # A repaint re-selects the row; that must not replace what the operator
        # is typing. Only a selection of ANOTHER row loads the editor.
        if index == self._sequence_editor_row or index >= len(self._sequence.steps):
            return
        self._sequence_editor_row = index
        step = self._sequence.steps[index]
        if step.preset in self._presets:
            self._sequence_preset_var.set(step.preset)
        self._sequence_time_spin.set(f"{step.time_s:.2f}")
        self._sequence_dwell_spin.set(f"{step.dwell_s:.2f}")
        self._sequence_next_spin.set(f"{step.next_at_pct}")

    def _on_sequence_preset_picked(self, _event=None) -> None:
        """Offer the picked preset's own grasp_time as the step's time."""
        data = self._presets.get(self._sequence_preset_var.get())
        if data is None:
            return
        with contextlib.suppress(TypeError, ValueError):
            self._sequence_time_spin.set(f"{clamp_time(float(data.get('grasp_time', 1.0))):.2f}")

    def _sequence_spin_value(self, spin, what: str, clamp, fmt: str = "{:.2f}") -> float | None:
        """A Spinbox's number, clamped and written back; None (and a dialog)
        when it is not a number."""
        try:
            value = float(spin.get())
            if not math.isfinite(value):
                raise ValueError(value)
        except ValueError:
            messagebox.showerror("Invalid Input", f"{what} must be a number.")
            return None
        value = clamp(value)
        spin.set(fmt.format(value))
        return value

    def _sequence_editor_step(self) -> SequenceStep | None:
        preset = self._sequence_preset_var.get()
        if preset not in self._presets:
            messagebox.showwarning("No Preset", "Pick a preset for the step.")
            return None
        time_s = self._sequence_spin_value(self._sequence_time_spin, "Time", clamp_time)
        if time_s is None:
            return None
        dwell_s = self._sequence_spin_value(self._sequence_dwell_spin, "Dwell", clamp_dwell)
        if dwell_s is None:
            return None
        pct = self._sequence_spin_value(
            self._sequence_next_spin, "Next %", clamp_next_at_pct, "{:.0f}"
        )
        if pct is None:
            return None
        return SequenceStep(preset, time_s, dwell_s, int(pct))

    def _commit_sequence(
        self, steps=None, select: int | None = None, tolerance_deg: float | None = None
    ) -> None:
        """Replace the list (and/or the tolerance), save it and repaint."""
        self._sequence = SequenceFile(
            self._sequence.steps if steps is None else tuple(steps),
            self._sequence.tolerance_deg if tolerance_deg is None else tolerance_deg,
        )
        try:
            save_sequence_file(self._sequence_path, self._sequence)
        except OSError as exc:
            self.get_logger().error(f"Failed to save the posture sequence: {exc}")
        self._sequence_editor_row = None  # the rows changed: show the selected one again
        self._refresh_sequence_view(select)

    def _sequence_edit_refused(self) -> bool:
        return self._sequence_runner.running

    def _add_sequence_step(self) -> None:
        """Insert the editor's step after the selected row (at the end without one)."""
        if self._sequence_edit_refused():
            return
        step = self._sequence_editor_step()
        if step is None:
            return
        steps = list(self._sequence.steps)
        index = self._selected_sequence_index()
        at = len(steps) if index is None else index + 1
        steps.insert(at, step)
        self._commit_sequence(steps, at)

    def _update_sequence_step(self) -> None:
        if self._sequence_edit_refused():
            return
        index = self._selected_sequence_index()
        if index is None:
            messagebox.showwarning("No Selection", "Select a step first.")
            return
        step = self._sequence_editor_step()
        if step is None:
            return
        steps = list(self._sequence.steps)
        steps[index] = step
        self._commit_sequence(steps, index)

    def _remove_sequence_step(self) -> None:
        if self._sequence_edit_refused():
            return
        index = self._selected_sequence_index()
        if index is None:
            messagebox.showwarning("No Selection", "Select a step first.")
            return
        steps = list(self._sequence.steps)
        del steps[index]
        self._commit_sequence(steps, min(index, len(steps) - 1))

    def _move_sequence_step(self, offset: int) -> None:
        if self._sequence_edit_refused():
            return
        index = self._selected_sequence_index()
        if index is None:
            return
        steps, at = moved(self._sequence.steps, index, offset)
        self._commit_sequence(steps, at)

    def _set_all_sequence_times(
        self, *, time: bool = False, dwell: bool = False, pct: bool = False
    ) -> None:
        """Give every step the editor's Time, Dwell and/or Next %."""
        if self._sequence_edit_refused() or not self._sequence.steps:
            return
        time_s = dwell_s = next_at_pct = None
        if time:
            time_s = self._sequence_spin_value(self._sequence_time_spin, "Time", clamp_time)
            if time_s is None:
                return
        if dwell:
            dwell_s = self._sequence_spin_value(self._sequence_dwell_spin, "Dwell", clamp_dwell)
            if dwell_s is None:
                return
        if pct:
            value = self._sequence_spin_value(
                self._sequence_next_spin, "Next %", clamp_next_at_pct, "{:.0f}"
            )
            if value is None:
                return
            next_at_pct = int(value)
        self._commit_sequence(with_all_times(self._sequence.steps, time_s, dwell_s, next_at_pct))

    def _apply_sequence_lock(self) -> None:
        """Editing and Play are off while a run plays; Stop is on only then."""
        running = self._sequence_runner.running
        idle_state = "disabled" if running else "normal"
        for widget in (*self._sequence_edit_buttons, *self._sequence_play_buttons):
            widget.config(state=idle_state)
        for spin in (
            self._sequence_time_spin,
            self._sequence_dwell_spin,
            self._sequence_next_spin,
            self._sequence_tolerance_spin,
        ):
            spin.config(state=idle_state)
        self._sequence_preset_combo.config(state="disabled" if running else "readonly")
        self._sequence_stop_btn.config(state="normal" if running else "disabled")

    def _sequence_start_block(self, ctrl: str) -> str:
        """Why a run must not start on ``ctrl`` ("" = it may)."""
        if self.estop_active:
            return "E-STOP is active"
        if self._shape.hand_dof == 0:
            return "this profile has no hand"
        if not ctrl:
            return "no active controller has been reported yet"
        if ctrl in NO_EXTERNAL_COMMAND_CONTROLLERS:
            return f"{ctrl} accepts no external target"
        if self._toggle_in_flight:
            return "a preset toggle is still in flight"
        if reason := self._hand_goal_block():
            return reason
        with self._owned_topics_lock:
            if not self._toggle_publishers_matched(ctrl, False):
                return f"the hand goal publisher is not bound to /{ctrl} and subscribed to yet"
        if self._hand_state_stamp is None:
            return "no hand joint state has been received yet"
        return ""

    def _sequence_run_block(self) -> str:
        """Why the playing run must end now ("" = go on)."""
        if self.estop_active:
            return "E-STOP is active"
        if self._active_ctrl != self._sequence_ctrl:
            return (
                f"the active controller changed from {self._sequence_ctrl} to "
                f"{self._active_ctrl or 'none'}"
            )
        return self._hand_goal_block()

    def _play_sequence(self, mode: str) -> None:
        runner = self._sequence_runner
        if runner.running:
            return
        tolerance = self._sequence_spin_value(
            self._sequence_tolerance_spin, "Tolerance", clamp_tolerance, "{:.1f}"
        )
        if tolerance is None:
            return
        if tolerance != self._sequence.tolerance_deg:
            self._commit_sequence(tolerance_deg=tolerance)
        ctrl = self._active_ctrl
        steps, failure = resolve_steps(self._sequence.steps, self._presets, self._shape.hand_dof)
        # A controller that restarts every goal from rest gains nothing from
        # an early handover: it would only cut each move short.
        blend = ctrl in HAND_JOINT_OWNERS
        failure = (
            failure
            or self._sequence_start_block(ctrl)
            or runner.start(steps, mode, tolerance, self._shape.hand_motor_names, blend=blend)
        )
        if failure:
            self._sequence_message = f"not started — {failure}"
            self.get_logger().warn(f"Posture sequence not started — {failure}")
            self._paint_sequence(ok=False)
            return
        self._sequence_ctrl = ctrl
        self._sequence_toggle_warned = False
        self.get_logger().info(
            f"Posture sequence: playing {len(steps)} steps ({mode}) on {ctrl}, "
            f"tolerance {tolerance:.1f} deg"
        )
        self._sequence_note = ""
        notes = []
        if not blend and any(s.next_at_pct < MAX_NEXT_AT_PCT for s in steps):
            notes.append(f"next % ignored on {ctrl} (it restarts every goal from rest)")
        # Once: the last step settles anyway (the runner's rule) — only a loop
        # can run with no step that checks the hand.
        if mode == MODE_LOOP and (problem := settle_problem(steps)):
            notes.append(problem)
        if notes:
            note = "; ".join(notes)
            self._sequence_note = note
            self.get_logger().warn(f"Posture sequence: {note}")
        self._apply_sequence_lock()
        # One tick chain: a tick left over from the previous run must not
        # run beside the one started here.
        if self._sequence_after is not None:
            self.root.after_cancel(self._sequence_after)
        self._sequence_tick()

    def _stop_sequence(self) -> None:
        """No further step is sent. A trajectory already started runs to its end."""
        self._sequence_runner.stop()

    def _sequence_tick(self) -> None:
        """Run loop on the Tk thread; reschedules itself while a run plays."""
        self._sequence_after = None
        runner = self._sequence_runner
        try:
            now = time.monotonic()
            stamp = self._hand_state_stamp
            step = runner.tick(
                now,
                list(self.current_hand_positions),
                None if stamp is None else now - stamp,
                self._sequence_run_block(),
            )
            if step is not None:
                self._send_sequence_step(step, runner.token)
            if runner.running:
                self._paint_sequence()
                self._sequence_after = self.root.after(SEQUENCE_TICK_MS, self._sequence_tick)
        except Exception as exc:
            # An exception here would otherwise leave the tab locked for good.
            runner.stop(f"stopped by an internal error ({exc!r})")
            self._sequence_finished()
            raise
        if not runner.running:
            self._sequence_finished()

    def _sequence_finished(self) -> None:
        runner = self._sequence_runner
        self._sequence_message = runner.result
        # Unlock before anything that can raise: a locked tab outlives the run.
        self._apply_sequence_lock()
        self._paint_sequence(ok=not runner.aborted)
        text = f"Posture sequence {runner.result} ({runner.cycle} full cycles)"
        # Two call sites: rclpy refuses one that changes severity between calls.
        if runner.aborted:
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)

    def _paint_sequence(self, ok: bool | None = None) -> None:
        """Status line and the row being played; dirty-checked, the run loop
        calls this every tick."""
        runner = self._sequence_runner
        running = runner.running
        if running:
            text = runner.status(time.monotonic())
            if self._sequence_note:
                text += f" [{self._sequence_note}]"
        else:
            text = self._sequence_message or "idle"
        fg = _result_fg(None if running else ok)
        painted = (text, fg, runner.index if running else -1)
        if painted == self._sequence_painted:
            return
        previous = self._sequence_painted
        self._sequence_painted = painted
        self._sequence_status_var.set(text)
        self._sequence_status_label.config(fg=fg)
        if running and (previous is None or previous[2] != runner.index):
            self._sequence_tree.selection_set(str(runner.index))
            self._sequence_tree.see(str(runner.index))

    def _send_sequence_step(self, step, token: int) -> None:
        """Send one step's hand target: set the speed its time asks for, then
        publish — from the completion of the set, like a preset send. The
        runner hears back exactly once (``on_sent``), published or not."""
        runner = self._sequence_runner
        ctrl = self._sequence_ctrl
        what = f"Sequence '{step.preset}' ({runner.index + 1})"
        max_dist = 0.0
        for target, current in zip(step.target_rad, self.current_hand_positions, strict=False):
            max_dist = max(max_dist, abs(target - current))

        hand_msg = RobotTarget()
        hand_msg.goal_type = "joint"
        hand_msg.joint_names = list(self._shape.hand_motor_names)
        hand_msg.joint_target = list(step.target_rad)

        planned: dict[str, float | None] = {"min_duration": None}

        def _on_plan(plan) -> None:
            planned["min_duration"] = plan.min_duration

        def _send_step_goal() -> None:
            """Tk thread, once the speed set has answered (or was skipped):
            whatever could have changed meanwhile is asked again."""
            if not runner.awaiting(token):
                return  # stopped while the speed was being set — nothing goes out
            refusal = self._sequence_run_block()
            if not refusal and self.hand_cmd_pub is None:
                refusal = "the hand goal publisher is not bound"
            if not refusal:
                refusal = self._publish_hand(hand_msg, what)
            runner.on_sent(token, time.monotonic(), refusal, planned["min_duration"])

        self._set_hand_speed_then(
            ctrl, max_dist, step.time_s, what, _send_step_goal, on_plan=_on_plan
        )

    def _confirm_preset_overwrite(self, name: str) -> bool:
        """True if saving under ``name`` may proceed — either the name is new,
        or the user confirmed overwriting the existing preset."""
        if name not in self._presets:
            return True
        return messagebox.askyesno(
            "Confirm Overwrite", f"Preset '{name}' already exists. Overwrite it?"
        )

    def _save_current_as_preset(self):
        name = self._preset_name_entry.get().strip()
        if not name:
            messagebox.showwarning("Missing Name", "Enter a preset name.")
            return
        try:
            grasp_time = float(self._preset_time_entry.get())
        except ValueError:
            messagebox.showerror("Invalid Time", "Grasp time must be a number.")
            return

        positions_deg = [math.degrees(v) for v in self.current_hand_positions]
        preset_data = {
            "type": self._preset_type_var.get(),
            "positions_deg": [round(v, 2) for v in positions_deg],
            "grasp_time": round(grasp_time, 3),
        }
        if self._profile.side:
            preset_data[PRESET_SIDE_KEY] = self._profile.side
        if self._preset_include_robot_var.get():
            ctrl = self._preset_ctrl_var.get()
            goal_type = self._preset_goal_type_var.get()
            preset_data["controller"] = ctrl
            preset_data["robot_goal_type"] = goal_type
            if goal_type == "joint":
                preset_data["robot_target"] = [
                    round(math.degrees(v), 4) for v in self.current_positions
                ]
            else:
                # #292: a task preset saved from an unsettled frame records a
                # pose in an unknown frame and is silently wrong every time it
                # is replayed afterwards. Refuse rather than persist it.
                if not self._task_pose_valid:
                    messagebox.showwarning(
                        "Frame Not Settled",
                        "The active controller's task control frame has not settled, so the "
                        "current pose cannot be saved as a task preset. Wait until the task "
                        "state shows a live pose and try again.",
                    )
                    return
                preset_data["robot_target"] = [
                    round(v, 4) if i < 3 else round(math.degrees(v), 4)
                    for i, v in enumerate(self.current_task_positions)
                ]
        if not self._confirm_preset_overwrite(name):
            return
        self._presets[name] = preset_data
        self._save_presets_to_file()
        self._refresh_preset_tree()
        self.get_logger().info(f"Saved preset '{name}' from current positions")

    def _save_target_as_preset(self):
        name = self._preset_name_entry.get().strip()
        if not name:
            messagebox.showwarning("Missing Name", "Enter a preset name.")
            return
        try:
            grasp_time = float(self._preset_time_entry.get())
        except ValueError:
            messagebox.showerror("Invalid Time", "Grasp time must be a number.")
            return
        try:
            positions_deg = [float(e.get()) for e in self._hand_target_entries]
        except ValueError:
            messagebox.showerror("Invalid Input", "Hand target entries contain invalid values.")
            return

        preset_data = {
            "type": self._preset_type_var.get(),
            "positions_deg": [round(v, 2) for v in positions_deg],
            "grasp_time": round(grasp_time, 3),
        }
        if self._profile.side:
            preset_data[PRESET_SIDE_KEY] = self._profile.side
        if self._preset_include_robot_var.get():
            ctrl = self._preset_ctrl_var.get()
            goal_type = self._preset_goal_type_var.get()
            preset_data["controller"] = ctrl
            preset_data["robot_goal_type"] = goal_type
            if goal_type == "joint":
                try:
                    preset_data["robot_target"] = [
                        round(float(e.get()), 4) for e in self._joint_target_entries
                    ]
                except ValueError:
                    messagebox.showerror(
                        "Invalid Input", "Joint target entries contain invalid values."
                    )
                    return
            else:
                try:
                    preset_data["robot_target"] = self._task_entries_as_root_preset()
                except ValueError:
                    messagebox.showerror(
                        "Invalid Input", "Task target entries contain invalid values."
                    )
                    return
        if not self._confirm_preset_overwrite(name):
            return
        self._presets[name] = preset_data
        self._save_presets_to_file()
        self._refresh_preset_tree()
        self.get_logger().info(f"Saved preset '{name}' from target entries")

    def _mirror_profile(self) -> RobotProfile:
        return ROBOT_PROFILES[self._profile.mirror_robot]

    def _import_mirrored_presets(self):
        """The other hand's presets, mirrored joint by joint into this hand's
        (RobotProfile.mirror_signs), and optionally its sequence — the same
        preset names, so a sequence written for one hand plays on the other."""
        other = self._mirror_profile()
        token = other.preset_token()
        source_path = _resolve_preset_path(token)
        shipped_sequence = None
        try:
            with open(source_path) as f:
                source = json.load(f)
        except FileNotFoundError as exc:
            # The other hand has no working copy here: it would start on its
            # shipped one, so that is what it has.
            source, shipped_sequence = self._shipped_of(self._profile.mirror_robot)
            if source is None:
                messagebox.showwarning(
                    "Import Mirrored", f"No presets of '{self._profile.mirror_robot}': {exc}"
                )
                return
            source_path = f"the shipped presets of '{self._profile.mirror_robot}'"
        except (OSError, json.JSONDecodeError) as exc:
            messagebox.showwarning(
                "Import Mirrored", f"No presets of '{self._profile.mirror_robot}': {exc}"
            )
            return
        if not isinstance(source, dict):
            messagebox.showwarning("Import Mirrored", f"{source_path} holds no preset table.")
            return
        mirrored, skipped = mirror_presets(
            source, self._profile.mirror_signs, other.side, self._profile.side
        )
        if not mirrored:
            messagebox.showwarning(
                "Import Mirrored", f"Nothing to import from {source_path} (skipped: {skipped})."
            )
            return
        clashes = sorted(set(mirrored) & set(self._presets))
        if clashes and not messagebox.askyesno(
            "Import Mirrored",
            f"{len(clashes)} preset(s) already exist here: {', '.join(clashes)}.\n"
            "Overwrite them? (No = import only the new names)",
        ):
            mirrored = {k: v for k, v in mirrored.items() if k not in clashes}
        if mirrored:
            self._presets.update(mirrored)
            self._save_presets_to_file()
            self._refresh_preset_tree()
        self.get_logger().info(
            f"Imported {len(mirrored)} mirrored preset(s) from {source_path}"
            + (
                f"; kept this hand's {clashes}"
                if clashes and not set(clashes) & set(mirrored)
                else ""
            )
            + (f"; skipped {skipped}" if skipped else "")
        )
        sequence_path = os.path.join(
            os.path.dirname(self._preset_path), f"demo_gui_sequences_{token}.json"
        )
        sequence = load_sequence_file(sequence_path)
        if shipped_sequence is not None and not os.path.exists(sequence_path):
            sequence = normalize_sequence_file(shipped_sequence)
        if sequence.steps and messagebox.askyesno(
            "Import Mirrored",
            f"Also replace this hand's sequence ({len(self._sequence.steps)} step(s)) with "
            f"'{self._profile.mirror_robot}''s ({len(sequence.steps)} step(s))?",
        ):
            self._commit_sequence(sequence.steps, tolerance_deg=sequence.tolerance_deg)
            self.get_logger().info(f"Copied the sequence of {sequence_path}")

    def _delete_preset(self):
        result = self._get_selected_preset()
        if result is None:
            return
        name, _ = result
        if not messagebox.askyesno("Confirm Delete", f"Delete preset '{name}'?"):
            return
        del self._presets[name]
        self._save_presets_to_file()
        self._refresh_preset_tree()
        self.get_logger().info(f"Deleted preset '{name}'")

    def shutdown_cleanup(self):
        """Tear down ROS entities (catalog timer/client + node). MUST run on
        the main thread after ``rclpy.spin`` has returned — destroying entities
        that the running executor owns from another thread contends with the
        executor's wait-set locks and can hang. Idempotent; wrapped by callers
        in ``contextlib.suppress`` so a partial teardown never blocks exit."""
        with contextlib.suppress(Exception):
            self._catalog.stop()
        with contextlib.suppress(Exception):
            self.destroy_node()

    def _on_close(self):
        """Window-close handler — runs on the Tk (daemon) thread. Do the
        minimum here: close the window (ends mainloop) and signal the main
        thread's ``rclpy.spin`` to return via the thread-safe ``try_shutdown``.
        ROS-entity teardown is deferred to main()'s finally on the main thread;
        doing it here raced the still-spinning executor and left ``ros2 run``
        alive because ``try_shutdown`` — the only thing that wakes spin — was
        sequenced after a teardown that could hang."""
        # A speed set still in flight must not publish a step after the close.
        self._sequence_runner.stop("stopped — the window was closed")
        with contextlib.suppress(Exception):
            self.root.destroy()
        # Thread-safe; wakes rclpy.spin on the main thread, which then runs the
        # ROS teardown in main()'s finally (shutdown_cleanup).
        rclpy.try_shutdown()


def _parse_args(argv):
    """Parse the GUI's own flags from ``argv`` (ROS args already removed).

    ``--robot <key>`` plus convenience aliases ``--ur5e`` / ``--p1b`` /
    ``--iiwa`` / ``--g1`` that map onto the canonical ``config/<key>/`` names.
    Unknown keys are not rejected here — ``RobotProfile.for_robot`` validates
    and raises so the error surfaces in one place.

    ``--session <dir>`` names the session directory whose controller logs the
    multi-frame controller's status readout follows. Without it the GUI uses
    ``$RTC_SESSION_DIR`` and then the newest session under the logging root.
    """
    parser = argparse.ArgumentParser(prog="demo_controller_gui")
    parser.add_argument(
        "--robot",
        default="ur5e_p1a",
        help="robot profile selecting arm/hand joint schema + TCP frames "
        "(ur5e_p1a | ur5e_p1b | iiwa7_leap | g1_p1b | g1_loco | b7_loco | p2 | p2_left)",
    )
    parser.add_argument(
        "--session",
        default=None,
        help="session directory to read the multi-frame controller's per-tick log from "
        "(default: $RTC_SESSION_DIR, then the newest session)",
    )
    parser.add_argument(
        "--ur5e",
        dest="robot",
        action="store_const",
        const="ur5e_p1a",
        help="alias for --robot ur5e_p1a",
    )
    parser.add_argument(
        "--p1b",
        dest="robot",
        action="store_const",
        const="ur5e_p1b",
        help="alias for --robot ur5e_p1b",
    )
    parser.add_argument(
        "--iiwa",
        dest="robot",
        action="store_const",
        const="iiwa7_leap",
        help="alias for --robot iiwa7_leap",
    )
    parser.add_argument(
        "--g1",
        dest="robot",
        action="store_const",
        const="g1_p1b",
        help="alias for --robot g1_p1b",
    )
    return parser.parse_args(argv)


def _parse_robot_arg(argv):
    """The ``--robot`` value of ``argv`` (see ``_parse_args``)."""
    return _parse_args(argv).robot


def main(args=None):
    rclpy.init(args=args)
    # ROS strips its own args inside rclpy.init; remove_ros_args drops them
    # (and argv[0]) so argparse sees only the GUI's own flags.
    raw = sys.argv if args is None else args
    cli = _parse_args(remove_ros_args(raw)[1:])
    try:
        node = DemoControllerGUI(robot=cli.robot, session_dir=cli.session)
    except ValueError as exc:
        print(f"demo_controller_gui: {exc}", file=sys.stderr)
        rclpy.try_shutdown()
        return
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        # All ROS teardown happens here on the main thread, after spin has
        # returned — whether shutdown was initiated by Ctrl-C (SIGINT →
        # context shutdown) or by the window-X path (_on_close →
        # try_shutdown). The executor is no longer running, so destroying the
        # catalog timer/client + node no longer races it. Unconditional
        # (no `if rclpy.ok()`) so the window-X path — where the context is
        # already shut down — still destroys the node exactly once.
        node.shutdown_cleanup()
        # try_shutdown silently no-ops if the context is already shut
        # down by _on_close (window-X path); plain shutdown() would
        # raise rclpy.handle.InvalidHandle in that race.
        rclpy.try_shutdown()
