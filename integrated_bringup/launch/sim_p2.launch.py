"""
sim_p2.launch.py — MuJoCo simulation launch file for one proto2 hand on its
own, right (default) or left (hand_joint_controller: joint goals + model
feedforward torque)
======================================================

Usage:
  # Default (uses YAML config): the right hand, config/p2
  ros2 launch integrated_bringup sim_p2.launch.py

  # The left hand: config/p2_left (device group p2_left, /p2/left/* topics)
  ros2 launch integrated_bringup sim_p2.launch.py side:=left

  # Headless mode (no display)
  ros2 launch integrated_bringup sim_p2.launch.py enable_viewer:=false

  # Viewer on, but world-changing keys / Ctrl+drag ignored (evaluation runs)
  ros2 launch integrated_bringup sim_p2.launch.py viewer_input_enabled:=false

  # No CPU shield / pinning (CI, or a machine without passwordless sudo)
  ros2 launch integrated_bringup sim_p2.launch.py use_cpu_affinity:=false

  # max_rtf override
  ros2 launch integrated_bringup sim_p2.launch.py max_rtf:=10.0

  # Scene overlay: a params file layered on top of mujoco_simulator.yaml.
  # This profile ships none, so pass a path.
  ros2 launch integrated_bringup sim_p2.launch.py sim_overlay:=/path/to/overlay.yaml

  # Measurement lanes: per-step clock phase + ball contact truth, written to
  # <session>/sim/{clock_lane,ball_contact_lane}.csv
  ros2 launch integrated_bringup sim_p2.launch.py sim_lanes:=true

Nodes launched:
  1. mujoco_simulator_node     — MuJoCo physics simulator
  2. integrated_rt_controller  — 500Hz controller (CV-based wakeup in sim mode)

One device group: `p2_right` (the proto2 right hand, 10 actuated joints, its
four-bar loops closed in the plant and in the controller's model), or
`p2_left` with `side:=left` — one hand per bringup, because the controller
manager's topics and services are absolute names. The hand is
mounted fingers up and the simulator's position servos run at a deliberately
LOW gain (config/p2/mujoco_simulator.yaml): the one controller this profile
ships, hand_joint_controller, sends `pd_feedforward` — a joint reference plus
the model's dynamics torque — and the hold gate of docs/hand-joint-controller.md is
that the fingers do not sag with it and do without it
(`ros2 param set /hand_joint_controller/hand_joint_controller
dynamics_feedforward.enabled false`).
`enable_mpc` selects the CPU layout and nothing else here, and defaults to
false.

The robot model (URDF + MJCF) is the private `hand_description` package's,
named by the YAML alone (package:// URIs in config/p2): this package takes no
dependency on it, and without it installed the two nodes do not start. There is
no public surrogate for this hand.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.substitutions import FindPackageShare
from lifecycle_msgs.msg import Transition

from integrated_bringup.sim_lanes import sim_lane_overrides, sim_lanes_argument_description
from integrated_bringup.sim_overlay import (
    resolve_sim_overlay,
    sim_overlay_argument_description,
)
from rtc_tools.launch import cpu_shield as shield
from rtc_tools.launch.pinning import pin_dds_threads_to_slot, pin_process_to_slot
from rtc_tools.launch.session import max_log_sessions_from_yaml, open_session
from rtc_tools.launch.thread_layout import get_rt_callback_core, get_sim_core
from rtc_tools.launch.trace_action import make_trace_action

PROFILE = "p2"
# side:= → the config profile that holds that hand. PROFILE (the right hand)
# also supplies the build-time argument defaults below; the two profiles keep
# those values equal (test_hand_overlay_topics:
# test_p2_sides_agree_on_the_launch_build_time_values).
SIDE_PROFILES = {"right": PROFILE, "left": "p2_left"}


def launch_setup(context, *args, **kwargs):
    """Setup function executed with launch context for conditional parameter loading."""
    profile = SIDE_PROFILES[LaunchConfiguration("side").perform(context)]

    # ── Session directory (YYMMDD_HHMMSS) ────────────────────────────────────
    session = open_session(context)
    session_dir = session.directory

    # ── Package paths ─────────────────────────────────────────────────────────
    pkg_sim = FindPackageShare("rtc_mujoco_sim")
    pkg_bringup = FindPackageShare("integrated_bringup")

    # MuJoCo sim params: agnostic defaults + solver SSoT (rtc_mujoco_sim/
    # config/solver_param.yaml) + this robot's robot_response groups, joint
    # names, topics, model_path (integrated_bringup/config/p2/
    # mujoco_simulator.yaml — overlaid on top).
    sim_default = PathJoinSubstitution([pkg_sim, "config", "solver_param.yaml"])
    sim_config = PathJoinSubstitution([pkg_bringup, "config", profile, "mujoco_simulator.yaml"])
    # Mode-agnostic base (URDF/model topology, rosters, limits, control_rate);
    # sim.yaml overlays only the sim-specific delta on top.
    base_config = PathJoinSubstitution([pkg_bringup, "config", profile, "_base.yaml"])
    ctrl_config = PathJoinSubstitution([pkg_bringup, "config", profile, "sim.yaml"])

    # ── Build simulator parameters (defaults → robot YAML → overlay → CLI) ──
    # The overlay sits between the shipped YAML and the per-argument overrides
    # so it can replace the scene while `model_path:=` & co. still win over it.
    # Both nodes get it; each reads only its own section.
    sim_overlay = resolve_sim_overlay(LaunchConfiguration("sim_overlay").perform(context), profile)
    sim_params = [sim_default, sim_config]
    if sim_overlay is not None:
        sim_params.append(sim_overlay)
    sim_overrides = {}

    # Check each launch argument - only add to overrides if explicitly provided
    model_path = LaunchConfiguration("model_path").perform(context)
    if model_path != "":
        sim_overrides["model_path"] = model_path

    enable_viewer = LaunchConfiguration("enable_viewer").perform(context)
    if enable_viewer != "":
        sim_overrides["enable_viewer"] = enable_viewer.lower() in ("true", "1", "yes")

    viewer_input_enabled = LaunchConfiguration("viewer_input_enabled").perform(context)
    if viewer_input_enabled != "":
        sim_overrides["viewer_input_enabled"] = viewer_input_enabled.lower() in (
            "true",
            "1",
            "yes",
        )

    sync_timeout_ms = LaunchConfiguration("sync_timeout_ms").perform(context)
    if sync_timeout_ms != "":
        sim_overrides["sync_timeout_ms"] = float(sync_timeout_ms)

    sync_timeout_armed_ms = LaunchConfiguration("sync_timeout_armed_ms").perform(context)
    if sync_timeout_armed_ms != "":
        sim_overrides["sync_timeout_armed_ms"] = float(sync_timeout_armed_ms)

    max_rtf = LaunchConfiguration("max_rtf").perform(context)
    if max_rtf != "":
        sim_overrides["max_rtf"] = float(max_rtf)

    use_yaml_servo_gains = LaunchConfiguration("use_yaml_servo_gains").perform(context)
    if use_yaml_servo_gains != "":
        sim_overrides["use_yaml_servo_gains"] = use_yaml_servo_gains.lower() in (
            "true",
            "1",
            "yes",
        )

    # ── Measurement lanes — integrated_bringup.sim_lanes ─────────────
    sim_overrides.update(
        sim_lane_overrides(LaunchConfiguration("sim_lanes").perform(context), session_dir)
    )

    # ── control_rate ─────────────────────────────────────
    import yaml

    try:
        # control_rate is mode-agnostic → SSoT lives in _base.yaml. Read from
        # _base so the simulator's rate stays locked to the RT node's rate
        # instead of silently defaulting to 500.0.
        ctrl_yaml_path = os.path.join(
            get_package_share_directory("integrated_bringup"), "config", profile, "_base.yaml"
        )
        with open(ctrl_yaml_path) as f:
            ctrl_yaml = yaml.safe_load(f)
        control_rate = (
            ctrl_yaml.get("/**", {}).get("ros__parameters", {}).get("control_rate", 500.0)
        )
        sim_overrides["control_rate"] = float(control_rate)
    except Exception:
        sim_overrides["control_rate"] = 500.0

    if sim_overrides:
        sim_params.append(sim_overrides)

    # ── Build controller parameters (YAML + overrides + launch args) ──────────
    ctrl_params = [base_config, ctrl_config, sim_config]
    if sim_overlay is not None:
        ctrl_params.append(sim_overlay)
    ctrl_overrides = {}

    # Same number the launch pruned with: the RT node prunes this tree again in
    # on_configure, and two independent numbers made the effective retention
    # min(launch, node) (#402).
    ctrl_overrides["max_log_sessions"] = session.max_sessions
    # `enable_mpc` picks the CPU layout profile. It reaches no controller
    # parameter on this profile: neither controller it ships has an MPC thread.
    enable_mpc = LaunchConfiguration("enable_mpc").perform(context)
    # One mapping for both consumers: the cset shield and the controller's
    # activation gate must agree on which profile is in force (#350).
    layout_profile = shield.resolve_layout_profile(
        LaunchConfiguration("layout_profile").perform(context), enable_mpc
    )

    # The controller refuses to activate a structurally MPC-enabled config under
    # a profile that dropped the MPC cores — otherwise the shield hands those
    # cores back while a SCHED_FIFO thread still runs on one (#350).
    ctrl_overrides["rt_layout_profile"] = layout_profile

    # Optional: override initial_controller
    initial_controller = LaunchConfiguration("initial_controller").perform(context)
    if initial_controller != "":
        ctrl_overrides["initial_controller"] = initial_controller

    if ctrl_overrides:
        ctrl_params.append(ctrl_overrides)

    # ── CPU Shield (Tier 1 only for simulation) ───────────────────────────────
    use_affinity = LaunchConfiguration("use_cpu_affinity").perform(context)
    # $RTC_SESSION_DIR + $RTC_RUN_ID, built by open_session above.
    actions = list(session.actions)

    # Issue #405: attaching a task to a cpuset overwrites that task's affinity
    # with the cpuset mask, so any pin applied before `cset shield` lands is
    # silently replaced. Everything below therefore waits for the shield action
    # to EXIT rather than starting beside it. When the shield is not built at
    # all (use_cpu_affinity:=false) there is no exit event to wait for, so the
    # same list is appended directly — sim decides in Python, unlike the robot
    # launches which need enable_cpu_shield(gated=False, pin_enabled=...).
    shield_action = None
    post_shield = []
    if use_affinity.lower() in ("true", "1", "yes"):
        # Same as the other sim launches.  The helper probes whether sudo will
        # run *the shield* without a password (`sudo -n -l "$SHIELD" ...`, #386 B)
        # before invoking it: launch's stdin isn't a tty, so an interactive sudo
        # prompt would silently hang and leave the cores un-isolated — better to
        # warn loudly and skip.
        enable_sim_cpu_shield = shield.enable_cpu_shield(
            "--sim",
            log_prefix="[SIM]",
            gated=False,
            layout_profile=layout_profile,
        )
        actions.append(enable_sim_cpu_shield)
        shield_action = enable_sim_cpu_shield

    # ── Node 1: MuJoCo Simulator (LifecycleNode) ────────────────────────────
    # `namespace=''` is required by launch_ros >= jazzy (keyword-only arg in
    # LifecycleNode.__init__); earlier ROS distros defaulted it implicitly.
    mujoco_node = LifecycleNode(
        package="rtc_mujoco_sim",
        executable="mujoco_simulator_node",
        name="mujoco_simulator",
        namespace="",
        output="screen",
        emulate_tty=True,
        parameters=sim_params,
    )

    # ── Node 2: Custom Controller (LifecycleNode) ─────────────────────────
    # Node name = executable name (= "integrated_rt_controller"). The robot-specific
    # bringup owns runtime identity; rtc_controller_manager is library-only.
    # See agent_docs/design-principles.md.
    rt_controller_node = LifecycleNode(
        package="integrated_bringup",
        executable="integrated_rt_controller",
        name="integrated_rt_controller",
        namespace="",
        output="screen",
        emulate_tty=True,
        parameters=ctrl_params,
        # Aligator's contact_rich MPC (gar StageFactor / ArenaMatrix) requires
        # mimalloc as the process allocator: it performs aligned/interior frees
        # that glibc free() aborts on ("free(): invalid pointer"), crashing the
        # WBC handler-MPC on grasp closure (contact_light → contact_rich swap).
        # libmimalloc is otherwise only *partially* adopted (transitive link
        # overrides C++ new/delete but not C malloc/free + Eigen) → cross-
        # allocator free. Preload it so the allocator is uniform. Bare soname
        # resolves via LD_LIBRARY_PATH (deps/install/lib).
        # TODO(rt-validate): confirm no RT-loop jitter regression on real
        # hardware before relying on this in production.
        additional_env={"LD_PRELOAD": "libmimalloc.so.2"},
    )

    # ── Lifecycle chain: mujoco configure→activate → integrated_rt_controller configure→activate
    mujoco_auto_activate = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=mujoco_node,
            start_state="configuring",
            goal_state="inactive",
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=lambda n: n == mujoco_node,
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        )
    )
    chain_rt_after_mujoco = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=mujoco_node,
            start_state="activating",
            goal_state="active",
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=lambda n: n == rt_controller_node,
                        transition_id=Transition.TRANSITION_CONFIGURE,
                    )
                )
            ],
        )
    )
    # Adopt the controller into the cset shield between configure and
    # activate, then gate ACTIVATE on that adopt's exit code. Same reason as
    # the robot launches: RT threads are spawned in on_activate and only
    # inherit the shielded cpuset if the process moved first, and a failed
    # adopt must not activate (issues #151, #344). --sim and --robot shield
    # the same CM-spanning range, so the sim path has the same exposure.
    _, rt_adopt_after_configure, rt_activate_after_adopt = shield.shield_adopt_then_activate(
        rt_controller_node, log_prefix="[SIM]"
    )
    trigger_mujoco_configure = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=lambda n: n == mujoco_node,
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )

    post_shield.extend(
        [
            mujoco_node,
            rt_controller_node,
            mujoco_auto_activate,
            chain_rt_after_mujoco,
            rt_adopt_after_configure,
            rt_activate_after_adopt,
            trigger_mujoco_configure,
        ]
    )

    # ── MuJoCo sim_thread CPU pinning (Phase 6) ───────────────────────────────
    # SystemThreadConfigs.sim_thread is the C++ SSoT; the same tier dispatch
    # lives in rtc_tools.launch.thread_layout. The MuJoCo node also calls
    # ApplyThreadConfig(...sim_thread) from inside the SimLoop thread — this
    # taskset is a redundant safety net for any auxiliary process-level work
    # that runs before SimLoop starts. cpu_core == -1 → skip (no pinning).
    #
    # thread_layout returns *slot indices*; pin_*_to_slot resolves them to
    # logical CPU ids via rt_common.sh::slot_to_logical_cpu (issue #163).
    if use_affinity.lower() in ("true", "1", "yes"):
        sim_slot = get_sim_core()
        if sim_slot >= 0:
            post_shield.append(
                TimerAction(
                    period=2.0,
                    actions=[
                        pin_process_to_slot("mujoco_simulator", "mujoco_simulator_node", sim_slot)
                    ],
                )
            )

        # Layout v4.1: integrated_rt_controller DDS/aux threads co-pinned to
        # the rt_callback core (tier-aware via get_rt_callback_core) for cache
        # locality. ApplyThreadConfig() already pins SCHED_FIFO executors
        # (rt_control, rt_callback, mpc_*); this timer only catches
        # DDS-internal reader/writer threads that are spawned outside our
        # control. exec name = ROS node name = "integrated_rt_controller".
        rt_callback_slot = get_rt_callback_core()
        post_shield.append(
            TimerAction(
                period=5.0,
                actions=[
                    pin_dds_threads_to_slot(
                        "integrated_rt_controller", "integrated_rt_controller", rt_callback_slot
                    )
                ],
            )
        )

    # ── ros2_tracing capture (LTTng UST + kernel, opt-in) ────────────────────
    if shield_action is not None:
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=shield_action,
                    on_exit=[LogInfo(msg="[SIM] CPU shield settled — launching nodes")]
                    + post_shield,
                )
            )
        )
    else:
        actions.extend(post_shield)

    actions.extend(make_trace_action(context, session_dir=session_dir))

    return actions


def generate_launch_description():
    side_arg = DeclareLaunchArgument(
        "side",
        default_value="right",
        choices=sorted(SIDE_PROFILES),
        description=(
            "Which hand: right → config/p2 (group p2_right), left → config/p2_left "
            "(group p2_left). One hand per bringup."
        ),
    )
    # ── Launch arguments with empty defaults (YAML values take precedence) ───
    model_path_arg = DeclareLaunchArgument(
        "model_path",
        default_value="",
        description=(
            "Override model_path from YAML. "
            "Empty -> use YAML value (hand_description's hand-only p2 scene). "
            "Absolute path -> use specified MuJoCo scene.xml"
        ),
    )

    enable_viewer_arg = DeclareLaunchArgument(
        "enable_viewer",
        default_value="",
        description=(
            "Override enable_viewer from YAML. "
            "Empty -> use YAML value (true). "
            'Set to "false" for headless mode'
        ),
    )

    viewer_input_enabled_arg = DeclareLaunchArgument(
        "viewer_input_enabled",
        default_value="",
        description=(
            "Override viewer_input_enabled from YAML. "
            "Empty -> use YAML value (true). "
            'Set to "false" so the viewer ignores every world-changing '
            "key and Ctrl+drag perturbation (camera / display keys still work)"
        ),
    )

    sync_timeout_ms_arg = DeclareLaunchArgument(
        "sync_timeout_ms",
        default_value="",
        description=(
            "Override sync_timeout_ms from YAML. "
            "Empty -> use YAML value (50.0). "
            "Command wait timeout per step in milliseconds"
        ),
    )

    sync_timeout_armed_ms_arg = DeclareLaunchArgument(
        "sync_timeout_armed_ms",
        default_value="",
        description=(
            "Override sync_timeout_armed_ms from YAML. "
            "Empty -> use YAML value (0.0 = same as sync_timeout_ms). "
            "Command wait per step once every command has arrived, in milliseconds; "
            "any expiry disarms it"
        ),
    )

    max_rtf_arg = DeclareLaunchArgument(
        "max_rtf",
        default_value="",
        description=(
            "Override max_rtf from YAML. "
            "Empty -> use YAML value (1.0). "
            "Maximum Real-Time Factor (0.0 = unlimited). "
            "Examples: 1.0 for real-time, 10.0 for 10x speed"
        ),
    )

    use_yaml_servo_gains_arg = DeclareLaunchArgument(
        "use_yaml_servo_gains",
        default_value="",
        description=(
            "Override use_yaml_servo_gains from YAML. "
            "Empty -> use YAML value (false). "
            "true: servo_kp/kd gains from YAML, false: XML gainprm/biasprm. "
            "This profile ships servo_kp/kd in its YAML (deliberately LOW, the "
            "feedforward carries the weight) and defaults to true; false falls back "
            "to the MJCF's own <position kp kv>, which would hold the hand up by itself."
        ),
    )

    # Default is read from the same YAML the RT node reads, so the launch-side
    # prune and the node's on_configure prune cannot disagree; overriding this
    # on the command line moves both (#402).
    max_log_sessions_arg = DeclareLaunchArgument(
        "max_log_sessions",
        default_value=str(
            max_log_sessions_from_yaml(
                os.path.join(
                    get_package_share_directory("integrated_bringup"),
                    "config",
                    PROFILE,
                    "_base.yaml",
                )
            )
        ),
        description=(
            "Maximum number of session folders to keep (YYMMDD_HHMMSS). Default "
            "comes from config/p2/_base.yaml, which is also the SSoT for "
            "the RT node's own max_log_sessions parameter."
        ),
    )

    sim_overlay_arg = DeclareLaunchArgument(
        "sim_overlay",
        default_value="",
        description=sim_overlay_argument_description(PROFILE),
    )

    sim_lanes_arg = DeclareLaunchArgument(
        "sim_lanes",
        default_value="false",
        description=sim_lanes_argument_description(),
    )

    use_cpu_affinity_arg = DeclareLaunchArgument(
        "use_cpu_affinity",
        default_value="true",
        description=(
            "Enable CPU shield (Tier 1 isolation) and MuJoCo core pinning. "
            "Set false for CI or environments without sudo."
        ),
    )

    initial_controller_arg = DeclareLaunchArgument(
        "initial_controller",
        default_value="",
        description=(
            "Override initial controller name. "
            "Empty = use value from config/p2/sim.yaml (hand_joint_controller, "
            "the only controller this profile ships)."
        ),
    )

    enable_mpc_arg = DeclareLaunchArgument(
        "enable_mpc",
        default_value="false",
        description=(
            "CPU layout profile: false (the default) leaves the MPC cores to "
            "the system, true shields them for an MPC or planner thread. The "
            "controller this profile ships starts none, so set it only "
            "together with a controller that does."
        ),
    )

    layout_profile_arg = shield.layout_profile_argument()

    enable_tracing_arg = DeclareLaunchArgument(
        "enable_tracing",
        default_value="false",
        description=(
            "Capture an LTTng trace via ros2_tracing for the active launch. "
            "Output: <session_dir>/tracing/<trace_session_name>/ (open with "
            "babeltrace2 or convert via repo_scripts/scripts/timeline.sh). "
            "Run ./install.sh --tracing for one-time setup."
        ),
    )

    trace_session_name_arg = DeclareLaunchArgument(
        "trace_session_name",
        default_value="",
        description=(
            "LTTng session name. Becomes the leaf directory under "
            '<session_dir>/tracing/. Empty (default) = "trace".'
        ),
    )

    trace_events_ust_arg = DeclareLaunchArgument(
        "trace_events_ust",
        default_value="",
        description=(
            "Comma-separated UST events to enable. Empty (default) = "
            "ros2_tracing's DEFAULT_EVENTS_ROS (broad ros2:* coverage). "
            "Example narrow set: 'ros2:callback_start,ros2:callback_end'."
        ),
    )

    trace_events_kernel_arg = DeclareLaunchArgument(
        "trace_events_kernel",
        default_value="sched_switch,sched_waking,sched_wakeup,irq_handler_entry,irq_handler_exit",
        description=(
            "Comma-separated kernel events. Default = sched_switch + IRQ "
            "entry/exit, enough to see which thread ran on which core when. "
            "'none' disables kernel tracing (UST only) — an empty value "
            "cannot be passed on the ros2 launch command line. Requires "
            "lttng-modules-dkms and 'tracing' group membership."
        ),
    )

    return LaunchDescription(
        [
            # Arguments
            side_arg,
            model_path_arg,
            enable_viewer_arg,
            viewer_input_enabled_arg,
            sync_timeout_ms_arg,
            sync_timeout_armed_ms_arg,
            max_rtf_arg,
            use_yaml_servo_gains_arg,
            sim_overlay_arg,
            sim_lanes_arg,
            max_log_sessions_arg,
            use_cpu_affinity_arg,
            initial_controller_arg,
            enable_mpc_arg,
            layout_profile_arg,
            enable_tracing_arg,
            trace_session_name_arg,
            trace_events_ust_arg,
            trace_events_kernel_arg,
            # Nodes (via OpaqueFunction for conditional parameter loading)
            OpaqueFunction(function=launch_setup),
        ]
    )
