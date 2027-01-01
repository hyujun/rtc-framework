#include "udp_hand_driver/canfd_hand_comm.hpp"
#include "udp_hand_driver/udp_hand_logging.hpp"
#include "udp_hand_driver/udp_hand_node.hpp"
#include <rtc_base/threading/thread_utils.hpp>
#include <rtc_base/tracing/trace_scope.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <lifecycle_msgs/msg/state.hpp>

#include <net/if.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <exception>
#include <string>
#include <vector>

using namespace std::chrono_literals;

UdpHandNode::UdpHandNode(const rclcpp::NodeOptions& options)
    : LifecycleNode("udp_hand_node", options) {
  // Lifecycle design: the constructor allocates no *resources* — publishers,
  // subscriptions, timers and the hands are on_configure's job.
  //
  // The two exceptions below describe the process *thread layout*, which main()
  // must know before it spins and therefore before any lifecycle transition can
  // occur (issue #345):
  //   - cb_group_aux_ is handed to the aux executor at startup, and must be the
  //     same object across an on_cleanup -> on_configure cycle (see the member).
  //   - hand_cpu_slot / aux_cpu_slot / use_cpu_affinity configure the threads
  //     main() pins before it spins. Launch / YAML values are applied at declare
  //     time, so declaring here still picks up the configured value. The hand
  //     slot defaults to the tier table (DefaultHandCpuSlot); the robot launches
  //     pass it explicitly so only the standalone launch honours a YAML value.
  cb_group_aux_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,
                                        /*automatically_add_to_executor_with_node=*/false);
  declare_parameter("hand_cpu_slot",
                    udp_hand_driver::DefaultHandCpuSlot(rtc::SelectThreadConfigs()));
  declare_parameter("aux_cpu_slot", rtc::kOsSlot);
  declare_parameter("use_cpu_affinity", true);
}

bool UdpHandNode::UseCpuAffinity() const {
  return get_parameter("use_cpu_affinity").as_bool();
}

int UdpHandNode::HandCpuSlot() const {
  return udp_hand_driver::ResolvePinSlot(static_cast<int>(get_parameter("hand_cpu_slot").as_int()),
                                         UseCpuAffinity());
}

int UdpHandNode::AuxCpuSlot() const {
  return udp_hand_driver::ResolvePinSlot(static_cast<int>(get_parameter("aux_cpu_slot").as_int()),
                                         UseCpuAffinity());
}

UdpHandNode::~UdpHandNode() {
  // Safety net — idempotent cleanup in case lifecycle callbacks were not
  // invoked (e.g. SIGTERM without graceful shutdown).
  //
  // Reuse StopRuntime() instead of open-coding the teardown: it is the one place
  // that cancels the aux timers, joins the detectors and then takes the quiesce
  // barrier in that order, so a destructor running while the aux executor is
  // still live cannot free a hand under an in-flight callback. Open-coding
  // it here previously skipped the barrier entirely and only worked because
  // main() happens to cancel and join the aux executor first (issue #345).
  StopRuntime();
  SaveCommStats();
}

UdpHandNode::CallbackReturn UdpHandNode::on_configure(const rclcpp_lifecycle::State& /*state*/) {
  // A FAILURE below returns to Unconfigured without on_cleanup, so the hands
  // of a previous attempt must not survive into this one. The loop is not
  // running outside Active, so its Clear() cannot be refused; the hands go
  // with it (each controller's destructor joins the idle loop — no wait).
  if (!comm_loop_.Clear()) {
    RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                 "on_configure: the comm loop is still running");
    return CallbackReturn::FAILURE;
  }
  {
    // Per-configuration state (#927): this may be a second configure on the
    // same node, which must not inherit the previous configuration's hands
    // (and with them their command-name maps, link edges and decimation
    // phases), and has not run yet.
    std::lock_guard<std::mutex> lock(aux_lane_mutex_);
    units_.clear();
    has_run_ = false;
  }

  // ── Parameters ─────────────────────────────────────────────────────
  // Declared here rather than in the constructor (conventions.md, Tier 0:
  // only what is needed before the first transition), and declared *once*.
  // The node may be configured again — after on_cleanup, a FAILURE or
  // on_error — and a second declare_parameter() throws
  // ParameterAlreadyDeclared, which rclcpp turns into ERROR → on_error →
  // Unconfigured: the node could never be configured again (#927). Same
  // guard as rtc_controller_manager's safe_declare. A later configure reads
  // the values already held, including any set_parameter() in between.
  const auto declare_once = [this](const std::string& name, const auto& default_value,
                                   const std::string& description = std::string{}) {
    if (!has_parameter(name)) {
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.description = description;
      declare_parameter(name, default_value, descriptor);
    }
  };
  declare_once("target_ip", std::string{"192.168.1.2"});
  declare_once("target_port", 55151);
  declare_once("local_ip", std::string{});
  declare_once("local_interface", std::string{});
  declare_once("publish_rate", 100.0);
  // Self-clocked CommLoop cadence (Hz). Drives the autonomous read/state-publish
  // period; write is command-gated. Independent of publish_rate (which only sets
  // the link_status decimation ratio below).
  declare_once("loop_rate_hz", 500.0);
  declare_once("recv_timeout_ms", 10.0);
  declare_once("broadcast_tail_guard_ms", 0.05);
  declare_once("enable_failure_detector", true);
  declare_once("failure_threshold", 5);
  declare_once("check_motor", true);
  declare_once("check_sensor", true);
  declare_once("min_rate_hz", 30.0);
  declare_once("rate_fail_threshold", 5);
  declare_once("check_link", true);
  // Link-down declared as a time budget (ms), converted to a consecutive-recv-
  // failure cycle count at on_configure via loop_rate_hz / comm_decimation. A
  // time param stays meaningful across loop-rate / decimation changes, unlike a
  // raw cycle count. Default 100 ms sits an order below the CM device_timeout
  // (1000 ms) so the hand link-down latches first.
  declare_once("link_fail_timeout_ms", 100.0);
  // Independent startup-grace windows. startup_grace_ms warms the RATE check,
  // link_startup_grace_ms spans the ARP / first-packet transient, and
  // sensor_startup_grace_ms optionally spans a firmware ADC stabilization period.
  declare_once("startup_grace_ms", 1000.0);
  declare_once("link_startup_grace_ms", 100.0);
  declare_once("sensor_startup_grace_ms", 0.0);
  // Per-tick timing CSV (<session>/timing/hand_timing_log.csv). false records
  // no tick at all — no producer, no drain timer, no file; the stats JSON and
  // link_status are unaffected. Read at configure.
  declare_once("enable_timing_log", true);

  // SIL entry point. Device-side firmware-process spawn is the launch layer's
  // job (a node cannot spawn a peer process); this param drives the node-side
  // effects, interpreted in the endpoint block below:
  //   off       — real hardware. use_fake_hand_=false, socket to target_ip.
  //   loopmodel — controller-side in-process LPF. use_fake_hand_=true, no socket.
  //   firmware  — device-side fake_hand_firmware over loopback. use_fake_hand_=false,
  //               target_ip forced to 127.0.0.1 and the local binding dropped
  //               (launch spawns the peer process).
  declare_once("sil_mode", std::string{"off"});
  // Fake-hand dynamics (sil_mode=loopmodel only). The CommLoop RT thread runs
  // exactly as in real mode; the commanded pose is driven through a first-order
  // LPF to produce read-back pos, its derivative (vel), and a PD-torque effort.
  // See udp_hand_controller.hpp StepFakeModel / README sil_mode table.
  declare_once("fake_lpf_time_constant_s", 0.1);
  declare_once("fake_effort_stiffness", 1.0);
  declare_once("fake_effort_damping", 0.1);

  // Whole-cycle UDP decimation (load-reduction test knob): 1 = communicate every
  // cycle (default). N>1 skips the entire UDP transaction on N-1 of every N
  // EventLoop cycles. See udp_hand_controller.hpp / README "통신 decimation".
  declare_once("comm_decimation", 1);

  // Sensor-read decimation: 1 = read sensors every comm cycle (default). N>1
  // reads sensors on 1 of every N comm cycles (motor/joint reads unaffected —
  // unlike comm_decimation, which skips the whole transaction).
  declare_once("sensor_decimation", 1);

  declare_once("joint_state_names", std::vector<std::string>{});
  declare_once("motor_state_names", std::vector<std::string>{});
  declare_once("hand_fingertip_names", std::vector<std::string>{});

  // Per-joint position offset in degrees (joint_state_names order, 10 values).
  // Converted to radians into each hand's joint_offset_rad below. Empty → all-zero.
  declare_once("joint_position_offsets_deg", std::vector<double>{});
  // Per-joint direction sign (joint_state_names order, 10 values of +1.0 / -1.0).
  // Empty → +1 everywhere. Parsed next to the offsets below.
  declare_once("joint_direction_signs", std::vector<double>{});

  declare_once("communication_mode", std::string{"individual"});

  // Firmware protocol seam: "1a" / "1b" (UDP) or "2" (CAN FD, epic #895). The
  // transport is derived from this key alone (D11) — there is no transport
  // parameter. YAML must quote "2": an unquoted 2 arrives as an integer and the
  // parameter declaration throws.
  declare_once("protocol_version", std::string{"1a"});
  // CAN FD link (protocol_version "2" only; ignored on 1a / 1b):
  //   can_interface   SocketCAN device (sil_mode=firmware forces vcan0)
  //   hand_side       "right" | "left" → node id (D51). Declared for every
  //                   protocol because an explicit value also suffixes the
  //                   stats / timing file names.
  //   hand_sides      ["right", "left"] — two hands on one bus, one loop (epic
  //                   #906 D71); empty = the hand_side mode. Typed string
  //                   array explicitly: the empty default is what makes the
  //                   declaration typed at all.
  //   feedforward_kt  per-motor torque constant Nm/A, firmware motor order
  //                   (D50); JointCommand.feedforward [Nm] / kt → wire [A].
  //   cmd_ack         "echo" | "none" — whether the firmware echoes CMD
  //                   frames (#945 D61); must match the firmware. Default
  //                   none: the PDO-like firmware, measured 2026-10-25 (D62).
  //   req_mode        "auto" | "per_hand" | "broadcast" (#956 D81 · D86) —
  //                   broadcast sends one REQ to node 0xFF per tick and every
  //                   hand answers it (protocol 2 with cmd_ack none only).
  //                   auto (the default) is broadcast for two hands on
  //                   protocol 2 with cmd_ack none, per_hand otherwise
  //                   (ResolveReqMode).
  //   recv_timeout_ms is shared with UDP: on CAN FD per_hand it is the
  //                   per-stage deadline (echo stage, RESP-set stage — D42;
  //                   under cmd_ack none the set stage after a write gets
  //                   2T). Unused under broadcast.
  //   broadcast_tail_guard_ms  req_mode broadcast (D89): every set of a tick
  //                   closes by the tick start + comm slot − this guard, the
  //                   room left for the tails (decode, sensor post-process,
  //                   FT inference — raise it by the inference time when FT
  //                   is on). Must be in (0, slot).
  declare_once("can_interface", std::string{"can0"});
  declare_once("hand_side", std::string{"right"});
  declare_once("hand_sides", std::vector<std::string>{});
  // The default mirrors udp_hand.launch.py's _FW_CMD_ACK_DEFAULT (D62).
  declare_once("cmd_ack", std::string{"none"});
  declare_once("req_mode", std::string{"auto"});
  declare_once("feedforward_kt",
               std::vector<double>(static_cast<std::size_t>(udp_hand_driver::kNumHandMotors), 1.0));

  declare_once("baro_lpf_enabled", false);
  declare_once("baro_lpf_cutoff_hz", 30.0);
  declare_once("tof_lpf_enabled", false);
  declare_once("tof_lpf_cutoff_hz", 15.0);

  declare_once("drift_detection_enabled", false);
  declare_once("drift_threshold", 5.0);
  declare_once("drift_window_size", 2500);

  declare_once("ft_inferencer.enabled", false);
  declare_once("ft_inferencer.num_fingertips", 4);
  declare_once("ft_inferencer.history_length", udp_hand_driver::kFTHistoryLength);
  declare_once("ft_inferencer.model_paths", std::vector<std::string>{});
  declare_once("ft_inferencer.calibration_enabled", true);
  declare_once("ft_inferencer.calibration_samples", 500);
  for (const auto& name : {"thumb", "index", "middle", "ring"}) {
    declare_once("ft_inferencer." + std::string(name) + "_max", std::vector<double>(16, 1.0));
  }

  // ── SIL mode → use_fake_hand_ ────────────────────────────────────────
  const std::string sil_mode = get_parameter("sil_mode").as_string();
  if (sil_mode != "off" && sil_mode != "loopmodel" && sil_mode != "firmware") {
    RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                 "Invalid sil_mode '%s' (expected \"off\", \"loopmodel\", or \"firmware\")",
                 sil_mode.c_str());
    return CallbackReturn::FAILURE;
  }
  use_fake_hand_ = (sil_mode == "loopmodel");

  // ── Sensor protocol (firmware version seam: 1a / 1b / 2) ─────────────
  // Resolved before the endpoint because the transport — and so which
  // endpoint fields matter — follows from the protocol (D11). Each hand gets
  // its own instance below; this one answers the node-level questions.
  const std::string protocol_version = get_parameter("protocol_version").as_string();
  const auto sensor_protocol = udp_hand_driver::CreateSensorProtocol(protocol_version);
  if (!sensor_protocol) {
    RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                 "Unsupported protocol_version '%s' (expected \"1a\", \"1b\" or \"2\")",
                 protocol_version.c_str());
    return CallbackReturn::FAILURE;
  }
  const bool is_canfd = (protocol_version == "2");
  const std::string comm_mode_str = get_parameter("communication_mode").as_string();
  const auto comm_mode = (comm_mode_str == "bulk")
                             ? udp_hand_driver::HandCommunicationMode::kBulk
                             : udp_hand_driver::HandCommunicationMode::kIndividual;
  // Cache the publish-layout capability off the hot path. Force-layout protocols
  // (1b, 2) route sensor decode only through the bulk path, so they require
  // bulk — for 2 that is also D16 (the CAN FD link has no individual sequence).
  sensor_uses_force_layout_ = !sensor_protocol->RunsSensorPostProcess();
  if (sensor_uses_force_layout_ && comm_mode != udp_hand_driver::HandCommunicationMode::kBulk) {
    RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                 "protocol_version '%s' (force sensor layout) requires "
                 "communication_mode \"bulk\" (got \"%s\")",
                 protocol_version.c_str(), comm_mode_str.c_str());
    return CallbackReturn::FAILURE;
  }

  // ── The hands (D51 · D71) ────────────────────────────────────────────
  // hand_side (every protocol: it names the forensic files; on 2 the node id)
  // is the one-hand mode; a non-empty hand_sides replaces it with one hand per
  // entry, each under its own topic prefix and stats-file suffix.
  const auto overrides = get_node_parameters_interface()->get_parameter_overrides();
  const std::string hand_side_str = get_parameter("hand_side").as_string();
  const std::vector<std::string> hand_sides = get_parameter("hand_sides").as_string_array();
  const bool sides_mode = !hand_sides.empty();
  std::vector<std::string> sides;
  std::vector<udp_hand_driver::canfd::HandSide> side_ids;
  if (!sides_mode) {
    udp_hand_driver::canfd::HandSide hand_side{};
    if (!udp_hand_driver::canfd::ParseHandSide(hand_side_str, hand_side)) {
      RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                   "Invalid hand_side '%s' (expected \"right\" or \"left\")",
                   hand_side_str.c_str());
      return CallbackReturn::FAILURE;
    }
    sides.push_back(hand_side_str);
    side_ids.push_back(hand_side);
  } else {
    // Two ways of naming the hands at once would leave one of them unread.
    if (overrides.count("hand_side") != 0) {
      RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                   "hand_side and hand_sides are both set — hand_sides names every hand; "
                   "remove hand_side");
      return CallbackReturn::FAILURE;
    }
    if (hand_sides.size() > udp_hand_driver::HandCommLoop::kMaxHands) {
      RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                   "hand_sides has %zu entries (at most %zu hands share one bus)",
                   hand_sides.size(), udp_hand_driver::HandCommLoop::kMaxHands);
      return CallbackReturn::FAILURE;
    }
    for (const auto& side : hand_sides) {
      udp_hand_driver::canfd::HandSide id{};
      if (!udp_hand_driver::canfd::ParseHandSide(side, id)) {
        RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                     "Invalid hand_sides entry '%s' (expected \"right\" or \"left\")",
                     side.c_str());
        return CallbackReturn::FAILURE;
      }
      if (std::find(sides.begin(), sides.end(), side) != sides.end()) {
        RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                     "hand_sides names '%s' twice — one node id answers one hand", side.c_str());
        return CallbackReturn::FAILURE;
      }
      sides.push_back(side);
      side_ids.push_back(id);
    }
    // Two hands share one bus only on CAN FD; the UDP endpoint is one device.
    if (sides.size() > 1 && !is_canfd) {
      RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                   "hand_sides with %zu hands needs protocol_version \"2\" (got \"%s\")",
                   sides.size(), protocol_version.c_str());
      return CallbackReturn::FAILURE;
    }
  }

  // Forensic file names. "Explicit" hand_side = the value came from YAML /
  // launch / NodeOptions, not from the declare default: only then do the
  // artifact names carry the side, so a one-hand deployment keeps
  // hand_stats.json / hand_timing_log.csv. Under hand_sides every hand's JSON
  // is suffixed and the one CSV is not (D72).
  std::string one_hand_suffix;
  if (!sides_mode && overrides.count("hand_side") != 0) {
    one_hand_suffix = "_" + hand_side_str;
  }
  timing_file_suffix_ = sides_mode ? std::string{} : one_hand_suffix;
  std::string hands_key = sides_mode ? "[" : hand_side_str;
  if (sides_mode) {
    for (std::size_t i = 0; i < sides.size(); ++i) {
      hands_key += (i > 0 ? "," : "");
      hands_key += sides[i];
    }
    hands_key += "]";
  }
  if (!hand_timing_opened_) {
    artifact_hands_ = hands_key;
  } else if (hands_key != artifact_hands_) {
    RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                 "hand_side '%s' differs from '%s', which names this process's forensic files "
                 "— restart the node to change sides",
                 hands_key.c_str(), artifact_hands_.c_str());
    return CallbackReturn::FAILURE;
  }

  // ── Effective endpoint (sil_mode × protocol) ──────────────────────────
  const udp_hand_driver::HandEndpoint configured_endpoint{
      get_parameter("target_ip").as_string(), get_parameter("local_ip").as_string(),
      get_parameter("local_interface").as_string(), get_parameter("can_interface").as_string()};
  const udp_hand_driver::HandEndpoint endpoint =
      udp_hand_driver::DeriveHandEndpoint(sil_mode, protocol_version, configured_endpoint);
  if (endpoint.target_ip != configured_endpoint.target_ip) {
    RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
                "sil_mode=%s → target_ip forced to %s (was %s)", sil_mode.c_str(),
                endpoint.target_ip.c_str(), configured_endpoint.target_ip.c_str());
  }
  if (endpoint.local_ip != configured_endpoint.local_ip ||
      endpoint.local_interface != configured_endpoint.local_interface) {
    RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
                "sil_mode=%s → local binding dropped (was local_ip=%s, local_interface=%s): a "
                "NIC-pinned socket silently discards datagrams bound for the loopback peer",
                sil_mode.c_str(), configured_endpoint.local_ip.c_str(),
                configured_endpoint.local_interface.c_str());
  }
  if (endpoint.can_interface != configured_endpoint.can_interface) {
    RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
                "sil_mode=%s → can_interface forced to %s (was %s)", sil_mode.c_str(),
                endpoint.can_interface.c_str(), configured_endpoint.can_interface.c_str());
  }
  if (is_canfd) {
    // The shipped YAML always carries target_ip, so its mere presence is not a
    // misconfiguration — one INFO line says the UDP keys are idle. A local
    // binding, on the other hand, is only ever set on purpose: warn.
    RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
                "protocol_version 2: target_ip / target_port are not used (CAN FD on %s)",
                endpoint.can_interface.c_str());
    if (!configured_endpoint.local_ip.empty() || !configured_endpoint.local_interface.empty()) {
      RCLCPP_WARN(::udp_hand_driver::logging::NodeLogger(),
                  "protocol_version 2: local_ip=\"%s\" / local_interface=\"%s\" are UDP keys and "
                  "are ignored on CAN FD",
                  configured_endpoint.local_ip.c_str(),
                  configured_endpoint.local_interface.c_str());
    }
  }
  const std::string& target_ip = endpoint.target_ip;
  const std::string& local_ip = endpoint.local_ip;
  const std::string& local_interface = endpoint.local_interface;
  const int target_port = static_cast<int>(get_parameter("target_port").as_int());
  const double recv_timeout_ms = get_parameter("recv_timeout_ms").as_double();

  const bool baro_lpf_enabled = get_parameter("baro_lpf_enabled").as_bool();
  const double baro_lpf_cutoff_hz = get_parameter("baro_lpf_cutoff_hz").as_double();
  const bool tof_lpf_enabled = get_parameter("tof_lpf_enabled").as_bool();
  const double tof_lpf_cutoff_hz = get_parameter("tof_lpf_cutoff_hz").as_double();

  udp_hand_driver::FingertipFTInferencer::Config ft_config;
  ft_config.enabled = get_parameter("ft_inferencer.enabled").as_bool();
  ft_config.num_fingertips =
      static_cast<int>(get_parameter("ft_inferencer.num_fingertips").as_int());
  ft_config.history_length =
      static_cast<int>(get_parameter("ft_inferencer.history_length").as_int());
  ft_config.model_paths = get_parameter("ft_inferencer.model_paths").as_string_array();

  {
    const std::string models_dir =
        ament_index_cpp::get_package_share_directory("udp_hand_driver") + "/models/";
    for (auto& p : ft_config.model_paths) {
      if (!p.empty() && p[0] != '/') {
        p = models_dir + p;
      }
    }
  }

  ft_config.calibration_enabled = get_parameter("ft_inferencer.calibration_enabled").as_bool();
  ft_config.calibration_samples =
      static_cast<int>(get_parameter("ft_inferencer.calibration_samples").as_int());

  const std::array<const char*, 4> ft_param_names = {"thumb", "index", "middle", "ring"};
  for (int f = 0; f < 4 && f < ft_config.num_fingertips; ++f) {
    auto max_vec = get_parameter("ft_inferencer." +
                                 std::string(ft_param_names[static_cast<std::size_t>(f)]) + "_max")
                       .as_double_array();
    for (int b = 0; b < udp_hand_driver::kFTInputSize && b < static_cast<int>(max_vec.size());
         ++b) {
      ft_config.input_max[static_cast<std::size_t>(f)][static_cast<std::size_t>(b)] =
          static_cast<float>(max_vec[static_cast<std::size_t>(b)]);
    }
  }

  const bool drift_enabled = get_parameter("drift_detection_enabled").as_bool();
  const double drift_threshold = get_parameter("drift_threshold").as_double();
  const int drift_window_size = static_cast<int>(get_parameter("drift_window_size").as_int());

  num_fingertips_ = udp_hand_driver::kDefaultNumFingertips;
  // use_fake_hand_ was derived from sil_mode in the target_ip block above.
  const int comm_decimation = static_cast<int>(get_parameter("comm_decimation").as_int());
  const int sensor_decimation = static_cast<int>(get_parameter("sensor_decimation").as_int());
  const double loop_rate_hz = get_parameter("loop_rate_hz").as_double();
  // Reject here rather than at Start(). UdpHandController::PrepareRun() already
  // treats a non-positive rate as a hard error, but that runs at on_activate —
  // by then the NRT publish timer below has turned 1.0 / (rate * oversampling)
  // into +inf and cast it to nanoseconds, and an out-of-range double -> int64
  // conversion is UB. The `!(x > 0.0)` form also rejects NaN (issue #345).
  if (!(loop_rate_hz > 0.0)) {
    RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(), "loop_rate_hz must be > 0 (got %.3f)",
                 loop_rate_hz);
    return CallbackReturn::FAILURE;
  }
  loop_rate_hz_ = loop_rate_hz;

  // Effective comm decimation, shared by the D42 slot below and the link_status
  // decimation further down so the two cannot disagree on the cycle period.
  const int comm_dec_guarded = udp_hand_driver::ClampCommDecimation(comm_decimation);

  // Per-hand key: `<side>.<name>` under hand_sides when it is set, else the
  // flat `<name>` every hand shares (D71). The one-hand mode reads the flat key.
  const auto hand_key = [&](std::size_t i, const std::string& name) {
    if (!sides_mode) {
      return name;
    }
    const std::string key = sides[i] + "." + name;
    const auto& v = get_parameter(key);
    const bool empty = (v.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY)
                           ? v.as_string_array().empty()
                           : v.as_double_array().empty();
    return empty ? name : key;
  };
  if (sides_mode) {
    for (const auto& side : sides) {
      declare_once(side + ".joint_state_names", std::vector<std::string>{});
      declare_once(side + ".motor_state_names", std::vector<std::string>{});
      declare_once(side + ".hand_fingertip_names", std::vector<std::string>{});
      declare_once(side + ".joint_position_offsets_deg", std::vector<double>{});
      declare_once(side + ".joint_direction_signs", std::vector<double>{});
      declare_once(side + ".feedforward_kt", std::vector<double>{});
    }
  }

  // ── REQ mode (#956 D81 · D86) ────────────────────────────────────────
  // auto never refuses: an echo firmware or one hand resolves to per_hand. An
  // explicit broadcast is held to the rules below.
  const std::string req_mode_param = get_parameter("req_mode").as_string();
  if (req_mode_param != "auto" && req_mode_param != "per_hand" && req_mode_param != "broadcast") {
    RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                 "req_mode '%s' must be \"auto\", \"per_hand\" or \"broadcast\"",
                 req_mode_param.c_str());
    return CallbackReturn::FAILURE;
  }
  const std::string req_mode = udp_hand_driver::ResolveReqMode(
      req_mode_param, is_canfd, sides.size(), get_parameter("cmd_ack").as_string() == "none");
  if (req_mode_param == "auto" && is_canfd) {
    RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
                "req_mode auto → %s (%zu hand(s), cmd_ack %s; #956 D86)", req_mode.c_str(),
                sides.size(), get_parameter("cmd_ack").as_string().c_str());
  }
  const bool req_broadcast = (req_mode == "broadcast");
  if (req_broadcast && !is_canfd) {
    RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                 "req_mode broadcast needs protocol_version \"2\" (got \"%s\")",
                 protocol_version.c_str());
    return CallbackReturn::FAILURE;
  }
  // Every powered hand on the bus answers the 0xFF REQ, configured here or
  // not. One configured hand is allowed, but then another hand on the same
  // bus still bursts every tick and can push this hand's set back.
  if (req_broadcast && sides.size() == 1) {
    RCLCPP_WARN(::udp_hand_driver::logging::NodeLogger(),
                "req_mode broadcast with one configured hand: every powered hand on the bus "
                "answers the 0xFF REQ — size loop_rate_hz for all of them");
  } else if (req_broadcast) {
    RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
                "req_mode broadcast: one REQ to node 0xFF per tick, every hand on the bus answers "
                "(%zu configured)",
                sides.size());
  }

  // ── CAN FD link validity (protocol_version "2") ────────────────────────
  // Everything the link needs is checked here, before a controller or any
  // publisher exists, so a bad configuration ends in Unconfigured with one
  // actionable line instead of an on_activate Open() failure.
  std::vector<udp_hand_driver::CanFdHandCommConfig> canfd_cfgs(sides.size());
  double broadcast_set_window_ms = 0.0;  // req_mode broadcast only (D89)
  if (is_canfd) {
    udp_hand_driver::CanFdHandCommConfig common{};
    common.interface_name = endpoint.can_interface;
    common.recv_timeout_ms = recv_timeout_ms;
    const std::string cmd_ack = get_parameter("cmd_ack").as_string();
    if (!udp_hand_driver::canfd::ParseCmdAck(cmd_ack, common.cmd_ack)) {
      RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                   "cmd_ack '%s' must be \"echo\" (firmware echoes CMD frames) or \"none\"",
                   cmd_ack.c_str());
      return CallbackReturn::FAILURE;
    }
    if (common.interface_name.empty() || common.interface_name.size() >= IFNAMSIZ) {
      RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                   "can_interface '%s' is not a valid interface name (1..%d chars)",
                   common.interface_name.c_str(), IFNAMSIZ - 1);
      return CallbackReturn::FAILURE;
    }
    // loopmodel never opens the socket, so a dev box without CAN can still run
    // the in-process model under protocol 2; every other mode needs the device.
    if (sil_mode != "loopmodel" && ::if_nametoindex(common.interface_name.c_str()) == 0) {
      RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                   "CAN interface '%s' not found (%s) — protocol_version 2 needs it up "
                   "(sil_mode=firmware: vcan0, see repo_scripts/README.md)",
                   common.interface_name.c_str(), std::strerror(errno));
      return CallbackReturn::FAILURE;
    }
    for (std::size_t h = 0; h < sides.size(); ++h) {
      auto& cfg = canfd_cfgs[h];
      cfg = common;
      cfg.hand_side = side_ids[h];
      const auto kt = get_parameter(hand_key(h, "feedforward_kt")).as_double_array();
      if (kt.size() != cfg.feedforward_kt.size()) {
        RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                     "%s feedforward_kt must have %zu values (got %zu)", sides[h].c_str(),
                     cfg.feedforward_kt.size(), kt.size());
        return CallbackReturn::FAILURE;
      }
      for (std::size_t i = 0; i < kt.size(); ++i) {
        const auto kt_f = static_cast<float>(kt[i]);
        if (!udp_hand_driver::CanFdHandComm::IsValidFeedforwardKt(kt_f)) {
          RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                       "%s feedforward_kt[%zu] = %g is not a usable torque constant (must be > 0 "
                       "with a finite reciprocal)",
                       sides[h].c_str(), i, kt[i]);
          return CallbackReturn::FAILURE;
        }
        cfg.feedforward_kt[i] = kt_f;
      }
    }
    const double slot_ms = 1000.0 / loop_rate_hz * static_cast<double>(comm_dec_guarded);
    // The link's Open() refuses T ≤ 0 in every mode. The declare default
    // (10 ms) is UDP's and fails the per_hand budget below: a proto2
    // configuration must set recv_timeout_ms itself (the shipped YAML: 0.4).
    // Broadcast never waits on T, so there the default passes unused; the
    // same file under per_hand (one hand, cmd_ack echo) is refused below.
    if (!(recv_timeout_ms > 0.0)) {
      RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                   "recv_timeout_ms=%.3f: protocol_version 2 needs recv_timeout_ms > 0",
                   recv_timeout_ms);
      return CallbackReturn::FAILURE;
    }
    if (req_broadcast) {
      // D89: every set of the tick shares one bound at the tick start + the
      // set window, so the slot itself is the budget and recv_timeout_ms plays
      // no part (the 2T of D83 was the echo era's two stages). The guard is
      // what is left for the tails once a set has run to the bound.
      const double guard_ms = get_parameter("broadcast_tail_guard_ms").as_double();
      if (!(guard_ms > 0.0) || !(guard_ms < slot_ms)) {
        RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                     "broadcast_tail_guard_ms=%.3f: req_mode broadcast needs 0 < "
                     "broadcast_tail_guard_ms < comm slot %.3f ms (1000 / loop_rate_hz × "
                     "comm_decimation) — D89",
                     guard_ms, slot_ms);
        return CallbackReturn::FAILURE;
      }
      broadcast_set_window_ms = udp_hand_driver::BroadcastSetWindowMs(slot_ms, guard_ms);
      RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
                  "req_mode broadcast: every set closes by %.3f ms after the tick start (comm "
                  "slot %.3f − broadcast_tail_guard_ms %.3f; recv_timeout_ms unused — D89)",
                  broadcast_set_window_ms, slot_ms, guard_ms);
      // Not refused, both: the figures are hosts' and models', not the
      // protocol's. A window under the fastest measured write tick times
      // every write tick's sets out (link down → E-Stop); FT inference runs
      // in every hand's tail after the window, inside the guard.
      if (broadcast_set_window_ms < udp_hand_driver::kBroadcastSetWindowWarnMs) {
        RCLCPP_WARN(::udp_hand_driver::logging::NodeLogger(),
                    "req_mode broadcast set window %.3f ms is under the fastest measured write "
                    "tick (%.3f ms, native CAN host — D89): its sets can miss the bound every "
                    "write tick (link down → E-Stop); lower loop_rate_hz or "
                    "broadcast_tail_guard_ms",
                    broadcast_set_window_ms, udp_hand_driver::kBroadcastSetWindowWarnMs);
      }
      if (ft_config.enabled) {
        RCLCPP_WARN(::udp_hand_driver::logging::NodeLogger(),
                    "req_mode broadcast with FT inference on: broadcast_tail_guard_ms %.3f must "
                    "also hold %zu hand(s)' inference after the window (Hand timing ft_infer) or "
                    "a tick whose set times out overruns the slot",
                    guard_ms, sides.size());
      }
    } else {
      // D42, generalized to N hands (D71): each hand's cycle has two receive
      // stages (echo, RESP set), each bounded by recv_timeout_ms, and the loop
      // runs the hands back to back — so N × 2T must fit the comm slot, or one
      // slow tick overruns the next by construction rather than by a fault.
      // Under cmd_ack none the one set stage after a write is bounded by the
      // nominal 2T itself (D64), so the bound is the same. What runs before
      // each window (drain, CMD sends) and after it (the tail) is outside this
      // bound — the 10 % warning below is the room left for it.
      const double margin_ms =
          udp_hand_driver::CommSlotMarginMs(slot_ms, sides.size(), recv_timeout_ms);
      if (!(margin_ms > 0.0)) {
        RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                     "recv_timeout_ms=%.3f: protocol_version 2 needs 0 < %zu × 2 × "
                     "recv_timeout_ms < comm slot %.3f ms (1000 / loop_rate_hz × comm_decimation) "
                     "— D42; set it in the YAML (the declare default is the UDP value)",
                     recv_timeout_ms, sides.size(), slot_ms);
        return CallbackReturn::FAILURE;
      }
      // Under a tenth of the slot left, the scheduler's own jitter can push a
      // worst-case tick over (#906 S1). Not refused: the operator may know the
      // stages close early on this rig; a nanosecond of slack keeps the exact
      // 10 % boundary (250 Hz · 0.9 ms · two hands) quiet.
      constexpr double kSlotMarginWarnFraction = 0.1;
      constexpr double kBoundarySlackMs = 1e-6;
      if (margin_ms + kBoundarySlackMs < kSlotMarginWarnFraction * slot_ms) {
        RCLCPP_WARN(::udp_hand_driver::logging::NodeLogger(),
                    "comm slot %.3f ms leaves %.3f ms after %zu × 2 × recv_timeout_ms (%.3f) — "
                    "under 10 %% of the slot; a jittery tick can overrun",
                    slot_ms, margin_ms, sides.size(), recv_timeout_ms);
      }
    }
  }

  const double fake_lpf_time_constant_s = get_parameter("fake_lpf_time_constant_s").as_double();
  const double fake_effort_stiffness = get_parameter("fake_effort_stiffness").as_double();
  const double fake_effort_damping = get_parameter("fake_effort_damping").as_double();

  // ── Topic names ──────────────────────────────────────────────────
  // Relative by default (D53): the node namespace supplies the prefix, so the
  // standalone launch (`-r __ns:=/hand`) still lands on /hand/*. Under
  // hand_sides every hand's relative names get its `<side>/` prefix (D71), so
  // the right hand publishes /hand/right/joint_states; the E-Stop topic is one
  // for all hands (D70) and is not prefixed. Absolute names remain accepted as
  // overrides (the robot overlays pin /p1a/*, /p1b/* that way) and are taken
  // as written.
  declare_once("command_topic", std::string("joint_command"));
  declare_once("joint_state_topic", std::string("joint_states"));
  declare_once("motor_state_topic", std::string("motor_states"));
  declare_once("sensor_topic", std::string("sensor_states"));
  declare_once("link_status_topic", std::string("link_status"));
  declare_once("estop_topic", std::string("estop"));
  declare_once("calibration_command_topic", std::string("calibration/command"));
  declare_once("calibration_status_topic", std::string("calibration/status"));
  declare_once("calibration_status_rate_hz", 5.0);
  const std::string cmd_topic = get_parameter("command_topic").as_string();
  const std::string joint_state_topic = get_parameter("joint_state_topic").as_string();
  const std::string motor_state_topic = get_parameter("motor_state_topic").as_string();
  const std::string sensor_topic = get_parameter("sensor_topic").as_string();
  const std::string link_status_topic = get_parameter("link_status_topic").as_string();
  const std::string estop_topic = get_parameter("estop_topic").as_string();
  const std::string calib_cmd_topic = get_parameter("calibration_command_topic").as_string();
  const std::string calib_status_topic = get_parameter("calibration_status_topic").as_string();
  const double calib_status_rate_hz = get_parameter("calibration_status_rate_hz").as_double();
  // A per-hand topic named absolutely would be one topic for both hands — every
  // command driving both, two hands' states interleaved — so two hands take
  // relative names only (the E-Stop topic is shared on purpose).
  if (sides.size() > 1) {
    for (const auto* name :
         {"command_topic", "joint_state_topic", "motor_state_topic", "sensor_topic",
          "link_status_topic", "calibration_command_topic", "calibration_status_topic"}) {
      const std::string value = get_parameter(name).as_string();
      if (udp_hand_driver::PrefixRelativeTopic("x/", value) == value) {
        RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                     "%s '%s' is not a relative name: with %zu hands it would be one topic for "
                     "all of them",
                     name, value.c_str(), sides.size());
        return CallbackReturn::FAILURE;
      }
    }
  }

  // ── Servo reset service ──────────────────────────────────────────────
  // Off unless named. Timing and limits: hand_servo_reset.hpp.
  const udp_hand_driver::ServoResetConfig servo_defaults{};
  declare_once("servo_reset_service", std::string{},
               "std_srvs/Trigger service that switches the hand's servos off and on again; empty "
               "= no service (protocol_version 2, one hand)");
  declare_once("servo_reset_off_wait_s", servo_defaults.off_wait_s,
               "servo reset: time between the servo-off reply and servo-on [s], >= 0");
  declare_once("servo_reset_on_retries", servo_defaults.on_retries,
               "servo reset: extra servo-on sends when servo-on gets no reply, >= 0");
  declare_once("servo_reset_resp_timeout_s", servo_defaults.resp_timeout_s,
               "servo reset: wait for the reply to one servo command [s], > 0");
  declare_once("servo_reset_resume_timeout_s", servo_defaults.resume_timeout_s,
               "servo reset: wait for the telemetry after the servo-on reply [s], > 0");
  const std::string servo_reset_service = get_parameter("servo_reset_service").as_string();
  udp_hand_driver::ServoResetConfig servo_reset_cfg{};
  if (!servo_reset_service.empty()) {
    constexpr std::int64_t kMaxOnRetries = 100;  // bounds the int cast; the budget is tighter
    const std::int64_t on_retries = get_parameter("servo_reset_on_retries").as_int();
    servo_reset_cfg = {
        .off_wait_s = get_parameter("servo_reset_off_wait_s").as_double(),
        .on_retries = on_retries > kMaxOnRetries ? -1 : static_cast<int>(on_retries),
        .resp_timeout_s = get_parameter("servo_reset_resp_timeout_s").as_double(),
        .resume_timeout_s = get_parameter("servo_reset_resume_timeout_s").as_double(),
    };
    if (!is_canfd || sides.size() != 1) {
      RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                   "servo_reset_service needs protocol_version \"2\" with one hand (got \"%s\", "
                   "%zu hand(s))",
                   protocol_version.c_str(), sides.size());
      return CallbackReturn::FAILURE;
    }
    if (on_retries < 0 || !udp_hand_driver::IsValidServoResetConfig(servo_reset_cfg)) {
      RCLCPP_ERROR(
          ::udp_hand_driver::logging::NodeLogger(),
          "servo_reset_*: off_wait_s %.3f >= 0, on_retries %ld >= 0, resp_timeout_s %.3f > 0 and "
          "resume_timeout_s %.3f > 0 must satisfy resp + off_wait + (on_retries + 1) x resp + "
          "resume <= %.1f s (the hand is silent meanwhile and the controller manager's device "
          "timeout is 1.0 s)",
          servo_reset_cfg.off_wait_s, static_cast<long>(on_retries), servo_reset_cfg.resp_timeout_s,
          servo_reset_cfg.resume_timeout_s, udp_hand_driver::kServoResetBudgetS);
      return CallbackReturn::FAILURE;
    }
    if (use_fake_hand_) {
      RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
                  "sil_mode=loopmodel has no servos: servo_reset_service '%s' is not created",
                  servo_reset_service.c_str());
    }
  }

  // ── Fault reset service ──────────────────────────────────────────────
  // Off unless named. States and limits: hand_fault_reset.hpp.
  declare_once("fault_reset_service", std::string{},
               "std_srvs/Trigger service that has the hand clear its motor driver errors and home; "
               "empty = no service (protocol_version 2, one hand)");
  declare_once("fault_reset_complete_timeout_s",
               udp_hand_driver::FaultResetConfig{}.complete_timeout_s,
               "fault reset: wait for the hand to report that its homing is over [s], 1 to 60; the "
               "controller manager's device timeout must be more than 0.5 s longer");
  declare_once("fault_reset_method", std::string{"driver_reset"},
               "driver_reset (sub-command 7) or fault_clear (sub-command 5)");
  const std::string fault_reset_service = get_parameter("fault_reset_service").as_string();
  fault_reset_cfg_ = {};
  if (!fault_reset_service.empty()) {
    fault_reset_cfg_.complete_timeout_s =
        get_parameter("fault_reset_complete_timeout_s").as_double();
    const std::string fault_reset_method = get_parameter("fault_reset_method").as_string();
    if (fault_reset_method == "fault_clear")
      fault_reset_cfg_.command = udp_hand_driver::FaultCommand::kClear;
    else if (fault_reset_method == "driver_reset")
      fault_reset_cfg_.command = udp_hand_driver::FaultCommand::kDriverReset;
    else {
      RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                   "fault_reset_method '%s' must be 'fault_clear' or 'driver_reset'",
                   fault_reset_method.c_str());
      return CallbackReturn::FAILURE;
    }
    if (!is_canfd || sides.size() != 1) {
      RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                   "fault_reset_service needs protocol_version \"2\" with one hand (got \"%s\", "
                   "%zu hand(s))",
                   protocol_version.c_str(), sides.size());
      return CallbackReturn::FAILURE;
    }
    if (!udp_hand_driver::IsValidFaultResetConfig(fault_reset_cfg_)) {
      RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                   "fault_reset_complete_timeout_s %.3f must be 1.0 to %.1f s",
                   fault_reset_cfg_.complete_timeout_s,
                   udp_hand_driver::kFaultResetMaxCompleteTimeoutS);
      return CallbackReturn::FAILURE;
    }
    if (use_fake_hand_) {
      RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
                  "sil_mode=loopmodel has no servos: fault_reset_service '%s' is not created",
                  fault_reset_service.c_str());
    }
  }

  // Convert the time-based link-fail budget to a cycle count once here; the three
  // consumers (failure detector CheckLink, publish link_ok, stats JSON link_ok)
  // all read this single member so they cannot drift. loop_rate_hz /
  // comm_decimation are the on_configure locals above. Every hand runs at the
  // loop's rate, so one pair serves them all.
  {
    const double link_fail_timeout_ms = get_parameter("link_fail_timeout_ms").as_double();
    // Motor/joint attempted every comm cycle → comm-rate cycles. Sensor attempted
    // every sensor_decimation-th comm cycle → the extra divisor gives the shorter
    // sensor-rate cycle count for the SAME wall-clock budget (#1 unit conversion).
    const int link_fail_cycles = udp_hand_driver::LinkFailCyclesFromTimeoutMs(
        link_fail_timeout_ms, loop_rate_hz, comm_decimation);
    const int link_fail_cycles_sensor = udp_hand_driver::LinkFailCyclesFromTimeoutMs(
        link_fail_timeout_ms, loop_rate_hz, comm_decimation, sensor_decimation);
    link_fail_threshold_ = static_cast<uint64_t>(link_fail_cycles);
    link_fail_threshold_sensor_ = static_cast<uint64_t>(link_fail_cycles_sensor);
    RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
                "link_fail_timeout_ms=%.1f -> comm=%d cycles, sensor=%d cycles "
                "(loop_rate=%.1f Hz, comm_decimation=%d, sensor_decimation=%d)",
                link_fail_timeout_ms, link_fail_cycles, link_fail_cycles_sensor, loop_rate_hz,
                comm_decimation, sensor_decimation);
  }

  ft_enabled_ = ft_config.enabled;

  // ── Link status decimation ─────────────────────────────────────────
  // link_status is decimated relative to the CommLoop cadence: one link_status
  // publish per (loop_rate_hz / publish_rate) state cycles (e.g. 500/100 = 5 →
  // ~100 Hz link_status at a 500 Hz loop). Derived from loop_rate_hz, not a
  // hardcoded 500, so a non-500 loop keeps the intended link_status rate.
  const double publish_rate = get_parameter("publish_rate").as_double();
  enable_timing_log_ = get_parameter("enable_timing_log").as_bool();
  // State-publish callbacks fire once per comm cycle — i.e. at
  // loop_rate_hz / comm_decimation, not loop_rate_hz — because decimated skip
  // cycles do no publish. Base the link_status decimation on that effective
  // cadence so the intended publish_rate holds when comm_decimation > 1. Guard
  // publish_rate > 0 (a non-positive value would divide by zero / yield garbage).
  const double effective_state_hz = loop_rate_hz / static_cast<double>(comm_dec_guarded);
  link_decimation_ =
      (publish_rate > 0.0) ? std::max(1, static_cast<int>(effective_state_hz / publish_rate)) : 1;

  // ── One hand per side ──────────────────────────────────────────────
  rclcpp::QoS sensor_pub_qos{1};
  sensor_pub_qos.best_effort();
  rclcpp::QoS link_pub_qos{1};
  link_pub_qos.transient_local();
  rclcpp::QoS cmd_sub_qos{1};
  cmd_sub_qos.best_effort();
  rclcpp::QoS calib_status_qos{1};
  calib_status_qos.reliable().transient_local();

  // The loop's tick shape (#956 D82): one whole cycle per hand, or the
  // shared-REQ passes. Set before any hand attaches; the loop is not running.
  const auto set_window =
      std::chrono::duration_cast<udp_hand_driver::HandReadOutcome::Clock::duration>(
          std::chrono::duration<double, std::milli>(broadcast_set_window_ms));
  if (!comm_loop_.SetSharedReq(req_broadcast, set_window)) {
    RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                 "Failed to set req_mode on the comm loop (still running)");
    return CallbackReturn::FAILURE;
  }

  for (std::size_t h = 0; h < sides.size(); ++h) {
    auto unit = std::make_unique<HandUnit>();
    HandUnit& u = *unit;
    u.side = sides[h];
    u.topic_prefix = sides_mode ? sides[h] + "/" : std::string{};
    u.file_suffix = sides_mode ? "_" + sides[h] : one_hand_suffix;
    u.log_tag = sides_mode ? "[" + sides[h] + "] " : std::string{};
    u.link_desc = is_canfd ? ("CAN FD " + endpoint.can_interface + " (" + sides[h] + ")")
                           : (target_ip + ":" + std::to_string(target_port));

    // ── UdpHandController ───────────────────────────────────────────
    const auto ft_names = get_parameter(hand_key(h, "hand_fingertip_names")).as_string_array();
    u.controller = std::make_unique<udp_hand_driver::UdpHandController>(
        udp_hand_driver::UdpHandControllerConfig{
            .target_ip = target_ip,
            .target_port = target_port,
            .local_ip = local_ip,
            .local_interface = local_interface,
            .recv_timeout_ms = recv_timeout_ms,
            .sensor_decimation = sensor_decimation,
            .num_fingertips = num_fingertips_,
            .use_fake_hand = use_fake_hand_,
            .fingertip_names = ft_names,
            .communication_mode = comm_mode,
            .tof_lpf_enabled = tof_lpf_enabled,
            .tof_lpf_cutoff_hz = tof_lpf_cutoff_hz,
            .baro_lpf_enabled = baro_lpf_enabled,
            .baro_lpf_cutoff_hz = baro_lpf_cutoff_hz,
            .ft_config = ft_config,
            .drift_detection_enabled = drift_enabled,
            .drift_threshold = drift_threshold,
            .drift_window_size = drift_window_size,
            .comm_decimation = comm_decimation,
            .loop_rate_hz = loop_rate_hz,
            .fake_lpf_time_constant_s = fake_lpf_time_constant_s,
            .fake_effort_stiffness = fake_effort_stiffness,
            .fake_effort_damping = fake_effort_damping,
            .servo_reset = servo_reset_cfg,
            .fault_reset = fault_reset_cfg_,
        });
    u.controller->SetSensorProtocol(udp_hand_driver::CreateSensorProtocol(protocol_version));
    if (is_canfd) {
      // Constructed in every sil_mode so the stats JSON has its canfd block even
      // under loopmodel (which never calls Open()); the socket is opened by the
      // controller's Start(). The raw pointer is taken before the move and kept
      // only if the controller accepted the comm (SetHandComm destroys it on
      // refusal — see the canfd_comm member note).
      auto comm = std::make_unique<udp_hand_driver::CanFdHandComm>(canfd_cfgs[h]);
      const udp_hand_driver::CanFdHandComm* raw = comm.get();
      // The link decides (one rule, SupportsBroadcastReq): CAN FD serves the
      // shared-REQ tick under cmd_ack none only — it has no echo stage.
      if (req_broadcast && !raw->SupportsBroadcastReq()) {
        RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                     "%sreq_mode broadcast is not supported by this CAN FD link — it needs "
                     "cmd_ack none (#956 D81)",
                     u.log_tag.c_str());
        return CallbackReturn::FAILURE;
      }
      if (!u.controller->SetHandComm(std::move(comm))) {
        RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                     "%sFailed to install the CAN FD link on the controller", u.log_tag.c_str());
        return CallbackReturn::FAILURE;
      }
      u.canfd_comm = raw;
    }
    // The CommLoop polls this flag at the head of every hand's cycle (E-8).
    // Handed over once here, on the controller that will run; on_activate
    // clears the latch before the hands start.
    u.controller->SetEstopFlag(&estop_flag_);
    // The node's loop drives every hand, in this order (D69).
    if (!u.controller->AttachLoop(&comm_loop_)) {
      RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                   "%sFailed to attach the controller to the comm loop", u.log_tag.c_str());
      return CallbackReturn::FAILURE;
    }

    // ── Publishers (LifecyclePublisher — gated by lifecycle state) ─────
    const auto topic = [&u](const std::string& name) {
      return udp_hand_driver::PrefixRelativeTopic(u.topic_prefix, name);
    };
    u.joint_state_pub =
        create_publisher<sensor_msgs::msg::JointState>(topic(joint_state_topic), sensor_pub_qos);
    u.motor_state_pub =
        create_publisher<sensor_msgs::msg::JointState>(topic(motor_state_topic), sensor_pub_qos);
    u.sensor_state_pub =
        create_publisher<rtc_msgs::msg::HandSensorState>(topic(sensor_topic), sensor_pub_qos);
    u.sensor_monitor_pub = create_publisher<rtc_msgs::msg::HandSensorState>(
        topic(sensor_topic) + "/monitor", rclcpp::QoS{1});

    // Link status: standalone rclcpp::Publisher (NOT LifecyclePublisher).
    // Must remain publishable in any lifecycle state — link status is a
    // safety-relevant signal that should report even when Inactive.
    u.link_status_pub = rclcpp::create_publisher<std_msgs::msg::Bool>(
        this->get_node_topics_interface(), topic(link_status_topic), link_pub_qos);

    // ── Hand joint/motor/fingertip names ────────────────────────────────
    auto joint_names = get_parameter(hand_key(h, "joint_state_names")).as_string_array();
    if (joint_names.empty()) {
      joint_names = udp_hand_driver::kDefaultHandMotorNames;
    }
    u.joint_names = joint_names;
    auto motor_names = get_parameter(hand_key(h, "motor_state_names")).as_string_array();
    if (motor_names.empty()) {
      motor_names = udp_hand_driver::kDefaultHandMotorNames;
    }
    u.motor_names = motor_names;
    auto fingertip_names = ft_names;
    if (fingertip_names.empty()) {
      fingertip_names = udp_hand_driver::kDefaultFingertipNames;
    }
    u.fingertip_names = fingertip_names;

    // ── Joint position offsets (degree YAML → radian) ──────────────────
    // Boundary conversion (degrees only at the config edge; radians internal).
    // Applied at +offset on publish and −offset on command so the round-trip
    // is identity. Size must match kNumHandMotors; otherwise fall back to zero
    // (same lenient pattern as the *_names params above).
    u.joint_offset_rad.fill(0.0f);
    {
      const auto offsets_deg =
          get_parameter(hand_key(h, "joint_position_offsets_deg")).as_double_array();
      if (!offsets_deg.empty()) {
        if (offsets_deg.size() != static_cast<std::size_t>(udp_hand_driver::kNumHandMotors)) {
          RCLCPP_WARN(
              ::udp_hand_driver::logging::NodeLogger(),
              "%sjoint_position_offsets_deg size %zu (expected %d) — ignoring, using zero offset",
              u.log_tag.c_str(), offsets_deg.size(), udp_hand_driver::kNumHandMotors);
        } else {
          constexpr double kDeg2Rad = M_PI / 180.0;
          for (std::size_t i = 0; i < offsets_deg.size(); ++i) {
            u.joint_offset_rad[i] = static_cast<float>(offsets_deg[i] * kDeg2Rad);
          }
          RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
                      "%sJoint position offsets applied (%d joints, degree YAML → radian)",
                      u.log_tag.c_str(), udp_hand_driver::kNumHandMotors);
        }
      }
    }

    // ── Joint direction signs (+1 / −1 per joint) ────────────────────────
    // Same leniency as the offsets for a wrong SIZE (ignored, +1 kept), but a
    // wrong VALUE is refused as a whole: a 0 or a 0.5 is not a direction, and
    // applying the valid entries while dropping one would flip some joints
    // and not others with no symptom but a finger that moves the wrong way.
    u.joint_sign = udp_hand_driver::UnitJointSigns();
    {
      const auto signs = get_parameter(hand_key(h, "joint_direction_signs")).as_double_array();
      if (!signs.empty()) {
        bool valid = signs.size() == static_cast<std::size_t>(udp_hand_driver::kNumHandMotors);
        for (const double s : signs) {
          valid = valid && (s == 1.0 || s == -1.0);
        }
        if (!valid) {
          RCLCPP_WARN(::udp_hand_driver::logging::NodeLogger(),
                      "%sjoint_direction_signs must be %d entries of +1.0 / -1.0 (got %zu) — "
                      "ignoring, keeping +1 on every joint",
                      u.log_tag.c_str(), udp_hand_driver::kNumHandMotors, signs.size());
        } else {
          int flipped = 0;
          for (std::size_t i = 0; i < signs.size(); ++i) {
            u.joint_sign[i] = static_cast<float>(signs[i]);
            flipped += (signs[i] < 0.0) ? 1 : 0;
          }
          RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
                      "%sJoint direction signs applied (%d of %d joints reversed)",
                      u.log_tag.c_str(), flipped, udp_hand_driver::kNumHandMotors);
        }
      }
    }

    // ── Pre-allocate ROS2 messages ─────────────────────────────────────
    PreallocateMessages(u);
    // A new controller restarts its SeqLock sequence at 0.
    u.last_published_seq = u.controller->state_sequence();

    // ── Subscriptions ──────────────────────────────────────────────────
    HandUnit* const up = unit.get();  // the unit outlives its subscriptions
    u.joint_command_sub = create_subscription<rtc_msgs::msg::JointCommand>(
        topic(cmd_topic), cmd_sub_qos, [this, up](rtc_msgs::msg::JointCommand::SharedPtr msg) {
          HandUnit& hu = *up;
          if (!hu.controller->IsRunning()) {
            return;
          }
          if (msg->values.size() < static_cast<std::size_t>(udp_hand_driver::kNumHandMotors)) {
            RCLCPP_WARN(::udp_hand_driver::logging::NodeLogger(),
                        "%sJointCommand values size %zu (expected %d)", hu.log_tag.c_str(),
                        msg->values.size(), udp_hand_driver::kNumHandMotors);
            return;
          }
          // L2 under the executor's ros2:callback_* (L1) — the name-reorder +
          // offset + SendCommandAndRequestStates body (guards excluded above).
          RTC_TRACE_SCOPE("hand_joint_command_cb");
          // The publisher labels values in its own (controller / URDF) joint_names
          // order, which can differ from this hand's firmware slot order
          // (joint_names = joint_state_names). Build the firmware-slot ← message
          // map once and remap; fall back to positional consumption (with a
          // one-shot warning) when the message omits names or a firmware joint is
          // unmatched.
          if (!hu.cmd_name_reorder_ready && !msg->joint_names.empty()) {
            hu.cmd_name_reorder =
                udp_hand_driver::BuildCommandNameReorder(hu.joint_names, msg->joint_names);
            bool complete = true;
            for (std::size_t i = 0; i < static_cast<std::size_t>(udp_hand_driver::kNumHandMotors);
                 ++i) {
              if (hu.cmd_name_reorder[i] < 0) {
                complete = false;
                break;
              }
            }
            if (complete) {
              hu.cmd_name_reorder_ready = true;
            } else {
              RCLCPP_WARN(::udp_hand_driver::logging::NodeLogger(),
                          "%sJointCommand joint_names do not cover all %d hand joints — using "
                          "positional order",
                          hu.log_tag.c_str(), udp_hand_driver::kNumHandMotors);
            }
          }
          // Pick each source value by name (firmware slot i ← published index),
          // subtract the per-joint offset, then apply the direction sign:
          // controller frame → firmware frame. offset and sign stay aligned to
          // firmware slot order (joint_names).
          const auto cmd = udp_hand_driver::ApplyCommandNameReorder(
              hu.cmd_name_reorder, hu.cmd_name_reorder_ready, msg->values, hu.joint_offset_rad,
              hu.joint_sign);
          // D39: the feedforward (Nm) rides the same name map with NO offset (a
          // position-frame correction has no business in a torque) but the SAME
          // sign (a torque flips with the joint's direction). Absent → zeros
          // silently; any other size → zeros, one throttled warning and a
          // counter (the position is still applied). command_type / kp / kd are
          // not consumed. The UDP comms ignore ff; the CAN FD comm sends it.
          udp_hand_driver::HandMotorArray ff{};
          if (msg->feedforward.size() == msg->values.size()) {
            ff = udp_hand_driver::ApplyCommandNameReorder(
                hu.cmd_name_reorder, hu.cmd_name_reorder_ready, msg->feedforward,
                udp_hand_driver::HandMotorArray{}, hu.joint_sign);
          } else if (!msg->feedforward.empty()) {
            hu.feedforward_size_mismatch.fetch_add(1, std::memory_order_relaxed);
            RCLCPP_WARN_THROTTLE(::udp_hand_driver::logging::NodeLogger(), *get_clock(), 1000,
                                 "%sJointCommand feedforward size %zu != values size %zu — "
                                 "feedforward zeroed (position applied)",
                                 hu.log_tag.c_str(), msg->feedforward.size(), msg->values.size());
          }
          // A NaN / ±inf feedforward would be serialized as-is into the current
          // frame (the comm only scales by 1/kt): zero that entry, count, warn.
          bool nonfinite = false;
          for (auto& v : ff) {
            if (!std::isfinite(v)) {
              v = 0.0f;
              nonfinite = true;
            }
          }
          if (nonfinite) {
            hu.feedforward_nonfinite.fetch_add(1, std::memory_order_relaxed);
            RCLCPP_WARN_THROTTLE(::udp_hand_driver::logging::NodeLogger(), *get_clock(), 1000,
                                 "%sJointCommand feedforward carried a non-finite value — that "
                                 "entry zeroed (position applied)",
                                 hu.log_tag.c_str());
          }
          hu.controller->SendCommandAndRequestStates(cmd, ff);
        });

    u.calib_cmd_sub = create_subscription<rtc_msgs::msg::CalibrationCommand>(
        topic(calib_cmd_topic), rclcpp::QoS(1).reliable(),
        [up](rtc_msgs::msg::CalibrationCommand::SharedPtr msg) {
          HandUnit& hu = *up;
          if (!hu.controller || !hu.controller->IsRunning()) {
            RCLCPP_WARN(::udp_hand_driver::logging::NodeLogger(),
                        "%sCalibration command ignored: controller not running",
                        hu.log_tag.c_str());
            return;
          }
          RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
                      "%sCalibration command: sensor_type=%u action=%u sample_count=%u",
                      hu.log_tag.c_str(), static_cast<unsigned>(msg->sensor_type),
                      static_cast<unsigned>(msg->action), static_cast<unsigned>(msg->sample_count));
          hu.controller->RequestCalibration(msg->sensor_type, msg->action, msg->sample_count);
        });

    if (!servo_reset_service.empty() && !use_fake_hand_) {
      // Deferred reply: the callback only starts the reset (the publish lane
      // answers), so the executor keeps serving commands meanwhile.
      u.servo_reset_srv = create_service<std_srvs::srv::Trigger>(
          topic(servo_reset_service),
          [this, up](const std::shared_ptr<rclcpp::Service<std_srvs::srv::Trigger>>& /*service*/,
                     const std::shared_ptr<rmw_request_id_t>& request,
                     const std::shared_ptr<std_srvs::srv::Trigger::Request>& /*body*/) {
            HandleServoResetRequest(*up, request);
          });
    }
    if (!fault_reset_service.empty() && !use_fake_hand_) {
      u.fault_reset_srv = create_service<std_srvs::srv::Trigger>(
          topic(fault_reset_service),
          [this, up](const std::shared_ptr<rclcpp::Service<std_srvs::srv::Trigger>>& /*service*/,
                     const std::shared_ptr<rmw_request_id_t>& request,
                     const std::shared_ptr<std_srvs::srv::Trigger::Request>& /*body*/) {
            HandleFaultResetRequest(*up, request);
          });
    }

    u.calib_status_pub = create_publisher<rtc_msgs::msg::CalibrationStatus>(
        topic(calib_status_topic), calib_status_qos);

    {
      std::string names_str;
      for (std::size_t i = 0; i < motor_names.size(); ++i) {
        if (i > 0)
          names_str += ", ";
        names_str += motor_names[i];
      }
      RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(), "%sHand motor order (%zu): [%s]",
                  u.log_tag.c_str(), motor_names.size(), names_str.c_str());
    }

    std::lock_guard<std::mutex> lock(aux_lane_mutex_);
    units_.push_back(std::move(unit));
  }
  // One latch for every hand: the loop re-checks it between hands (D70).
  comm_loop_.SetEstopFlag(&estop_flag_);

  // ── NRT publish lane ───────────────────────────────────────────────
  // Pull, not push (issue #345). The CommLoop stores a POD snapshot into each
  // hand's SeqLock and nothing else; this timer polls the sequences from the
  // default executor thread and publishes whatever the latest snapshots are.
  //
  // Poll faster than the producer. With a same-rate poll, producer and consumer
  // drift in and out of phase and every coincidence where two comm cycles land
  // between two polls costs a publish that is never recovered — the topic rate
  // would sit measurably below loop_rate_hz. Oversampling makes "at most one new
  // sample per poll" the common case instead of the lossy one, at the price of
  // wakeups that cost one atomic load per hand when there is nothing new.
  const auto publish_period = std::chrono::duration<double>(
      1.0 / (loop_rate_hz * udp_hand_driver::kPublishPollOversampling));
  publish_timer_ =
      create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(publish_period),
                        [this]() { PollAndPublish(); });

  // E-Stop input (E-8). Latch-only: `true` sets the flag the CommLoop polls
  // at the head of every hand's cycle and between hands (zero-write of every
  // hand + self-exit, UdpHandController::RunCommCycle / HandCommLoop); `false`
  // is ignored — the only way back is deactivate → activate, which clears the
  // latch right before the hands start. Reliable depth 1 so a single publish
  // is not dropped the way the best-effort command stream may be. One topic
  // for every hand (D70). Node-level only: nothing here knows whether a loop
  // is running — a `true` received while Inactive is discarded by the next
  // on_activate.
  estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      estop_topic, rclcpp::QoS(1).reliable(), [this](std_msgs::msg::Bool::SharedPtr msg) {
        if (!msg->data) {
          return;
        }
        if (estop_flag_.exchange(true, std::memory_order_acq_rel)) {
          return;  // already latched
        }
        const bool any_running = std::any_of(units_.begin(), units_.end(), [](const auto& u) {
          return u->controller && u->controller->IsRunning();
        });
        if (any_running) {
          RCLCPP_WARN(::udp_hand_driver::logging::NodeLogger(),
                      "E-Stop received: the CommLoop zero-writes once and stops; "
                      "deactivate → activate to resume");
        } else {
          RCLCPP_WARN(::udp_hand_driver::logging::NodeLogger(),
                      "E-Stop received while the CommLoop is not running: latched, and "
                      "discarded by the next activate");
        }
      });

  const int status_period_ms =
      (calib_status_rate_hz > 0.0) ? static_cast<int>(1000.0 / calib_status_rate_hz) : 200;
  calib_status_timer_ = create_wall_timer(std::chrono::milliseconds(status_period_ms),
                                          [this]() { PublishCalibrationStatus(); });

  // Cache config values needed by on_activate / the stats JSON
  comm_mode_str_ = comm_mode_str;
  protocol_version_ = protocol_version;
  req_mode_ = req_mode;

  std::string links;
  for (const auto& u : units_) {
    links += (links.empty() ? "" : ", ");
    links += u->link_desc;
  }
  RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
              "UdpHandNode configured: link %s, direct publish from EventLoop, comm=%s, "
              "protocol=%s",
              links.c_str(), comm_mode_str.c_str(), protocol_version.c_str());
  return CallbackReturn::SUCCESS;
}

bool UdpHandNode::StartHand(std::size_t index) {
  return units_.at(index)->controller->Start();
}

bool UdpHandNode::HandRunning(std::size_t index) const {
  return index < units_.size() && units_[index]->controller &&
         units_[index]->controller->IsRunning();
}

UdpHandNode::CallbackReturn UdpHandNode::on_activate(const rclcpp_lifecycle::State& state) {
  // Parent call activates LifecyclePublishers — must be called first.
  LifecycleNode::on_activate(state);

  // ── Per-tick timing CSV setup ──────────────────────────────────────
  // Inject producer before the loop starts so the CommLoop thread sees a
  // non-null producer on its first iteration. The loop (PeriodicRtThread)
  // computes jitter against its own loop_rate_hz period budget.
  // enable_timing_log false: no producer, so the loop records no tick.
  comm_loop_.SetTimingProducer(enable_timing_log_ ? &hand_timing_producer_
                                                  : static_cast<rtc::HandTimingBuffer*>(nullptr));

  // Per-run counters, reset where the controllers reset their own (Start →
  // PrepareRun → ResetCommStats) so one stats JSON never mixes two runs.
  for (auto& u : units_) {
    u->feedforward_size_mismatch.store(0, std::memory_order_relaxed);
    u->feedforward_nonfinite.store(0, std::memory_order_relaxed);
  }

  // Every run starts untripped (see the estop_flag_ member note). A `true`
  // that lands after this exchange and before the first tick still stops the
  // loop — it arrived once we had committed to run.
  if (estop_flag_.exchange(false, std::memory_order_acq_rel)) {
    RCLCPP_WARN(::udp_hand_driver::logging::NodeLogger(),
                "Discarding the E-Stop received while Inactive: this activate is the resume");
  }

  // Every hand starts before the loop thread does, so a hand whose start fails
  // ends the activate with no hand transacting: the hands already started are
  // stopped again (their links closed) and the loop never runs (#906 B3).
  for (std::size_t i = 0; i < units_.size(); ++i) {
    if (!StartHand(i)) {
      RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                   "%sFailed to start UdpHandController (%s)", units_[i]->log_tag.c_str(),
                   units_[i]->link_desc.c_str());
      for (std::size_t j = 0; j < i; ++j) {
        units_[j]->controller->Stop();
      }
      comm_loop_.SetTimingProducer(static_cast<rtc::HandTimingBuffer*>(nullptr));
      LifecycleNode::on_deactivate(state);  // back to Inactive with inactive publishers
      return CallbackReturn::FAILURE;
    }
  }
  // The controllers are attached, so their Start() prepared each run but left
  // the thread to us: started only once every hand on the loop has started.
  // A thread that cannot be created throws with Running() false; it takes the
  // same rollback as a loop that did not start, back to Inactive, so a retry
  // is an activate and not a reconfigure.
  try {
    comm_loop_.Start(
        {.thread_config = udp_hand_driver::kHandCommThreadConfig, .frequency_hz = loop_rate_hz_});
  } catch (const std::exception& e) {
    RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(),
                 "CommLoop thread could not be created: %s", e.what());
  }
  if (!comm_loop_.Running()) {
    // PeriodicRtThread::Start() is a silent no-op on a bad rate or a loop that
    // still runs; neither is reachable from configure, but a dead loop must
    // not pass for an active node.
    RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(), "CommLoop thread did not start");
    for (auto& u : units_) {
      u->controller->Stop();
    }
    comm_loop_.SetTimingProducer(static_cast<rtc::HandTimingBuffer*>(nullptr));
    LifecycleNode::on_deactivate(state);
    return CallbackReturn::FAILURE;
  }
  RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
              "CommLoop thread started (mode=%s, loop_rate=%.1f Hz, hands=%zu)",
              comm_mode_str_.c_str(), loop_rate_hz_, units_.size());
  // A run has started: from here the stats JSON describes it, without the
  // previous run's failure verdict (#927 I-1). Not before the start — a failed
  // start leaves the previous run's JSON and verdict to the teardown save.
  {
    std::lock_guard<std::mutex> lock(aux_lane_mutex_);
    has_run_ = true;
    for (auto& u : units_) {
      u->failure_latched = false;
      // The counters behind the cmd_ack WARN were reset with this run.
      u->warned_cmd_ack_silent = false;
      u->warned_cmd_ack_echoes = false;
    }
  }

  // Fake mode needs no node-side self-tick: the CommLoop RT thread self-clocks
  // at loop_rate_hz exactly as in real mode and latches each hand's staged
  // command each cycle (see UdpHandController::RunFakeCommCycle). Commands flow
  // through the normal command sub → SendCommandAndRequestStates staging path.

  // Failure Detector — one per hand, no cross-hand propagation (D74): a link
  // down on one hand saves that hand's stats and stops nothing else. Skipped
  // in fake mode.
  const bool enable_fd = get_parameter("enable_failure_detector").as_bool() && !use_fake_hand_;
  if (enable_fd) {
    udp_hand_driver::UdpHandFailureDetector::Config fd_cfg;
    fd_cfg.failure_threshold = static_cast<int>(get_parameter("failure_threshold").as_int());
    fd_cfg.check_motor = get_parameter("check_motor").as_bool();
    fd_cfg.check_sensor = get_parameter("check_sensor").as_bool();
    // 1b force layout → detector checks fx,fy,fz in sensor_force, not the int32
    // sensor_data buffer (which stays zero on 1b and would false-trigger).
    fd_cfg.sensor_force_layout = sensor_uses_force_layout_;
    // The rate detector measures controller.cycle_count() growth, which
    // increments once per comm cycle — i.e. at loop_rate_hz / comm_decimation,
    // since decimated skip cycles do no I/O and no cycle accounting. A
    // min_rate_hz set against the nominal loop rate would therefore false-
    // trigger when comm_decimation > 1. Scale the floor down to match.
    const int comm_dec = udp_hand_driver::ClampCommDecimation(
        static_cast<int>(get_parameter("comm_decimation").as_int()));
    const double min_rate_nominal = get_parameter("min_rate_hz").as_double();
    fd_cfg.min_rate_hz = min_rate_nominal / static_cast<double>(comm_dec);
    if (comm_dec > 1) {
      RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
                  "min_rate_hz scaled by comm_decimation=%d: %.1f -> %.1f Hz", comm_dec,
                  min_rate_nominal, fd_cfg.min_rate_hz);
    }
    fd_cfg.rate_fail_threshold = static_cast<int>(get_parameter("rate_fail_threshold").as_int());
    fd_cfg.check_link = get_parameter("check_link").as_bool();
    // Per-channel cycle counts converted from link_fail_timeout_ms at
    // on_configure — the SAME values the publish / stats link_ok reads through
    // UdpHandController::LinkDown (single source, no drift).
    fd_cfg.link_fail_threshold = static_cast<int>(link_fail_threshold_);
    fd_cfg.link_fail_threshold_sensor = static_cast<int>(link_fail_threshold_sensor_);
    // Split startup grace (#2): rate warmup (long) vs link grace (short). The
    // rate grace suppresses the polling-rate E-STOP while the loop reaches steady
    // cadence; the link grace only spans the ARP/firmware-boot transient, so a
    // dead link latches well below the CM device_timeout (1000 ms) instead of
    // waiting out the full rate warmup.
    fd_cfg.startup_grace_ms = get_parameter("startup_grace_ms").as_double();
    fd_cfg.link_startup_grace_ms = get_parameter("link_startup_grace_ms").as_double();
    fd_cfg.sensor_startup_grace_ms = get_parameter("sensor_startup_grace_ms").as_double();

    // The failure detector is an aux thread of the *hand driver* process, which
    // the launch taskset-pins to its own core (logical 11 on NUC13, in the cset
    // "system" cpuset). Reuse nrt_logging's SCHED_OTHER policy / nice, but drop
    // the CPU pin (cpu_core = -1): the dedicated nrt core (slot 8 -> logical 12)
    // is owned by the CM's cset "user" cpuset (issue #151), so pinning this
    // separate process's thread there EINVALs under an active shield. Inheriting
    // the hand process affinity keeps the detector beside the driver it monitors.
    auto cfgs = rtc::SelectThreadConfigs();
    auto fd_thread_cfg = cfgs.nrt_logging;
    fd_thread_cfg.cpu_core = -1;
    for (auto& unit : units_) {
      HandUnit* const up = unit.get();
      unit->failure_detector = std::make_unique<udp_hand_driver::UdpHandFailureDetector>(
          *unit->controller, fd_cfg, fd_thread_cfg);
      unit->failure_detector->SetFailureCallback([this, up](const std::string& reason) {
        RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(), "%sHand failure detected: %s",
                     up->log_tag.c_str(), reason.c_str());
        // Persist the forensic counters at failure time — the process may be
        // torn down (E-STOP) before any graceful-teardown save runs.
        SaveCommStats(*up, /*verbose=*/true);
      });
      unit->failure_detector->Start();
      RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(),
                  "%sUdpHandFailureDetector started (50 Hz, threshold=%d)", unit->log_tag.c_str(),
                  fd_cfg.failure_threshold);
    }
  }

  // ── Periodic stats save (crash-safety) ─────────────────────────────
  // Fixed 10 s interval (constant, not a ROS param): keeps the stats JSON at
  // most 10 s stale after SIGKILL / power loss. Quiet (verbose=false).
  {
    constexpr auto kStatsSavePeriod = std::chrono::seconds(10);
    // cb_group_aux_: blocking JSON write. Off the default executor thread, which
    // also serves the joint-command subscription (issue #345).
    stats_save_timer_ =
        create_wall_timer(kStatsSavePeriod, [this]() { SaveCommStats(false); }, cb_group_aux_);
  }

  // ── Per-tick timing CSV: open once, (re)start the drain timer ──────
  // Two lifetimes, deliberately separated (issue #345). The logger opens on the
  // first activation only. The drain timer is recreated on *every* activation
  // because StopRuntime() now cancels it to quiesce the aux lane — keeping both
  // on one flag would either skip on_deactivate's straggler drain (if the flag
  // were cleared) or leave the timer dead after deactivate -> activate (if not).
  if (enable_timing_log_ && !hand_timing_opened_) {
    if (!hand_timing_logger_.Open(timing_file_suffix_)) {
      RCLCPP_WARN(::udp_hand_driver::logging::NodeLogger(),
                  "UdpHandTimingLogger::Open() failed — timing CSV disabled");
    } else {
      RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(), "Hand tick-timing CSV: %s",
                  hand_timing_logger_.Path().c_str());
    }
    hand_timing_opened_ = true;
  }
  // cb_group_aux_: this is the heaviest callback in the process — one 1 Hz
  // burst writes up to kHandTimingBufferCapacity (512) CSV rows, two orders
  // of magnitude more per invocation than CM's equivalent drain, which its own
  // nrt_logging thread runs at 100 Hz (rt_tick_timing_sample.hpp) (issue #345).
  if (enable_timing_log_) {
    hand_timing_timer_ =
        create_wall_timer(std::chrono::seconds(1), [this]() { DrainHandTiming(); }, cb_group_aux_);
  }

  RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(), "UdpHandNode activated");
  return CallbackReturn::SUCCESS;
}

void UdpHandNode::DrainHandTiming() {
  // Two callers now: the 1 Hz aux timer (hand_aux_io thread) and on_deactivate's
  // straggler drain (executor thread). hand_timing_producer_ is SPSC — a
  // *single* consumer — so the two must never overlap. StopRuntime() cancels the
  // timer and waits out any in-flight callback before on_deactivate drains, and
  // this lock enforces the invariant rather than relying on that ordering (#345).
  std::lock_guard lock(aux_lane_mutex_);
  if (units_.empty())
    return;
  hand_timing_producer_.Drain(
      [this](const rtc::RtTickTimingSample& s) { hand_timing_logger_.Log(s); });
  const std::uint64_t drops = hand_timing_producer_.DropCount();
  if (drops > hand_timing_drop_baseline_) {
    const std::uint64_t delta = drops - hand_timing_drop_baseline_;
    hand_timing_drop_baseline_ = drops;
    RCLCPP_WARN(::udp_hand_driver::logging::NodeLogger(),
                "Hand timing SPSC dropped %lu samples since last drain",
                static_cast<unsigned long>(delta));
  }
}

UdpHandNode::CallbackReturn UdpHandNode::on_deactivate(const rclcpp_lifecycle::State& state) {
  StopRuntime();
  // Drop the producer pointer so a stopped loop cannot push into a
  // potentially-recreated buffer on a future activation.
  comm_loop_.SetTimingProducer(static_cast<rtc::HandTimingBuffer*>(nullptr));
  // Drain any stragglers so the CSV reflects everything pushed before stop. Safe
  // as the sole consumer here: StopRuntime() above cancelled the aux timer and
  // waited out any in-flight aux callback (issue #345).
  if (hand_timing_opened_) {
    DrainHandTiming();
  }

  // Parent call deactivates LifecyclePublishers.
  LifecycleNode::on_deactivate(state);

  RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(), "UdpHandNode deactivated");
  return CallbackReturn::SUCCESS;
}

UdpHandNode::CallbackReturn UdpHandNode::on_cleanup(const rclcpp_lifecycle::State& /*state*/) {
  // Unconditional, not state-conditional: ReleaseResources() must never run
  // while an aux-lane callback can still be in flight, and StopRuntime() is the
  // only thing that guarantees that. Making every caller responsible for
  // ordering it left the guarantee resting on an invariant nothing enforced —
  // and on_shutdown's guard silently failed to hold it (issue #345). Every
  // branch inside StopRuntime() is null-guarded and both Stop()s are idempotent,
  // so the configure -> cleanup path (hands built, never started) is a
  // no-op beyond one "stopped: 0 cycles" log line per hand.
  StopRuntime();
  SaveCommStats();
  ReleaseResources();

  RCLCPP_INFO(::udp_hand_driver::logging::NodeLogger(), "UdpHandNode cleaned up");
  return CallbackReturn::SUCCESS;
}

UdpHandNode::CallbackReturn UdpHandNode::on_shutdown(const rclcpp_lifecycle::State& state) {
  // `state` — NOT get_current_state(). rclcpp_lifecycle dispatches transition
  // callbacks after moving the machine into the transition state, so inside this
  // callback get_current_state() is TRANSITION_STATE_SHUTTINGDOWN and never
  // PRIMARY_STATE_ACTIVE; the previous primary state arrives as the argument.
  // The old get_current_state() form was therefore dead, and shutdown-from-active
  // skipped the deactivate path entirely (issue #345).
  if (state.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    on_deactivate(state);
  }
  return on_cleanup(state);
}

UdpHandNode::CallbackReturn UdpHandNode::on_error(const rclcpp_lifecycle::State& /*state*/) {
  RCLCPP_ERROR(::udp_hand_driver::logging::NodeLogger(), "UdpHandNode error — attempting recovery");
  // Preserve the order: cancel timers → stop threads → save stats → release.
  StopRuntime();
  SaveCommStats();
  ReleaseResources();

  // SUCCESS -> Unconfigured (recoverable), not Finalized.
  return CallbackReturn::SUCCESS;
}

// ── Teardown helpers (shared by on_deactivate / on_cleanup / on_error) ───────

void UdpHandNode::StopRuntime() {
  // Before anything here blocks: this thread also delivers the E-Stop, so while
  // it waits below the comm loop could send servo-on past one still queued.
  for (auto& u : units_) {
    if (u->controller) {
      u->controller->PauseServoReset();
    }
  }
  // Quiesce the aux lane first. cancel() guarantees no *further* invocation, but
  // says nothing about one already running on the hand_aux_io thread, so take
  // aux_lane_mutex_ empty as a barrier once no new callback can start. The
  // detectors are joined before the barrier because their failure callbacks
  // are the third SaveCommStats caller — joining them first makes the barrier
  // conclusive rather than a snapshot (issue #345).
  if (stats_save_timer_) {
    stats_save_timer_->cancel();
    stats_save_timer_.reset();
  }
  // Timer only — `hand_timing_opened_` stays true so a later on_activate
  // reuses the open CSV instead of re-running Open().
  if (hand_timing_timer_) {
    hand_timing_timer_->cancel();
    hand_timing_timer_.reset();
  }
  for (auto& u : units_) {
    if (u->failure_detector) {
      // Join outside the lock: the detector's failure callback is itself a
      // SaveCommStats caller, so it can be blocked on aux_lane_mutex_ — joining
      // while holding that mutex would deadlock against the thread being joined.
      u->failure_detector->Stop();
    }
  }
  {
    // Barrier and destruction share one critical section. An aux callback that
    // already entered SaveCommStats holds this mutex and dereferences
    // failure_detector directly (it is a unique_ptr, so the reader gets no
    // ownership), which means a reset placed before the barrier frees the
    // object out from under a live reader.
    std::lock_guard<std::mutex> quiesce(aux_lane_mutex_);
    for (auto& u : units_) {
      // The verdict outlives the detector: the teardown save after this
      // (on_cleanup / on_error / ~UdpHandNode) must still report it (#927 I-1).
      // Only a live detector updates it — a second StopRuntime() in the same
      // teardown finds none and keeps the first one's verdict.
      if (u->failure_detector) {
        u->failure_latched = u->failure_detector->failed();
      }
      u->failure_detector.reset();
    }
  }
  // The loop first: its thread runs every hand's cycle, so no comm a
  // controller closes in Stop() may still be in use (Stop() joins it too —
  // idempotent — but the order is the node's to state). Stop() is called
  // unconditionally (it is idempotent): the E-Stop self-exit clears running_
  // from inside the CommLoop (#4), so an IsRunning() guard would skip the
  // required socket close + stats log after an E-Stop.
  comm_loop_.Join();
  for (auto& u : units_) {
    if (u->controller) {
      // The servos before the reply and the link: a reset cut short here must
      // not leave the hand off, unless the hand E-Stop is what cut it short.
      const bool on_sent =
          u->controller->RestoreServosAfterLoopJoin([this]() { return EstopLatchedNow(); });
      if (on_sent) {
        RCLCPP_WARN(::udp_hand_driver::logging::NodeLogger(),
                    "%sStopped with the servos off: servo-on sent (no reply awaited)",
                    u->log_tag.c_str());
      }
      if (u->servo_reset_request) {
        if (u->controller->ServoResetBusy()) {
          AnswerServoReset(
              *u, false,
              on_sent ? "outcome=aborted servo_on=sent" : "outcome=aborted servo_on=not_sent");
        } else {
          PollServoReset(*u);  // it ended before the loop did
        }
      }
      if (u->fault_reset_request) {
        if (u->controller->FaultResetBusy()) {
          AnswerFaultReset(*u, false, "outcome=aborted");  // the hand goes on by itself
        } else {
          PollFaultReset(*u);
        }
      }
      u->controller->Stop();
    }
  }
}

void UdpHandNode::ReleaseResources() {
  // Aux-lane timers first, for the same reason StopRuntime() cancels them: their
  // callbacks run on the hand_aux_io thread and touch the hands, which this
  // function destroys below (issue #345).
  //
  // Precondition — every caller (on_cleanup, on_error) runs StopRuntime() first,
  // so by the time the hands go the aux timers are gone, the detectors are
  // joined, the loop is joined, and the quiesce barrier has waited out any
  // in-flight callback. That ordering is what makes the clear below safe.
  stats_save_timer_.reset();
  hand_timing_timer_.reset();
  calib_status_timer_.reset();
  publish_timer_.reset();
  estop_sub_.reset();
  // The loop forgets the hands first (joined by StopRuntime(), so this cannot
  // be refused), the same order as on_configure.
  (void)comm_loop_.Clear();
  {
    // Each unit drops its subscriptions and publishers, then its controller
    // (whose destructor joins the already-joined loop — no wait under the
    // lock). No detector is alive here (StopRuntime() reset them): a live one
    // would be joined under this lock while its failure callback waits on it.
    std::lock_guard<std::mutex> lock(aux_lane_mutex_);
    units_.clear();
  }
}
