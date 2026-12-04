// ── mujoco_simulator_node.cpp
// ───────────────────────────────────────────────── ROS2 lifecycle node for
// MuJoCo simulation with multi-group support. robot_response groups use MuJoCo
// physics; fake_response groups use LPF. All groups use rtc_msgs/JointCommand
// for commands, sensor_msgs/JointState for state publishing.
//
// Lifecycle states:
//   Unconfigured -> on_configure -> Inactive -> on_activate -> Active
//   Active -> on_deactivate -> Inactive -> on_cleanup -> Unconfigured
//
// Tier 1 (on_configure): parameters, simulator, publishers, subscribers.
// Tier 2 (on_activate): sim Start, timers.
// ──────────────────────────────────────────────────────────────────────────────
#include "rtc_mujoco_sim/mujoco_simulator.hpp"
#include "rtc_mujoco_sim/ros2_resource_provider.hpp"
#include <rtc_msgs/msg/joint_command.hpp>
#include <rtc_msgs/msg/sim_sensor.hpp>
#include <rtc_msgs/msg/sim_sensor_state.hpp>
#include <rtc_msgs/srv/launch_ball.hpp>
#include <rtc_msgs/srv/set_external_wrench.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

using namespace std::chrono_literals;
namespace urtc = rtc;

namespace {
// Frame the contact-point debug lane stamps. Spelled out rather than taken from
// object_state_config_.frame_id: that one names whatever reference_body the
// object lane was pointed at, while a contact point is always MuJoCo world.
// The two coincide with the shipped (empty) reference_body, which is what makes
// a contact point and an object pose comparable without a transform.
constexpr const char* kWorldFrameId = "world";

// Echo a request's numbers back in the response rather than only in the node's
// log. A caller sweeping release states records the response; making it read
// the values the simulator actually armed closes the loop without a second
// query, and makes a unit-converted or transposed request visible on the spot.
[[nodiscard]] std::string FormatTriple(const std::array<double, 3>& v) {
  std::ostringstream os;
  os << std::fixed << std::setprecision(4) << v[0] << ' ' << v[1] << ' ' << v[2];
  return os.str();
}
}  // namespace

// ── GroupRosHandles
// ──────────────────────────────────────────────────────────────

struct GroupRosHandles {
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::JointState>::SharedPtr state_pub;
  rclcpp_lifecycle::LifecyclePublisher<rtc_msgs::msg::SimSensorState>::SharedPtr sensor_pub;
  // Contact wrench publishers (one per discovered target). Size matches
  // sim_->GetContactWrenchInfos(group_idx). Empty when ContactWrenchConfig
  // is disabled or no mjSENS_CONTACT sensors exist in the model.
  std::vector<rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::WrenchStamped>::SharedPtr>
      contact_wrench_pubs;
  std::vector<rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr>
      contact_state_pubs;
  // Last published contact_state per target — Bool topic transitions only.
  std::vector<bool> contact_state_last;
  // Debug lane (ContactWrenchConfig::publish_debug). Empty unless that key is
  // true. Separate from the wrench lane on purpose: the wrench is expressed in
  // the fingertip's own frame, while these two are the contact as MuJoCo
  // reports it — a WORLD-frame point and a signed distance — so they say where
  // the touch is, which the per-fingertip wrenches cannot without forward
  // kinematics through this hand's closed chain.
  std::vector<rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PointStamped>::SharedPtr>
      contact_point_pubs;
  std::vector<rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64>::SharedPtr>
      contact_depth_pubs;
  rclcpp::Subscription<rtc_msgs::msg::JointCommand>::SharedPtr cmd_sub;
  rclcpp::TimerBase::SharedPtr fake_timer;  // fake groups only
  std::size_t group_idx{0};
  std::unordered_map<std::string, std::size_t> name_index_map;
  bool indices_resolved{false};
};

// ── MuJoCoSimulatorNode
// ────────────────────────────────────────────────────────

class MuJoCoSimulatorNode : public rclcpp_lifecycle::LifecycleNode {
 public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  MuJoCoSimulatorNode() : LifecycleNode("mujoco_simulator") {
    urtc::RegisterRos2ResourceProvider();
    // Lifecycle design: constructor is intentionally minimal.
    // All resource allocation happens in on_configure().
  }

  // Ctrl-C reaches here without any transition: the Jazzy LifecycleNode
  // destructor does not call on_shutdown, and the launch sends no SHUTDOWN.
  // So the CSV lanes are drained and closed here, after the sim has stopped.
  ~MuJoCoSimulatorNode() override {
    if (sim_ && sim_->IsRunning()) {
      sim_->Stop();
    }
    DrainAndCloseCsvLanes();
  }

  /// Tier 1: parameters, simulator, publishers, subscribers.
  CallbackReturn on_configure(const rclcpp_lifecycle::State& /*state*/) override {
    DeclareAndLoadParameters();
    CreateSimulator();
    CreateGroupHandles();

    sim_status_pub_ =
        create_publisher<std_msgs::msg::Float64MultiArray>("/sim/status", rclcpp::QoS(1));
    // The simulator's clock: the step's sim time [s], with the first robot
    // group's state publish (so at that group's state_publish_divisor) — for
    // a tool that times its script by sim time. Message stamps elsewhere stay
    // wall time.
    sim_time_pub_ = create_publisher<std_msgs::msg::Float64>("/sim/time", rclcpp::QoS(1));

    // The external wrench report. A report that cannot name its body, or has
    // no rate, is refused rather than left silent: its reader would log
    // "nothing known" for a whole run and the run would look like one without
    // a push.
    ext_report_body_id_ = -1;
    if (!ext_report_topic_.empty()) {
      ext_report_body_id_ = sim_->FindBodyId(ext_report_body_.c_str());
      if (ext_report_body_id_ <= 0 || !std::isfinite(ext_report_rate_hz_) ||
          ext_report_rate_hz_ <= 0.0) {
        RCLCPP_ERROR(get_logger(),
                     "[MuJoCoSimulatorNode] external_wrench_report: body '%s' is not a movable "
                     "body of the model, or rate_hz %.3f is not finite and > 0",
                     ext_report_body_.c_str(), ext_report_rate_hz_);
        return CallbackReturn::FAILURE;
      }
      // ARCH-6: depth 1 — a latest-wins report.
      ext_report_pub_ = create_publisher<geometry_msgs::msg::WrenchStamped>(
          ext_report_topic_, rclcpp::QoS(rclcpp::KeepLast(1)));
      ext_report_msg_.header.frame_id = ext_report_body_;
    }

    set_external_wrench_srv_ = create_service<rtc_msgs::srv::SetExternalWrench>(
        "/sim/set_external_wrench",
        [this](const std::shared_ptr<rtc_msgs::srv::SetExternalWrench::Request> req,
               std::shared_ptr<rtc_msgs::srv::SetExternalWrench::Response> res) {
          SetExternalWrenchCallback(req, res);
        });

    launch_ball_srv_ = create_service<std_srvs::srv::Trigger>(
        "/sim/launch_ball", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                   std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          if (!sim_ || !sim_->HasProjectileBall()) {
            response->success = false;
            response->message = "projectile ball is disabled (projectile_ball.enabled: false)";
            return;
          }
          sim_->RequestProjectileBallLaunch();
          response->success = true;
          response->message = "projectile ball launch requested";
        });
    launch_ball_at_srv_ = create_service<rtc_msgs::srv::LaunchBall>(
        "/sim/launch_ball_at", [this](const std::shared_ptr<rtc_msgs::srv::LaunchBall::Request> req,
                                      std::shared_ptr<rtc_msgs::srv::LaunchBall::Response> res) {
          LaunchBallCallback(req, res);
        });
    reset_ball_srv_ = create_service<std_srvs::srv::Trigger>(
        "/sim/reset_ball", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                  std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          if (!sim_ || !sim_->HasProjectileBall()) {
            response->success = false;
            response->message = "projectile ball is disabled (projectile_ball.enabled: false)";
            return;
          }
          sim_->RequestProjectileBallReset();
          response->success = true;
          response->message = "projectile ball reset requested";
        });
    // Whole-scene reset — the viewer's `R` without a viewer. The sim loop
    // drains the request on its synchronous path (pending commands are
    // dropped, the control mode persists) and returns to reset_keyframe /
    // initial_qpos, so a headless run can reproduce its start state (#977).
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
        "/sim/reset", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          if (!sim_) {
            response->success = false;
            response->message = "simulator is not configured";
            return;
          }
          sim_->RequestReset();
          response->success = true;
          response->message = "scene reset requested";
        });

    RCLCPP_INFO(get_logger(),
                "[MuJoCoSimulatorNode] Configured — model: %s  viewer: %s  "
                "groups: %zu  max_rtf: %.1f",
                model_path_.c_str(), enable_viewer_ ? "ON" : "OFF", sim_->NumGroups(), max_rtf_);
    return CallbackReturn::SUCCESS;
  }

  /// Tier 2: start simulation and timers.
  CallbackReturn on_activate(const rclcpp_lifecycle::State& state) override {
    LifecycleNode::on_activate(state);

    if (clock_lane_enabled_) {
      OpenClockLaneCsv();
    }
    if (ball_contact_lane_enabled_) {
      OpenBallContactCsv();
    }
    sim_->Start();
    if (!sim_->IsRunning()) {
      // The sim thread could not be created (Start() logged why). Undo this
      // activation — the CSVs above and the base activation at the top — and
      // stay Inactive.
      RCLCPP_ERROR(get_logger(), "[MuJoCoSimulatorNode] Simulation thread did not start");
      CloseClockLaneCsv();
      CloseBallContactCsv();
      LifecycleNode::on_deactivate(state);
      return CallbackReturn::FAILURE;
    }
    CreateTimers();

    RCLCPP_INFO(get_logger(), "[MuJoCoSimulatorNode] Activated");
    return CallbackReturn::SUCCESS;
  }

  /// Stop simulation and timers.
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& state) override {
    // Cancel all timers
    if (status_timer_)
      status_timer_->cancel();
    if (ext_report_timer_)
      ext_report_timer_->cancel();
    if (clock_lane_timer_)
      clock_lane_timer_->cancel();
    if (ball_contact_timer_)
      ball_contact_timer_->cancel();
    for (auto& h : group_handles_) {
      if (h.fake_timer)
        h.fake_timer->cancel();
    }

    if (sim_ && sim_->IsRunning()) {
      sim_->Stop();
    }

    // One last drain before the file closes, so the tail of the run is not the
    // part that goes missing.
    DrainAndCloseCsvLanes();

    LifecycleNode::on_deactivate(state);
    RCLCPP_INFO(get_logger(), "[MuJoCoSimulatorNode] Deactivated");
    return CallbackReturn::SUCCESS;
  }

  /// Release all resources (reverse order of on_configure).
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& /*state*/) override {
    status_timer_.reset();
    ext_report_timer_.reset();
    clock_lane_timer_.reset();
    ball_contact_timer_.reset();
    for (auto& h : group_handles_) {
      h.fake_timer.reset();
      h.cmd_sub.reset();
      h.sensor_pub.reset();
      h.contact_wrench_pubs.clear();
      h.contact_state_pubs.clear();
      h.contact_state_last.clear();
      h.contact_point_pubs.clear();
      h.contact_depth_pubs.clear();
      h.state_pub.reset();
    }
    group_handles_.clear();
    object_state_pub_.reset();
    object_state_msg_.transforms.clear();
    sim_status_pub_.reset();
    sim_time_pub_.reset();
    sim_time_group_.reset();
    ext_report_pub_.reset();
    set_external_wrench_srv_.reset();
    launch_ball_srv_.reset();
    launch_ball_at_srv_.reset();
    reset_ball_srv_.reset();
    reset_srv_.reset();
    ground_truth_pub_.reset();
    camera_position_pub_.reset();
    sim_.reset();
    group_configs_.clear();

    RCLCPP_INFO(get_logger(), "[MuJoCoSimulatorNode] Cleaned up");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State& state) override {
    // `state`, not get_current_state(): inside a transition callback the
    // machine is already in TRANSITION_STATE_SHUTTINGDOWN, and the previous
    // primary state arrives as the argument.
    if (state.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      on_deactivate(state);
    }
    return on_cleanup(state);
  }

  CallbackReturn on_error(const rclcpp_lifecycle::State& /*state*/) override {
    RCLCPP_ERROR(get_logger(), "[MuJoCoSimulatorNode] Error — attempting recovery");
    if (status_timer_)
      status_timer_->cancel();
    if (ext_report_timer_)
      ext_report_timer_->cancel();
    if (clock_lane_timer_)
      clock_lane_timer_->cancel();
    if (ball_contact_timer_)
      ball_contact_timer_->cancel();
    for (auto& h : group_handles_) {
      if (h.fake_timer)
        h.fake_timer->cancel();
    }
    if (sim_ && sim_->IsRunning()) {
      sim_->Stop();
    }
    DrainAndCloseCsvLanes();

    status_timer_.reset();
    ext_report_timer_.reset();
    clock_lane_timer_.reset();
    ball_contact_timer_.reset();
    for (auto& h : group_handles_) {
      h.fake_timer.reset();
      h.cmd_sub.reset();
      h.sensor_pub.reset();
      h.contact_wrench_pubs.clear();
      h.contact_state_pubs.clear();
      h.contact_state_last.clear();
      h.contact_point_pubs.clear();
      h.contact_depth_pubs.clear();
      h.state_pub.reset();
    }
    group_handles_.clear();
    object_state_pub_.reset();
    object_state_msg_.transforms.clear();
    sim_status_pub_.reset();
    sim_time_pub_.reset();
    sim_time_group_.reset();
    ext_report_pub_.reset();
    set_external_wrench_srv_.reset();
    launch_ball_srv_.reset();
    launch_ball_at_srv_.reset();
    reset_ball_srv_.reset();
    reset_srv_.reset();
    ground_truth_pub_.reset();
    camera_position_pub_.reset();
    sim_.reset();
    group_configs_.clear();

    return CallbackReturn::SUCCESS;
  }

 private:
  // ── Parameter loading
  // ────────────────────────────────────────────────────────
  void DeclareAndLoadParameters() {
    declare_parameter("model_path", std::string(""));
    declare_parameter("enable_viewer", true);
    declare_parameter("sync_timeout_ms", 50.0);
    declare_parameter("sync_timeout_armed_ms", 0.0);
    declare_parameter("max_rtf", 0.0);
    declare_parameter("control_rate", 500.0);
    declare_parameter("physics_timestep", 0.0);
    declare_parameter("n_substeps", 1);
    declare_parameter("viewer_refresh_rate", 60.0);
    declare_parameter("viewer_input_enabled", true);
    declare_parameter("reset_keyframe", std::string(""));
    declare_parameter("settle_steps", 0);
    declare_parameter("viewer_camera.lookat", std::vector<double>{0.0, 0.0, 0.0});
    declare_parameter("viewer_camera.distance", 2.5);
    declare_parameter("viewer_camera.azimuth_deg", 90.0);
    declare_parameter("viewer_camera.elevation_deg", -20.0);
    declare_parameter("use_yaml_servo_gains", false);
    declare_parameter("servo_kp", std::vector<double>{500.0, 500.0, 500.0, 150.0, 150.0, 150.0});
    declare_parameter("servo_kd", std::vector<double>{400.0, 400.0, 400.0, 100.0, 100.0, 100.0});

    declare_parameter("projectile_ball.enabled", false);
    declare_parameter("projectile_ball.body_name", std::string("projectile_ball"));
    declare_parameter("projectile_ball.ball_type", std::string("tennis"));
    declare_parameter("projectile_ball.radius_m", 0.0335);
    declare_parameter("projectile_ball.mass_kg", 0.057);
    declare_parameter("projectile_ball.collision_contype", 2);
    declare_parameter("projectile_ball.collision_conaffinity", 1);
    declare_parameter("projectile_ball.aerodynamics", false);
    declare_parameter("projectile_ball.spawn_position_m", std::vector<double>{0.0, 0.0, 0.5});
    declare_parameter("projectile_ball.park_position_m", std::vector<double>{0.0, 0.0, -50.0});
    declare_parameter("projectile_ball.launch_direction", std::vector<double>{1.0, 0.0, 0.0});
    declare_parameter("projectile_ball.launch_angle_deg", 0.0);
    declare_parameter("projectile_ball.launch_angle_variation_deg", 0.0);
    declare_parameter("projectile_ball.launch_speed_m_s", 1.0);
    declare_parameter("projectile_ball.launch_speed_variation_m_s", 0.0);
    declare_parameter("projectile_ball.launch_azimuth_variation_deg", 0.0);
    declare_parameter("projectile_ball.launch_spin_rad_s", std::vector<double>{0.0, 0.0, 0.0});
    declare_parameter("projectile_ball.launch_spin_variation_rad_s",
                      std::vector<double>{0.0, 0.0, 0.0});
    declare_parameter("projectile_ball.launch_noise", std::string("uniform"));
    declare_parameter("projectile_ball.seed", 0);
    declare_parameter("projectile_ball.publish.sample_rate_hz", 100.0);
    declare_parameter("projectile_ball.publish.frame_id", std::string("world"));
    declare_parameter("projectile_ball.publish.ground_truth_topic",
                      std::string("/sim/ball/ground_truth"));
    declare_parameter("projectile_ball.publish.camera_topic",
                      std::string("/sim/ball/camera_position"));
    declare_parameter("projectile_ball.publish.position_noise_stddev_m",
                      std::vector<double>{0.0, 0.0, 0.0});

    // Per-step clock phase lane. See SimClockSample for why this
    // exists rather than a sim-time stamp on the ball truth topic.
    // The staged external wrench of one body, published for a controller's
    // truth log (empty topic = off). See PublishExternalWrenchReport.
    declare_parameter("external_wrench_report.topic", std::string(""));
    declare_parameter("external_wrench_report.body", std::string(""));
    declare_parameter("external_wrench_report.rate_hz", 50.0);
    declare_parameter("clock_lane.enabled", false);
    declare_parameter("clock_lane.csv_path", std::string(""));
    declare_parameter("clock_lane.drain_rate_hz", 20.0);
    declare_parameter("ball_contact_lane.enabled", false);
    declare_parameter("ball_contact_lane.csv_path", std::string(""));

    // ── Solver parameters (solver_param.yaml)
    // ─────────────────────────────────
    declare_parameter("solver.solver", std::string("Newton"));
    declare_parameter("solver.cone", std::string("pyramidal"));
    declare_parameter("solver.jacobian", std::string("auto"));
    declare_parameter("solver.integrator", std::string("Euler"));
    declare_parameter("solver.iterations", 100);
    declare_parameter("solver.tolerance", 1e-8);
    declare_parameter("solver.ls_iterations", 50);
    declare_parameter("solver.ls_tolerance", 0.01);
    declare_parameter("solver.noslip_iterations", 0);
    declare_parameter("solver.noslip_tolerance", 1e-6);
    declare_parameter("solver.ccd_iterations", 50);
    declare_parameter("solver.ccd_tolerance", 1e-6);
    declare_parameter("solver.sdf_iterations", 10);
    declare_parameter("solver.sdf_initpoints", 40);
    declare_parameter("solver.impratio", 1.0);
    declare_parameter("solver.warmstart", true);
    declare_parameter("solver.refsafe", true);
    declare_parameter("solver.island", false);
    declare_parameter("solver.eulerdamp", true);
    declare_parameter("solver.filterparent", true);
    declare_parameter("solver.multiccd", false);
    declare_parameter("solver.autoreset", true);
    declare_parameter("solver.nativeccd", true);
    declare_parameter("solver.contact_override.enable", false);
    declare_parameter("solver.contact_override.o_margin", 0.0);
    declare_parameter("solver.contact_override.o_solref", std::vector<double>{0.02, 1.0});
    declare_parameter("solver.contact_override.o_solimp",
                      std::vector<double>{0.9, 0.95, 0.001, 0.5, 2.0});
    declare_parameter("solver.contact_override.o_friction",
                      std::vector<double>{1.0, 1.0, 0.005, 0.0001, 0.0001});

    declare_parameter("robot_response.groups", std::vector<std::string>{});
    declare_parameter("fake_response.groups", std::vector<std::string>{});

    model_path_ = get_parameter("model_path").as_string();
    enable_viewer_ = get_parameter("enable_viewer").as_bool();
    sync_timeout_ms_ = get_parameter("sync_timeout_ms").as_double();
    sync_timeout_armed_ms_ = get_parameter("sync_timeout_armed_ms").as_double();
    max_rtf_ = get_parameter("max_rtf").as_double();
    control_rate_ = get_parameter("control_rate").as_double();
    physics_timestep_ = get_parameter("physics_timestep").as_double();
    n_substeps_ = get_parameter("n_substeps").as_int();
    viewer_refresh_rate_ = get_parameter("viewer_refresh_rate").as_double();
    viewer_input_enabled_ = get_parameter("viewer_input_enabled").as_bool();
    reset_keyframe_ = get_parameter("reset_keyframe").as_string();
    settle_steps_ = static_cast<int>(get_parameter("settle_steps").as_int());
    viewer_camera_.lookat = LoadVec3Param("viewer_camera.lookat");
    viewer_camera_.distance = get_parameter("viewer_camera.distance").as_double();
    viewer_camera_.azimuth_deg = get_parameter("viewer_camera.azimuth_deg").as_double();
    viewer_camera_.elevation_deg = get_parameter("viewer_camera.elevation_deg").as_double();
    // A camera MuJoCo would render from nowhere is refused here, not clamped:
    // the viewer would open on a blank window with nothing to say why.
    if (!std::isfinite(viewer_camera_.lookat[0]) || !std::isfinite(viewer_camera_.lookat[1]) ||
        !std::isfinite(viewer_camera_.lookat[2]) || !std::isfinite(viewer_camera_.azimuth_deg) ||
        !(viewer_camera_.distance > 0.0) || !std::isfinite(viewer_camera_.distance) ||
        !(viewer_camera_.elevation_deg >= -90.0 && viewer_camera_.elevation_deg <= 90.0)) {
      throw std::runtime_error(
          "viewer_camera: lookat and azimuth_deg must be finite, distance > 0 and "
          "elevation_deg within [-90, 90]");
    }
    use_yaml_servo_gains_ = get_parameter("use_yaml_servo_gains").as_bool();
    servo_kp_ = get_parameter("servo_kp").as_double_array();
    servo_kd_ = get_parameter("servo_kd").as_double_array();

    projectile_ball_config_.enabled = get_parameter("projectile_ball.enabled").as_bool();
    projectile_ball_config_.body_name = get_parameter("projectile_ball.body_name").as_string();
    const auto ball_type = get_parameter("projectile_ball.ball_type").as_string();
    if (!ParseProjectileBallType(ball_type, projectile_ball_config_.type)) {
      throw std::runtime_error("projectile_ball.ball_type must be tennis, beanbag or hard (got '" +
                               ball_type + "')");
    }
    projectile_ball_config_.radius_m = get_parameter("projectile_ball.radius_m").as_double();
    projectile_ball_config_.mass_kg = get_parameter("projectile_ball.mass_kg").as_double();
    projectile_ball_config_.collision_contype =
        static_cast<int>(get_parameter("projectile_ball.collision_contype").as_int());
    projectile_ball_config_.collision_conaffinity =
        static_cast<int>(get_parameter("projectile_ball.collision_conaffinity").as_int());
    projectile_ball_config_.aerodynamics_enabled =
        get_parameter("projectile_ball.aerodynamics").as_bool();
    projectile_ball_config_.spawn_position_m = LoadVec3Param("projectile_ball.spawn_position_m");
    projectile_ball_config_.park_position_m = LoadVec3Param("projectile_ball.park_position_m");
    projectile_ball_config_.launch_direction = LoadVec3Param("projectile_ball.launch_direction");
    projectile_ball_config_.launch_angle_deg =
        get_parameter("projectile_ball.launch_angle_deg").as_double();
    projectile_ball_config_.launch_angle_variation_deg =
        get_parameter("projectile_ball.launch_angle_variation_deg").as_double();
    projectile_ball_config_.launch_speed_m_s =
        get_parameter("projectile_ball.launch_speed_m_s").as_double();
    projectile_ball_config_.launch_speed_variation_m_s =
        get_parameter("projectile_ball.launch_speed_variation_m_s").as_double();
    projectile_ball_config_.launch_azimuth_variation_deg =
        get_parameter("projectile_ball.launch_azimuth_variation_deg").as_double();
    projectile_ball_config_.launch_spin_rad_s = LoadVec3Param("projectile_ball.launch_spin_rad_s");
    projectile_ball_config_.launch_spin_variation_rad_s =
        LoadVec3Param("projectile_ball.launch_spin_variation_rad_s");
    const auto launch_noise = get_parameter("projectile_ball.launch_noise").as_string();
    if (!ParseProjectileBallNoise(launch_noise, projectile_ball_config_.launch_noise)) {
      throw std::runtime_error("projectile_ball.launch_noise must be uniform or normal (got '" +
                               launch_noise + "')");
    }
    const auto ball_seed = get_parameter("projectile_ball.seed").as_int();
    if (ball_seed < 0) {
      throw std::runtime_error("projectile_ball.seed must be >= 0");
    }
    projectile_ball_config_.seed = static_cast<std::uint64_t>(ball_seed);
    projectile_ball_sample_rate_hz_ =
        get_parameter("projectile_ball.publish.sample_rate_hz").as_double();

    clock_lane_enabled_ = get_parameter("clock_lane.enabled").as_bool();
    clock_lane_csv_path_ = get_parameter("clock_lane.csv_path").as_string();
    clock_lane_drain_rate_hz_ = get_parameter("clock_lane.drain_rate_hz").as_double();
    if (clock_lane_enabled_ && clock_lane_csv_path_.empty()) {
      // Refused rather than defaulted to a path of our choosing: a measurement
      // run that writes its only output somewhere the operator did not name is
      // a run whose data is found later, or not at all.
      RCLCPP_ERROR(get_logger(),
                   "[MuJoCoSimulatorNode] clock_lane.enabled is true but "
                   "clock_lane.csv_path is empty — lane disabled");
      clock_lane_enabled_ = false;
    }
    if (clock_lane_enabled_ &&
        (!std::isfinite(clock_lane_drain_rate_hz_) || clock_lane_drain_rate_hz_ <= 0.0)) {
      RCLCPP_ERROR(get_logger(),
                   "[MuJoCoSimulatorNode] clock_lane.drain_rate_hz must be finite and > 0");
      clock_lane_enabled_ = false;
    }

    ext_report_topic_ = get_parameter("external_wrench_report.topic").as_string();
    ext_report_body_ = get_parameter("external_wrench_report.body").as_string();
    ext_report_rate_hz_ = get_parameter("external_wrench_report.rate_hz").as_double();

    ball_contact_lane_enabled_ = get_parameter("ball_contact_lane.enabled").as_bool();
    ball_contact_csv_path_ = get_parameter("ball_contact_lane.csv_path").as_string();
    if (ball_contact_lane_enabled_ && ball_contact_csv_path_.empty()) {
      RCLCPP_ERROR(get_logger(),
                   "[MuJoCoSimulatorNode] ball_contact_lane.enabled is true but "
                   "ball_contact_lane.csv_path is empty — lane disabled");
      ball_contact_lane_enabled_ = false;
    }
    projectile_ball_frame_id_ = get_parameter("projectile_ball.publish.frame_id").as_string();
    projectile_ball_ground_truth_topic_ =
        get_parameter("projectile_ball.publish.ground_truth_topic").as_string();
    projectile_ball_camera_topic_ =
        get_parameter("projectile_ball.publish.camera_topic").as_string();
    projectile_ball_noise_stddev_m_ =
        LoadVec3Param("projectile_ball.publish.position_noise_stddev_m");
    for (const double value : projectile_ball_noise_stddev_m_) {
      if (!std::isfinite(value) || value < 0.0) {
        throw std::runtime_error("projectile_ball noise standard deviations must be >= 0");
      }
    }
    if (projectile_ball_sample_rate_hz_ <= 0.0 || projectile_ball_frame_id_.empty() ||
        projectile_ball_ground_truth_topic_.empty() || projectile_ball_camera_topic_.empty()) {
      throw std::runtime_error("invalid projectile_ball publish configuration");
    }
    // std::normal_distribution requires stddev > 0, and 0 is the default
    // ("no noise"), so a zero axis keeps a unit distribution and is skipped at
    // draw time instead.
    for (std::size_t i = 0; i < projectile_ball_noise_.size(); ++i) {
      const double stddev = projectile_ball_noise_stddev_m_[i];
      projectile_ball_noise_[i] =
          std::normal_distribution<double>(0.0, stddev > 0.0 ? stddev : 1.0);
    }

    solver_config_.solver = get_parameter("solver.solver").as_string();
    solver_config_.cone = get_parameter("solver.cone").as_string();
    solver_config_.jacobian = get_parameter("solver.jacobian").as_string();
    solver_config_.integrator = get_parameter("solver.integrator").as_string();
    solver_config_.iterations = static_cast<int>(get_parameter("solver.iterations").as_int());
    solver_config_.tolerance = get_parameter("solver.tolerance").as_double();
    solver_config_.ls_iterations = static_cast<int>(get_parameter("solver.ls_iterations").as_int());
    solver_config_.ls_tolerance = get_parameter("solver.ls_tolerance").as_double();
    solver_config_.noslip_iterations =
        static_cast<int>(get_parameter("solver.noslip_iterations").as_int());
    solver_config_.noslip_tolerance = get_parameter("solver.noslip_tolerance").as_double();
    solver_config_.ccd_iterations =
        static_cast<int>(get_parameter("solver.ccd_iterations").as_int());
    solver_config_.ccd_tolerance = get_parameter("solver.ccd_tolerance").as_double();
    solver_config_.sdf_iterations =
        static_cast<int>(get_parameter("solver.sdf_iterations").as_int());
    solver_config_.sdf_initpoints =
        static_cast<int>(get_parameter("solver.sdf_initpoints").as_int());
    solver_config_.impratio = get_parameter("solver.impratio").as_double();
    solver_config_.warmstart = get_parameter("solver.warmstart").as_bool();
    solver_config_.refsafe = get_parameter("solver.refsafe").as_bool();
    solver_config_.island = get_parameter("solver.island").as_bool();
    solver_config_.eulerdamp = get_parameter("solver.eulerdamp").as_bool();
    solver_config_.filterparent = get_parameter("solver.filterparent").as_bool();
    solver_config_.multiccd = get_parameter("solver.multiccd").as_bool();
    solver_config_.autoreset = get_parameter("solver.autoreset").as_bool();
    solver_config_.nativeccd = get_parameter("solver.nativeccd").as_bool();
    solver_config_.contact_override.enable =
        get_parameter("solver.contact_override.enable").as_bool();
    solver_config_.contact_override.o_margin =
        get_parameter("solver.contact_override.o_margin").as_double();
    {
      auto v = get_parameter("solver.contact_override.o_solref").as_double_array();
      for (std::size_t i = 0; i < std::min(v.size(), std::size_t{2}); ++i)
        solver_config_.contact_override.o_solref[i] = v[i];
    }
    {
      auto v = get_parameter("solver.contact_override.o_solimp").as_double_array();
      for (std::size_t i = 0; i < std::min(v.size(), std::size_t{5}); ++i)
        solver_config_.contact_override.o_solimp[i] = v[i];
    }
    {
      auto v = get_parameter("solver.contact_override.o_friction").as_double_array();
      for (std::size_t i = 0; i < std::min(v.size(), std::size_t{5}); ++i)
        solver_config_.contact_override.o_friction[i] = v[i];
    }

    // ── Object pool (randomised object spawning) ────────────────────────────
    declare_parameter("object_pool.enabled", false);
    declare_parameter("object_pool.directory", std::string(""));
    declare_parameter("object_pool.objects", std::vector<std::string>{});
    declare_parameter("object_pool.fixed_object", std::string(""));
    declare_parameter("object_pool.selection", std::string("fixed"));
    declare_parameter("object_pool.pose", std::string("fixed"));
    declare_parameter("object_pool.position", std::vector<double>{0.0, 0.0, 0.2});
    declare_parameter("object_pool.position_variation", std::vector<double>{0.0, 0.0, 0.0});
    declare_parameter("object_pool.rpy", std::vector<double>{0.0, 0.0, 0.0});
    declare_parameter("object_pool.rpy_variation", std::vector<double>{0.0, 0.0, 0.0});
    declare_parameter("object_pool.park_position", std::vector<double>{0.0, 0.0, -50.0});
    declare_parameter("object_pool.seed", 0);
    declare_parameter("object_pool.avoid_repeat", true);
    declare_parameter("object_pool.spawn_on_start", true);
    declare_parameter("object_pool.object_file", std::string("object.xml"));
    declare_parameter("object_pool.body_name", std::string("object"));
    declare_parameter("object_pool.prefix", std::string("pool_"));

    object_pool_config_.enabled = get_parameter("object_pool.enabled").as_bool();
    object_pool_config_.directory = get_parameter("object_pool.directory").as_string();
    object_pool_config_.objects = get_parameter("object_pool.objects").as_string_array();
    object_pool_config_.fixed_object = get_parameter("object_pool.fixed_object").as_string();
    object_pool_config_.position = LoadVec3Param("object_pool.position");
    object_pool_config_.position_variation = LoadVec3Param("object_pool.position_variation");
    object_pool_config_.rpy = LoadVec3Param("object_pool.rpy");
    object_pool_config_.rpy_variation = LoadVec3Param("object_pool.rpy_variation");
    object_pool_config_.park_position = LoadVec3Param("object_pool.park_position");
    object_pool_config_.avoid_repeat = get_parameter("object_pool.avoid_repeat").as_bool();
    object_pool_config_.spawn_on_start = get_parameter("object_pool.spawn_on_start").as_bool();
    object_pool_config_.object_file = get_parameter("object_pool.object_file").as_string();
    object_pool_config_.body_name = get_parameter("object_pool.body_name").as_string();
    object_pool_config_.prefix = get_parameter("object_pool.prefix").as_string();
    {
      // Validated even when the pool is disabled: a typo that only surfaces the
      // day someone flips `enabled` is worse than one that surfaces now.
      const auto selection = get_parameter("object_pool.selection").as_string();
      if (!urtc::ParseObjectSelection(selection, object_pool_config_.selection)) {
        RCLCPP_FATAL(get_logger(),
                     "[MuJoCoSimulatorNode] object_pool.selection must be "
                     "'fixed' or 'random' (got '%s')",
                     selection.c_str());
        throw std::runtime_error("invalid object_pool.selection");
      }
      const auto pose = get_parameter("object_pool.pose").as_string();
      if (!urtc::ParsePoseSampling(pose, object_pool_config_.pose)) {
        RCLCPP_FATAL(get_logger(),
                     "[MuJoCoSimulatorNode] object_pool.pose must be "
                     "'fixed' or 'random' (got '%s')",
                     pose.c_str());
        throw std::runtime_error("invalid object_pool.pose");
      }
      const auto seed = get_parameter("object_pool.seed").as_int();
      if (seed < 0) {
        RCLCPP_FATAL(get_logger(),
                     "[MuJoCoSimulatorNode] object_pool.seed must be >= 0 (0 = "
                     "non-reproducible); got %ld",
                     static_cast<long>(seed));
        throw std::runtime_error("invalid object_pool.seed");
      }
      object_pool_config_.seed = static_cast<std::uint64_t>(seed);
    }

    // ── Object state publishing (object_state block) ──────────────────────
    declare_parameter("object_state.enabled", false);
    declare_parameter("object_state.topic", std::string("object_transforms"));
    declare_parameter("object_state.reference_body", std::string(""));
    declare_parameter("object_state.frame_id", std::string(""));
    declare_parameter("object_state.publish_divisor", 1);

    object_state_config_.enabled = get_parameter("object_state.enabled").as_bool();
    object_state_config_.topic = get_parameter("object_state.topic").as_string();
    object_state_config_.reference_body = get_parameter("object_state.reference_body").as_string();
    object_state_config_.frame_id = get_parameter("object_state.frame_id").as_string();
    object_state_config_.publish_divisor =
        static_cast<int>(get_parameter("object_state.publish_divisor").as_int());

    if (object_state_config_.enabled && object_state_config_.topic.empty()) {
      // An empty topic reaches create_publisher as an invalid name and throws
      // there instead, with a message that does not name the YAML key.
      RCLCPP_FATAL(get_logger(),
                   "[MuJoCoSimulatorNode] object_state.enabled is true but "
                   "object_state.topic is empty");
      throw std::runtime_error("invalid object_state.topic");
    }

    auto robot_groups = get_parameter("robot_response.groups").as_string_array();
    for (const auto& gname : robot_groups) {
      DeclareGroupParams("robot_response", gname);
      urtc::JointGroupConfig gc;
      gc.name = gname;
      gc.is_robot = true;
      gc.joint_names = get_parameter("robot_response." + gname + ".joint_names").as_string_array();
      gc.command_joint_names =
          get_parameter("robot_response." + gname + ".command_joint_names").as_string_array();
      gc.state_joint_names =
          get_parameter("robot_response." + gname + ".state_joint_names").as_string_array();
      gc.command_topic = get_parameter("robot_response." + gname + ".command_topic").as_string();
      gc.state_topic = get_parameter("robot_response." + gname + ".state_topic").as_string();
      gc.sensor_topic = get_parameter("robot_response." + gname + ".sensor_topic").as_string();
      gc.sensor_names =
          get_parameter("robot_response." + gname + ".sensor_names").as_string_array();

      try {
        gc.servo_kp = get_parameter("robot_response." + gname + ".servo_kp").as_double_array();
        gc.servo_kd = get_parameter("robot_response." + gname + ".servo_kd").as_double_array();
      } catch (...) {
      }

      // Deliberately outside the catch-all above: an initial_qpos the loader
      // rejects (the usual cause is a YAML sequence written with integer
      // literals, which parses as an integer array and never matches the
      // declared double array) must abort the node, not leave the arm at the
      // pose this key exists to replace.
      gc.initial_qpos =
          get_parameter("robot_response." + gname + ".initial_qpos").as_double_array();
      gc.state_publish_divisor = static_cast<int>(
          get_parameter("robot_response." + gname + ".state_publish_divisor").as_int());
      gc.wait_for_command =
          get_parameter("robot_response." + gname + ".wait_for_command").as_bool();

      LoadContactWrenchConfig("robot_response", gname, gc.contact_wrench);
      LoadImuNoiseConfig("robot_response", gname, gc.imu_noise);
      {
        const auto key = "robot_response." + gname + ".imu_rate_export";
        const auto text = get_parameter(key).as_string();
        const auto mode = urtc::ParseImuRateExport(text);
        if (!mode) {
          throw std::runtime_error(key + " must be \"sample\" or \"tick_mean\", got \"" + text +
                                   "\"");
        }
        gc.imu_rate_export = *mode;
      }

      group_configs_.push_back(std::move(gc));
    }

    auto fake_groups = get_parameter("fake_response.groups").as_string_array();
    for (const auto& gname : fake_groups) {
      DeclareGroupParams("fake_response", gname);
      declare_parameter("fake_response." + gname + ".filter_alpha", 0.1);

      urtc::JointGroupConfig gc;
      gc.name = gname;
      gc.is_robot = false;
      gc.joint_names = get_parameter("fake_response." + gname + ".joint_names").as_string_array();
      gc.command_joint_names =
          get_parameter("fake_response." + gname + ".command_joint_names").as_string_array();
      gc.state_joint_names =
          get_parameter("fake_response." + gname + ".state_joint_names").as_string_array();
      gc.command_topic = get_parameter("fake_response." + gname + ".command_topic").as_string();
      gc.state_topic = get_parameter("fake_response." + gname + ".state_topic").as_string();
      gc.sensor_topic = get_parameter("fake_response." + gname + ".sensor_topic").as_string();
      gc.sensor_names = get_parameter("fake_response." + gname + ".sensor_names").as_string_array();
      gc.filter_alpha = get_parameter("fake_response." + gname + ".filter_alpha").as_double();
      // Read so Initialize can reject it with a reason. A fake group has no
      // qpos to initialise, so silently dropping the value here would leave a
      // config that looks honoured and is not.
      gc.initial_qpos = get_parameter("fake_response." + gname + ".initial_qpos").as_double_array();
      gc.state_publish_divisor = static_cast<int>(
          get_parameter("fake_response." + gname + ".state_publish_divisor").as_int());

      group_configs_.push_back(std::move(gc));
    }

    // model_path is required and must be supplied by the robot bringup YAML
    // or via launch arg. Relative paths are interpreted relative to the
    // current working directory by MuJoCo's mj_loadXML.
    // Use `package://<pkg>/<rel>` to resolve through ament; the
    // robot-specific bringup is expected to do that substitution before
    // passing the param.
    if (model_path_.empty()) {
      throw std::runtime_error(
          "mujoco_simulator: model_path parameter is required and must be set "
          "by the robot bringup config (e.g. "
          "package://<pkg>/path/to/scene.xml)");
    }
  }

  void DeclareGroupParams(const std::string& section, const std::string& gname) {
    const auto prefix = section + "." + gname + ".";
    declare_parameter(prefix + "joint_names", std::vector<std::string>{});
    declare_parameter(prefix + "command_joint_names", std::vector<std::string>{});
    declare_parameter(prefix + "state_joint_names", std::vector<std::string>{});
    declare_parameter(prefix + "command_topic", std::string(""));
    declare_parameter(prefix + "state_topic", std::string(""));
    declare_parameter(prefix + "sensor_topic", std::string(""));
    declare_parameter(prefix + "sensor_names", std::vector<std::string>{});
    // Per-group PD overrides; empty default = inherit the global servo_kp/kd.
    // Required when groups have different DoF since a single global
    // servo_kp/kd array cannot match multiple distinct joint counts.
    declare_parameter(prefix + "servo_kp", std::vector<double>{});
    declare_parameter(prefix + "servo_kd", std::vector<double>{});
    // Startup + reset pose, in command_joint_names order, radians. Empty =
    // fall back to the MJCF keyframe (and to zeros when there is none), which
    // is what every config did before this key existed. Declared for both
    // sections so a fake_response group's value is *read* and then rejected by
    // Initialize; declaring it only for robot groups would instead make the
    // key an unknown parameter, whose error names the parameter rather than
    // the reason it cannot apply.
    declare_parameter(prefix + "initial_qpos", std::vector<double>{});
    // Publish decimation: this group's state/sensor/wrench topics refresh every
    // Nth step (issue #566). Declared for both sections for the same reason
    // as initial_qpos — a fake group's value is read and rejected by reason.
    declare_parameter(prefix + "state_publish_divisor", 1);
    // Lock-step command wait opt-out (robot groups; issue #566).
    declare_parameter(prefix + "wait_for_command", true);
    // Contact wrench publishing (opt-in). enabled+topic_prefix are required
    // to activate; suffix lists default to the "_tip_contact"/"_tip_ft_site"
    // convention but are fully YAML-overridable for any MJCF naming scheme.
    declare_parameter(prefix + "contact_wrench.enabled", false);
    declare_parameter(prefix + "contact_wrench.topic_prefix", std::string(""));
    declare_parameter(prefix + "contact_wrench.sensor_name_suffixes",
                      std::vector<std::string>{"_tip_contact", "_contact"});
    declare_parameter(prefix + "contact_wrench.reference_site_suffixes",
                      std::vector<std::string>{"_tip_ft_site", "_ft_site"});
    // "body" (default) or "site" — which frame the wrench is rotated into and
    // which name goes out as frame_id. See ContactWrenchConfig.
    declare_parameter(prefix + "contact_wrench.reference_frame", std::string("body"));
    declare_parameter(prefix + "contact_wrench.publish_state", false);
    declare_parameter(prefix + "contact_wrench.publish_debug", false);
    declare_parameter(prefix + "contact_wrench.allow_partial_discovery", false);
    // Viewer force arrows. Default ON (unlike every other opt-in above) —
    // see ContactWrenchConfig::visualize.
    declare_parameter(prefix + "contact_wrench.visualize", true);
    declare_parameter(prefix + "contact_wrench.visualize_scale", 0.005);
    // IMU export noise (robot groups; off by default = the export is the raw
    // sensordata). One block for every gyro / accelerometer the group
    // exports — see ImuNoiseConfig. Each key is spelled out in full so the
    // shipped-YAML declaration check can see it.
    declare_parameter(prefix + "imu_noise.enabled", false);
    declare_parameter(prefix + "imu_noise.seed", 0);
    declare_parameter(prefix + "imu_noise.gyro.white_sigma", 0.0);
    declare_parameter(prefix + "imu_noise.gyro.bias_sigma", 0.0);
    declare_parameter(prefix + "imu_noise.gyro.bias_walk_sigma", 0.0);
    declare_parameter(prefix + "imu_noise.accel.white_sigma", 0.0);
    declare_parameter(prefix + "imu_noise.accel.bias_sigma", 0.0);
    declare_parameter(prefix + "imu_noise.accel.bias_walk_sigma", 0.0);
    // What the gyros / accelerometers export for one step: "sample" (the
    // default) = mjData::sensordata, "tick_mean" = the mean of the IMU site's
    // motion over the step — see ImuRateExport.
    declare_parameter(prefix + "imu_rate_export", std::string("sample"));
  }

  void LoadImuNoiseConfig(const std::string& section, const std::string& gname,
                          urtc::ImuNoiseConfig& cfg) {
    const auto prefix = section + "." + gname + ".imu_noise.";
    cfg.enabled = get_parameter(prefix + "enabled").as_bool();
    const auto seed = get_parameter(prefix + "seed").as_int();
    if (seed < 0) {
      throw std::runtime_error(prefix + "seed must be >= 0 (0 = random_device)");
    }
    cfg.seed = static_cast<std::uint64_t>(seed);
    const auto load = [&](const std::string& kind, urtc::ImuNoiseParams& p) {
      p.white_sigma = get_parameter(prefix + kind + ".white_sigma").as_double();
      p.bias_sigma = get_parameter(prefix + kind + ".bias_sigma").as_double();
      p.bias_walk_sigma = get_parameter(prefix + kind + ".bias_walk_sigma").as_double();
    };
    load("gyro", cfg.gyro);
    load("accel", cfg.accel);
  }

  void LoadContactWrenchConfig(const std::string& section, const std::string& gname,
                               urtc::JointGroupConfig::ContactWrenchConfig& cwc) {
    const auto prefix = section + "." + gname + ".contact_wrench.";
    cwc.enabled = get_parameter(prefix + "enabled").as_bool();
    cwc.topic_prefix = get_parameter(prefix + "topic_prefix").as_string();
    cwc.sensor_name_suffixes = get_parameter(prefix + "sensor_name_suffixes").as_string_array();
    cwc.reference_site_suffixes =
        get_parameter(prefix + "reference_site_suffixes").as_string_array();
    cwc.reference_frame = get_parameter(prefix + "reference_frame").as_string();
    cwc.publish_state = get_parameter(prefix + "publish_state").as_bool();
    cwc.publish_debug = get_parameter(prefix + "publish_debug").as_bool();
    cwc.allow_partial_discovery = get_parameter(prefix + "allow_partial_discovery").as_bool();
    cwc.visualize = get_parameter(prefix + "visualize").as_bool();
    cwc.visualize_scale = get_parameter(prefix + "visualize_scale").as_double();
  }

  /// Read a 3-element double array parameter.
  ///
  /// A wrong length is fatal rather than partially applied: silently taking
  /// the first two elements of a two-element `position` would put the object
  /// somewhere nobody configured, and nothing downstream could tell.
  std::array<double, 3> LoadVec3Param(const std::string& name) {
    const auto v = get_parameter(name).as_double_array();
    if (v.size() != 3) {
      RCLCPP_FATAL(get_logger(), "[MuJoCoSimulatorNode] %s must have exactly 3 elements (got %zu)",
                   name.c_str(), v.size());
      throw std::runtime_error(name + " must have exactly 3 elements");
    }
    return {v[0], v[1], v[2]};
  }

  // ── Simulator creation
  // ───────────────────────────────────────────────────────
  void CreateSimulator() {
    urtc::MuJoCoSimulator::Config cfg{
        .model_path = model_path_,
        .window_title = {},
        .enable_viewer = enable_viewer_,
        .sync_timeout_ms = sync_timeout_ms_,
        .sync_timeout_armed_ms = sync_timeout_armed_ms_,
        .max_rtf = max_rtf_,
        .physics_timestep = physics_timestep_,
        .n_substeps = static_cast<int>(n_substeps_),
        .viewer_refresh_rate = viewer_refresh_rate_,
        .viewer_input_enabled = viewer_input_enabled_,
        .viewer_camera = viewer_camera_,
        .use_yaml_servo_gains = use_yaml_servo_gains_,
        .servo_kp = servo_kp_,
        .servo_kd = servo_kd_,
        .solver_config = solver_config_,
        .object_pool = object_pool_config_,
        .object_state = object_state_config_,
        .projectile_ball = projectile_ball_config_,
        .reset_keyframe = reset_keyframe_,
        .settle_steps = settle_steps_,
        .clock_lane_enabled = clock_lane_enabled_,
        .ball_contact_lane_enabled = ball_contact_lane_enabled_,
        .groups = group_configs_,
    };
    sim_ = std::make_unique<urtc::MuJoCoSimulator>(std::move(cfg));

    if (!sim_->Initialize()) {
      RCLCPP_FATAL(get_logger(),
                   "[MuJoCoSimulatorNode] Failed to initialize MuJoCo "
                   "simulator from '%s'",
                   model_path_.c_str());
      throw std::runtime_error("MuJoCo initialization failed");
    }

    // Lock-step makes one simulator step one controller tick, and the
    // controller integrates ControllerState::dt = 1/control_rate per tick. So
    // the control period must EQUAL the step, not merely fit in it: a step of
    // half the period (physics faster than control_rate, which this used to
    // accept) runs every dt-integrating law at twice the simulated time
    // (issue #566). Relative tolerance only for the 1/x round trip.
    const double xml_dt = sim_->GetPhysicsTimestep();
    if (xml_dt > 0.0 && control_rate_ > 0.0) {
      const double physics_freq = 1.0 / xml_dt;
      if (std::abs(xml_dt * control_rate_ - 1.0) > 1e-6) {
        RCLCPP_FATAL(get_logger(),
                     "[MuJoCoSimulatorNode] Physics frequency (%.1f Hz) != "
                     "control_rate (%.1f Hz) — lock-step needs physics_timestep = "
                     "1/control_rate",
                     physics_freq, control_rate_);
        throw std::runtime_error("physics_timestep vs control_rate mismatch");
      }
    }
  }

  // ── Create per-group publishers, subscribers, callbacks
  // ─────────────────────
  void CreateGroupHandles() {
    const auto num_groups = sim_->NumGroups();
    group_handles_.resize(num_groups);

    rclcpp::QoS cmd_qos{1};
    cmd_qos.best_effort();

    for (std::size_t idx = 0; idx < num_groups; ++idx) {
      auto& h = group_handles_[idx];
      h.group_idx = idx;

      const auto& cmd_joint_names = sim_->GetJointNames(idx);
      const bool is_robot = sim_->IsGroupRobot(idx);

      for (std::size_t j = 0; j < cmd_joint_names.size(); ++j) {
        h.name_index_map[cmd_joint_names[j]] = j;
      }

      const std::string& cmd_topic = group_configs_[idx].command_topic;
      const std::string& state_topic = group_configs_[idx].state_topic;

      rclcpp::QoS state_pub_qos{1};
      state_pub_qos.best_effort();
      h.state_pub = create_publisher<sensor_msgs::msg::JointState>(state_topic, state_pub_qos);

      h.cmd_sub = create_subscription<rtc_msgs::msg::JointCommand>(
          cmd_topic, cmd_qos, [this, idx](const rtc_msgs::msg::JointCommand::SharedPtr msg) {
            GroupCommandCallback(idx, msg);
          });

      if (is_robot) {
        if (!sim_time_group_.has_value()) {
          sim_time_group_ = idx;  // one clock message per step, with this group's state
        }
        sim_->SetStateCallback(
            idx,
            [this, idx](const std::vector<double>& pos, const std::vector<double>& vel,
                        const std::vector<double>& eff) { PublishGroupState(idx, pos, vel, eff); });
      }

      const std::string& sensor_topic = group_configs_[idx].sensor_topic;
      if (is_robot && !sensor_topic.empty() && sim_->HasSensors(idx)) {
        rclcpp::QoS sensor_qos{1};
        sensor_qos.best_effort();
        h.sensor_pub = create_publisher<rtc_msgs::msg::SimSensorState>(sensor_topic, sensor_qos);

        sim_->SetSensorCallback(idx,
                                [this, idx](const std::vector<urtc::JointGroup::SensorInfo>& infos,
                                            const std::vector<double>& values) {
                                  PublishGroupSensors(idx, infos, values);
                                });
      }

      // ── Contact wrench publishers (one per auto-discovered target) ──
      const auto& cw_cfg = group_configs_[idx].contact_wrench;
      if (is_robot && cw_cfg.enabled && !cw_cfg.topic_prefix.empty() &&
          sim_->HasContactWrenches(idx)) {
        const auto& cw_infos = sim_->GetContactWrenchInfos(idx);
        rclcpp::QoS cw_qos = rclcpp::SensorDataQoS().keep_last(1);

        h.contact_wrench_pubs.reserve(cw_infos.size());
        if (cw_cfg.publish_state) {
          h.contact_state_pubs.reserve(cw_infos.size());
          h.contact_state_last.assign(cw_infos.size(), false);
        }
        if (cw_cfg.publish_debug) {
          h.contact_point_pubs.reserve(cw_infos.size());
          h.contact_depth_pubs.reserve(cw_infos.size());
        }

        for (const auto& cw_info : cw_infos) {
          const std::string wrench_topic =
              cw_cfg.topic_prefix + "/" + cw_info.target_name + "/contact_wrench";
          h.contact_wrench_pubs.push_back(
              create_publisher<geometry_msgs::msg::WrenchStamped>(wrench_topic, cw_qos));
          if (cw_cfg.publish_state) {
            const std::string contact_state_topic =
                cw_cfg.topic_prefix + "/" + cw_info.target_name + "/contact_state";
            h.contact_state_pubs.push_back(
                create_publisher<std_msgs::msg::Bool>(contact_state_topic, cw_qos));
          }
          if (cw_cfg.publish_debug) {
            h.contact_point_pubs.push_back(create_publisher<geometry_msgs::msg::PointStamped>(
                cw_cfg.topic_prefix + "/" + cw_info.target_name + "/contact_point", cw_qos));
            h.contact_depth_pubs.push_back(create_publisher<std_msgs::msg::Float64>(
                cw_cfg.topic_prefix + "/" + cw_info.target_name + "/contact_depth", cw_qos));
          }
          RCLCPP_INFO(get_logger(),
                      "[MuJoCoSimulatorNode] Group[%zu] contact_wrench target='%s' "
                      "frame=%s topic=%s",
                      idx, cw_info.target_name.c_str(), cw_info.frame_id.c_str(),
                      wrench_topic.c_str());
        }

        sim_->SetContactWrenchCallback(
            idx, [this, idx](const std::vector<urtc::JointGroup::ContactWrenchInfo>& infos,
                             const std::vector<urtc::JointGroup::ContactWrenchSample>& samples) {
              PublishGroupContactWrenches(idx, infos, samples);
            });
      }

      RCLCPP_INFO(get_logger(),
                  "[MuJoCoSimulatorNode] Group[%zu] '%s' %s — cmd: %s  "
                  "state: %s  sensor: %s  cmd_joints: %d  state_joints: %d",
                  idx, group_configs_[idx].name.c_str(), is_robot ? "ROBOT" : "FAKE",
                  cmd_topic.c_str(), state_topic.c_str(),
                  sensor_topic.empty() ? "(none)" : sensor_topic.c_str(), sim_->NumGroupJoints(idx),
                  sim_->NumStateJoints(idx));
    }

    SetupObjectStatePublisher();
    SetupProjectileBallPublishers();
  }

  // ── Object state publisher (scene-level, one topic for every object) ──────
  //
  // Silent when object_state is disabled OR when the scene has no free body:
  // publishing an always-empty TFMessage would look like a working lane with
  // nothing in the scene, which is exactly the confusion this log line avoids.
  void SetupObjectStatePublisher() {
    if (!object_state_config_.enabled) {
      return;
    }
    if (!sim_->HasObjectStates()) {
      RCLCPP_WARN(get_logger(),
                  "[MuJoCoSimulatorNode] object_state enabled but the scene has "
                  "no freejoint body — nothing will be published");
      return;
    }

    object_state_pub_ = create_publisher<tf2_msgs::msg::TFMessage>(
        object_state_config_.topic, rclcpp::SensorDataQoS().keep_last(1));
    // Reserve the worst case once: every tick refills this message in place,
    // and the transform count only ever shrinks from here (parked objects drop
    // out), so the publish path never reallocates.
    object_state_msg_.transforms.reserve(sim_->GetObjectStateInfos().size());

    sim_->SetObjectStateCallback([this](const std::vector<urtc::ObjectStateInfo>& infos,
                                        const std::vector<urtc::ObjectStateSample>& samples) {
      PublishObjectStates(infos, samples);
    });

    RCLCPP_INFO(get_logger(),
                "[MuJoCoSimulatorNode] object_state — topic: %s  frame_id: %s  objects: %zu",
                object_state_config_.topic.c_str(), sim_->GetObjectStateFrameId().c_str(),
                sim_->GetObjectStateInfos().size());
  }

  void SetupProjectileBallPublishers() {
    if (!projectile_ball_config_.enabled || !sim_->HasProjectileBall()) {
      return;
    }
    ground_truth_pub_ = create_publisher<nav_msgs::msg::Odometry>(
        projectile_ball_ground_truth_topic_, rclcpp::SensorDataQoS().keep_last(1));
    camera_position_pub_ = create_publisher<geometry_msgs::msg::PointStamped>(
        projectile_ball_camera_topic_, rclcpp::SensorDataQoS().keep_last(1));
    // Same configured seed as the simulator's launch RNG, so mix in a stream
    // tag: identically seeded mt19937_64s would make the camera noise a
    // replay of the launch draws.
    const std::uint64_t noise_seed =
        projectile_ball_config_.seed == 0 ? std::random_device{}() : projectile_ball_config_.seed;
    std::seed_seq noise_seq{static_cast<std::uint32_t>(noise_seed),
                            static_cast<std::uint32_t>(noise_seed >> 32U),
                            static_cast<std::uint32_t>(0x6e6f6973U)};
    projectile_ball_noise_rng_.seed(noise_seq);
    projectile_ball_last_publish_time_ = -1.0;
    ground_truth_msg_.header.frame_id = projectile_ball_frame_id_;
    ground_truth_msg_.child_frame_id = projectile_ball_config_.body_name;
    camera_position_msg_.header.frame_id = projectile_ball_frame_id_;
    sim_->SetProjectileBallCallback(
        [this](const urtc::ProjectileBallSample& sample) { PublishProjectileBall(sample); });
    RCLCPP_INFO(
        get_logger(),
        "[MuJoCoSimulatorNode] projectile_ball — ground_truth: %s  camera: %s  rate: %.1f Hz",
        projectile_ball_ground_truth_topic_.c_str(), projectile_ball_camera_topic_.c_str(),
        projectile_ball_sample_rate_hz_);
  }

  void PublishProjectileBall(const urtc::ProjectileBallSample& sample) {
    if (!ground_truth_pub_ || !camera_position_pub_) {
      return;
    }
    // Parked ball: publish nothing, like object_state omits parked pool bodies.
    if (!sample.active) {
      return;
    }
    if (!urtc::ShouldPublishProjectileBallSample(sample.sim_time_sec,
                                                 1.0 / projectile_ball_sample_rate_hz_,
                                                 projectile_ball_last_publish_time_)) {
      return;
    }
    // The publish gate above is on SIM time, so the samples are 1/sample_rate
    // apart on that axis. Stamping them with now() would put the stepper's
    // burst-and-sleep rhythm into header.stamp (measured 2026-09-22 at RTF 1.0:
    // gaps p05 2.7 / p95 33.6 ms for a 10 ms period), which a consumer that
    // reads the stamp as capture time turns into estimator init failures. The
    // stamp is therefore the sim-time axis laid onto the wall from the launch
    // instant (ProjectileBallSample::stamp_steady_ns): the same axis (ROS
    // system time, no /clock), off the wall only by the phase error the
    // flight accumulates — what the clock phase lane measures, either sign —
    // never by the wake jitter. Both ball topics carry the same
    // stamp, so ball_perception's stamp pairing of truth and camera is
    // untouched. The guard keeps a clock that reads near zero (use_sim_time
    // without /clock) from underflowing rclcpp::Time in this noexcept frame.
    const std::int64_t lag_ns = urtc::SteadyNowNs() - sample.stamp_steady_ns;  // either sign
    const rclcpp::Time ros_now = now();
    const rclcpp::Time stamp = (lag_ns <= 0 || ros_now.nanoseconds() >= lag_ns)
                                   ? ros_now - rclcpp::Duration::from_nanoseconds(lag_ns)
                                   : ros_now;

    auto& ground_truth = ground_truth_msg_;
    ground_truth.header.stamp = stamp;
    ground_truth.pose.pose.position.x = sample.position[0];
    ground_truth.pose.pose.position.y = sample.position[1];
    ground_truth.pose.pose.position.z = sample.position[2];
    ground_truth.pose.pose.orientation.w = sample.orientation[0];
    ground_truth.pose.pose.orientation.x = sample.orientation[1];
    ground_truth.pose.pose.orientation.y = sample.orientation[2];
    ground_truth.pose.pose.orientation.z = sample.orientation[3];
    ground_truth.twist.twist.linear.x = sample.linear_velocity[0];
    ground_truth.twist.twist.linear.y = sample.linear_velocity[1];
    ground_truth.twist.twist.linear.z = sample.linear_velocity[2];
    ground_truth.twist.twist.angular.x = sample.angular_velocity[0];
    ground_truth.twist.twist.angular.y = sample.angular_velocity[1];
    ground_truth.twist.twist.angular.z = sample.angular_velocity[2];
    ground_truth_pub_->publish(ground_truth);

    auto& camera_position = camera_position_msg_;
    camera_position.header.stamp = stamp;
    std::array<double, 3> noisy = sample.position;
    for (std::size_t i = 0; i < noisy.size(); ++i) {
      if (projectile_ball_noise_stddev_m_[i] > 0.0) {
        noisy[i] += projectile_ball_noise_[i](projectile_ball_noise_rng_);
      }
    }
    camera_position.point.x = noisy[0];
    camera_position.point.y = noisy[1];
    camera_position.point.z = noisy[2];
    camera_position_pub_->publish(camera_position);
  }

  // One TransformStamped per ACTIVE object; parked pool candidates are omitted
  // from the array rather than published at the park position, so a consumer's
  // frame set matches what is actually in the scene.
  void PublishObjectStates(const std::vector<urtc::ObjectStateInfo>& infos,
                           const std::vector<urtc::ObjectStateSample>& samples) {
    if (!object_state_pub_ || infos.size() != samples.size()) {
      return;
    }
    const auto stamp = now();
    const auto& frame_id = sim_->GetObjectStateFrameId();

    object_state_msg_.transforms.clear();
    for (std::size_t i = 0; i < infos.size(); ++i) {
      if (!samples[i].active) {
        continue;
      }
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = stamp;
      tf.header.frame_id = frame_id;
      tf.child_frame_id = infos[i].name;
      tf.transform.translation.x = samples[i].position[0];
      tf.transform.translation.y = samples[i].position[1];
      tf.transform.translation.z = samples[i].position[2];
      // MuJoCo stores (w, x, y, z); geometry_msgs/Quaternion is (x, y, z, w).
      // The reorder happens here and nowhere else — writing it componentwise
      // rather than by index keeps the swap visible at the one boundary that
      // performs it.
      tf.transform.rotation.w = samples[i].quat[0];
      tf.transform.rotation.x = samples[i].quat[1];
      tf.transform.rotation.y = samples[i].quat[2];
      tf.transform.rotation.z = samples[i].quat[3];
      object_state_msg_.transforms.push_back(std::move(tf));
    }
    object_state_pub_->publish(object_state_msg_);
  }

  // ── Timers
  // ───────────────────────────────────────────────────────────────────
  void CreateTimers() {
    for (std::size_t idx = 0; idx < sim_->NumGroups(); ++idx) {
      if (sim_->IsGroupRobot(idx))
        continue;
      group_handles_[idx].fake_timer =
          create_wall_timer(10ms, [this, idx]() { PublishFakeState(idx); });
    }

    status_timer_ = create_wall_timer(1s, [this]() { PublishSimStatus(); });

    if (ext_report_pub_) {
      const auto period = std::chrono::duration<double>(1.0 / ext_report_rate_hz_);
      ext_report_timer_ =
          create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                            [this]() { PublishExternalWrenchReport(); });
    }

    if (clock_lane_enabled_) {
      const auto period = std::chrono::duration<double>(1.0 / clock_lane_drain_rate_hz_);
      clock_lane_timer_ =
          create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                            [this]() { DrainClockLaneToCsv(); });
    }

    if (ball_contact_lane_enabled_) {
      // Contact episodes are rare next to steps, so a slow drain is enough —
      // the ring holds 256 of them.
      ball_contact_timer_ = create_wall_timer(200ms, [this]() { DrainBallContactToCsv(); });
    }
  }

  // ── Clock phase lane ───────────────────────────────────────────────────────
  //
  // The sim thread only ever pushes into a ring. Everything here — opening a
  // file, formatting, writing — happens on the node's executor, because none of
  // it belongs anywhere near the physics loop.
  void OpenClockLaneCsv() {
    clock_lane_csv_.open(clock_lane_csv_path_, std::ios::out | std::ios::trunc);
    if (!clock_lane_csv_) {
      RCLCPP_ERROR(get_logger(), "[MuJoCoSimulatorNode] cannot open clock lane csv '%s'",
                   clock_lane_csv_path_.c_str());
      clock_lane_enabled_ = false;
      return;
    }
    // `dropped_total` is per row on purpose. A single count at the end cannot
    // say WHEN the ring overflowed, and where it overflowed is exactly where
    // the phase error was worst — a run's most interesting rows are the ones
    // most likely to be the missing ones.
    clock_lane_csv_ << "step,sim_time_sec,steady_ns,launch_seq,ball_active,dropped_total\n";
    clock_lane_written_ = 0;
    RCLCPP_INFO(get_logger(), "[MuJoCoSimulatorNode] clock lane -> %s (drain %.1f Hz)",
                clock_lane_csv_path_.c_str(), clock_lane_drain_rate_hz_);
  }

  void CloseClockLaneCsv() {
    if (!clock_lane_csv_.is_open()) {
      return;
    }
    clock_lane_csv_.flush();
    clock_lane_csv_.close();
    const auto dropped = sim_ ? sim_->ClockLaneDropped() : 0;
    if (dropped > 0) {
      RCLCPP_WARN(get_logger(),
                  "[MuJoCoSimulatorNode] clock lane wrote %llu rows and DROPPED %llu — the "
                  "distribution tail is not trustworthy; raise clock_lane.drain_rate_hz",
                  static_cast<unsigned long long>(clock_lane_written_),
                  static_cast<unsigned long long>(dropped));
    } else {
      RCLCPP_INFO(get_logger(), "[MuJoCoSimulatorNode] clock lane wrote %llu rows, 0 dropped",
                  static_cast<unsigned long long>(clock_lane_written_));
    }
  }

  // Drains both CSV lanes and closes the files. Call with the sim stopped;
  // each step is a no-op when its file is not open.
  void DrainAndCloseCsvLanes() {
    DrainClockLaneToCsv();
    CloseClockLaneCsv();
    DrainBallContactToCsv();
    CloseBallContactCsv();
  }

  void DrainClockLaneToCsv() {
    if (!sim_ || !clock_lane_csv_.is_open()) {
      return;
    }
    std::array<urtc::SimClockSample, 512> batch{};
    std::size_t n = 0;
    while ((n = sim_->DrainClockLane(batch.data(), batch.size())) > 0) {
      const auto dropped = sim_->ClockLaneDropped();
      for (std::size_t i = 0; i < n; ++i) {
        clock_lane_csv_ << batch[i].step << ',' << std::setprecision(17) << batch[i].sim_time_sec
                        << ',' << batch[i].steady_ns << ',' << batch[i].launch_seq << ','
                        << (batch[i].ball_active ? 1 : 0) << ',' << dropped << '\n';
      }
      clock_lane_written_ += n;
      if (n < batch.size()) {
        break;
      }
    }
  }

  // ── Ball contact truth lane ───────────────────────────────────────────────
  void OpenBallContactCsv() {
    ball_contact_csv_.open(ball_contact_csv_path_, std::ios::out | std::ios::trunc);
    if (!ball_contact_csv_) {
      RCLCPP_ERROR(get_logger(), "[MuJoCoSimulatorNode] cannot open ball contact csv '%s'",
                   ball_contact_csv_path_.c_str());
      ball_contact_lane_enabled_ = false;
      return;
    }
    // The body NAME is resolved here, not in the accumulator: building a string
    // is not something the physics thread should be doing.
    ball_contact_csv_ << "step,begin_sim_time_sec,end_sim_time_sec,substeps,"
                         "impulse_x,impulse_y,impulse_z,peak_force_n,"
                         "pos_x,pos_y,pos_z,vel_x,vel_y,vel_z,"
                         "first_body,distinct_bodies,dropped_total\n";
    ball_contact_written_ = 0;
    RCLCPP_INFO(get_logger(), "[MuJoCoSimulatorNode] ball contact lane -> %s",
                ball_contact_csv_path_.c_str());
  }

  void CloseBallContactCsv() {
    if (!ball_contact_csv_.is_open()) {
      return;
    }
    ball_contact_csv_.flush();
    ball_contact_csv_.close();
    const auto dropped = sim_ ? sim_->BallContactDropped() : 0;
    if (dropped > 0) {
      RCLCPP_WARN(get_logger(),
                  "[MuJoCoSimulatorNode] ball contact lane wrote %llu episodes and DROPPED %llu",
                  static_cast<unsigned long long>(ball_contact_written_),
                  static_cast<unsigned long long>(dropped));
    } else {
      RCLCPP_INFO(get_logger(),
                  "[MuJoCoSimulatorNode] ball contact lane wrote %llu episodes, 0 dropped",
                  static_cast<unsigned long long>(ball_contact_written_));
    }
  }

  void DrainBallContactToCsv() {
    if (!sim_ || !ball_contact_csv_.is_open()) {
      return;
    }
    std::array<urtc::BallContactEvent, 64> batch{};
    std::size_t n = 0;
    while ((n = sim_->DrainBallContactLane(batch.data(), batch.size())) > 0) {
      const auto dropped = sim_->BallContactDropped();
      for (std::size_t i = 0; i < n; ++i) {
        const auto& e = batch[i];
        const char* body = sim_->BodyName(e.first_body_id);
        ball_contact_csv_ << e.step << ',' << std::setprecision(17) << e.begin_sim_time_sec << ','
                          << e.end_sim_time_sec << ',' << e.substeps << ',' << e.impulse_world[0]
                          << ',' << e.impulse_world[1] << ',' << e.impulse_world[2] << ','
                          << e.peak_force_n << ',' << e.position_at_begin[0] << ','
                          << e.position_at_begin[1] << ',' << e.position_at_begin[2] << ','
                          << e.velocity_at_begin[0] << ',' << e.velocity_at_begin[1] << ','
                          << e.velocity_at_begin[2] << ',' << (body ? body : "?") << ','
                          << e.distinct_bodies << ',' << dropped << '\n';
      }
      ball_contact_written_ += n;
      if (n < batch.size()) {
        break;
      }
    }
  }

  // ── External-wrench service ────────────────────────────────────────────────

  // Hang a known wrench on a named body, or take every staged one off.
  //
  // EVERY REFUSAL IS REPORTED. The estimator lane this serves (#135) spent two
  // sessions paying for silent failures — a fixture that went red in CI without
  // saying so, a gate that never fired, a hold that never froze the payload —
  // and a request that resolves to no body is the same failure wearing a
  // different hat: the caller believes a load is hanging, the estimator
  // correctly reports none, and the two never meet. So an unknown or empty body
  // name comes back accepted=false with the name quoted, and the log line is
  // WARN rather than DEBUG. This runs on the ROS executor thread, not the sim
  // loop, so logging and string building here are free of the RT rules.
  void SetExternalWrenchCallback(
      const std::shared_ptr<rtc_msgs::srv::SetExternalWrench::Request> req,
      std::shared_ptr<rtc_msgs::srv::SetExternalWrench::Response> res) {
    if (!sim_) {
      res->accepted = false;
      res->message = "simulator not configured";
      RCLCPP_WARN(get_logger(), "[SetExternalWrench] refused — simulator not configured");
      return;
    }

    if (req->clear) {
      sim_->ClearExternalForce();
      PublishExternalWrenchReport();
      res->accepted = true;
      res->message = "cleared all staged external wrenches";
      RCLCPP_INFO(get_logger(), "[SetExternalWrench] cleared all staged wrenches");
      return;
    }

    const int body_id = sim_->FindBodyId(req->body_name.c_str());
    if (body_id < 0) {
      res->accepted = false;
      res->message = "unknown body '" + req->body_name + "' — no such movable body in the model";
      RCLCPP_WARN(get_logger(), "[SetExternalWrench] refused — unknown body '%s'",
                  req->body_name.c_str());
      return;
    }

    const std::array<double, 3> point = {req->point.x, req->point.y, req->point.z};
    const std::array<double, 6> wrench = {req->wrench.force.x,  req->wrench.force.y,
                                          req->wrench.force.z,  req->wrench.torque.x,
                                          req->wrench.torque.y, req->wrench.torque.z};

    if (!sim_->SetExternalWrenchAtPoint(body_id, point, wrench)) {
      res->accepted = false;
      res->message = "body '" + req->body_name + "' resolved but the wrench was rejected";
      RCLCPP_WARN(get_logger(), "[SetExternalWrench] refused — body '%s' (id %d) rejected",
                  req->body_name.c_str(), body_id);
      return;
    }

    // The report follows the change at once; its timer only keeps it fresh.
    PublishExternalWrenchReport();
    if (ext_report_pub_ && body_id != ext_report_body_id_) {
      RCLCPP_WARN(get_logger(),
                  "[SetExternalWrench] '%s' is not the reported body ('%s'): %s does not show "
                  "this wrench",
                  req->body_name.c_str(), ext_report_body_.c_str(), ext_report_topic_.c_str());
    }
    res->accepted = true;
    res->message = "staged on '" + req->body_name + "' (body id " + std::to_string(body_id) + ")";
    RCLCPP_INFO(get_logger(),
                "[SetExternalWrench] '%s' (id %d) f=[%.3f %.3f %.3f] N "
                "t=[%.3f %.3f %.3f] N.m at body-local point [%.4f %.4f %.4f] m",
                req->body_name.c_str(), body_id, wrench[0], wrench[1], wrench[2], wrench[3],
                wrench[4], wrench[5], point[0], point[1], point[2]);
  }

  // The wrench staged on the reported body, read back from the simulator (so
  // a scene reset, which drops every staged wrench, shows as zero within one
  // period without anyone telling this node). World axes, about the request's
  // point; header.frame_id = the body. Called from the report timer and from
  // the service callback — both on this node's default (mutually exclusive)
  // callback group.
  void PublishExternalWrenchReport() {
    if (!ext_report_pub_ || !ext_report_pub_->is_activated() || !sim_) {
      return;
    }
    std::array<double, 6> wrench{};
    std::array<double, 3> point{};
    if (!sim_->GetExternalWrench(ext_report_body_id_, wrench, point)) {
      return;
    }
    ext_report_msg_.header.stamp = now();
    ext_report_msg_.wrench.force.x = wrench[0];
    ext_report_msg_.wrench.force.y = wrench[1];
    ext_report_msg_.wrench.force.z = wrench[2];
    ext_report_msg_.wrench.torque.x = wrench[3];
    ext_report_msg_.wrench.torque.y = wrench[4];
    ext_report_msg_.wrench.torque.z = wrench[5];
    ext_report_pub_->publish(ext_report_msg_);
  }

  void LaunchBallCallback(const std::shared_ptr<rtc_msgs::srv::LaunchBall::Request> req,
                          std::shared_ptr<rtc_msgs::srv::LaunchBall::Response> res) {
    if (!sim_) {
      res->accepted = false;
      res->message = "simulator not configured";
      RCLCPP_WARN(get_logger(), "[LaunchBall] refused — simulator not configured");
      return;
    }

    const urtc::ProjectileBallLaunchCommand command{
        {req->position.x, req->position.y, req->position.z},
        {req->velocity.x, req->velocity.y, req->velocity.z},
        {req->angular_velocity.x, req->angular_velocity.y, req->angular_velocity.z}};

    // The simulator owns the refusal set (no ball, non-finite field) so the
    // service and the viewer cannot drift apart on what counts as launchable.
    std::string error;
    if (!sim_->RequestProjectileBallLaunchAt(command, error)) {
      res->accepted = false;
      res->message = error;
      RCLCPP_WARN(get_logger(), "[LaunchBall] refused — %s", error.c_str());
      return;
    }

    res->accepted = true;
    res->message = "armed at p=[" + FormatTriple(command.position_m) + "] m v=[" +
                   FormatTriple(command.linear_velocity_m_s) + "] m/s w=[" +
                   FormatTriple(command.angular_velocity_rad_s) + "] rad/s";
    RCLCPP_INFO(get_logger(),
                "[LaunchBall] armed p=[%.4f %.4f %.4f] m v=[%.4f %.4f %.4f] m/s "
                "w=[%.4f %.4f %.4f] rad/s",
                command.position_m[0], command.position_m[1], command.position_m[2],
                command.linear_velocity_m_s[0], command.linear_velocity_m_s[1],
                command.linear_velocity_m_s[2], command.angular_velocity_rad_s[0],
                command.angular_velocity_rad_s[1], command.angular_velocity_rad_s[2]);
  }

  // ── Command callback (all groups) ──────────────────────────────────────────

  void GroupCommandCallback(std::size_t group_idx,
                            const rtc_msgs::msg::JointCommand::SharedPtr msg) {
    if (msg->values.empty()) {
      return;
    }

    const int nj = sim_->NumGroupJoints(group_idx);
    const bool is_robot = sim_->IsGroupRobot(group_idx);
    auto& h = group_handles_[group_idx];

    // Remap a per-joint array into group index order. joint_names empty → use
    // the message order directly (truncated to nj); otherwise map by name.
    // Unlisted joints stay 0 — fine for command/feedforward, NOT for gains
    // (validated for full coverage separately below).
    auto remap = [&](const std::vector<double>& src) {
      std::vector<double> out(static_cast<std::size_t>(nj), 0.0);
      if (msg->joint_names.empty()) {
        std::copy_n(src.begin(), std::min(src.size(), static_cast<std::size_t>(nj)), out.begin());
      } else {
        for (std::size_t i = 0; i < msg->joint_names.size() && i < src.size(); ++i) {
          auto it = h.name_index_map.find(msg->joint_names[i]);
          if (it != h.name_index_map.end())
            out[it->second] = src[i];
        }
      }
      return out;
    };

    const std::vector<double> cmd = remap(msg->values);

    if (!is_robot) {
      sim_->SetFakeTarget(group_idx, cmd);
      return;
    }

    urtc::JointControlMode mode = urtc::JointControlMode::kPosition;
    if (msg->command_type == "torque")
      mode = urtc::JointControlMode::kTorque;
    else if (msg->command_type == "pd_feedforward")
      mode = urtc::JointControlMode::kPdFeedforward;

    if (sim_->GetControlMode(group_idx) != mode) {
      RCLCPP_INFO(get_logger(), "[MuJoCoSimulatorNode] Group[%zu] → %s mode", group_idx,
                  mode == urtc::JointControlMode::kTorque          ? "torque"
                  : mode == urtc::JointControlMode::kPdFeedforward ? "pd_feedforward"
                                                                   : "position servo");
    }

    std::vector<double> feedforward;
    if (mode == urtc::JointControlMode::kPdFeedforward)
      feedforward = remap(msg->feedforward);

    // Runtime PD gains — all-or-nothing: kp/kd must both be present, cover every
    // group joint, and be non-negative. Partial/short/negative → ignore (keep
    // current gains) with a throttled warning. Empty kp & kd → keep current.
    std::vector<double> kp;
    std::vector<double> kd;
    if (!msg->kp.empty() || !msg->kd.empty()) {
      bool ok = (msg->kp.size() == msg->kd.size());
      if (ok) {
        ok = msg->joint_names.empty()
                 ? (static_cast<int>(msg->kp.size()) == nj)
                 : (msg->kp.size() == msg->joint_names.size() && GainsCoverAllJoints(h, msg, nj));
      }
      if (ok) {
        for (double v : msg->kp)
          ok = ok && (v >= 0.0);
        for (double v : msg->kd)
          ok = ok && (v >= 0.0);
      }
      if (ok) {
        kp = remap(msg->kp);
        kd = remap(msg->kd);
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "[MuJoCoSimulatorNode] Group[%zu] gain update ignored: kp/kd must "
                             "both be non-negative and cover all %d joints",
                             group_idx, nj);
      }
    }

    // The servo's velocity target rides with the gains: taken only when this
    // message's gains were, one finite value per gain. Otherwise 0, and so on
    // every message without it (not sticky).
    std::vector<double> velocities;
    if (!msg->velocities.empty() && mode == urtc::JointControlMode::kPdFeedforward) {
      bool ok = !kp.empty() && msg->velocities.size() == msg->kp.size();
      for (double v : msg->velocities)
        ok = ok && std::isfinite(v);
      if (ok) {
        velocities = remap(msg->velocities);
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "[MuJoCoSimulatorNode] Group[%zu] velocity target ignored: it rides "
                             "with accepted kp/kd, one finite value per gain",
                             group_idx);
      }
    }

    sim_->StageCommand(group_idx, mode, cmd, feedforward, kp, kd, velocities);
  }

  // True iff every group joint index is named exactly once in msg->joint_names.
  static bool GainsCoverAllJoints(const GroupRosHandles& handle,
                                  const rtc_msgs::msg::JointCommand::SharedPtr& msg, int nj) {
    if (static_cast<int>(msg->joint_names.size()) < nj)
      return false;
    std::vector<bool> seen(static_cast<std::size_t>(nj), false);
    int covered = 0;
    for (const auto& name : msg->joint_names) {
      auto it = handle.name_index_map.find(name);
      if (it != handle.name_index_map.end() && it->second < static_cast<std::size_t>(nj) &&
          !seen[it->second]) {
        seen[it->second] = true;
        ++covered;
      }
    }
    return covered == nj;
  }

  // ── State publishing
  // ────────────────────────────────────────────────────────

  void PublishGroupState(std::size_t group_idx, const std::vector<double>& positions,
                         const std::vector<double>& velocities,
                         const std::vector<double>& efforts) {
    if (group_idx >= group_handles_.size())
      return;
    if (sim_time_group_.has_value() && group_idx == *sim_time_group_ && sim_time_pub_) {
      std_msgs::msg::Float64 clock;
      clock.data = sim_->SimTimeSec();
      sim_time_pub_->publish(clock);
    }
    auto msg = sensor_msgs::msg::JointState();
    msg.header.stamp = now();
    msg.name.assign(sim_->GetStateJointNames(group_idx).begin(),
                    sim_->GetStateJointNames(group_idx).end());
    msg.position = positions;
    msg.velocity = velocities;
    msg.effort = efforts;
    group_handles_[group_idx].state_pub->publish(msg);
  }

  void PublishGroupSensors(std::size_t group_idx,
                           const std::vector<urtc::JointGroup::SensorInfo>& infos,
                           const std::vector<double>& values) {
    if (group_idx >= group_handles_.size() || !group_handles_[group_idx].sensor_pub)
      return;
    auto msg = rtc_msgs::msg::SimSensorState();
    msg.header.stamp = now();
    int offset = 0;
    for (const auto& info : infos) {
      rtc_msgs::msg::SimSensor s;
      s.name = info.name;
      s.sensor_type = info.type;
      s.values.assign(values.begin() + offset, values.begin() + offset + info.dim);
      offset += info.dim;
      msg.sensors.push_back(std::move(s));
    }
    group_handles_[group_idx].sensor_pub->publish(msg);
  }

  // Publishes one WrenchStamped per discovered contact target (link frame).
  // found=false → wrench=0 still published every tick (SensorDataQoS stale guard).
  // If publish_state is enabled, a Bool is also emitted on transitions only.
  void PublishGroupContactWrenches(
      std::size_t group_idx, const std::vector<urtc::JointGroup::ContactWrenchInfo>& infos,
      const std::vector<urtc::JointGroup::ContactWrenchSample>& samples) {
    if (group_idx >= group_handles_.size())
      return;
    auto& handle = group_handles_[group_idx];
    if (handle.contact_wrench_pubs.size() != infos.size())
      return;
    const auto stamp = now();
    for (std::size_t i = 0; i < infos.size(); ++i) {
      const auto& cw_info = infos[i];
      const auto& sample = samples[i];
      geometry_msgs::msg::WrenchStamped wmsg;
      wmsg.header.stamp = stamp;
      wmsg.header.frame_id = cw_info.frame_id;
      wmsg.wrench.force.x = sample.force[0];
      wmsg.wrench.force.y = sample.force[1];
      wmsg.wrench.force.z = sample.force[2];
      wmsg.wrench.torque.x = sample.torque[0];
      wmsg.wrench.torque.y = sample.torque[1];
      wmsg.wrench.torque.z = sample.torque[2];
      handle.contact_wrench_pubs[i]->publish(wmsg);

      if (i < handle.contact_state_pubs.size() && handle.contact_state_pubs[i]) {
        const bool last =
            (i < handle.contact_state_last.size()) ? handle.contact_state_last[i] : false;
        if (sample.found != last) {
          std_msgs::msg::Bool bmsg;
          bmsg.data = sample.found;
          handle.contact_state_pubs[i]->publish(bmsg);
          if (i < handle.contact_state_last.size()) {
            handle.contact_state_last[i] = sample.found;
          }
        }
      }

      // Debug lane. Published EVERY tick, including when `found` is false (the
      // sample is zeroed then), because the consumer of a contact point is
      // usually tracking where a touch moved to and a lane that goes silent on
      // loss is indistinguishable from a lane that stalled.
      //
      // FRAME. `point_world` is the MuJoCo world frame, so it is stamped
      // "world" rather than the wrench's fingertip frame — the same literal the
      // object_state lane falls back to, which is what makes a contact point
      // and an object pose directly comparable. `dist` is MuJoCo's signed
      // contact distance: negative is penetration.
      if (i < handle.contact_point_pubs.size() && handle.contact_point_pubs[i]) {
        geometry_msgs::msg::PointStamped pmsg;
        pmsg.header.stamp = stamp;
        pmsg.header.frame_id = kWorldFrameId;
        pmsg.point.x = sample.point_world[0];
        pmsg.point.y = sample.point_world[1];
        pmsg.point.z = sample.point_world[2];
        handle.contact_point_pubs[i]->publish(pmsg);
      }
      if (i < handle.contact_depth_pubs.size() && handle.contact_depth_pubs[i]) {
        std_msgs::msg::Float64 dmsg;
        dmsg.data = sample.dist;
        handle.contact_depth_pubs[i]->publish(dmsg);
      }
    }
  }

  void PublishFakeState(std::size_t group_idx) {
    sim_->AdvanceFakeLPF(group_idx);
    auto state = sim_->GetFakeState(group_idx);

    auto msg = sensor_msgs::msg::JointState();
    msg.header.stamp = now();
    msg.name.assign(sim_->GetStateJointNames(group_idx).begin(),
                    sim_->GetStateJointNames(group_idx).end());
    msg.position = state;
    msg.velocity.resize(state.size(), 0.0);
    msg.effort.resize(state.size(), 0.0);
    group_handles_[group_idx].state_pub->publish(msg);
  }

  void PublishSimStatus() {
    const bool is_running = sim_->IsRunning();
    const bool is_paused = sim_->IsPaused();
    const double rtf = sim_->GetRtf();
    const double sim_time = sim_->SimTimeSec();
    const auto steps = sim_->StepCount();

    auto msg = std_msgs::msg::Float64MultiArray();
    msg.data = {
        static_cast<double>(steps),
        sim_time,
        rtf,
        is_paused ? 1.0 : 0.0,
        // Appended (readers by index keep theirs): steps that ran on the
        // command wait's timeout with no command in.
        static_cast<double>(sim_->NoCommandTimeoutSteps()),
    };
    sim_status_pub_->publish(msg);

    RCLCPP_INFO(get_logger(),
                "[MuJoCoSimulatorNode] Simulator running=%s%s  steps=%lu  "
                "sim_time=%.2f s  rtf=%.1fx",
                is_running ? "true" : "false", is_paused ? " [PAUSED]" : "",
                static_cast<unsigned long>(steps), sim_time, rtf);
  }

  // ── Members
  // ─────────────────────────────────────────────────────────────────

  std::unique_ptr<urtc::MuJoCoSimulator> sim_;
  std::vector<urtc::JointGroupConfig> group_configs_;
  std::vector<GroupRosHandles> group_handles_;

  // sim_status_pub_ initialized in on_configure (NOT in member initializer
  // list).
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64MultiArray>::SharedPtr sim_status_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64>::SharedPtr sim_time_pub_;
  std::optional<std::size_t> sim_time_group_;  // the robot group whose state publish carries it

  // Not a LifecyclePublisher analogue: rclcpp_lifecycle gates PUBLISHERS only,
  // so this service answers from Inactive too. That is deliberate — staging a
  // load before activation is exactly how a run starts with one already hung.
  rclcpp::Service<rtc_msgs::srv::SetExternalWrench>::SharedPtr set_external_wrench_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr launch_ball_srv_;
  rclcpp::Service<rtc_msgs::srv::LaunchBall>::SharedPtr launch_ball_at_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_ball_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;

  rclcpp::TimerBase::SharedPtr status_timer_;

  // External wrench report (external_wrench_report.*; empty topic = off).
  std::string ext_report_topic_;
  std::string ext_report_body_;
  double ext_report_rate_hz_{50.0};
  int ext_report_body_id_{-1};
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::WrenchStamped>::SharedPtr
      ext_report_pub_;
  rclcpp::TimerBase::SharedPtr ext_report_timer_;
  geometry_msgs::msg::WrenchStamped ext_report_msg_;
  rclcpp::TimerBase::SharedPtr clock_lane_timer_;
  rclcpp::TimerBase::SharedPtr ball_contact_timer_;
  std::ofstream ball_contact_csv_;
  std::string ball_contact_csv_path_;
  std::uint64_t ball_contact_written_{0};
  bool ball_contact_lane_enabled_{false};
  std::ofstream clock_lane_csv_;
  std::string clock_lane_csv_path_;
  double clock_lane_drain_rate_hz_{20.0};
  std::uint64_t clock_lane_written_{0};
  bool clock_lane_enabled_{false};

  // Parameters
  std::string model_path_;
  std::string reset_keyframe_;  // Config::reset_keyframe; empty = qpos0 + initial_qpos
  int settle_steps_{0};         // Config::settle_steps; 0 = no settle
  bool enable_viewer_{true};
  double sync_timeout_ms_{50.0};
  double sync_timeout_armed_ms_{0.0};
  double max_rtf_{0.0};
  double control_rate_{500.0};
  double physics_timestep_{0.0};
  int64_t n_substeps_{1};
  double viewer_refresh_rate_{60.0};
  bool viewer_input_enabled_{true};
  urtc::MuJoCoSimulator::Config::ViewerCamera viewer_camera_{};
  bool use_yaml_servo_gains_{false};
  std::vector<double> servo_kp_;
  std::vector<double> servo_kd_;
  urtc::SolverConfig solver_config_;
  urtc::ObjectPoolConfig object_pool_config_;
  urtc::ObjectStateConfig object_state_config_;
  urtc::ProjectileBallConfig projectile_ball_config_;
  double projectile_ball_sample_rate_hz_{100.0};
  double projectile_ball_last_publish_time_{-1.0};
  std::string projectile_ball_frame_id_;
  std::string projectile_ball_ground_truth_topic_;
  std::string projectile_ball_camera_topic_;
  std::array<double, 3> projectile_ball_noise_stddev_m_{0.0, 0.0, 0.0};
  std::mt19937_64 projectile_ball_noise_rng_{};
  std::array<std::normal_distribution<double>, 3> projectile_ball_noise_{};
  // Pre-allocated so the sim-thread publish only writes numbers and the stamp;
  // frame ids are set once in SetupProjectileBallPublishers.
  nav_msgs::msg::Odometry ground_truth_msg_;
  geometry_msgs::msg::PointStamped camera_position_msg_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr ground_truth_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PointStamped>::SharedPtr
      camera_position_pub_;

  // Scene-level, so not a GroupRosHandles member. Null when object_state is
  // disabled or the scene has no free body.
  rclcpp_lifecycle::LifecyclePublisher<tf2_msgs::msg::TFMessage>::SharedPtr object_state_pub_;
  // Reused across ticks so the publish path does not reallocate the transform
  // vector every sim step; capacity is reserved in SetupObjectStatePublisher.
  tf2_msgs::msg::TFMessage object_state_msg_;
};

// ── Entry point
// ────────────────────────────────────────────────────────────────

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<MuJoCoSimulatorNode>();
    // Constructor is minimal — launch event handler triggers
    // configure/activate.
    rclcpp::spin(node->get_node_base_interface());
  } catch (const std::exception& e) {
    fprintf(stderr, "[MuJoCoSimulatorNode] Fatal: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
