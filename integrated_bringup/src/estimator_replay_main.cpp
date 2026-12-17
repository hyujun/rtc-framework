// estimator_replay — the inekf state source replayed offline from a run's logs
// (controllers/locomotion/estimator_replay.hpp).
//
//   ros2 run integrated_bringup estimator_replay --session <dir> --out <replay.csv>
//       [--profile g1_loco] [--config-dir <dir>] [--overlay <yaml>]... [--run <n>|all]
//       [--no-truth] [--joint-sigma <rad> [--joint-seed <n>]]
//       [--contact-observer --observer-out <obs.csv> [--effort-set <name>=<csv>]...]
//
// <dir> holds locomotion_diag.csv and joint_ff.csv (a session's
// controllers/locomotion_controller/, or the session root above it);
// locomotion_truth.csv beside them, when present, adds the truth columns. A file
// that holds two sims (a later run appended to the same session folder) is
// replayed from its last one unless --run names another. The
// model and the estimator.inekf section are the profile's (installed share by
// default), each --overlay laid on the controller's section in order — a sim
// overlay file (integrated_rt_controller: ros__parameters: <key>: …, or any ROS
// parameter file), a file keyed by the controller (<key>: …) or the section
// itself; one that sets nothing, or a key the section does not have, is
// refused — so an A/B runs one input through two configs. Writes the
// replay CSV (17 significant digits) and <out>.json (counts, extrinsic,
// contact names, Update() wall time — reported, not judged). --joint-sigma adds
// seeded white noise to the joint positions the source reads (the truth
// contact velocities keep the recorded ones; default 0 = the recorded values
// bit for bit), named in the sidecar — the sim records exact encoders.
//
// --contact-observer replays the residual contact observer beside the source
// (the config's contact_observation.residual, overlays included, at the
// profile's control_rate) on the body's logged torques (<body_group>_state.csv
// beside the other logs) and writes <obs.csv> (WriteObserverHeader). Each
// --effort-set feeds another observer instance the torques of <csv> (the state
// log's t_relative_s and effort_<j> columns, one run, so the log's too — e.g. the logged ones
// with a friction model added) on the same replayed state, written to
// <obs>.<name>.csv. The observer's own verdict: the plan's fusion is the
// analysis's (contact_mask, sample_mask are in every row).
#include "integrated_bringup/controllers/locomotion/estimator_replay.hpp"
#include "integrated_bringup/controllers/locomotion/humanoid_model_config.hpp"
#include "integrated_bringup/controllers/locomotion/measured_state_source.hpp"
#include "integrated_bringup/controllers/locomotion_controller.hpp"
#include "integrated_bringup/support/profile_params.hpp"
#include "rtc_controller_manager/controller_config_loader.hpp"
#include "rtc_urdf_bridge/free_flyer_root.hpp"
#include "rtc_urdf_bridge/pinocchio_model_builder.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/multibody/model.hpp>
#pragma GCC diagnostic pop

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

namespace fs = std::filesystem;
namespace loco = integrated_bringup::locomotion;

constexpr const char* kKey = "locomotion_controller";

struct Args {
  std::string session;
  std::string out;
  std::string profile{"g1_loco"};
  std::string config_dir;
  std::vector<std::string> overlays;
  bool truth{true};
  int run{loco::kLastRun};
  double joint_sigma{0.0};
  uint64_t joint_seed{1};
  bool observer{false};
  std::string observer_out;
  std::vector<std::pair<std::string, std::string>> effort_sets;  ///< name, path
};

void Usage() {
  std::cerr
      << "usage: estimator_replay --session <dir> --out <replay.csv> [--profile <name>]\n"
         "                        [--config-dir <dir>] [--overlay <yaml>]... [--run <n>|all]\n"
         "                        [--no-truth] [--joint-sigma <rad> [--joint-seed <n>]]\n"
         "                        [--contact-observer --observer-out <obs.csv>\n"
         "                         [--effort-set <name>=<csv>]...]\n";
}

bool Parse(int argc, char** argv, Args& a) {
  bool seed_given = false;
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    const auto value = [&](std::string& dst) {
      if (i + 1 >= argc) {
        return false;
      }
      dst = argv[++i];
      return true;
    };
    std::string v;
    if (k == "--session" && value(a.session)) {
    } else if (k == "--out" && value(a.out)) {
    } else if (k == "--profile" && value(a.profile)) {
    } else if (k == "--config-dir" && value(a.config_dir)) {
    } else if (k == "--overlay" && value(v)) {
      a.overlays.push_back(v);
    } else if (k == "--run" && value(v)) {
      if (v == "all") {
        a.run = loco::kAllRuns;
      } else {
        char* end = nullptr;
        const long n = std::strtol(v.c_str(), &end, 10);  // NOLINT(runtime/int)
        if (v.empty() || *end != '\0' || n < 0 || n > 1'000'000) {
          return false;
        }
        a.run = static_cast<int>(n);
      }
    } else if (k == "--no-truth") {
      a.truth = false;
    } else if (k == "--contact-observer") {
      a.observer = true;
    } else if (k == "--observer-out" && value(a.observer_out)) {
    } else if (k == "--effort-set" && value(v)) {
      const std::size_t eq = v.find('=');
      if (eq == 0 || eq == std::string::npos || eq + 1 == v.size()) {
        return false;
      }
      const std::string name = v.substr(0, eq);
      for (const char ch : name) {
        if (std::isalnum(static_cast<unsigned char>(ch)) == 0 && ch != '_' && ch != '-') {
          return false;  // the name goes into a file name
        }
      }
      for (const auto& [n, p] : a.effort_sets) {
        if (n == name) {
          return false;
        }
      }
      a.effort_sets.emplace_back(name, v.substr(eq + 1));
    } else if (k == "--joint-sigma" && value(v)) {
      char* end = nullptr;
      a.joint_sigma = std::strtod(v.c_str(), &end);
      if (v.empty() || *end != '\0' || !std::isfinite(a.joint_sigma) || a.joint_sigma < 0.0) {
        return false;
      }
    } else if (k == "--joint-seed" && value(v)) {
      char* end = nullptr;
      errno = 0;
      const unsigned long long n = std::strtoull(v.c_str(), &end, 10);  // NOLINT(runtime/int)
      if (v.empty() || std::isdigit(static_cast<unsigned char>(v[0])) == 0 || *end != '\0' ||
          errno == ERANGE) {
        return false;
      }
      a.joint_seed = static_cast<uint64_t>(n);
      seed_given = true;
    } else {
      return false;
    }
  }
  // A seed without a sigma would name a noise that is not there; an observer
  // output without the observer, or the observer without one, the same.
  const bool observer_ok =
      a.observer == !a.observer_out.empty() && (a.observer || a.effort_sets.empty());
  return !a.session.empty() && !a.out.empty() && !(seed_given && a.joint_sigma == 0.0) &&
         observer_ok;
}

std::string ShareFile(const std::string& package, const std::string& rel) {
  return ament_index_cpp::get_package_share_directory(package) + "/" + rel;
}

// Whether `n` holds a value anywhere below it (a scalar or a sequence), rather
// than only maps whose entries were all left out.
bool SetsAValue(const YAML::Node& n) {
  if (!n.IsMap()) {
    return n.IsScalar() || n.IsSequence();
  }
  for (auto it = n.begin(); it != n.end(); ++it) {
    if (SetsAValue(it->second)) {
      return true;
    }
  }
  return false;
}

double Percentile(std::vector<double> x, double p) {
  if (x.empty()) {
    return 0.0;
  }
  std::sort(x.begin(), x.end());
  const auto at = static_cast<std::size_t>(p * static_cast<double>(x.size() - 1) + 0.5);
  return x[std::min(at, x.size() - 1)];
}

// A JSON string literal (quotes, backslashes and control characters escaped).
std::string Json(const std::string& s) {
  std::string out = "\"";
  for (const char ch : s) {
    if (ch == '"' || ch == '\\') {
      out += '\\';
      out += ch;
    } else if (static_cast<unsigned char>(ch) < 0x20) {
      std::array<char, 8> buf{};
      std::snprintf(buf.data(), buf.size(), "\\u%04x", static_cast<unsigned>(ch));
      out += buf.data();
    } else {
      out += ch;
    }
  }
  return out + '"';
}

void JsonStrings(std::ostream& os, const std::vector<std::string>& v) {
  os << '[';
  for (std::size_t i = 0; i < v.size(); ++i) {
    os << (i == 0 ? "" : ", ") << Json(v[i]);
  }
  os << ']';
}

int Run(const Args& a) {
  // ── the logs ──────────────────────────────────────────────────────────────
  fs::path dir = a.session;
  if (!fs::exists(dir / "locomotion_diag.csv")) {
    dir = dir / "controllers" / kKey;
  }
  const fs::path diag = dir / "locomotion_diag.csv";
  const fs::path joint_ff = dir / "joint_ff.csv";
  const fs::path truth = dir / "locomotion_truth.csv";
  const bool with_truth = a.truth && fs::exists(truth);

  // ── the profile: model and estimator ──────────────────────────────────────
  const std::string config_dir =
      a.config_dir.empty() ? ShareFile("integrated_bringup", "config") : a.config_dir;
  const fs::path profile = fs::path(config_dir) / a.profile;
  std::vector<std::string> files;
  for (const char* f : {"_base.yaml", "sim.yaml"}) {
    if (fs::exists(profile / f)) {
      files.push_back((profile / f).string());
    }
  }
  const YAML::Node params = integrated_bringup::LoadProfileParams(files);
  const YAML::Node urdf = params["urdf"];
  if (!urdf || !urdf.IsMap()) {
    throw std::runtime_error(profile.string() + ": no urdf block");
  }
  const std::string pkg = urdf["package"].as<std::string>("robot_descriptions");
  const bool extended = urdf["extended"].as<bool>(false);
  const rtc_urdf_bridge::ModelConfig model_cfg = integrated_bringup::ModelConfigFromUrdfParams(
      urdf, ShareFile(pkg, urdf["path"].as<std::string>()),
      extended ? ShareFile(pkg, urdf["closure_path"].as<std::string>()) : "");
  rtc_urdf_bridge::PinocchioModelBuilder builder(model_cfg);
  auto full = builder.GetActuatedModel();
  if (!full) {
    full = builder.GetFullModel();
  }
  if (!full || !rtc_urdf_bridge::IsFreeFlyerRoot(*full)) {
    throw std::runtime_error("the profile's model has no free-flyer root");
  }

  YAML::Node ctrl = rtc::LoadControllerConfig(
      (profile / "controllers" / (std::string(kKey) + ".yaml")).string(), kKey);
  for (const auto& o : a.overlays) {
    const YAML::Node section = integrated_bringup::OverlaySection(YAML::LoadFile(o), kKey);
    // An A/B against an overlay that changes nothing would compare a config
    // with itself: refuse one that sets no value, or that names a key the
    // controller's section does not have (another controller's file read as
    // a bare section, a typo).
    if (!SetsAValue(section)) {
      throw std::invalid_argument("--overlay " + o + ": nothing for " + kKey);
    }
    for (auto it = section.begin(); it != section.end(); ++it) {
      const auto key = it->first.as<std::string>();
      if (!std::as_const(ctrl)[key].IsDefined()) {
        throw std::invalid_argument("--overlay " + o + ": '" + key + "' is not a key of " + kKey);
      }
    }
    integrated_bringup::MergeParamsInto(ctrl, section);
  }
  const loco::HumanoidModelConfig model = loco::LoadHumanoidModelConfig(ctrl["model"], "model");
  loco::ValidateAgainstModel(model, *full, "model");
  const loco::EstimatorConfig estimator =
      loco::ParseEstimatorConfig(ctrl["estimator"], "estimator");
  if (!estimator.inekf) {
    throw std::runtime_error("the controller config has no estimator.inekf section");
  }
  const auto body_tree = builder.GetTreeModel(model.body_group);
  if (!body_tree) {
    throw std::runtime_error("the model declares no tree model '" + model.body_group + "'");
  }
  const loco::BodyModel body = loco::BuildBodyModel(*full, *body_tree);

  // ── the contact observer (optional) ──────────────────────────────────────
  const fs::path state_log = dir / (model.body_group + "_state.csv");
  loco::ResidualContactObserver::Config observer_cfg;
  if (a.observer) {
    const YAML::Node rate = params["control_rate"];
    const double hz = rate ? rate.as<double>() : 0.0;
    if (!(std::isfinite(hz) && hz > 0.0)) {
      throw std::runtime_error(profile.string() + ": no control_rate");
    }
    const auto cc = integrated_bringup::ParseLocomotionControllerConfig(ctrl);
    if (!cc.contact_observation.has_residual) {
      throw std::runtime_error("the controller config has no contact_observation.residual");
    }
    if (auto why = integrated_bringup::ResidualObserverSettings(cc.contact_observation.residual,
                                                                1.0 / hz, observer_cfg);
        !why.empty()) {
      throw std::invalid_argument("contact_observation.residual: " + why);
    }
    if (!fs::exists(state_log)) {
      throw std::runtime_error(state_log.string() + ": no such file (the body's torques)");
    }
  }

  loco::ReplaySetup setup;
  setup.params.body_max_age_ns = static_cast<int64_t>(estimator.body_max_age_ms * 1e6);
  setup.params.hand_max_age_ns = static_cast<int64_t>(estimator.hand_max_age_ms * 1e6);
  const auto& sites = model.imu.sites;
  setup.params.imu_site = static_cast<int>(
      std::find(sites.begin(), sites.end(), model.imu.primary_site) - sites.begin());
  setup.params.config = *estimator.inekf;
  setup.model = body.reduced;
  for (const auto& c : model.contacts) {
    setup.contact_names.push_back(c.name);
    setup.contact_frames.push_back(c.frame);
  }

  const loco::ReplayLog log =
      loco::LoadReplayLog(diag.string(), joint_ff.string(), with_truth ? truth.string() : "",
                          setup.contact_names, a.run, a.observer ? state_log.string() : "");
  setup.roster = log.roster;
  setup.joint_noise_sigma = a.joint_sigma;
  setup.joint_noise_seed = a.joint_seed;
  std::vector<std::vector<std::optional<std::array<double, loco::kMaxStateJoints>>>> sets;
  if (a.observer) {
    setup.observer = observer_cfg;
    setup.observers = 1 + a.effort_sets.size();
    if (!a.effort_sets.empty() && a.run == loco::kAllRuns && log.runs > 1) {
      // An effort set is joined on t_relative_s, which every run restarts.
      throw std::runtime_error("--effort-set is one run's torques: the log holds " +
                               std::to_string(log.runs) + " runs — pick one with --run");
    }
    for (const auto& [name, path] : a.effort_sets) {
      sets.push_back(loco::LoadEffortSet(path, log.roster, log.ticks));
    }
  }
  loco::EstimatorReplay replay(setup);

  // ── replay ────────────────────────────────────────────────────────────────
  std::ofstream os(a.out);
  if (!os) {
    throw std::runtime_error(a.out + ": cannot write");
  }
  os << std::setprecision(17);
  loco::WriteReplayHeader(os, setup.contact_names);
  os << '\n';
  // One observer CSV per instance: the logged torques, then each effort set.
  std::vector<std::string> obs_paths;
  std::vector<std::ofstream> obs_os;
  if (a.observer) {
    obs_paths.push_back(a.observer_out);
    fs::path stem = a.observer_out;
    stem.replace_extension();
    for (const auto& [name, path] : a.effort_sets) {
      obs_paths.push_back(stem.string() + "." + name + ".csv");
    }
    for (const auto& p : obs_paths) {
      obs_os.emplace_back(p);
      if (!obs_os.back()) {
        throw std::runtime_error(p + ": cannot write");
      }
      obs_os.back() << std::setprecision(17);
      loco::WriteObserverHeader(obs_os.back(), setup.contact_names);
      obs_os.back() << '\n';
    }
  }
  const std::array<double, loco::kMaxStateJoints> no_tau{};
  std::vector<std::size_t> set_unmatched(sets.size(), 0);
  std::vector<double> update_ns;
  update_ns.reserve(log.ticks.size());
  std::size_t approx = 0;
  for (std::size_t i = 0; i < log.ticks.size(); ++i) {
    const loco::ReplayTruth* t = with_truth && log.truth[i].has_value() ? &*log.truth[i] : nullptr;
    const auto t0 = std::chrono::steady_clock::now();
    static_cast<void>(replay.Step(log.ticks[i], t));
    update_ns.push_back(static_cast<double>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0)
            .count()));
    approx += replay.last_joint_exact() ? 0 : 1;
    loco::WriteReplayRow(os, log.ticks[i], t, replay);
    os << '\n';
    if (a.observer) {
      const auto& in = log.ticks[i];
      const auto nc = setup.contact_names.size();
      loco::WriteObserverRow(obs_os[0], in, replay.last(),
                             replay.Observe(0, in.effort_valid, in.tau), nc);
      obs_os[0] << '\n';
      for (std::size_t k = 0; k < sets.size(); ++k) {
        const auto& tau = sets[k][i];
        set_unmatched[k] += tau ? 0 : 1;
        loco::WriteObserverRow(obs_os[k + 1], in, replay.last(),
                               replay.Observe(k + 1, tau.has_value(), tau ? *tau : no_tau), nc);
        obs_os[k + 1] << '\n';
      }
    }
  }

  // ── the sidecar ───────────────────────────────────────────────────────────
  std::ofstream js(a.out + ".json");
  if (!js) {
    throw std::runtime_error(a.out + ".json: cannot write");
  }
  js << std::setprecision(17) << "{\n"
     << "  \"session\": " << Json(dir.string()) << ",\n"
     << "  \"profile\": " << Json(profile.string()) << ",\n"
     << "  \"overlays\": ";
  JsonStrings(js, a.overlays);
  js << ",\n  \"truth\": " << (with_truth ? "true" : "false") << ",\n"
     << "  \"joint_sigma\": " << a.joint_sigma << ",\n"
     << "  \"joint_seed\": " << a.joint_seed << ",\n"
     << "  \"rows\": " << log.ticks.size() << ",\n"
     << "  \"diag_rows\": " << log.diag_rows << ",\n"
     << "  \"unmatched_rows\": " << log.unmatched << ",\n"
     << "  \"gaps\": " << log.gaps << ",\n"
     << "  \"missing_ticks\": " << log.missing_ticks << ",\n"
     << "  \"runs\": " << log.runs << ",\n"
     << "  \"run\": " << log.run << ",\n"
     << "  \"approx_joint_ticks\": " << approx << ",\n"
     << "  \"observer\": " << (a.observer ? "true" : "false") << ",\n"
     << "  \"observer_outputs\": ";
  JsonStrings(js, obs_paths);
  js << ",\n  \"effort_unmatched_ticks\": [" << log.effort_unmatched;
  for (const std::size_t n : set_unmatched) {
    js << ", " << n;
  }
  js << "],\n"
     << "  \"sample_period_s\": " << setup.params.config.imu.sample_period_s << ",\n"
     << "  \"gravity\": " << setup.params.config.core.gravity << ",\n"
     << "  \"weight_n\": " << pinocchio::computeTotalMass(*full) * full->gravity.linear().norm()
     << ",\n"
     << "  \"contacts\": ";
  JsonStrings(js, setup.contact_names);
  js << ",\n  \"contact_frames\": ";
  JsonStrings(js, setup.contact_frames);
  js << ",\n  \"imu_frame\": " << Json(setup.params.config.imu_frame) << ",\n  \"R_BI\": [";
  for (int i = 0; i < 9; ++i) {
    js << (i == 0 ? "" : ", ") << replay.R_BI()(i / 3, i % 3);
  }
  js << "],\n  \"p_BI\": [" << replay.p_BI().x() << ", " << replay.p_BI().y() << ", "
     << replay.p_BI().z() << "],\n"
     << "  \"update_ns\": {\"p50\": " << Percentile(update_ns, 0.5)
     << ", \"p99\": " << Percentile(update_ns, 0.99) << ", \"max\": " << Percentile(update_ns, 1.0)
     << "}\n}\n";
  std::cout << a.out << ": " << log.ticks.size() << " ticks (" << log.unmatched
            << " diag rows without joint_ff, " << log.gaps << " gaps, " << approx
            << " approximate joint receipts)\n";
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  Args a;
  if (!Parse(argc, argv, a)) {
    Usage();
    return 2;
  }
  try {
    return Run(a);
  } catch (const std::exception& e) {
    std::cerr << "estimator_replay: " << e.what() << '\n';
    return 1;
  }
}
