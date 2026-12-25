// Gait table · GaitScheduler · ContactSchedule (reference/): the W2-F01
// [SPRINT] PR B gates.
//
// The tiling oracle is an explicit (time, mode) list built by looping tiles
// from the anchor — every phase start, then merged on equal modes — not a
// modulo of t. Fixture contacts [A, B, C] = bits 0, 1, 2:
//   walk-like  [0, 0.13, 0.37, 0.52, 0.90]  {0b101, 0b111, 0b010, 0b111}
//              (the first event after a 0.63 s lead is not full support)
//   wrap       [0, 0.3, 0.6, 0.9]           {0b011, 0b110, 0b011} (last == first)
//   hop        [0, 0.25, 0.5]               {0b001, 0b010} (no full support)
//   stance     [0, 0.5]                     {0b111}
//   hop_a      [0, 0.5]                     {0b001} (one mode, one contact)
// Every refusal sits next to an accepted twin.
#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/reference/contact_schedule.hpp"
#include "rtc_mpc/reference/gait_scheduler.hpp"
#include "rtc_mpc/reference/gait_table.hpp"
#include "test_utils/panda_fixture.hpp"
#include "test_utils/shipped_walk_yaml.hpp"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace {

using rtc::mpc::ContactSchedule;
using rtc::mpc::FilteredCommand;
using rtc::mpc::GaitScheduler;
using rtc::mpc::GaitSchedulerError;
using rtc::mpc::GaitTable;
using rtc::mpc::GaitTableError;
using rtc::mpc::GaitTemplate;
using rtc::mpc::PlanarVelocity;

const std::vector<std::string> kAbc = {"contact_a", "contact_b", "contact_c"};
constexpr double kHorizon = 1.0;
constexpr double kDt = 0.01;

struct GaitDef {
  const char* modes;
  const char* times;
};

const std::map<std::string, GaitDef>& Library() {
  static const std::map<std::string, GaitDef> lib = {
      {"walk",
       {"[[contact_a, contact_c], [contact_a, contact_b, contact_c], [contact_b], "
        "[contact_a, contact_b, contact_c]]",
        "[0.0, 0.13, 0.37, 0.52, 0.90]"}},
      {"wrap",
       {"[[contact_a, contact_b], [contact_b, contact_c], [contact_a, contact_b]]",
        "[0.0, 0.3, 0.6, 0.9]"}},
      {"hop", {"[[contact_a], [contact_b]]", "[0.0, 0.25, 0.5]"}},
      {"stance", {"[[contact_a, contact_b, contact_c]]", "[0.0, 0.5]"}},
      {"hop_a", {"[[contact_a]]", "[0.0, 0.5]"}},
  };
  return lib;
}

// Gait p of a sequence: faster_above 0.1 + 0.4 p, slower_below (p > 0) 0.05 + 0.4 (p − 1),
// tolerance 0.05 (10 on the slowest — it leaves only by command).
YAML::Node GaitYaml(const std::string& name, std::size_t p) {
  YAML::Node g;
  g["modes"] = YAML::Load(Library().at(name).modes);
  g["switching_times"] = YAML::Load(Library().at(name).times);
  const double f = 0.1 + 0.4 * static_cast<double>(p);
  const double s = p == 0 ? 0.0 : 0.05 + 0.4 * static_cast<double>(p - 1);
  const double tol = p == 0 ? 10.0 : 0.05;
  g["faster_above"] = YAML::Load("[" + std::to_string(f) + ", " + std::to_string(f) + "]");
  g["slower_below"] = YAML::Load("[" + std::to_string(s) + ", " + std::to_string(s) + "]");
  g["measured_tolerance"] =
      YAML::Load("[" + std::to_string(tol) + ", " + std::to_string(tol) + "]");
  return g;
}

YAML::Node TableYaml(const std::vector<std::string>& seq, double lead, double dwell = 0.2) {
  YAML::Node n;
  for (const auto& s : seq) {
    n["sequence"].push_back(s);
  }
  n["min_dwell"] = dwell;
  n["switch_lead"] = lead;
  for (std::size_t p = 0; p < seq.size(); ++p) {
    n["gaits"][seq[p]] = GaitYaml(seq[p], p);
  }
  return n;
}

GaitTable Table(const std::vector<std::string>& seq, double lead, double dwell = 0.2) {
  GaitTable t;
  EXPECT_EQ(rtc::mpc::LoadGaitTable(TableYaml(seq, lead, dwell), kAbc, t),
            GaitTableError::kNoError);
  return t;
}

FilteredCommand Cmd(double vx, double vy = 0.0, double wz = 0.0) {
  FilteredCommand c;
  c.v_x = vx;
  c.v_y = vy;
  c.omega_z = wz;
  c.valid = true;
  return c;
}

PlanarVelocity Meas(double vx, double vy = 0.0, double wz = 0.0) {
  return PlanarVelocity{vx, vy, wz};
}

// ── The oracle ───────────────────────────────────────────────────────────────

struct Edge {
  double t;
  std::uint32_t mode;
};

// Every phase start of `g` anchored at `anchor`, up to `until`.
std::vector<Edge> PhaseStarts(const GaitTemplate& g, double anchor, double until) {
  std::vector<Edge> out;
  for (int k = 0;; ++k) {
    for (std::uint32_t j = 0; j < g.n_phases; ++j) {
      const double t = anchor + k * g.period + g.switching_time[j];
      if (t > until) {
        return out;
      }
      out.push_back({t, g.mode[j]});
    }
  }
}

// Mode at x from an edge list (last start ≤ x).
std::uint32_t OracleMode(const std::vector<Edge>& starts, double x) {
  std::uint32_t m = starts.front().mode;
  for (const Edge& e : starts) {
    if (e.t > x) {
      break;
    }
    m = e.mode;
  }
  return m;
}

// The window [t0, t_end) the list implies: mode at t0 and the merged changes.
struct Window {
  std::uint32_t first;
  std::vector<Edge> events;
};

Window OracleWindow(const std::vector<Edge>& starts, double t0, double t_end) {
  Window w{OracleMode(starts, t0), {}};
  std::uint32_t last = w.first;
  for (const Edge& e : starts) {
    if (e.t > t0 && e.t < t_end && e.mode != last) {
      w.events.push_back(e);
      last = e.mode;
    }
  }
  return w;
}

void ExpectWindow(const ContactSchedule& s, const Window& w) {
  ASSERT_EQ(s.n_events, w.events.size());
  EXPECT_EQ(s.mode[0], w.first);
  for (std::size_t i = 0; i < w.events.size(); ++i) {
    EXPECT_NEAR(s.event_time[i], w.events[i].t, 1e-9) << "event " << i;
    EXPECT_EQ(s.mode[i + 1], w.events[i].mode) << "event " << i;
  }
}

// First event of `starts` at or after `earliest` whose new mode is `full`.
double OracleSwitch(const std::vector<Edge>& starts, double earliest, double limit,
                    std::uint32_t full) {
  std::uint32_t prev = starts.front().mode;
  for (std::size_t i = 0; i < starts.size(); ++i) {
    const Edge& e = starts[i];
    if (e.t >= limit) {
      break;
    }
    if (i > 0 && e.t >= earliest && e.mode == full && prev != full) {
      return e.t;
    }
    prev = e.mode;
  }
  return limit;
}

// ── YAML · bits ──────────────────────────────────────────────────────────────

constexpr const char* kOriginalYaml = R"(
sequence: [stance, slow_walk, walk]
min_dwell: 0.2
switch_lead: 1.0
gaits:
  stance:
    modes: [[contact_a, contact_b]]
    switching_times: [0.0, 0.5]
    faster_above: [0.1, 0.1]
    slower_below: [0.0, 0.0]
    measured_tolerance: [10.0, 10.0]
  slow_walk:
    modes: [[contact_a], [contact_a, contact_b], [contact_b], [contact_a, contact_b]]
    switching_times: [0.0, 0.65, 0.85, 1.5, 1.7]
    faster_above: [0.3, 0.2]
    slower_below: [0.05, 0.05]
    measured_tolerance: [0.05, 0.05]
  walk:
    modes: [[contact_a], [contact_a, contact_b], [contact_b], [contact_a, contact_b]]
    switching_times: [0.0, 0.6, 0.7, 1.3, 1.4]
    faster_above: [0.5, 0.35]
    slower_below: [0.25, 0.15]
    measured_tolerance: [0.05, 0.05]
)";

TEST(GaitTable, LoadsTheStanceAndWalkGaitsAsBitmasks) {
  const std::vector<std::string> ab = {"contact_a", "contact_b"};
  GaitTable t;
  std::vector<std::string> names;
  ASSERT_EQ(rtc::mpc::LoadGaitTable(YAML::Load(kOriginalYaml), ab, t, &names),
            GaitTableError::kNoError);
  EXPECT_EQ(names, (std::vector<std::string>{"stance", "slow_walk", "walk"}));
  ASSERT_EQ(t.n_gaits, 3U);
  EXPECT_EQ(t.n_contacts, 2U);
  const GaitTemplate& walk = t.gaits[2];
  ASSERT_EQ(walk.n_phases, 4U);
  EXPECT_EQ(walk.mode[0], 0b01U);
  EXPECT_EQ(walk.mode[1], 0b11U);
  EXPECT_EQ(walk.mode[2], 0b10U);
  EXPECT_EQ(walk.mode[3], 0b11U);
  EXPECT_EQ(rtc::mpc::ModeUnion(walk), 0b11U);
  EXPECT_EQ(walk.period, 1.4);
  EXPECT_EQ(t.gaits[0].mode[0], 0b11U);
  EXPECT_EQ(t.gaits[0].n_phases, 1U);
  EXPECT_EQ(walk.faster_above[rtc::mpc::kAngularAxis], 0.35);
  EXPECT_EQ(t.min_dwell, 0.2);
  EXPECT_EQ(t.switch_lead, 1.0);
}

TEST(GaitTable, TheContactListSetsTheBitOrder) {
  const std::vector<std::string> cab = {"contact_c", "contact_a", "contact_b"};
  GaitTable t;
  ASSERT_EQ(rtc::mpc::LoadGaitTable(TableYaml({"walk"}, 0.63), cab, t), GaitTableError::kNoError);
  EXPECT_EQ(t.gaits[0].mode[0], 0b011U);  // {a, c} → bits 1, 0
  EXPECT_EQ(t.gaits[0].mode[1], 0b111U);
  EXPECT_EQ(t.gaits[0].mode[2], 0b100U);  // {b} → bit 2
  const GaitTable abc = Table({"walk"}, 0.63);
  EXPECT_EQ(abc.gaits[0].mode[0], 0b101U);
  EXPECT_EQ(abc.gaits[0].mode[2], 0b010U);
}

GaitTableError LoadEdited(const std::function<void(YAML::Node&)>& edit) {
  YAML::Node n = TableYaml({"stance", "walk", "wrap"}, 0.63);
  edit(n);
  GaitTable t;
  return rtc::mpc::LoadGaitTable(n, kAbc, t);
}

TEST(GaitTable, RefusesEachBadValueNextToAnAcceptedTwin) {
  using E = GaitTableError;

  struct Case {
    const char* what;
    std::function<void(YAML::Node&)> bad;
    E error;
    std::function<void(YAML::Node&)> good;
  };

  const auto none = [](YAML::Node&) {};
  const std::vector<Case> cases = {
      {"unknown top key", [](YAML::Node& n) { n["min_dwel"] = 0.2; }, E::kUnknownKey, none},
      {"unknown gait key", [](YAML::Node& n) { n["gaits"]["walk"]["period"] = 0.9; },
       E::kUnknownKey, none},
      {"missing key", [](YAML::Node& n) { n.remove("switch_lead"); }, E::kMissingKey, none},
      {"length mismatch",
       [](YAML::Node& n) {
         n["gaits"]["walk"]["switching_times"] = YAML::Load("[0.0, 0.13, 0.37, 0.52]");
       },
       E::kLengthMismatch, none},
      {"first time not 0",
       [](YAML::Node& n) {
         n["gaits"]["walk"]["switching_times"] = YAML::Load("[0.01, 0.13, 0.37, 0.52, 0.90]");
       },
       E::kBadSwitchingTimes,
       [](YAML::Node& n) {
         n["gaits"]["walk"]["switching_times"] = YAML::Load("[0.0, 0.13, 0.37, 0.52, 0.91]");
       }},
      {"not increasing",
       [](YAML::Node& n) {
         n["gaits"]["walk"]["switching_times"] = YAML::Load("[0.0, 0.37, 0.37, 0.52, 0.90]");
       },
       E::kBadSwitchingTimes,
       [](YAML::Node& n) {
         n["gaits"]["walk"]["switching_times"] = YAML::Load("[0.0, 0.36, 0.37, 0.52, 0.90]");
       }},
      {"non-finite",
       [](YAML::Node& n) {
         n["gaits"]["walk"]["switching_times"] = YAML::Load("[0.0, 0.13, .nan, 0.52, 0.90]");
       },
       E::kNonFinite, none},
      {"non-finite threshold",
       [](YAML::Node& n) { n["gaits"]["walk"]["faster_above"] = YAML::Load("[.inf, 0.5]"); },
       E::kNonFinite, none},
      {"unknown contact",
       [](YAML::Node& n) {
         n["gaits"]["stance"]["modes"] = YAML::Load("[[contact_a, contact_d]]");
       },
       E::kUnknownContact,
       [](YAML::Node& n) {
         n["gaits"]["stance"]["modes"] = YAML::Load("[[contact_a, contact_c]]");
       }},
      {"a contact twice in one mode",
       [](YAML::Node& n) {
         n["gaits"]["stance"]["modes"] = YAML::Load("[[contact_a, contact_a]]");
       },
       E::kRepeatedContact,
       [](YAML::Node& n) {
         n["gaits"]["stance"]["modes"] = YAML::Load("[[contact_a, contact_b]]");
       }},
      {"gait without a mode",
       [](YAML::Node& n) {
         n["gaits"]["stance"]["modes"] = YAML::Load("[]");
         n["gaits"]["stance"]["switching_times"] = YAML::Load("[0.0]");
       },
       E::kNoPhase,
       [](YAML::Node& n) { n["gaits"]["stance"]["modes"] = YAML::Load("[[]]"); }},  // flight passes
      {"gait outside the sequence", [](YAML::Node& n) { n["gaits"]["hop"] = GaitYaml("hop", 3); },
       E::kBadSequence,
       [](YAML::Node& n) {
         n["gaits"]["hop"] = GaitYaml("hop", 3);
         n["sequence"].push_back("hop");
       }},
      {"sequence names an undefined gait", [](YAML::Node& n) { n["sequence"].push_back("hop"); },
       E::kBadSequence, none},
      {"a gait listed twice",
       [](YAML::Node& n) { n["sequence"] = YAML::Load("[stance, walk, wrap, walk]"); },
       E::kBadSequence, none},
      {"too many phases",
       [](YAML::Node& n) {
         n["gaits"]["walk"]["modes"] = YAML::Load(
             "[[contact_a],[contact_b],[contact_a],[contact_b],[contact_a],[contact_b],[contact_a],"
             "[contact_b],[contact_a]]");
         n["gaits"]["walk"]["switching_times"] =
             YAML::Load("[0,0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8,0.9]");
       },
       E::kTooManyPhases,
       [](YAML::Node& n) {
         n["gaits"]["walk"]["modes"] = YAML::Load(
             "[[contact_a],[contact_b],[contact_a],[contact_b],[contact_a],[contact_b],[contact_a],"
             "[contact_b]]");
         n["gaits"]["walk"]["switching_times"] = YAML::Load("[0,0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8]");
       }},
      {"hysteresis inversion",
       [](YAML::Node& n) { n["gaits"]["walk"]["slower_below"] = YAML::Load("[0.1, 0.05]"); },
       E::kHysteresisInversion,
       [](YAML::Node& n) { n["gaits"]["walk"]["slower_below"] = YAML::Load("[0.0999, 0.05]"); }},
      {"negative min_dwell", [](YAML::Node& n) { n["min_dwell"] = -0.01; }, E::kNegativeValue,
       [](YAML::Node& n) { n["min_dwell"] = 0.0; }},
      {"negative switch_lead", [](YAML::Node& n) { n["switch_lead"] = -0.01; }, E::kNegativeValue,
       [](YAML::Node& n) { n["switch_lead"] = 0.0; }},
      {"negative tolerance",
       [](YAML::Node& n) {
         n["gaits"]["walk"]["measured_tolerance"] = YAML::Load("[-0.01, 0.05]");
       },
       E::kNegativeValue,
       [](YAML::Node& n) { n["gaits"]["walk"]["measured_tolerance"] = YAML::Load("[0.0, 0.05]"); }},
      {"wrong kind", [](YAML::Node& n) { n["gaits"]["walk"]["faster_above"] = 0.5; }, E::kWrongType,
       none},
  };
  for (const Case& c : cases) {
    SCOPED_TRACE(c.what);
    EXPECT_EQ(LoadEdited(c.bad), c.error);
    EXPECT_EQ(LoadEdited(c.good), E::kNoError);
  }
}

TEST(GaitTable, RefusesTooManyGaitsAndABadContactList) {
  YAML::Node n = TableYaml({"stance"}, 0.5);
  n["sequence"] = YAML::Node();
  for (int i = 0; i < 9; ++i) {
    const std::string name = "g" + std::to_string(i);
    n["sequence"].push_back(name);
    n["gaits"][name] = GaitYaml("stance", static_cast<std::size_t>(i));
  }
  n["gaits"].remove("stance");
  GaitTable t;
  EXPECT_EQ(rtc::mpc::LoadGaitTable(n, kAbc, t), GaitTableError::kTooManyGaits);
  n["sequence"].remove(8);
  n["gaits"].remove("g8");
  EXPECT_EQ(rtc::mpc::LoadGaitTable(n, kAbc, t), GaitTableError::kNoError);

  const YAML::Node ok = TableYaml({"stance"}, 0.5);
  const std::vector<std::string> dup = {"contact_a", "contact_a", "contact_c"};
  EXPECT_EQ(rtc::mpc::LoadGaitTable(ok, dup, t), GaitTableError::kBadContactList);
  EXPECT_EQ(rtc::mpc::LoadGaitTable(ok, {}, t), GaitTableError::kBadContactList);
  EXPECT_EQ(rtc::mpc::LoadGaitTable(ok, kAbc, t), GaitTableError::kNoError);
}

TEST(GaitTable, ValidateRefusesAPeriodOffTheLastTimeAndABitOutOfRange) {
  GaitTable t = Table({"walk"}, 0.63);
  ASSERT_EQ(rtc::mpc::ValidateGaitTable(t), GaitTableError::kNoError);
  GaitTable bad = t;
  bad.gaits[0].period = 0.91;
  EXPECT_EQ(rtc::mpc::ValidateGaitTable(bad), GaitTableError::kBadSwitchingTimes);
  bad = t;
  bad.gaits[0].mode[2] = 0b1000;  // bit 3 with 3 contacts
  EXPECT_EQ(rtc::mpc::ValidateGaitTable(bad), GaitTableError::kModeOutOfRange);
}

TEST(GaitTable, TheShippedTemplateLoads) {
  const YAML::Node root =
      YAML::LoadFile(std::string(RTC_MPC_CONFIG_DIR) + "/reference_default.yaml");
  const std::vector<std::string> ab = {"contact_a", "contact_b"};
  GaitTable t;
  ASSERT_EQ(rtc::mpc::LoadGaitTable(root["gait"], ab, t), GaitTableError::kNoError);
  GaitScheduler s;
  EXPECT_EQ(s.Init(t, kHorizon), GaitSchedulerError::kNoError);
}

// ── Tiling ───────────────────────────────────────────────────────────────────

GaitTable ScaledWalk(double period, double lead) {
  GaitTable t = Table({"walk"}, lead);
  GaitTemplate& g = t.gaits[0];
  const double scale = period / g.period;
  for (std::size_t j = 0; j <= g.n_phases; ++j) {
    g.switching_time[j] *= scale;
  }
  g.period = g.switching_time[g.n_phases];
  return t;
}

TEST(GaitScheduler, TilesTheGaitExactlyAsTheOracleList) {
  std::mt19937_64 rng(11);
  std::uniform_real_distribution<double> t0_dist(0.0, 100.0);
  std::uniform_real_distribution<double> period_dist(0.5, 2.2);
  int mode_checks = 0;
  for (int n = 0; n < 1000; ++n) {
    const double period = period_dist(rng);
    const double lead = 0.7 * period;
    const GaitTable table = ScaledWalk(period, lead);
    GaitScheduler s;
    ASSERT_EQ(s.Init(table, kHorizon), GaitSchedulerError::kNoError);
    ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    const double t0 = t0_dist(rng);
    ASSERT_EQ(s.Advance(t0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    const ContactSchedule& w = s.schedule();
    const GaitTemplate& g = table.gaits[0];
    ASSERT_GE(w.t_end, t0 + kHorizon + lead);
    const auto starts = PhaseStarts(g, 0.0, w.t_end + period);
    ExpectWindow(w, OracleWindow(starts, w.t0, w.t_end));
    const double min_phase = rtc::mpc::MinPhase(table);
    for (std::uint32_t i = 0; i + 1 < w.n_events; ++i) {
      ASSERT_GE(w.event_time[i + 1] - w.event_time[i], min_phase - 1e-9);
    }
    for (std::uint32_t i = 0; i < w.n_events; ++i) {
      ASSERT_NE(w.mode[i + 1], w.mode[i]);
      ASSERT_EQ(rtc::mpc::ModeAt(w, w.event_time[i]), OracleMode(starts, w.event_time[i]));
      ASSERT_EQ(rtc::mpc::ModeAt(w, std::nextafter(w.event_time[i], -1e300)), w.mode[i]);
    }
    std::uniform_real_distribution<double> in(w.t0, w.t_end);
    for (int k = 0; k < 10; ++k, ++mode_checks) {
      const double x = in(rng);
      ASSERT_EQ(rtc::mpc::ModeAt(w, x), OracleMode(starts, x)) << "t = " << x;
    }
  }
  EXPECT_EQ(mode_checks, 10000);
}

TEST(GaitScheduler, StanceHasNoEventAndALastEqualsFirstGaitNoPeriodEvent) {
  GaitScheduler s;
  ASSERT_EQ(s.Init(Table({"stance"}, 0.35), kHorizon), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(3.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  EXPECT_EQ(s.schedule().n_events, 0U);
  EXPECT_EQ(s.schedule().mode[0], 0b111U);

  const GaitTable wrap = Table({"wrap"}, 0.63);
  ASSERT_EQ(s.Init(wrap, kHorizon), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  for (double t = 0.0; t < 5.0; t += 0.05) {
    ASSERT_EQ(s.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    const ContactSchedule& w = s.schedule();
    for (std::uint32_t i = 0; i < w.n_events; ++i) {
      const double cycles = w.event_time[i] / 0.9;
      ASSERT_GT(std::abs(cycles - std::round(cycles)), 1e-9) << "an event on a period boundary";
    }
    ExpectWindow(w, OracleWindow(PhaseStarts(wrap.gaits[0], 0.0, w.t_end + 1.0), w.t0, w.t_end));
  }
}

TEST(GaitScheduler, InitRefusesAWindowBeyondTheEventCapacityAndChangesNothing) {
  // window = 1.0 + 0.16 = 1.16 s; ceil(1.16 / 0.04) + 2 = 31 fits, a 0.0399 s phase → 32.
  auto table_with_phase = [](double phase) {
    GaitTable t = Table({"hop"}, 0.16);
    t.gaits[0].switching_time[1] = phase;
    t.gaits[0].switching_time[2] = 2.0 * phase;
    t.gaits[0].period = 2.0 * phase;
    return t;
  };
  GaitScheduler s;
  ASSERT_EQ(s.Init(table_with_phase(0.04), kHorizon), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(0.5, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  const ContactSchedule before = s.schedule();
  EXPECT_LE(before.n_events, rtc::mpc::kMaxScheduleEvents);
  EXPECT_EQ(s.Init(table_with_phase(0.0399), kHorizon), GaitSchedulerError::kCapacity);
  EXPECT_EQ(std::memcmp(&before, &s.schedule(), sizeof(ContactSchedule)), 0);
  EXPECT_EQ(s.table().gaits[0].switching_time[1], 0.04);
  EXPECT_EQ(s.Init(Table({"hop"}, 0.16), 0.0), GaitSchedulerError::kInvalidHorizon);
  GaitTable invalid = Table({"hop"}, 0.16);
  invalid.n_contacts = 0;
  EXPECT_EQ(s.Init(invalid, kHorizon), GaitSchedulerError::kInvalidTable);
}

// ── Switches ─────────────────────────────────────────────────────────────────

TEST(GaitScheduler, ARequestedSwitchLandsOnTheFirstFullSupportEventAfterTheLead) {
  const double lead = 0.63;
  const GaitTable table = Table({"walk", "wrap"}, lead);
  GaitScheduler s;
  ASSERT_EQ(s.Init(table, kHorizon), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(0.01, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  const ContactSchedule prev = s.schedule();
  const std::uint64_t epoch = prev.epoch;
  s.RequestGait(1);
  ASSERT_EQ(s.Advance(0.02, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  const ContactSchedule& w = s.schedule();
  EXPECT_EQ(w.epoch, epoch + 1);

  const auto walk_starts = PhaseStarts(table.gaits[0], 0.0, 10.0);
  const double t_s = OracleSwitch(walk_starts, 0.02 + lead, w.t_end, 0b111);
  EXPECT_NEAR(t_s, 1.03, 1e-12);  // 0.90 (→ 0b101) comes first and is not full support
  ASSERT_TRUE(s.switch_pending());
  EXPECT_DOUBLE_EQ(s.switch_time(), t_s);

  // Before t_s: the previous window's events; from t_s: wrap anchored at t_s.
  std::vector<Edge> expected;
  for (std::uint32_t i = 0; i < prev.n_events; ++i) {
    if (prev.event_time[i] > 0.02 && prev.event_time[i] < t_s) {
      expected.push_back({prev.event_time[i], prev.mode[i + 1]});
    }
  }
  std::uint32_t last = expected.empty() ? rtc::mpc::ModeAt(prev, 0.02) : expected.back().mode;
  for (const Edge& e : PhaseStarts(table.gaits[1], t_s, w.t_end)) {
    if (e.t < w.t_end && e.mode != last) {
      expected.push_back(e);
      last = e.mode;
    }
  }
  ExpectWindow(w, Window{rtc::mpc::ModeAt(prev, 0.02), expected});

  // t_s is latched: it does not move as t passes t_s − lead, and the switch lands on it.
  bool switched = false;
  for (int k = 3; k <= 200; ++k) {
    const double t = k * kDt;
    ASSERT_EQ(s.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    if (!switched && s.current_gait() == 1U) {
      switched = true;
      EXPECT_GE(t, t_s);
      EXPECT_LT(t - kDt, t_s);
    }
    if (!switched) {
      ASSERT_DOUBLE_EQ(s.switch_time(), t_s) << "t = " << t;
    }
  }
  ASSERT_TRUE(switched);
  EXPECT_EQ(s.schedule().epoch, epoch + 1);
  const ContactSchedule& after = s.schedule();
  ExpectWindow(after, OracleWindow(PhaseStarts(table.gaits[1], t_s, after.t_end + 1.0), after.t0,
                                   after.t_end));
}

TEST(GaitScheduler, WithoutFullSupportTheSwitchFallsBackToTheWindowEnd) {
  GaitScheduler s;
  ASSERT_EQ(s.Init(Table({"hop", "stance"}, 0.35), kHorizon), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  s.RequestGait(1);
  ASSERT_EQ(s.Advance(0.2, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  EXPECT_DOUBLE_EQ(s.switch_time(), s.schedule().t_end);
  EXPECT_DOUBLE_EQ(s.switch_time(), 0.2 + kHorizon + 0.35);
}

TEST(GaitScheduler, ASingleModeGaitSwitchesAtTheLead) {
  GaitScheduler s;
  ASSERT_EQ(s.Init(Table({"stance", "walk"}, 0.63), kHorizon), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  s.RequestGait(1);
  ASSERT_EQ(s.Advance(0.4, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  const double t_s = 0.4 + 0.63;
  EXPECT_DOUBLE_EQ(s.switch_time(), t_s);
  // Walk enters at its full-support phase 1 ([0.13, 0.37) of its period), so the
  // stance support carries on through t_s and the first change is walk's 0b010.
  const ContactSchedule& w = s.schedule();
  ASSERT_GE(w.n_events, 1U);
  EXPECT_EQ(w.mode[0], 0b111U);
  EXPECT_NEAR(w.event_time[0], t_s + (0.37 - 0.13), 1e-12);
  EXPECT_EQ(w.mode[1], 0b010U);
}

// Switching between two strides (single support → double support → the other
// single support) must not merge two swings into one or cut out the double
// support: the executed mode never goes straight from one single support to the
// other, and no swing outlasts the longest single support of either gait.
TEST(GaitScheduler, SwitchingBetweenStridesKeepsTheDoubleSupport) {
  const std::vector<std::string> ab = {"contact_a", "contact_b"};
  GaitTable t;
  ASSERT_EQ(rtc::mpc::LoadGaitTable(YAML::Load(kOriginalYaml), ab, t), GaitTableError::kNoError);
  GaitScheduler s;
  ASSERT_EQ(s.Init(t, kHorizon), GaitSchedulerError::kNoError);
  std::mt19937_64 rng(9);
  std::uniform_real_distribution<double> gap(1.0, 3.0);
  double next_request = 0.0;
  std::uint32_t want = 1;
  std::uint32_t prev_mode = 0b11;
  std::array<double, 2> swing_start = {-1.0, -1.0};
  double longest = 0.0;
  int switches = 0;
  std::uint32_t last_gait = 0;
  for (int k = 0; k < 20000; ++k) {
    const double t = k * kDt;
    if (t >= next_request) {
      s.RequestGait(want);
      want = want == 1 ? 2 : 1;
      next_request = t + gap(rng);
    }
    ASSERT_EQ(s.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    if (s.current_gait() != last_gait) {
      ++switches;
      last_gait = s.current_gait();
    }
    const std::uint32_t m = rtc::mpc::ModeAt(s.schedule(), t);
    ASSERT_FALSE((prev_mode == 0b01U && m == 0b10U) || (prev_mode == 0b10U && m == 0b01U))
        << "single support to single support at t = " << t;
    for (std::size_t c = 0; c < 2; ++c) {
      const bool down = (m >> c) & 1U;
      if (!down && swing_start[c] < 0.0) {
        swing_start[c] = t;
      } else if (down && swing_start[c] >= 0.0) {
        longest = std::max(longest, t - swing_start[c]);
        swing_start[c] = -1.0;
      }
    }
    prev_mode = m;
  }
  EXPECT_GT(switches, 20);
  EXPECT_LE(longest, 0.65 + kDt + 1e-9);  // slow_walk's single support, at tick resolution
}

TEST(GaitScheduler, AnotherInitKeepsCountingIds) {
  GaitScheduler s;
  ASSERT_EQ(s.Init(Table({"walk"}, 0.63), kHorizon), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(0.5, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  const ContactSchedule before = s.schedule();
  ASSERT_EQ(s.Init(Table({"walk"}, 0.63), kHorizon), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  EXPECT_GT(s.schedule().schedule_id, before.schedule_id);
  EXPECT_GT(s.schedule().epoch, before.epoch);
}

std::string Content(const ContactSchedule& s) {
  ContactSchedule c = s;
  c.schedule_id = 0;
  return std::string(reinterpret_cast<const char*>(&c), sizeof(c));
}

TEST(GaitScheduler, TheIdChangesExactlyWithTheContent) {
  GaitScheduler s;
  ASSERT_EQ(s.Init(Table({"stance", "walk", "wrap"}, 0.63), kHorizon),
            GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(0.5, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  const ContactSchedule first = s.schedule();
  EXPECT_EQ(first.schedule_id, 1U);
  ASSERT_EQ(s.Advance(0.5, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  EXPECT_EQ(std::memcmp(&first, &s.schedule(), sizeof(ContactSchedule)), 0);  // unused slots too
  ASSERT_EQ(s.Advance(0.5 + kDt, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  EXPECT_EQ(s.schedule().schedule_id, 2U);

  std::map<std::uint64_t, std::string> by_id;
  std::set<std::string> contents;
  std::mt19937_64 rng(5);
  std::uniform_real_distribution<double> v(-1.2, 1.2);
  for (int k = 0; k < 1000; ++k) {
    const double t = 0.52 + kDt * (k / 2);  // every t twice
    const double c = (k / 100) % 2 == 0 ? 1.2 : 0.0;
    ASSERT_EQ(s.Advance(t, Cmd(c), Meas(c + 0.1 * v(rng))), GaitSchedulerError::kNoError);
    const auto [it, fresh] = by_id.emplace(s.schedule().schedule_id, Content(s.schedule()));
    if (fresh) {
      contents.insert(it->second);
    } else {
      ASSERT_EQ(it->second, Content(s.schedule())) << "one id, two contents";
    }
  }
  EXPECT_EQ(contents.size(), by_id.size()) << "two ids, one content";
  EXPECT_GE(by_id.size(), 500U);
}

TEST(GaitScheduler, AfterWalkToStanceTheTailSlotsAreZero) {
  GaitScheduler s;
  ASSERT_EQ(s.Init(Table({"stance", "walk"}, 0.63), kHorizon), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  s.RequestGait(1);
  double t = 0.0;
  for (; t < 3.0; t += kDt) {
    ASSERT_EQ(s.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  }
  ASSERT_EQ(s.current_gait(), 1U);
  ASSERT_GT(s.schedule().n_events, 2U);
  s.RequestGait(0);
  for (; t < 8.0; t += kDt) {
    ASSERT_EQ(s.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  }
  const ContactSchedule& w = s.schedule();
  ASSERT_EQ(s.current_gait(), 0U);
  ASSERT_EQ(w.n_events, 0U);
  EXPECT_EQ(w.mode[0], 0b111U);
  for (std::size_t i = 0; i < rtc::mpc::kMaxScheduleEvents; ++i) {
    EXPECT_EQ(w.event_time[i], 0.0) << i;
    EXPECT_EQ(w.mode[i + 1], 0U) << i;
  }
}

TEST(GaitScheduler, ARequestedGaitLatchesUntilThePolicyIsEnabled) {
  GaitScheduler s;
  ASSERT_EQ(s.Init(Table({"stance", "walk", "wrap"}, 0.63), kHorizon),
            GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  s.RequestGait(1);
  EXPECT_FALSE(s.policy_enabled());
  double t = 0.0;
  for (; t < 10.0; t += kDt) {  // far above walk's faster_above, measured too
    ASSERT_EQ(s.Advance(t, Cmd(1.5), Meas(1.5)), GaitSchedulerError::kNoError);
    ASSERT_EQ(s.target_gait(), 1U) << "t = " << t;
  }
  EXPECT_EQ(s.current_gait(), 1U);
  s.SetPolicyEnabled(true);
  ASSERT_EQ(s.Advance(t, Cmd(1.5), Meas(1.5)), GaitSchedulerError::kNoError);
  EXPECT_EQ(s.target_gait(), 2U);
}

// ShiftClock(d) runs the gait d later: the window at t is, event for event,
// the window an unshifted twin builds at t − d moved by d — with a pending
// switch too (its time moves by d), and on every later tick. SwingStart moves
// with it. A delay not finite or ≤ 0, or one before anything is anchored,
// changes nothing.
TEST(GaitScheduler, ShiftClockRunsTheGaitThatMuchLater) {
  constexpr double kShift = 0.07;
  const GaitTable table = Table({"walk", "wrap"}, 0.63);
  for (const bool switching : {false, true}) {
    GaitScheduler a;
    GaitScheduler twin;
    for (GaitScheduler* s : {&a, &twin}) {
      ASSERT_EQ(s->Init(table, kHorizon), GaitSchedulerError::kNoError);
      s->SetPolicyEnabled(false);
      ASSERT_EQ(s->Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
      if (switching) {
        s->RequestGait(1);
      }
      ASSERT_EQ(s->Advance(0.5, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    }
    ASSERT_EQ(a.switch_pending(), switching);
    const double t_s = a.switch_time();
    a.ShiftClock(kShift);
    if (switching) {
      EXPECT_NEAR(a.switch_time(), t_s + kShift, 1e-12);
    }
    for (int k = 0; k <= 300; ++k) {
      // 3 ms off the table's 10 ms event grid: no tick on an event (SwingStart,
      // the switch's completion).
      const double t = 0.603 + k * kDt;
      ASSERT_EQ(a.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
      ASSERT_EQ(twin.Advance(t - kShift, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
      // Events within a nanosecond of either end are left out: t − kShift and
      // the window ends round, so such an event may fall on either side.
      const ContactSchedule& w = a.schedule();
      const ContactSchedule& o = twin.schedule();
      const double lo = t + 1e-9;
      const double hi = w.t_end - 1e-9;
      const auto inside = [lo, hi](const ContactSchedule& s, double shift) {
        std::vector<Edge> out;
        for (std::uint32_t i = 0; i < s.n_events; ++i) {
          const double e = s.event_time[i] + shift;
          if (e > lo && e < hi) {
            out.push_back({e, s.mode[i + 1]});
          }
        }
        return out;
      };
      const std::vector<Edge> ea = inside(w, 0.0);
      const std::vector<Edge> eo = inside(o, kShift);
      ASSERT_EQ(ea.size(), eo.size()) << "t = " << t;
      for (std::size_t i = 0; i < ea.size(); ++i) {
        EXPECT_NEAR(ea[i].t, eo[i].t, 1e-9) << "t = " << t << ", " << i;
        EXPECT_EQ(ea[i].mode, eo[i].mode) << "t = " << t << ", " << i;
      }
      EXPECT_EQ(rtc::mpc::ModeAt(w, t + 2e-9), rtc::mpc::ModeAt(o, t - kShift + 2e-9))
          << "t = " << t;
      EXPECT_EQ(a.current_gait(), twin.current_gait()) << "t = " << t;
      for (std::size_t c = 0; c < 3; ++c) {
        double lo_a = 0.0;
        double lo_o = 0.0;
        bool cl_a = false;
        bool cl_o = false;
        const bool sw = a.SwingStart(c, t, lo_a, cl_a);
        ASSERT_EQ(sw, twin.SwingStart(c, t - kShift, lo_o, cl_o)) << "t = " << t << ", " << c;
        if (sw) {
          EXPECT_NEAR(lo_a, lo_o + kShift, 1e-9) << "t = " << t << ", " << c;
          EXPECT_EQ(cl_a, cl_o);
        }
      }
    }
  }
  // Nothing anchored, or a delay that is none: the windows stay the twin's.
  GaitScheduler a;
  GaitScheduler twin;
  for (GaitScheduler* s : {&a, &twin}) {
    ASSERT_EQ(s->Init(table, kHorizon), GaitSchedulerError::kNoError);
  }
  a.ShiftClock(kShift);
  double t = 0.2;
  for (const double d : {std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity(), 0.0, -0.1}) {
    for (GaitScheduler* s : {&a, &twin}) {
      ASSERT_EQ(s->Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    }
    a.ShiftClock(d);
    t += 0.1;
    for (GaitScheduler* s : {&a, &twin}) {
      ASSERT_EQ(s->Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    }
    t += 0.1;
    EXPECT_EQ(Content(a.schedule()), Content(twin.schedule())) << d;
  }
}

TEST(GaitTable, TheSupportAfterATouchDownIsTheShortestFullSupport) {
  const GaitTable t = Table({"stance", "walk", "wrap", "hop"}, 0.63);
  EXPECT_EQ(rtc::mpc::SupportAfterTouchDown(t.gaits[0]), 0.0) << "never lifts";
  EXPECT_NEAR(rtc::mpc::SupportAfterTouchDown(t.gaits[1]), 0.24, 1e-12);
  EXPECT_EQ(rtc::mpc::SupportAfterTouchDown(t.gaits[2]), 0.0) << "no full support";
  EXPECT_EQ(rtc::mpc::SupportAfterTouchDown(t.gaits[3]), 0.0) << "no full support";
}

// Events of `w` in (lo, hi), each moved by `shift(t)`.
std::vector<Edge> Moved(const ContactSchedule& w, double lo, double hi,
                        const std::function<double(double)>& shift) {
  std::vector<Edge> out;
  for (std::uint32_t i = 0; i < w.n_events; ++i) {
    const double e = w.event_time[i] + shift(w.event_time[i]);
    if (e > lo && e < hi) {
      out.push_back({e, w.mode[i + 1]});
    }
  }
  return out;
}

// StretchSupport at t: every event up to the touch-down that starts the
// support keeps its time, every later one (a pending switch and the target's
// tiling too) comes `d` later. Asked in the swing before it (the next
// touch-down) and in the support (the one under way), then grown before,
// inside and after the pause; the same or a smaller total adds nothing. The
// walk: touch-downs at 0.13 · 0.52 + 0.9 k, lift-offs at 0.37 · 0.90 + 0.9 k.
TEST(GaitScheduler, StretchSupportMovesOnlyWhatFollowsTheTouchDown) {
  constexpr double kLanding = 0.9 + 0.52;
  const GaitTable table = Table({"walk", "wrap"}, 0.63);

  struct Ask {
    double t;
    double total;
    double added;
  };

  const std::vector<std::vector<Ask>> cases = {
      {{1.303, 0.07, 0.07}},                                          // ahead of it
      {{1.443, 0.07, 0.07}},                                          // under way
      {{1.303, 0.07, 0.07}, {1.343, 0.07, 0.0}, {1.443, 0.05, 0.0}},  // once
      {{1.303, 0.035, 0.035}, {1.343, 0.07, 0.035}},                  // grown before
      {{1.303, 0.035, 0.035}, {1.443, 0.07, 0.035}},                  // inside the pause
      {{1.303, 0.035, 0.035}, {1.643, 0.105, 0.07}},                  // after it
  };
  for (const bool switching : {false, true}) {
    for (std::size_t n = 0; n < cases.size(); ++n) {
      SCOPED_TRACE(::testing::Message() << "switching " << switching << ", case " << n);
      GaitScheduler a;
      GaitScheduler twin;
      for (GaitScheduler* s : {&a, &twin}) {
        ASSERT_EQ(s->Init(table, kHorizon), GaitSchedulerError::kNoError);
        s->SetPolicyEnabled(false);
        ASSERT_EQ(s->Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
      }
      double d = 0.0;
      double phase_before = -1.0;
      std::size_t next = 0;
      for (int k = 0; k <= 300; ++k) {
        const double t = 1.203 + k * kDt;
        if (switching && k == 0) {
          a.RequestGait(1);  // at 1.203 + 0.63: the switch is the touch-down at 1.93
          twin.RequestGait(1);
        }
        if (next < cases[n].size() && t >= cases[n][next].t - 1e-9) {
          const double added = a.StretchSupport(t, cases[n][next].total);
          EXPECT_NEAR(added, cases[n][next].added, 1e-12) << "t = " << t;
          d += added;
          ++next;
        }
        ASSERT_EQ(a.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
        // The twin at the gait's own time: t up to the touch-down and through
        // the stretch, t − d after it.
        const double own = t <= kLanding ? t : std::max(kLanding + 0.001, t - d);
        ASSERT_EQ(twin.Advance(std::max(own, twin.schedule().t0), Cmd(0.0), Meas(0.0)),
                  GaitSchedulerError::kNoError);
        const auto stretched = [d](double e) { return e <= kLanding + 1e-9 ? 0.0 : d; };
        const double hi =
            std::min(a.schedule().t_end, twin.schedule().t_end + stretched(twin.schedule().t_end)) -
            1e-9;
        const auto got = Moved(a.schedule(), t + 1e-9, hi, [](double) { return 0.0; });
        const auto want = Moved(twin.schedule(), t + 1e-9, hi, stretched);
        ASSERT_EQ(got.size(), want.size()) << "t = " << t;
        for (std::size_t i = 0; i < got.size(); ++i) {
          EXPECT_NEAR(got[i].t, want[i].t, 1e-9) << "t = " << t << ", " << i;
          EXPECT_EQ(got[i].mode, want[i].mode) << "t = " << t << ", " << i;
        }
        EXPECT_EQ(a.schedule().mode[0], twin.schedule().mode[0]) << "t = " << t;
        EXPECT_EQ(a.current_gait(), twin.current_gait()) << "t = " << t;
        for (std::size_t c = 0; c < 3; ++c) {
          double lo_a = 0.0;
          double lo_o = 0.0;
          bool cl_a = false;
          bool cl_o = false;
          const bool sw = a.SwingStart(c, t, lo_a, cl_a);
          ASSERT_EQ(sw, twin.SwingStart(c, twin.schedule().t0, lo_o, cl_o)) << t << ", " << c;
          if (sw) {
            EXPECT_NEAR(lo_a, lo_o + stretched(lo_o), 1e-9) << "t = " << t << ", " << c;
            EXPECT_EQ(cl_a, cl_o);
          }
        }
        // The gait phase follows: it never runs back and never faster than t.
        rtc::mpc::GaitPhaseInfo info;
        ASSERT_TRUE(a.PhaseInfo(info));
        if (!switching) {
          const double phase = rtc::mpc::GaitPhase(info, t);
          const double step = phase - phase_before + (phase < phase_before - 0.5 ? 1.0 : 0.0);
          if (phase_before >= 0.0) {
            EXPECT_GE(step, -1e-9) << "t = " << t;
            EXPECT_LE(step, kDt / 0.9 + 1e-9) << "t = " << t;
          }
          phase_before = phase;
        }
      }
      EXPECT_EQ(next, cases[n].size());
    }
  }
}

// Each touch-down is counted by itself: the next support is stretched anew.
TEST(GaitScheduler, EverySupportIsStretchedOnItsOwn) {
  GaitScheduler s;
  ASSERT_EQ(s.Init(Table({"walk"}, 0.63), kHorizon), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  double added = 0.0;
  std::vector<double> lengths;
  double down = -1.0;
  std::uint32_t before = s.schedule().mode[0];
  for (int k = 0; k < 500; ++k) {
    const double t = 0.003 + k * kDt;
    added += s.StretchSupport(t, 0.05);
    ASSERT_EQ(s.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    const std::uint32_t mode = s.schedule().mode[0];
    if (mode == 0b111U && before != 0b111U) {
      down = t;
    } else if (mode != 0b111U && before == 0b111U && down >= 0.0) {
      lengths.push_back(t - down);
    }
    before = mode;
  }
  ASSERT_GE(lengths.size(), 8U);
  for (std::size_t i = 0; i < lengths.size(); ++i) {
    EXPECT_NEAR(lengths[i], (i % 2 == 0 ? 0.24 : 0.38) + 0.05, kDt + 1e-9) << i;
  }
  EXPECT_NEAR(added / 0.05, std::round(added / 0.05), 1e-9);
}

// Nothing to stretch, or nothing asked: the windows stay the twin's, byte for
// byte. A stand's first support after the walk begins follows no touch-down,
// so the one stretched is the next. A reset forgets the stretch.
TEST(GaitScheduler, StretchSupportWithoutATouchDownOrATotalChangesNothing) {
  for (const auto& seq : {std::vector<std::string>{"stance"}, std::vector<std::string>{"wrap"},
                          std::vector<std::string>{"walk"}}) {
    const GaitTable table = Table(seq, 0.63);
    GaitScheduler a;
    GaitScheduler twin;
    for (GaitScheduler* s : {&a, &twin}) {
      ASSERT_EQ(s->Init(table, kHorizon), GaitSchedulerError::kNoError);
    }
    EXPECT_EQ(a.StretchSupport(0.0, 0.07), 0.0) << "nothing anchored";
    const bool walk = seq[0] == "walk";
    for (int k = 0; k < 200; ++k) {
      const double t = 0.003 + k * kDt;
      for (const double total :
           {0.0, -0.1, std::numeric_limits<double>::quiet_NaN(), walk ? 0.0 : 0.07}) {
        EXPECT_EQ(a.StretchSupport(t, total), 0.0);
      }
      for (GaitScheduler* s : {&a, &twin}) {
        ASSERT_EQ(s->Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
      }
      ASSERT_EQ(Content(a.schedule()), Content(twin.schedule())) << seq[0] << " t = " << t;
    }
  }
  GaitScheduler s;
  ASSERT_EQ(s.Init(Table({"stance", "walk"}, 0.63), kHorizon), GaitSchedulerError::kNoError);
  s.SetPolicyEnabled(false);
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  s.RequestGait(1);
  ASSERT_EQ(s.Advance(0.003, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  // The walk enters its support at 0.633 (0.24 s): lift-off, touch-down 0.15 s on.
  ASSERT_EQ(s.Advance(0.703, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  ASSERT_GE(s.schedule().n_events, 3U);
  const auto e = s.schedule().event_time;
  EXPECT_NEAR(s.StretchSupport(0.703, 0.07), 0.07, 1e-12);
  ASSERT_EQ(s.Advance(0.703, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  EXPECT_NEAR(s.schedule().event_time[0], e[0], 1e-9) << "the first lift-off";
  EXPECT_NEAR(s.schedule().event_time[1], e[1], 1e-9) << "its touch-down";
  EXPECT_NEAR(s.schedule().event_time[2], e[2] + 0.07, 1e-9);
  s.RequestReset();
  ASSERT_EQ(s.Advance(0.803, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  rtc::mpc::GaitPhaseInfo info;
  ASSERT_TRUE(s.PhaseInfo(info));
  EXPECT_EQ(info.pause, 0.0);
  EXPECT_EQ(info.anchor, 0.803);
}

// ── ShortenNextSwing ─────────────────────────────────────────────────────────
// The two-contact walk of kOriginalYaml from its anchor t0: b swings
// t0 … + 0.6, a + 0.7 … + 1.3, full supports of 0.1 between, period 1.4.

GaitTable TwoContactTable() {
  const std::vector<std::string> ab = {"contact_a", "contact_b"};
  GaitTable t;
  EXPECT_EQ(rtc::mpc::LoadGaitTable(YAML::Load(kOriginalYaml), ab, t), GaitTableError::kNoError);
  return t;
}

// The walk (gait 2) running from t = 0 on a fresh scheduler.
void StartWalking(GaitScheduler& s, const GaitTable& table) {
  ASSERT_EQ(s.Init(table, kHorizon), GaitSchedulerError::kNoError);
  s.SetPolicyEnabled(false);
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  s.RequestGait(2);
  // stance has one mode: the switch is the lead after the request.
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(table.switch_lead, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.current_gait(), 2U);
}

// The lift-off of `contact`'s swing under way at x, from an edge list.
bool OracleLiftOff(const std::vector<Edge>& starts, std::uint32_t contact, double x, double& lo) {
  const std::uint32_t bit = 1U << contact;
  if ((OracleMode(starts, x) & bit) != 0) {
    return false;
  }
  for (std::size_t i = 1; i < starts.size() && starts[i].t <= x; ++i) {
    if ((starts[i].mode & bit) == 0 && (starts[i - 1].mode & bit) != 0) {
      lo = starts[i].t;
    }
  }
  return true;
}

// A swing that has not started lands `cut` earlier, with everything after it;
// its lift-off and every earlier event stay, and no support changes length.
// Alone, with a stretched support asked before it, and with one asked while
// the shortened swing is under way. The oracle is the explicit event list
// with the two moves applied by hand.
TEST(GaitScheduler, AShortenedSwingLandsEarlierAndTakesEveryLaterEventWithIt) {
  const GaitTable table = TwoContactTable();
  const double t0 = table.switch_lead - 0.6;  // the walk's anchor (it enters at 0.6)
  constexpr double kCut = 0.2;
  constexpr double kStretch = 0.1;
  enum class Stretch { kNone, kBefore, kDuring };
  for (const Stretch stretch : {Stretch::kNone, Stretch::kBefore, Stretch::kDuring}) {
    SCOPED_TRACE(::testing::Message() << "stretch " << static_cast<int>(stretch));
    GaitScheduler s;
    StartWalking(s, table);
    std::vector<Edge> oracle = PhaseStarts(table.gaits[2], t0, t0 + 20.0);
    const auto move_from = [&oracle](double from, double by) {
      for (Edge& e : oracle) {
        if (e.t >= from - 1e-9) {
          e.t += by;
        }
      }
    };
    bool cut_done = false;
    bool stretch_done = false;
    double phase_before = -1.0;
    double jump = 0.0;
    for (int k = 0; k <= 400; ++k) {
      // b swings t0 + 1.4 … 2.0; a, the contact that lifts next, t0 + 2.1 … 2.7.
      const double t = t0 + 1.403 + k * kDt;
      if (stretch == Stretch::kBefore && !stretch_done) {
        ASSERT_NEAR(s.StretchSupport(t, kStretch), kStretch, 1e-12);
        move_from(t0 + 2.0 + 1e-6, kStretch);  // after b's touch-down
        stretch_done = true;
      }
      if (!cut_done) {
        GaitScheduler::NextSwing next;
        ASSERT_TRUE(s.FindNextSwing(t, next));
        const double shift = stretch_done ? kStretch : 0.0;
        EXPECT_EQ(next.contact, 0U);
        EXPECT_FALSE(next.full_support);
        EXPECT_NEAR(next.lift_off, t0 + 2.1 + shift, 1e-9);
        EXPECT_NEAR(next.touch_down, t0 + 2.7 + shift, 1e-9);
        ASSERT_NEAR(s.ShortenNextSwing(t, kCut, 0.1, 0.3), kCut, 1e-12);
        move_from(t0 + 2.7 + shift, -kCut);
        EXPECT_NEAR(s.pending_cut(), kCut, 1e-12);
        EXPECT_EQ(s.ShortenNextSwing(t, kCut, 0.1, 0.3), 0.0) << "one swing at a time";
        cut_done = true;
      }
      if (stretch == Stretch::kDuring && !stretch_done && t > t0 + 2.2) {
        ASSERT_NEAR(s.StretchSupport(t, kStretch), kStretch, 1e-12);
        move_from(t0 + 2.5 + 1e-6, kStretch);  // after a's shortened touch-down
        stretch_done = true;
      }
      ASSERT_EQ(s.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
      ExpectWindow(s.schedule(), OracleWindow(oracle, t, s.schedule().t_end));
      for (std::uint32_t c = 0; c < 2; ++c) {
        double lo = 0.0;
        double want = 0.0;
        bool clamped = false;
        const bool swinging = OracleLiftOff(oracle, c, t, want);
        ASSERT_EQ(s.SwingStart(c, t, lo, clamped), swinging) << "t = " << t << ", " << c;
        if (swinging) {
          EXPECT_NEAR(lo, want, 1e-9) << "t = " << t << ", " << c;
          EXPECT_FALSE(clamped);
        }
      }
      // The gait phase never runs back, and jumps ahead once by the cut.
      rtc::mpc::GaitPhaseInfo info;
      ASSERT_TRUE(s.PhaseInfo(info));
      const double phase = rtc::mpc::GaitPhase(info, t);
      if (phase_before >= 0.0) {
        const double step = phase - phase_before + (phase < phase_before - 0.5 ? 1.0 : 0.0);
        EXPECT_GE(step, -1e-9) << "t = " << t;
        if (step > kDt / 1.4 + 1e-9) {
          EXPECT_EQ(jump, 0.0) << "a second jump at t = " << t;
          jump = step;
        }
      }
      phase_before = phase;
    }
    EXPECT_NEAR(jump, kCut / 1.4, kDt / 1.4 + 1e-9);
    EXPECT_EQ(s.pending_cut(), 0.0) << "the touch-down is behind";
    EXPECT_NEAR(s.ShortenNextSwing(t0 + 5.5, kCut, 0.0, 0.3), kCut, 1e-12) << "the next one";
  }
}

TEST(GaitScheduler, ShortenNextSwingKeepsTheSwingLongEnoughAndRefusesNextToAnAcceptedTwin) {
  const GaitTable table = TwoContactTable();
  const double t0 = table.switch_lead - 0.6;  // the walk's anchor (it enters at 0.6)
  const double t = t0 + 1.403;                // a lifts 0.697 from here, for 0.6

  struct Ask {
    double cut, lead, min_swing, taken;
  };

  for (const Ask& a :
       {Ask{0.2, 0.1, 0.3, 0.2},   // the twin
        Ask{0.5, 0.1, 0.3, 0.3},   // as much as leaves min_swing
        Ask{0.2, 0.1, 0.6, 0.0},   // nothing to take
        Ask{0.2, 0.69, 0.3, 0.2},  // just in time
        Ask{0.2, 0.70, 0.3, 0.0},  // too close to the lift-off
        Ask{0.0, 0.1, 0.3, 0.0}, Ask{std::numeric_limits<double>::quiet_NaN(), 0.1, 0.3, 0.0}}) {
    GaitScheduler s;
    StartWalking(s, table);
    ASSERT_EQ(s.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    const ContactSchedule before = s.schedule();
    EXPECT_NEAR(s.ShortenNextSwing(t, a.cut, a.lead, a.min_swing), a.taken, 1e-12)
        << a.cut << ", " << a.lead << ", " << a.min_swing;
    ASSERT_EQ(s.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    EXPECT_EQ(std::memcmp(&before, &s.schedule(), sizeof(ContactSchedule)) == 0, a.taken == 0.0);
  }
  {
    GaitScheduler s;  // before the last Advance, and nothing anchored
    EXPECT_EQ(s.ShortenNextSwing(t, 0.2, 0.1, 0.3), 0.0);
    StartWalking(s, table);
    ASSERT_EQ(s.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    EXPECT_EQ(s.ShortenNextSwing(t - 0.01, 0.2, 0.1, 0.3), 0.0);
  }
  {
    GaitScheduler s;  // a pending switch: its time is set on the tiling as it is
    StartWalking(s, table);
    s.RequestGait(1);
    ASSERT_EQ(s.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    ASSERT_TRUE(s.switch_pending());
    GaitScheduler::NextSwing next;
    EXPECT_FALSE(s.FindNextSwing(t, next));
    EXPECT_EQ(s.ShortenNextSwing(t, 0.2, 0.1, 0.3), 0.0);
  }
  {
    GaitScheduler s;  // one mode: no swing
    ASSERT_EQ(s.Init(table, kHorizon), GaitSchedulerError::kNoError);
    s.SetPolicyEnabled(false);
    ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    GaitScheduler::NextSwing next;
    EXPECT_FALSE(s.FindNextSwing(0.0, next));
    EXPECT_EQ(s.ShortenNextSwing(0.0, 0.2, 0.0, 0.3), 0.0);
  }
}

// A swing over more than one phase of the table (a flight inside it) is left
// alone: its touch-down cannot come earlier without passing the event in it.
TEST(GaitScheduler, ShortenNextSwingLeavesASwingOverSeveralPhasesAlone) {
  const std::vector<std::string> ab = {"contact_a", "contact_b"};
  YAML::Node cfg = YAML::Load(kOriginalYaml);
  // b is off 0.2 … 0.9 and a 0.7 … 1.4, with a flight 0.7 … 0.9 in both.
  cfg["gaits"]["walk"]["modes"] =
      YAML::Load("[[contact_a, contact_b], [contact_a], [], [contact_b]]");
  cfg["gaits"]["walk"]["switching_times"] = YAML::Load("[0.0, 0.2, 0.7, 0.9, 1.4]");
  GaitTable table;
  ASSERT_EQ(rtc::mpc::LoadGaitTable(cfg, ab, table), GaitTableError::kNoError);
  GaitScheduler s;
  StartWalking(s, table);
  int found = 0;
  for (int i = 0; i < 40; ++i) {
    const double t = table.switch_lead + 0.07 * i;
    ASSERT_EQ(s.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    const ContactSchedule before = s.schedule();
    GaitScheduler::NextSwing next;
    if (!s.FindNextSwing(t, next)) {
      continue;
    }
    ++found;
    EXPECT_GT(next.touch_down - next.lift_off, 0.69);
    EXPECT_EQ(s.ShortenNextSwing(t, 0.2, 0.0, 0.3), 0.0) << t;
    EXPECT_EQ(s.pending_cut(), 0.0);
    ASSERT_EQ(s.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    EXPECT_EQ(std::memcmp(&before, &s.schedule(), sizeof(ContactSchedule)), 0) << t;
  }
  EXPECT_GT(found, 30);
}

// A switch asked after the cut is set on the shortened tiling; a reset or a
// completed switch drops a cut still ahead.
TEST(GaitScheduler, ASwitchFollowsTheShortenedTilingAndAResetDropsTheCut) {
  const GaitTable table = TwoContactTable();
  const double t0 = table.switch_lead - 0.6;  // the walk's anchor (it enters at 0.6)
  const double t = t0 + 1.403;
  {
    GaitScheduler s;
    StartWalking(s, table);
    ASSERT_NEAR(s.ShortenNextSwing(t, 0.2, 0.1, 0.3), 0.2, 1e-12);
    s.RequestGait(1);
    // Earliest t + 1.0 = t0 + 2.403: the first touch-down after it is a's, at
    // t0 + 2.7 − 0.2.
    ASSERT_EQ(s.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    ASSERT_TRUE(s.switch_pending());
    EXPECT_NEAR(s.switch_time(), t0 + 2.5, 1e-9);
    ASSERT_EQ(s.Advance(t0 + 2.6, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    EXPECT_EQ(s.current_gait(), 1U);
    EXPECT_EQ(s.pending_cut(), 0.0);
    EXPECT_EQ(s.schedule().mode[0], 0b11U);
  }
  {
    GaitScheduler s;
    GaitScheduler fresh;
    StartWalking(s, table);
    ASSERT_NEAR(s.ShortenNextSwing(t, 0.2, 0.1, 0.3), 0.2, 1e-12);
    s.RequestReset();
    ASSERT_EQ(s.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    EXPECT_EQ(s.pending_cut(), 0.0);
    ASSERT_EQ(fresh.Init(table, kHorizon), GaitSchedulerError::kNoError);
    fresh.SetPolicyEnabled(false);
    ASSERT_EQ(fresh.Advance(t, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    EXPECT_EQ(s.schedule().n_events, fresh.schedule().n_events);
    EXPECT_EQ(s.schedule().mode[0], fresh.schedule().mode[0]);
  }
}

// A step put into standing (RequestStep): bit 1 of [A, B, C] lifts at 0.3 and
// lands at 0.7 of a scheduler standing since 0.
TEST(GaitScheduler, AStepPutsOneSwingIntoStandingAndNothingElse) {
  GaitScheduler s;
  ASSERT_EQ(s.Init(Table({"stance", "walk"}, 0.63), kHorizon), GaitSchedulerError::kNoError);
  s.SetPolicyEnabled(false);
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  const ContactSchedule standing = s.schedule();
  ASSERT_EQ(standing.n_events, 0U);
  EXPECT_FALSE(s.step_pending());

  ASSERT_TRUE(s.RequestStep(0.1, 1, 0.2, 0.4));
  EXPECT_TRUE(s.step_pending());
  GaitScheduler::StepInfo info;
  ASSERT_TRUE(s.PendingStep(info));
  EXPECT_EQ(info.contact, 1U);
  EXPECT_DOUBLE_EQ(info.lift_off, 0.1 + 0.2);
  EXPECT_DOUBLE_EQ(info.touch_down, 0.1 + 0.2 + 0.4);

  ASSERT_EQ(s.Advance(0.1, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  {
    const ContactSchedule& w = s.schedule();
    EXPECT_EQ(w.epoch, standing.epoch + 1);
    ASSERT_EQ(w.n_events, 2U);
    EXPECT_EQ(w.mode[0], 0b111U);
    EXPECT_DOUBLE_EQ(w.event_time[0], info.lift_off);
    EXPECT_EQ(w.mode[1], 0b101U);
    EXPECT_DOUBLE_EQ(w.event_time[1], info.touch_down);
    EXPECT_EQ(w.mode[2], 0b111U);
    double lo = 0.0;
    bool clamped = true;
    EXPECT_FALSE(s.SwingStart(1, 0.1, lo, clamped)) << "not lifted yet";
  }
  // In the swing: the window starts with the contact off, and the lift-off
  // it no longer shows is the one SwingStart gives.
  ASSERT_EQ(s.Advance(0.5, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  {
    const ContactSchedule& w = s.schedule();
    ASSERT_EQ(w.n_events, 1U);
    EXPECT_EQ(w.mode[0], 0b101U);
    EXPECT_DOUBLE_EQ(w.event_time[0], info.touch_down);
    EXPECT_EQ(w.mode[1], 0b111U);
    double lo = 0.0;
    bool clamped = true;
    ASSERT_TRUE(s.SwingStart(1, 0.5, lo, clamped));
    EXPECT_DOUBLE_EQ(lo, info.lift_off);
    EXPECT_FALSE(clamped);
    EXPECT_FALSE(s.SwingStart(0, 0.5, lo, clamped)) << "the other contacts stand";
  }
  // At the touch-down the step is over and the window is standing's again.
  ASSERT_EQ(s.Advance(info.touch_down, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  EXPECT_FALSE(s.step_pending());
  EXPECT_FALSE(s.PendingStep(info));
  EXPECT_EQ(s.schedule().n_events, 0U);
  EXPECT_EQ(s.schedule().mode[0], 0b111U);
  EXPECT_EQ(s.schedule().epoch, standing.epoch + 1);
}

TEST(GaitScheduler, RequestStepRefusesNextToAnAcceptedTwin) {
  const auto standing = [](GaitScheduler& s) {
    ASSERT_EQ(s.Init(Table({"stance", "walk"}, 0.63), kHorizon), GaitSchedulerError::kNoError);
    s.SetPolicyEnabled(false);
    ASSERT_EQ(s.Advance(1.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  };
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  {
    GaitScheduler s;
    ASSERT_EQ(s.Init(Table({"stance", "walk"}, 0.63), kHorizon), GaitSchedulerError::kNoError);
    EXPECT_FALSE(s.RequestStep(1.0, 1, 0.2, 0.4)) << "nothing anchored";
  }

  struct Bad {
    double t, lead, swing;
    std::uint32_t contact;
  };

  for (const Bad& b : {Bad{nan, 0.2, 0.4, 1}, Bad{1.0, nan, 0.4, 1}, Bad{1.0, 0.2, inf, 1},
                       Bad{1.0, -0.01, 0.4, 1}, Bad{1.0, 0.2, 0.0, 1}, Bad{0.9, 0.2, 0.4, 1},
                       Bad{1.0, 0.2, 0.4, 3}}) {
    GaitScheduler s;
    standing(s);
    const ContactSchedule before = s.schedule();
    EXPECT_FALSE(s.RequestStep(b.t, b.contact, b.lead, b.swing));
    EXPECT_FALSE(s.step_pending());
    ASSERT_EQ(s.Advance(1.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    EXPECT_EQ(s.schedule().schedule_id, before.schedule_id);
  }
  {
    GaitScheduler s;  // the twin: a zero lead lifts at once
    standing(s);
    EXPECT_TRUE(s.RequestStep(1.0, 1, 0.0, 0.4));
    ASSERT_EQ(s.Advance(1.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    EXPECT_EQ(s.schedule().mode[0], 0b101U);
    EXPECT_FALSE(s.RequestStep(1.0, 0, 0.2, 0.4)) << "a step is under way";
  }
  {
    GaitScheduler s;  // a switch is pending
    standing(s);
    s.RequestGait(1);
    ASSERT_EQ(s.Advance(1.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    ASSERT_TRUE(s.switch_pending());
    EXPECT_FALSE(s.RequestStep(1.0, 1, 0.2, 0.4));
  }
  {
    GaitScheduler s;  // a gait request waits for the next Advance
    standing(s);
    s.RequestGait(1);
    EXPECT_FALSE(s.RequestStep(1.0, 1, 0.2, 0.4));
  }
  {
    GaitScheduler s;  // the running gait has a stride
    standing(s);
    s.RequestGait(1);
    ASSERT_EQ(s.Advance(1.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    ASSERT_EQ(s.Advance(3.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    ASSERT_EQ(s.current_gait(), 1U);
    EXPECT_FALSE(s.RequestStep(3.0, 1, 0.2, 0.4));
  }
  {
    GaitScheduler s;  // the contact is not in the standing mode, or is all of it
    ASSERT_EQ(s.Init(Table({"hop_a"}, 0.0), kHorizon), GaitSchedulerError::kNoError);
    ASSERT_EQ(s.Advance(1.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    EXPECT_FALSE(s.RequestStep(1.0, 1, 0.2, 0.4));
    EXPECT_FALSE(s.RequestStep(1.0, 0, 0.2, 0.4));
  }
}

TEST(GaitScheduler, AStepHoldsTheGaitCommitUntilItsTouchDown) {
  GaitScheduler s;
  const GaitTable table = Table({"stance", "walk"}, 0.0);
  ASSERT_EQ(s.Init(table, kHorizon), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  ASSERT_TRUE(s.RequestStep(0.0, 1, 0.1, 0.4));
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  const std::uint64_t epoch = s.schedule().epoch;
  // Neither a request nor the policy (a command far over the threshold, the
  // dwell long over) commits while the step is under way.
  ASSERT_EQ(s.Advance(0.3, Cmd(1.0), Meas(1.0)), GaitSchedulerError::kNoError);
  EXPECT_FALSE(s.switch_pending());
  EXPECT_EQ(s.current_gait(), 0U);
  s.RequestGait(1);
  ASSERT_EQ(s.Advance(0.4, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  EXPECT_FALSE(s.switch_pending());
  EXPECT_EQ(s.current_gait(), 0U);
  EXPECT_EQ(s.schedule().epoch, epoch);
  ASSERT_EQ(s.schedule().n_events, 1U);
  EXPECT_DOUBLE_EQ(s.schedule().event_time[0], 0.5);
  // The first Advance at the touch-down takes the latched request (zero lead,
  // one mode: it switches at once).
  ASSERT_EQ(s.Advance(0.5, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  EXPECT_FALSE(s.step_pending());
  EXPECT_EQ(s.current_gait(), 1U);
  EXPECT_EQ(s.schedule().epoch, epoch + 1);
}

TEST(GaitScheduler, AResetDropsTheStepAndShiftClockMovesWhatIsStillToCome) {
  {
    GaitScheduler s;
    ASSERT_EQ(s.Init(Table({"stance", "walk"}, 0.63), kHorizon), GaitSchedulerError::kNoError);
    ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    ASSERT_TRUE(s.RequestStep(0.0, 1, 0.1, 0.4));
    ASSERT_EQ(s.Advance(0.2, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    ASSERT_EQ(s.schedule().mode[0], 0b101U);
    s.RequestReset();
    ASSERT_EQ(s.Advance(0.2, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    EXPECT_FALSE(s.step_pending());
    EXPECT_EQ(s.schedule().n_events, 0U);
    EXPECT_EQ(s.schedule().mode[0], 0b111U);
  }
  {
    GaitScheduler s;  // before the lift-off: both move
    ASSERT_EQ(s.Init(Table({"stance", "walk"}, 0.63), kHorizon), GaitSchedulerError::kNoError);
    ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    ASSERT_TRUE(s.RequestStep(0.0, 1, 0.1, 0.4));
    ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    s.ShiftClock(0.05);
    GaitScheduler::StepInfo info;
    ASSERT_TRUE(s.PendingStep(info));
    EXPECT_DOUBLE_EQ(info.lift_off, 0.1 + 0.05);
    EXPECT_DOUBLE_EQ(info.touch_down, 0.1 + 0.4 + 0.05);
  }
  {
    GaitScheduler s;  // in the swing: the touch-down alone
    ASSERT_EQ(s.Init(Table({"stance", "walk"}, 0.63), kHorizon), GaitSchedulerError::kNoError);
    ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    ASSERT_TRUE(s.RequestStep(0.0, 1, 0.1, 0.4));
    ASSERT_EQ(s.Advance(0.3, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    s.ShiftClock(0.05);
    GaitScheduler::StepInfo info;
    ASSERT_TRUE(s.PendingStep(info));
    EXPECT_DOUBLE_EQ(info.lift_off, 0.1);
    EXPECT_DOUBLE_EQ(info.touch_down, 0.1 + 0.4 + 0.05);
    ASSERT_EQ(s.Advance(0.52, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    EXPECT_TRUE(s.step_pending()) << "the touch-down came later";
    EXPECT_EQ(s.StretchSupport(0.52, 0.1), 0.0) << "nothing is stretched under a step";
    ASSERT_EQ(s.Advance(0.55, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    EXPECT_FALSE(s.step_pending());
  }
}

TEST(GaitScheduler, AResetReanchorsTheFirstGait) {
  GaitScheduler s;
  ASSERT_EQ(s.Init(Table({"stance", "walk"}, 0.63), kHorizon), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  s.RequestGait(1);
  ASSERT_EQ(s.Advance(2.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(4.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.current_gait(), 1U);
  const ContactSchedule before = s.schedule();
  s.RequestReset();
  ASSERT_EQ(s.Advance(4.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  EXPECT_EQ(s.current_gait(), 0U);
  EXPECT_FALSE(s.switch_pending());
  EXPECT_EQ(s.schedule().epoch, before.epoch + 1);
  EXPECT_EQ(s.schedule().schedule_id, before.schedule_id + 1);
}

TEST(GaitScheduler, RefusesBadTimesAndLeavesTheScheduleAlone) {
  GaitScheduler s;
  EXPECT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNotInitialised);
  ASSERT_EQ(s.Init(Table({"walk"}, 0.63), kHorizon), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(1.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  const ContactSchedule before = s.schedule();
  EXPECT_EQ(s.Advance(0.99, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kTimeWentBack);
  EXPECT_EQ(s.Advance(std::numeric_limits<double>::quiet_NaN(), Cmd(0.0), Meas(0.0)),
            GaitSchedulerError::kNonFiniteTime);
  EXPECT_EQ(std::memcmp(&before, &s.schedule(), sizeof(ContactSchedule)), 0);
  ASSERT_EQ(s.Advance(1.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
}

// ── Transition policy ────────────────────────────────────────────────────────

TEST(GaitScheduler, ThePolicyFollowsTheScenarioTable) {
  // [stance, walk, wrap]: faster_above 0.1 / 0.5 / 0.9, slower_below 0 / 0.05 / 0.45,
  // tolerance 10 / 0.05 / 0.05 (same on both axes); dwell 0.2. Stance gets a
  // slower_below of 0.05 so that "slower" is true at the bottom and the clamp is what holds it.
  GaitTable table = Table({"stance", "walk", "wrap"}, 0.63);
  table.gaits[0].slower_below = {0.05, 0.05};
  GaitScheduler s;
  ASSERT_EQ(s.Init(table, kHorizon), GaitSchedulerError::kNoError);
  const GaitTable& tb = s.table();
  const double s1 = tb.gaits[1].slower_below[0] + tb.gaits[1].measured_tolerance[0];

  struct Step {
    const char* what;
    double t;
    FilteredCommand c;
    PlanarVelocity m;
    std::uint32_t expected;
  };

  const double dwell_edge = 0.5 + tb.min_dwell;  // the commit below lands at 0.5
  const std::vector<Step> steps = {
      {"start", 0.0, Cmd(0.0), Meas(0.0), 0},
      {"A1 stance band: |c| = faster_above is not above", 0.25, Cmd(0.1), Meas(0.0), 0},
      {"A1 up from stance by command (tolerance 10)", 0.5, Cmd(0.11), Meas(0.0), 1},
      {"D dwell: just before last + min_dwell", std::nextafter(dwell_edge, 0.0), Cmd(0.6),
       Meas(0.46), 1},
      {"D dwell: at last + min_dwell", dwell_edge, Cmd(0.6), Meas(0.46), 2},
      {"E top clamp", 1.0, Cmd(2.0, 1.2, 1.0), Meas(2.0, 1.2, 1.0), 2},
      {"down from wrap", 1.25, Cmd(0.3), Meas(0.3), 1},
      {"A1 walk band", 1.5, Cmd(0.3), Meas(0.3), 1},
      {"A2 measured below faster_above − tol", 1.75, Cmd(0.6), Meas(0.44), 1},
      {"A2 any measured axis", 2.0, Cmd(0.6), Meas(0.44, 0.0, 0.46), 2},
      {"down to walk", 2.25, Cmd(0.0), Meas(0.0), 1},
      {"B measured yaw rate holds walk", 2.5, Cmd(0.0), Meas(0.0, 0.0, 0.2), 1},
      {"C measured == slower_below + tol is not below", 2.75, Cmd(0.0), Meas(s1), 1},
      {"C just below", 3.0, Cmd(0.0), Meas(std::nextafter(s1, 0.0)), 0},
      {"E bottom clamp", 3.25, Cmd(0.0), Meas(0.0), 0},
      {"invalid command reads as zero", 3.5,
       [] {
         FilteredCommand c = Cmd(1.0);
         c.valid = false;
         return c;
       }(),
       Meas(1.0), 0},
  };
  for (const Step& st : steps) {
    SCOPED_TRACE(st.what);
    ASSERT_EQ(s.Advance(st.t, st.c, st.m), GaitSchedulerError::kNoError);
    EXPECT_EQ(s.target_gait(), st.expected);
  }
}

TEST(GaitScheduler, ARandomRunStaysInRangeAndKeepsTheDwell) {
  GaitScheduler s;
  ASSERT_EQ(s.Init(Table({"stance", "walk", "wrap"}, 0.63), kHorizon),
            GaitSchedulerError::kNoError);
  std::mt19937_64 rng(3);
  std::uniform_real_distribution<double> v(-2.0, 2.0);
  std::uint32_t last = 0;
  double last_change = 0.0;
  int changes = 0;
  for (int k = 0; k < 100000; ++k) {
    const double t = k * kDt;
    const double a = v(rng);
    ASSERT_EQ(s.Advance(t, Cmd(a, 0.1 * v(rng), 0.1 * v(rng)), Meas(a + 0.1 * v(rng))),
              GaitSchedulerError::kNoError);
    const std::uint32_t g = s.target_gait();
    ASSERT_LT(g, 3U);
    if (g != last) {
      if (changes > 0) {
        ASSERT_GE(t - last_change, 0.2 - 1e-9) << "t = " << t;
      }
      ++changes;
      last = g;
      last_change = t;
    }
  }
  EXPECT_GT(changes, 100);
}

// ── Helpers ──────────────────────────────────────────────────────────────────

TEST(ContactSchedule, SwingIntervalsAlternateWithTheTableLengths) {
  struct Expect {
    const char* gait;
    std::array<double, 3> swing;  // per contact, 0 = never lifts
  };

  for (const Expect& e : {Expect{"walk", {0.15, 0.13, 0.15}}, Expect{"hop", {0.25, 0.25, 0.5}},
                          Expect{"stance", {0.0, 0.0, 0.0}}}) {
    SCOPED_TRACE(e.gait);
    GaitScheduler s;
    ASSERT_EQ(s.Init(Table({e.gait}, 0.63), kHorizon), GaitSchedulerError::kNoError);
    ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    ASSERT_EQ(s.Advance(5.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
    const ContactSchedule& w = s.schedule();
    for (std::size_t c = 0; c < 3; ++c) {
      std::array<rtc::mpc::SwingInterval, 16> out{};
      const std::size_t n = rtc::mpc::SwingIntervals(w, c, out);
      if (e.swing[c] == 0.0) {
        EXPECT_EQ(n, 0U) << "contact " << c;
        continue;
      }
      if (e.swing[c] == 0.5) {  // hop's contact C never touches: one open stretch
        ASSERT_EQ(n, 1U);
        EXPECT_TRUE(out[0].open_start && out[0].open_end);
        continue;
      }
      ASSERT_GE(n, 1U) << "contact " << c;
      double prev_touch = -1.0;
      for (std::size_t i = 0; i < n; ++i) {
        const auto& sw = out[i];
        ASSERT_LT(sw.lift_off, sw.touch_down);
        ASSERT_GT(sw.lift_off, prev_touch - 1e-15);
        prev_touch = sw.touch_down;
        if (!sw.open_start && !sw.open_end) {
          EXPECT_NEAR(sw.touch_down - sw.lift_off, e.swing[c], 1e-12) << "contact " << c;
          EXPECT_EQ(rtc::mpc::ModeAt(w, sw.lift_off) & (1U << c), 0U);
          EXPECT_NE(rtc::mpc::ModeAt(w, sw.touch_down) & (1U << c), 0U);
        }
      }
    }
    std::array<rtc::mpc::SwingInterval, 2> tiny{};
    EXPECT_EQ(rtc::mpc::SwingIntervals(w, 3, tiny), 0U);  // out of range
  }
}

TEST(ContactSchedule, NextEventAndSampleNodesFollowModeAt) {
  GaitScheduler s;
  ASSERT_EQ(s.Init(Table({"walk"}, 0.63), kHorizon), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(0.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  const ContactSchedule& w = s.schedule();
  double te = 0.0;
  std::uint32_t after = 0;
  ASSERT_TRUE(rtc::mpc::NextEvent(w, 0.0, te, after));
  EXPECT_NEAR(te, 0.13, 1e-12);
  EXPECT_EQ(after, 0b111U);
  ASSERT_TRUE(rtc::mpc::NextEvent(w, te, te, after));  // strictly after
  EXPECT_NEAR(te, 0.37, 1e-12);
  double untouched = -1.0;
  EXPECT_FALSE(rtc::mpc::NextEvent(w, w.t_end, untouched, after));
  EXPECT_EQ(untouched, -1.0);

  std::array<std::uint32_t, 21> nodes{};
  ASSERT_TRUE(rtc::mpc::SampleNodes(w, 0.0, 0.05, 20, nodes));
  for (std::size_t k = 0; k <= 20; ++k) {
    EXPECT_EQ(nodes[k], rtc::mpc::ModeAt(w, 0.05 * static_cast<double>(k)));
  }
  std::array<std::uint32_t, 21> keep{};
  keep.fill(7);
  EXPECT_FALSE(rtc::mpc::SampleNodes(w, 0.0, 0.1, 20, keep));     // 2.0 s > t_end
  EXPECT_FALSE(rtc::mpc::SampleNodes(w, -0.01, 0.05, 20, keep));  // before t0
  EXPECT_FALSE(rtc::mpc::SampleNodes(w, 0.0, 0.0, 20, keep));
  EXPECT_FALSE(rtc::mpc::SampleNodes(w, 0.0, 0.05, 21, keep));  // out too short
  EXPECT_EQ(keep[3], 7U);
}

// An event a few ulp after a node is on that node (kEventSnap): the gait's
// events and the grid's nodes are computed apart and round to either side.
// Past the snap the event belongs to the next node, as before.
TEST(ContactSchedule, AnEventWithinTheSnapAfterANodeIsOnThatNode) {
  const rtc::mpc::NodeGrid grid{1234.5678, 0.035};
  const double node = grid.Time(13);
  const auto window = [&](double event) {
    ContactSchedule w{};
    w.t0 = grid.Time(0);
    w.t_end = grid.Time(40);
    w.n_contacts = 2;
    w.n_events = 1;
    w.event_time[0] = event;
    w.mode[0] = 0b01U;
    w.mode[1] = 0b11U;
    return w;
  };
  const double inf = std::numeric_limits<double>::infinity();
  std::array<std::uint32_t, 21> modes{};
  for (const double event : {std::nextafter(node, -inf), node, std::nextafter(node, inf),
                             node + 1e-12, node + 0.9 * rtc::mpc::kEventSnap}) {
    ASSERT_TRUE(rtc::mpc::SampleGridNodes(window(event), grid, 0, 20, modes));
    EXPECT_EQ(modes[12], 0b01U) << event - node;
    EXPECT_EQ(modes[13], 0b11U) << event - node;
  }
  ASSERT_TRUE(
      rtc::mpc::SampleGridNodes(window(node + 2.0 * rtc::mpc::kEventSnap), grid, 0, 20, modes));
  EXPECT_EQ(modes[13], 0b01U) << "beyond the snap: the next node's event";
  EXPECT_EQ(modes[14], 0b11U);
  // SampleNodes reads the same way.
  ASSERT_TRUE(
      rtc::mpc::SampleNodes(window(std::nextafter(node, inf)), grid.Time(0), 0.035, 20, modes));
  EXPECT_EQ(modes[13], 0b11U);
}

TEST(GaitTable, EventsOnNodeGridChecksEveryPhaseStartAndTheLead) {
  const std::vector<std::string> contacts = {"left_foot", "right_foot"};
  rtc::mpc::GaitTable shipped;
  ASSERT_EQ(rtc::mpc::LoadGaitTable(YAML::Load(rtc::mpc::test_utils::kShippedGaitYaml), contacts,
                                    shipped),
            GaitTableError::kNoError);
  EXPECT_TRUE(rtc::mpc::EventsOnNodeGrid(shipped, 0.035));
  EXPECT_TRUE(rtc::mpc::EventsOnNodeGrid(shipped, 0.0175));  // a finer grid holds them too
  EXPECT_FALSE(rtc::mpc::EventsOnNodeGrid(shipped, 0.05));
  EXPECT_FALSE(rtc::mpc::EventsOnNodeGrid(shipped, 0.0));
  EXPECT_FALSE(rtc::mpc::EventsOnNodeGrid(shipped, std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(rtc::mpc::EventsOnNodeGrid(rtc::mpc::GaitTable{}, 0.035));

  rtc::mpc::GaitTable t = shipped;
  t.switch_lead = 1.0;  // 28.57 nodes
  EXPECT_FALSE(rtc::mpc::EventsOnNodeGrid(t, 0.035));
  t = shipped;
  t.gaits[2].switching_time[1] = 0.45;  // one phase start off the grid
  EXPECT_FALSE(rtc::mpc::EventsOnNodeGrid(t, 0.035));
  t = shipped;
  t.gaits[0].switching_time[1] = 0.5;  // a single-mode gait's period counts too
  t.gaits[0].period = 0.5;
  EXPECT_FALSE(rtc::mpc::EventsOnNodeGrid(t, 0.035));
}

TEST(ContactSchedule, ToContactPlanMapsBitsToTheModelContactFrames) {
  if (!std::filesystem::exists(rtc::mpc::test_utils::kPandaUrdf)) {
    GTEST_SKIP() << "Panda URDF not installed";
  }
  pinocchio::Model model;
  pinocchio::urdf::buildModel(rtc::mpc::test_utils::kPandaUrdf, model);
  rtc::mpc::RobotModelHandler handler;
  ASSERT_EQ(handler.Init(model, YAML::Load(rtc::mpc::test_utils::kPandaTwoFingerYaml)),
            rtc::mpc::RobotModelInitError::kNoError);
  const std::vector<std::string> two = {"contact_a", "contact_b"};
  GaitTable t;
  YAML::Node n = TableYaml({"hop"}, 0.2);
  ASSERT_EQ(rtc::mpc::LoadGaitTable(n, two, t), GaitTableError::kNoError);
  GaitScheduler s;
  ASSERT_EQ(s.Init(t, 0.6), GaitSchedulerError::kNoError);
  ASSERT_EQ(s.Advance(1.0, Cmd(0.0), Meas(0.0)), GaitSchedulerError::kNoError);
  rtc::mpc::ContactPlan plan;
  ASSERT_EQ(rtc::mpc::ToContactPlan(s.schedule(), handler, plan),
            rtc::mpc::ContactPlanError::kNoError);
  const ContactSchedule& w = s.schedule();
  ASSERT_EQ(plan.frames.size(), 2U);
  ASSERT_EQ(plan.phases.size(), w.n_events + 1);
  EXPECT_EQ(plan.phases.front().t_start, 0.0);
  EXPECT_NEAR(plan.phases.back().t_end, w.t_end - w.t0, 1e-12);
  for (std::size_t i = 0; i < plan.phases.size(); ++i) {
    ASSERT_EQ(plan.phases[i].active_frame_ids.size(), 1U);  // hop: one foot at a time
    const int expected = plan.frames[w.mode[i] == 0b01U ? 0 : 1].frame_id;
    EXPECT_EQ(plan.phases[i].active_frame_ids[0], expected);
  }
  ContactSchedule three = w;
  three.n_contacts = 3;
  EXPECT_EQ(rtc::mpc::ToContactPlan(three, handler, plan),
            rtc::mpc::ContactPlanError::kContactCountMismatch);
}

// A switch at an arbitrary request time: the target gait enters at its entry
// phase at t_s, and the next phase starts a phase length later — no interval
// of a few ulp around t_s, whose start the anchor arithmetic rounds to either
// side of it (a swing that short is refused by the swing planner). The
// shipped table (test_utils' copy; stance → walk, the walk entering at double
// support), 1000 request times in [0.5, 1) s (seed 20261114; at that
// magnitude the anchor arithmetic rounds above t_s for about one request in
// five), every window until the switch completes.
TEST(GaitSchedulerSwitch, TheEntryPhaseStartsExactlyAtTheSwitch) {
  rtc::mpc::GaitTable table;
  const std::vector<std::string> contacts = {"left_foot", "right_foot"};
  ASSERT_EQ(
      rtc::mpc::LoadGaitTable(YAML::Load(rtc::mpc::test_utils::kShippedGaitYaml), contacts, table),
      rtc::mpc::GaitTableError::kNoError);
  std::mt19937_64 rng(20261114);
  std::uniform_real_distribution<double> uniform(0.5, 1.0);
  int short_intervals = 0;
  int windows = 0;
  for (int n = 0; n < 1000; ++n) {
    GaitScheduler s;
    ASSERT_EQ(s.Init(table, 1.12), rtc::mpc::GaitSchedulerError::kNoError);
    s.SetPolicyEnabled(false);
    const double t_r = uniform(rng);
    ASSERT_EQ(s.Advance(0.0, FilteredCommand{}, rtc::mpc::PlanarVelocity{}),
              rtc::mpc::GaitSchedulerError::kNoError);
    s.RequestGait(2);
    for (double t = t_r; t < t_r + 1.2; t += 0.035) {
      ASSERT_EQ(s.Advance(t, FilteredCommand{}, rtc::mpc::PlanarVelocity{}),
                rtc::mpc::GaitSchedulerError::kNoError);
      const ContactSchedule& w = s.schedule();
      ++windows;
      for (std::uint32_t i = 1; i < w.n_events; ++i) {
        short_intervals += w.event_time[i] - w.event_time[i - 1] < 0.05;
      }
    }
  }
  EXPECT_GT(windows, 30000);
  EXPECT_EQ(short_intervals, 0);
}

// The switch completing on a grid node: with the switch lead a whole number
// of node intervals (0.7 s = 20 × 0.035 s), t_s falls on a grid node, and the
// tick that completes the switch must give that node the mode the ticks
// before it gave (the entry phase's): a node shared by two consecutive
// windows keeps its mode through the take-over. 1000 grid anchors and
// request ticks (seed 20261114).
TEST(GaitSchedulerSwitch, AGridNodeKeepsItsModeThroughTheSwitchCompletion) {
  rtc::mpc::GaitTable table;
  const std::vector<std::string> contacts = {"left_foot", "right_foot"};
  ASSERT_EQ(rtc::mpc::LoadGaitTable(YAML::Load(R"(
sequence: [stance, walk]
min_dwell: 0.2
switch_lead: 0.7
gaits:
  stance:
    modes: [[left_foot, right_foot]]
    switching_times: [0.0, 0.5]
    faster_above: [0.1, 0.1]
    slower_below: [0.0, 0.0]
    measured_tolerance: [10.0, 10.0]
  walk:
    modes: [[left_foot], [left_foot, right_foot], [right_foot], [left_foot, right_foot]]
    switching_times: [0.0, 0.6, 0.7, 1.3, 1.4]
    faster_above: [0.5, 0.35]
    slower_below: [0.05, 0.05]
    measured_tolerance: [0.05, 0.05]
)"),
                                    contacts, table),
            rtc::mpc::GaitTableError::kNoError);
  constexpr double kDt = 0.035;
  constexpr std::size_t kNodes = 32;
  std::mt19937_64 rng(20261114);
  std::uniform_real_distribution<double> anchor(0.0, 40.0);
  std::uniform_int_distribution<int> request(1, 40);
  int flips = 0;
  int compared = 0;
  for (int n = 0; n < 1000; ++n) {
    const rtc::mpc::NodeGrid grid{anchor(rng), kDt};
    const int r = request(rng);
    GaitScheduler s;
    ASSERT_EQ(s.Init(table, kNodes * kDt), GaitSchedulerError::kNoError);
    s.SetPolicyEnabled(false);
    std::array<std::uint32_t, kNodes + 1> prev{};
    std::array<std::uint32_t, kNodes + 1> modes{};
    for (int i = 0; i <= r + 60; ++i) {
      if (i == r) {
        s.RequestGait(1);
      }
      ASSERT_EQ(s.Advance(grid.Time(i), FilteredCommand{}, PlanarVelocity{}),
                GaitSchedulerError::kNoError);
      ASSERT_TRUE(rtc::mpc::SampleGridNodes(s.schedule(), grid, i, kNodes, modes));
      if (i > 0 && i != r) {  // the commit tick changes the window's future
        for (std::size_t k = 0; k < kNodes; ++k) {
          ++compared;
          flips += modes[k] != prev[k + 1];
        }
      }
      prev = modes;
    }
  }
  EXPECT_GT(compared, 1000000);
  EXPECT_EQ(flips, 0);
}

}  // namespace

// The shipped gait's events are whole nodes: on any grid anchor, through
// stance → slow_walk → walk, every event of the window sits on a node (within
// the snap) and that node samples the event's new mode — the plan's contact
// mode switches at the touch-down, not up to a node later. The control, the
// pre-2026-12-06 times (single support 0.45 s, lead 1.0 s), puts events off
// the grid on the same anchors.
namespace {

struct GridEventCount {
  int on_node{0};
  int off_node{0};
  int sampled_late{0};
};

GridEventCount CountGridEvents(const rtc::mpc::GaitTable& table, std::uint64_t seed) {
  constexpr double kDt = 0.035;
  constexpr std::size_t kNodes = 32;
  GridEventCount count;
  std::mt19937_64 rng(seed);
  std::uniform_real_distribution<double> anchor(0.0, 400.0);
  std::uniform_int_distribution<int> request(1, 40);
  std::set<std::pair<std::uint64_t, double>> seen;  // (epoch, event) once each
  for (int n = 0; n < 200; ++n) {
    const rtc::mpc::NodeGrid grid{anchor(rng), kDt};
    const int r1 = request(rng);
    const int r2 = r1 + 80 + request(rng);
    GaitScheduler s;
    EXPECT_EQ(s.Init(table, kNodes * kDt), GaitSchedulerError::kNoError);
    s.SetPolicyEnabled(false);
    std::array<std::uint32_t, kNodes + 1> modes{};
    seen.clear();
    for (int i = 0; i <= r2 + 200; ++i) {
      if (i == r1) {
        s.RequestGait(1);
      }
      if (i == r2) {
        s.RequestGait(2);
      }
      EXPECT_EQ(s.Advance(grid.Time(i), FilteredCommand{}, PlanarVelocity{}),
                GaitSchedulerError::kNoError);
      const ContactSchedule& w = s.schedule();
      if (!rtc::mpc::SampleGridNodes(w, grid, i, kNodes, modes)) {
        ADD_FAILURE() << "sample at " << i;
        return count;
      }
      for (std::uint32_t e = 0; e < w.n_events; ++e) {
        const double t = w.event_time[e];
        const auto node = static_cast<std::int64_t>(std::llround((t - grid.anchor) / kDt));
        const std::int64_t k = node - i;
        if (k < 1 || k > static_cast<std::int64_t>(kNodes) || !seen.insert({w.epoch, t}).second) {
          continue;  // past the horizon, or already counted
        }
        if (std::fabs(t - grid.Time(node)) <= rtc::mpc::kEventSnap) {
          ++count.on_node;
          count.sampled_late += modes[static_cast<std::size_t>(k)] != w.mode[e + 1];
        } else {
          ++count.off_node;
        }
      }
    }
  }
  return count;
}

}  // namespace

TEST(GaitSchedulerSwitch, TheShippedGaitPutsEveryEventOnANode) {
  rtc::mpc::GaitTable shipped;
  const std::vector<std::string> contacts = {"left_foot", "right_foot"};
  ASSERT_EQ(rtc::mpc::LoadGaitTable(YAML::Load(rtc::mpc::test_utils::kShippedGaitYaml), contacts,
                                    shipped),
            GaitTableError::kNoError);
  ASSERT_TRUE(rtc::mpc::EventsOnNodeGrid(shipped, 0.035));
  const GridEventCount on = CountGridEvents(shipped, 20261206);
  EXPECT_GT(on.on_node, 2000);
  EXPECT_EQ(on.off_node, 0);
  EXPECT_EQ(on.sampled_late, 0);

  rtc::mpc::GaitTable old = shipped;  // the control
  old.switch_lead = 1.0;
  old.gaits[0].switching_time[1] = 0.5;
  old.gaits[0].period = 0.5;
  const std::array<double, 5> slow = {0.0, 0.45, 0.65, 1.1, 1.3};
  const std::array<double, 5> walk = {0.0, 0.45, 0.55, 1.0, 1.1};
  std::copy(slow.begin(), slow.end(), old.gaits[1].switching_time.begin());
  std::copy(walk.begin(), walk.end(), old.gaits[2].switching_time.begin());
  old.gaits[1].period = slow.back();
  old.gaits[2].period = walk.back();
  ASSERT_EQ(rtc::mpc::ValidateGaitTable(old), GaitTableError::kNoError);
  EXPECT_FALSE(rtc::mpc::EventsOnNodeGrid(old, 0.035));
  const GridEventCount off = CountGridEvents(old, 20261206);
  EXPECT_GT(off.off_node, on.on_node / 2) << "the control must leave events off the grid";
}
