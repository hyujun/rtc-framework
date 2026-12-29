/// @file test_locomotion_phase_manager.cpp
/// @brief The gait phase manager on the public G1 with the shipped walk: its
///        loader (every refusal), the context it hands the OCP (the horizon
///        equal byte for byte to the scheduler and builder driven directly
///        with the same inputs, accepted by the kinodynamic OCP), the ticks
///        that give no horizon, the command slot written from another thread,
///        the forwarded requests, the measured planar velocity, and the node
///        grid the tick time is quantised to (node times from the grid index,
///        a node's time and mode the same on every tick that holds it, and a
///        tick time of whole nanoseconds given the integer cell and offset).

#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/ocp/kinodynamic_ocp.hpp"
#include "rtc_mpc/ocp/kinodynamic_ocp_config.hpp"
#include "rtc_mpc/phase/locomotion_phase_manager.hpp"
#include "rtc_mpc/reference/contact_mode_manager.hpp"
#include "rtc_mpc/reference/stage_reference_builder.hpp"
#include "test_utils/g1_fixture.hpp"
#include "test_utils/kinodynamic_ocp_fixture.hpp"
#include "test_utils/loco_reference_fixture.hpp"
#include "test_utils/shipped_walk_fixture.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include <Eigen/Geometry>
#pragma GCC diagnostic pop

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

namespace tu = rtc::mpc::test_utils;
using rtc::mpc::ContactModeError;
using rtc::mpc::FilteredCommand;
using rtc::mpc::LocomotionPhaseError;
using rtc::mpc::LocomotionPhaseManager;
using rtc::mpc::PhaseContext;
using rtc::mpc::ReferenceError;

/// The shipped command of a straight walk (filtered, valid).
FilteredCommand WalkCommand(std::uint64_t sequence = 11) {
  FilteredCommand c = tu::RegisteredCommand();
  c.v_y = 0.0;
  c.omega_z = 0.0;
  c.base_height = 0.7925;
  c.sequence = sequence;
  return c;
}

class LocomotionPhaseManagerTest : public ::testing::Test {
 protected:
  void SetUp() override {
    if (!std::filesystem::exists(tu::kG1Urdf)) {
      GTEST_SKIP() << "G1 URDF not found at " << tu::kG1Urdf;
    }
    model_ = tu::BuildG1Floating();
    ASSERT_EQ(handler_.Init(model_, YAML::Load(tu::kG1SolesYaml)),
              rtc::mpc::RobotModelInitError::kNoError);
    stand_ = tu::G1Stand(model_);
  }

  [[nodiscard]] LocomotionPhaseError LoadWith(const YAML::Node& cfg) const {
    LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
    return m.Load(cfg);
  }

  /// The tick of the thread: the snapshot and the vectors copied from it.
  [[nodiscard]] PhaseContext Tick(LocomotionPhaseManager& m, const rtc::mpc::MPCStateSnapshot& snap,
                                  double t) const {
    const Eigen::VectorXd q = Eigen::Map<const Eigen::VectorXd>(snap.q.data(), model_.nq);
    const Eigen::VectorXd v = Eigen::Map<const Eigen::VectorXd>(snap.v.data(), model_.nv);
    rtc::mpc::PhaseManagerBase& base = m;
    return base.Update(snap, q, v, Eigen::VectorXd(), pinocchio::SE3::Identity(), t);
  }

  pinocchio::Model model_;
  rtc::mpc::RobotModelHandler handler_;
  Eigen::VectorXd stand_;
};

// ── Loader ──────────────────────────────────────────────────────────────────

TEST_F(LocomotionPhaseManagerTest, LoadsTheShippedSections) {
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  EXPECT_FALSE(m.events_on_node_grid()) << "before Load";
  ASSERT_EQ(m.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
  EXPECT_TRUE(m.Initialised());
  EXPECT_TRUE(m.events_on_node_grid()) << "the shipped gait's events are whole nodes";
  EXPECT_EQ(m.horizon_nodes(), tu::kKinoNodes);
  EXPECT_EQ(m.dt(), tu::kKinoDt);
  EXPECT_EQ(m.builder().n_nodes(), tu::kKinoNodes + 1);
  EXPECT_EQ(m.contact_modes().table().n_gaits, 3U);
  EXPECT_EQ(m.CurrentPhaseId(), 0);
  EXPECT_EQ(m.CurrentPhaseName(), "stance");
  EXPECT_EQ(m.LastUpdateError(), LocomotionPhaseError::kNotInitialised) << "no Update yet";
  EXPECT_NO_THROW(m.Init(tu::ShippedLocomotionYaml()));
}

TEST_F(LocomotionPhaseManagerTest, EveryKeyIsRequiredAndAnUnknownOneRefused) {
  for (const char* key : {"horizon_nodes", "dt", "gait", "swing", "reference"}) {
    YAML::Node n = tu::ShippedLocomotionYaml();
    n.remove(key);
    EXPECT_EQ(LoadWith(n), LocomotionPhaseError::kMissingKey) << key;
  }
  YAML::Node extra = tu::ShippedLocomotionYaml();
  extra["command"] = 1.0;
  EXPECT_EQ(LoadWith(extra), LocomotionPhaseError::kUnknownKey);
  // No terrain is configured (heights are read off the soles): the old section is refused.
  YAML::Node terrain = tu::ShippedLocomotionYaml();
  terrain["terrain"] = YAML::Load("{height: 0.0}");
  EXPECT_EQ(LoadWith(terrain), LocomotionPhaseError::kUnknownKey);
  EXPECT_EQ(LoadWith(YAML::Load("[1, 2]")), LocomotionPhaseError::kNotAMap);
}

TEST_F(LocomotionPhaseManagerTest, ABadValueIsRefusedByItsSection) {
  struct Case {
    const char* key;
    const char* value;
    LocomotionPhaseError expect;
  };

  for (const Case c :
       {Case{"horizon_nodes", "0", LocomotionPhaseError::kInvalidHorizon},
        Case{"horizon_nodes", "2.5", LocomotionPhaseError::kInvalidHorizon},
        Case{"horizon_nodes", "100000", LocomotionPhaseError::kInvalidHorizon},
        Case{"dt", "0.0", LocomotionPhaseError::kInvalidHorizon},
        Case{"dt", ".nan", LocomotionPhaseError::kInvalidHorizon},
        Case{"gait", "{sequence: []}", LocomotionPhaseError::kInvalidGait},
        Case{"swing", "{height: 0.08}", LocomotionPhaseError::kInvalidSwing},
        Case{"reference", "{q_default: {}}", LocomotionPhaseError::kInvalidReference}}) {
    YAML::Node n = tu::ShippedLocomotionYaml();
    n[c.key] = YAML::Load(c.value);
    EXPECT_EQ(LoadWith(n), c.expect) << c.key << ": " << c.value;
  }
  LocomotionPhaseManager one(handler_, {"left_foot"});
  EXPECT_EQ(one.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kContactNameMismatch);
  EXPECT_FALSE(one.Initialised());
  EXPECT_THROW(one.Init(tu::ShippedLocomotionYaml()), std::runtime_error);

  rtc::mpc::RobotModelHandler empty;
  LocomotionPhaseManager none(empty, tu::ShippedContactNames());
  EXPECT_EQ(none.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kModelNotInitialised);
}

// ── Per tick ────────────────────────────────────────────────────────────────

// The manager's horizon is the one the scheduler and the builder give when
// driven directly with the same table, configs, snapshot and command (the
// shipped walk taken over from stance) at the tick's grid time and node index,
// byte for byte, tick after tick.
TEST_F(LocomotionPhaseManagerTest, TheHorizonIsTheDirectlyBuiltOne) {
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  ASSERT_EQ(m.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);

  rtc::mpc::ContactModeManager scheduler;
  rtc::mpc::StageReferenceBuilder builder;
  rtc::mpc::GaitTable table;
  ASSERT_EQ(
      rtc::mpc::LoadGaitTable(YAML::Load(tu::kShippedGaitYaml), tu::ShippedContactNames(), table),
      rtc::mpc::GaitTableError::kNoError);
  ASSERT_EQ(scheduler.Init(table, tu::kKinoNodes * tu::kKinoDt), ContactModeError::kNoError);
  rtc::mpc::ReferenceConfig ref;
  ASSERT_EQ(rtc::mpc::LoadReferenceConfig(YAML::Load(tu::kShippedReferenceYaml),
                                          tu::ActuatedJointNames(model_), ref),
            ReferenceError::kNoError);
  ASSERT_EQ(builder.Init(handler_, ref, tu::ShippedSwing(), rtc::mpc::FlatSurface(0.0),
                         tu::kKinoNodes + 1, tu::kKinoDt),
            ReferenceError::kNoError);

  const FilteredCommand cmd = WalkCommand();
  m.SetCommand(cmd);
  m.SetPolicyEnabled(false);
  scheduler.SetPolicyEnabled(false);
  rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);

  std::vector<double> times = {16.0, 16.1, 17.0, 18.0, 19.0, 20.0};
  for (int n = 1; n <= 40; ++n) {
    times.push_back(20.0 + n * tu::kKinoDt);
  }
  for (std::size_t i = 0; i < times.size(); ++i) {
    if (i == 1) {
      m.RequestGait(2);
      scheduler.RequestGait(2);
    }
    snap.sequence = 100 + i;
    const PhaseContext ctx = Tick(m, snap, times[i]);
    // The manager ticks on its node grid (anchored at the first tick): the
    // direct drive gets the same grid time and node index.
    const rtc::mpc::NodeGrid grid{times[0], tu::kKinoDt};
    std::int64_t index = 0;
    ASSERT_TRUE(rtc::mpc::NodeIndexAt(grid, times[i], index));
    ASSERT_EQ(scheduler.Advance(grid.Time(index), cmd, rtc::mpc::PlanarVelocity{}),
              ContactModeError::kNoError);
    ASSERT_EQ(builder.Build(scheduler.View(), snap, cmd, grid, index), ReferenceError::kNoError);

    ASSERT_EQ(m.LastUpdateError(), LocomotionPhaseError::kNoError) << "t " << times[i];
    ASSERT_NE(ctx.horizon, nullptr);
    EXPECT_EQ(ctx.horizon, &m.builder().active());
    EXPECT_EQ(std::memcmp(ctx.horizon, &builder.active(), sizeof(rtc::mpc::HorizonReference)), 0)
        << "t " << times[i];
    EXPECT_EQ(ctx.horizon->observation_sequence, snap.sequence);
    EXPECT_EQ(ctx.horizon->command_sequence, cmd.sequence);
    EXPECT_EQ(ctx.ocp_type, "kinodynamic");
    EXPECT_FALSE(ctx.phase_changed);
    EXPECT_EQ(ctx.phase_id, static_cast<int>(scheduler.current_gait()));
    EXPECT_TRUE(ctx.phase_name.empty());
    EXPECT_EQ(ctx.cost_config.horizon_length, tu::kKinoNodes);
    EXPECT_EQ(ctx.cost_config.dt, tu::kKinoDt);
  }
  EXPECT_EQ(m.CurrentPhaseId(), 2);
  EXPECT_EQ(m.CurrentPhaseName(), "walk");
}

// ── Node grid ───────────────────────────────────────────────────────────────

// The tick time is quantised to the node grid anchored at the first tick:
// node 0 sits at the grid node at or before t, within one node interval, and
// every node's time is the grid's own (from the integer index). 1000 random
// tick times (seed 20261114) and the grid nodes themselves, in time order.
TEST_F(LocomotionPhaseManagerTest, TheTickTimeIsQuantisedToTheNodeGrid) {
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  ASSERT_EQ(m.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
  m.SetCommand(WalkCommand());
  const rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
  const double anchor = 3.0;
  const double dt = tu::kKinoDt;
  ASSERT_NE(Tick(m, snap, anchor).horizon, nullptr);
  const rtc::mpc::NodeGrid grid = m.grid();
  EXPECT_EQ(grid.anchor, anchor);
  EXPECT_EQ(grid.dt, dt);

  std::mt19937_64 rng(20261114);
  std::uniform_real_distribution<double> uniform(0.0, 100.0);
  std::uniform_int_distribution<int> node(1, 2800);
  std::vector<double> times;
  for (int i = 0; i < 1000; ++i) {
    times.push_back(anchor + uniform(rng));
    times.push_back(grid.Time(node(rng)));  // a tick exactly on a grid node
  }
  std::sort(times.begin(), times.end());
  int bad = 0;
  for (const double t : times) {
    const PhaseContext ctx = Tick(m, snap, t);
    ASSERT_NE(ctx.horizon, nullptr)
        << "t " << t << " error " << static_cast<int>(m.LastUpdateError());
    ASSERT_TRUE(ctx.on_node_grid);
    const double t0 = ctx.horizon->t0;
    bad += !(t0 == grid.Time(ctx.node_index));
    bad += !(t - t0 >= 0.0 && t - t0 < dt * (1.0 - 1e-12));
    bad += !(ctx.horizon_offset == t - t0);
    bad += !(m.contact_modes().schedule().t0 == t0);
    for (std::uint32_t k = 0; k < ctx.horizon->n_stages; ++k) {
      bad += !(ctx.horizon->stages[k].time == grid.Time(ctx.node_index + k));
    }
  }
  EXPECT_EQ(bad, 0);
}

// At 60 Hz (t = n/60 from 0) the horizon moves 0 or 1 node a tick and, over
// ten seconds, by as many nodes as the grid index of the last tick. The cell
// is the integer one: t = n/60 is node 10n/21's time when 21 divides n and
// 1.6 ms or more from any node otherwise, so the cell is ⌊10n / 21⌋.
TEST_F(LocomotionPhaseManagerTest, AtSixtyHertzTheHorizonMovesZeroOrOneNode) {
  ASSERT_EQ(std::llround(tu::kKinoDt * 1e9), 35'000'000);
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  ASSERT_EQ(m.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
  m.SetCommand(WalkCommand());
  const rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
  std::int64_t prev = 0;
  std::int64_t sum = 0;
  int zeros = 0;
  int ones = 0;
  int other = 0;
  int cell_mismatch = 0;
  int on_node = 0;
  int floor_below = 0;
  for (int n = 0; n <= 600; ++n) {
    const double t = n / 60.0;
    const PhaseContext ctx = Tick(m, snap, t);
    ASSERT_NE(ctx.horizon, nullptr)
        << "n " << n << " error " << static_cast<int>(m.LastUpdateError());
    if (n > 0) {
      const std::int64_t k = ctx.node_index - prev;
      zeros += k == 0;
      ones += k == 1;
      other += k != 0 && k != 1;
      sum += k;
    }
    prev = ctx.node_index;
    cell_mismatch += ctx.node_index != (10 * static_cast<std::int64_t>(n)) / 21;
    if (n % 21 == 0) {
      // On a node, t and the node's grid time are rounded apart, and so is
      // ⌊t / dt⌋ in floating point: either may come out one below.
      ++on_node;
      floor_below += static_cast<std::int64_t>(std::floor(t / tu::kKinoDt)) < ctx.node_index;
    }
  }
  std::printf(
      "[report] 60 Hz over 10 s: %d ticks moved 0 nodes, %d moved 1, sum %lld; %d ticks on a "
      "node, %d of them where floor(t / dt) rounds one below\n",
      zeros, ones, static_cast<long long>(sum), on_node, floor_below);
  EXPECT_EQ(other, 0);
  EXPECT_EQ(sum, prev);
  EXPECT_EQ(prev, 285);
  EXPECT_EQ(cell_mismatch, 0) << "the cell is floor(10 n / 21)";
}

// The phase time the MPC thread hands the manager (handler_mpc_thread.cpp: a
// carried base plus the snapshot stamps since the stream's anchor, in
// seconds) for a stamp `elapsed_ns` after that anchor.
double PhaseTimeAt(double base_s, std::int64_t elapsed_ns) {
  return base_s + static_cast<double>(elapsed_ns) * 1e-9;
}

// A phase time made of whole nanoseconds gets the grid cell and the offset
// the integers give — elapsed / dt and elapsed % dt in ns — though the time
// and the grid's node times are rounded apart: on a node (every MPC period of
// a lock-step, 70 ms), the 1 ns either side of one, and every 2 ms control
// tick for 40 s, from phase bases 0, about an hour and about ten hours. The
// offset is never negative.
TEST_F(LocomotionPhaseManagerTest, AWholeNanosecondTickTimeGetsTheIntegerGridCell) {
  const std::int64_t dt_ns = std::llround(tu::kKinoDt * 1e9);
  ASSERT_EQ(static_cast<double>(dt_ns) * 1e-9, tu::kKinoDt);
  std::vector<std::int64_t> stamps;
  constexpr std::int64_t kSpan = 40'000'000'000;
  for (std::int64_t s = 0; s <= kSpan; s += 2'000'000) {
    stamps.push_back(s);
  }
  for (std::int64_t s = dt_ns; s <= kSpan; s += dt_ns) {
    stamps.push_back(s - 1);
    stamps.push_back(s + 1);
  }
  std::sort(stamps.begin(), stamps.end());
  const rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
  for (const double base : {0.0, 3600.123456789, 36000.5}) {
    LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
    ASSERT_EQ(m.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
    m.SetCommand(WalkCommand());
    int wrong_cell = 0;
    int wrong_offset = 0;
    int negative = 0;
    for (const std::int64_t s : stamps) {
      const PhaseContext ctx = Tick(m, snap, PhaseTimeAt(base, s));
      ASSERT_NE(ctx.horizon, nullptr) << "base " << base << " stamp " << s;
      wrong_cell += ctx.node_index != s / dt_ns;
      wrong_offset += std::llround(ctx.horizon_offset * 1e9) != s % dt_ns;
      negative += !(ctx.horizon_offset >= 0.0) || std::signbit(ctx.horizon_offset);
    }
    EXPECT_EQ(wrong_cell, 0) << "base " << base;
    EXPECT_EQ(wrong_offset, 0) << "base " << base;
    EXPECT_EQ(negative, 0) << "base " << base;
  }
}

// A lock-step stream solves every two nodes (70 ms of whole-nanosecond
// stamps): for 1400 s each solve is on node 2k with a zero offset.
TEST_F(LocomotionPhaseManagerTest, LockstepSolvesLandOnTheirNodeForTwentyThousandPeriods) {
  const std::int64_t dt_ns = std::llround(tu::kKinoDt * 1e9);
  const rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  ASSERT_EQ(m.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
  m.SetCommand(WalkCommand());
  int off_node = 0;
  int nonzero_offset = 0;
  for (std::int64_t k = 0; k <= 20000; ++k) {
    const PhaseContext ctx = Tick(m, snap, PhaseTimeAt(0.0, k * 2 * dt_ns));
    ASSERT_NE(ctx.horizon, nullptr) << "period " << k;
    off_node += ctx.node_index != 2 * k;
    nonzero_offset +=
        std::llround(ctx.horizon_offset * 1e9) != 0 || std::signbit(ctx.horizon_offset);
  }
  EXPECT_EQ(off_node, 0);
  EXPECT_EQ(nonzero_offset, 0);
}

// The snap's edge is half a nanosecond: a tick 0.4 ns before a node is on it
// (offset +0), one 0.6 ns before stays in the cell before, its offset in
// whole ns one under the node interval (llround never reaches the interval).
TEST_F(LocomotionPhaseManagerTest, TheSnapTakesATickWithinHalfANanosecondOfANode) {
  const std::int64_t dt_ns = std::llround(tu::kKinoDt * 1e9);
  const rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  ASSERT_EQ(m.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
  m.SetCommand(WalkCommand());
  ASSERT_NE(Tick(m, snap, 0.0).horizon, nullptr);
  const rtc::mpc::NodeGrid grid = m.grid();
  int wrong = 0;
  for (std::int64_t i = 1; i <= 200; ++i) {
    const PhaseContext before = Tick(m, snap, grid.Time(i) - 0.6e-9);
    ASSERT_NE(before.horizon, nullptr) << "node " << i;
    wrong += before.node_index != i - 1;
    wrong += std::llround(before.horizon_offset * 1e9) != dt_ns - 1;
    const PhaseContext on = Tick(m, snap, grid.Time(i) - 0.4e-9);
    ASSERT_NE(on.horizon, nullptr) << "node " << i;
    wrong += on.node_index != i;
    wrong += !(on.horizon_offset == 0.0) || std::signbit(on.horizon_offset);
  }
  EXPECT_EQ(wrong, 0);
}

// A new state stream re-anchors the phase time where the last tick left it
// (handler_mpc_thread.cpp): the base is then a rounded sum, carried through
// a hundred re-anchors here (each stream five 14 ms steps, so every fifth
// tick of the elapsed phase time is a lock-step node), and the cell and
// offset still follow the integer phase time. Each re-anchor's rounding adds
// the same way, so the drift grows with their count (about 0.03 ns here; the
// grid snap absorbs 0.5 ns).
TEST_F(LocomotionPhaseManagerTest, ReanchoredStreamsKeepTheIntegerGridCell) {
  const std::int64_t dt_ns = std::llround(tu::kKinoDt * 1e9);
  const rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  ASSERT_EQ(m.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
  m.SetCommand(WalkCommand());
  double base = 12345.678901;
  std::int64_t phase_ns = 0;  // the integer phase time since the first tick
  int wrong_cell = 0;
  int wrong_offset = 0;
  int negative = 0;
  for (int stream = 0; stream < 100; ++stream) {
    double last_t = base;
    for (std::int64_t step = 0; step <= 5; ++step) {
      const std::int64_t elapsed = step * 14'000'000;
      const double t = PhaseTimeAt(base, elapsed);
      const PhaseContext ctx = Tick(m, snap, t);
      ASSERT_NE(ctx.horizon, nullptr) << "stream " << stream << " step " << step;
      const std::int64_t now_ns = phase_ns + elapsed;
      wrong_cell += ctx.node_index != now_ns / dt_ns;
      wrong_offset += std::llround(ctx.horizon_offset * 1e9) != now_ns % dt_ns;
      negative += !(ctx.horizon_offset >= 0.0) || std::signbit(ctx.horizon_offset);
      last_t = t;
    }
    base = last_t;  // the re-anchor: the next stream starts where this one left
    phase_ns += 5 * 14'000'000;
  }
  EXPECT_EQ(wrong_cell, 0);
  EXPECT_EQ(wrong_offset, 0);
  EXPECT_EQ(negative, 0);
}

// The shipped walk ticked on the grid with shifts of 0, 1 and 2 nodes: a node
// index keeps its time and its mode from one tick to the next (the events of
// a gait whose phases are not multiples of dt still fall on some grid nodes;
// computed from the index, such a node can no longer read either side).
TEST_F(LocomotionPhaseManagerTest, AGridNodeKeepsItsTimeAndModeFromTickToTick) {
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  ASSERT_EQ(m.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
  m.SetCommand(WalkCommand());
  m.SetPolicyEnabled(false);
  const rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
  const double dt = tu::kKinoDt;
  ASSERT_NE(Tick(m, snap, 16.0).horizon, nullptr);
  m.RequestGait(2);
  rtc::mpc::HorizonReference prev{};
  std::int64_t prev_index = 0;
  bool have_prev = false;
  std::int64_t index = 1;
  int compared = 0;
  int changed = 0;
  int mode_changes_in_window = 0;
  const int steps[] = {1, 1, 0, 2, 1};
  for (int n = 0; n < 400; ++n) {
    index += steps[n % 5];
    const PhaseContext ctx = Tick(m, snap, m.grid().Time(index) + 0.4 * dt);
    ASSERT_NE(ctx.horizon, nullptr) << "n " << n;
    ASSERT_EQ(ctx.node_index, index);
    const rtc::mpc::HorizonReference& h = *ctx.horizon;
    for (std::uint32_t k = 1; k < h.n_stages; ++k) {
      mode_changes_in_window += h.stages[k].mode != h.stages[k - 1].mode;
    }
    // From the tick after the walk's switch is committed the window only moves.
    if (have_prev && m.contact_modes().current_gait() == 2U &&
        !m.contact_modes().switch_pending()) {
      const std::int64_t shift = index - prev_index;
      for (std::uint32_t k = 0; k + shift < h.n_stages; ++k) {
        const auto& was = prev.stages[k + static_cast<std::uint32_t>(shift)];
        ++compared;
        changed += was.time != h.stages[k].time || was.mode != h.stages[k].mode;
      }
    }
    std::memcpy(&prev, &h, sizeof(prev));
    prev_index = index;
    have_prev = true;
  }
  std::printf("[report] grid walk: %d node pairs compared, %d mode changes inside windows\n",
              compared, mode_changes_in_window);
  EXPECT_GT(compared, 5000);
  EXPECT_GT(mode_changes_in_window, 0);
  EXPECT_EQ(changed, 0);
}

// What the manager hands over is what the kinodynamic OCP takes: the same
// horizon length and node spacing as its config, a horizon it accepts.
TEST_F(LocomotionPhaseManagerTest, TheKinodynamicOcpAcceptsTheContext) {
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  ASSERT_EQ(m.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
  m.SetCommand(WalkCommand());
  const PhaseContext ctx = Tick(m, tu::SnapshotAt(model_, stand_), 20.0);
  ASSERT_NE(ctx.horizon, nullptr);
  rtc::mpc::KinodynamicOCPConfig cfg;
  ASSERT_EQ(rtc::mpc::LoadKinodynamicOCPConfig(tu::G1KinodynamicNode(), handler_, cfg),
            rtc::mpc::KinodynamicOCPConfigError::kNoError);
  rtc::mpc::KinodynamicOCP ocp(cfg);
  ASSERT_EQ(ocp.Build(ctx, handler_, {}), rtc::mpc::OCPBuildError::kNoError);
  const PhaseContext next = Tick(m, tu::SnapshotAt(model_, stand_), 20.0 + tu::kKinoDt);
  EXPECT_EQ(ocp.UpdateReferences(next), rtc::mpc::OCPBuildError::kNoError);
}

TEST_F(LocomotionPhaseManagerTest, ATickWithoutAReferenceGivesNoHorizon) {
  const rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  EXPECT_EQ(Tick(m, snap, 1.0).horizon, nullptr) << "before Load";
  EXPECT_EQ(m.LastUpdateError(), LocomotionPhaseError::kNotInitialised);
  ASSERT_EQ(m.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);

  // No command yet: the scheduler runs on a command that is not valid, and the
  // builder refuses its zero base height.
  PhaseContext ctx = Tick(m, snap, 1.0);
  EXPECT_EQ(ctx.horizon, nullptr);
  EXPECT_EQ(m.LastUpdateError(), LocomotionPhaseError::kReferenceBuildFailed);
  EXPECT_FALSE(m.command().valid);
  EXPECT_EQ(m.command().sequence, 0U);
  EXPECT_EQ(m.contact_modes().schedule().t0, 1.0) << "the scheduler advanced";
  EXPECT_EQ(ctx.ocp_type, "kinodynamic");

  m.SetCommand(WalkCommand());
  ctx = Tick(m, snap, 1.1);
  EXPECT_NE(ctx.horizon, nullptr);
  EXPECT_EQ(m.LastUpdateError(), LocomotionPhaseError::kNoError);

  // Time going back: the scheduler refuses the tick.
  ctx = Tick(m, snap, 1.05);
  EXPECT_EQ(ctx.horizon, nullptr);
  EXPECT_EQ(m.LastUpdateError(), LocomotionPhaseError::kAdvanceFailed);

  // The overload without a snapshot has no provenance to build from.
  rtc::mpc::PhaseManagerBase& base = m;
  ctx = base.Update(Eigen::VectorXd::Zero(model_.nq), Eigen::VectorXd::Zero(model_.nv),
                    Eigen::VectorXd(), pinocchio::SE3::Identity(), 2.0);
  EXPECT_EQ(ctx.horizon, nullptr);
  EXPECT_EQ(m.LastUpdateError(), LocomotionPhaseError::kNoSnapshot);
}

TEST_F(LocomotionPhaseManagerTest, TheReferenceTraceIsThisTicksOrNoValue) {
  const rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  ASSERT_EQ(m.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
  const rtc::mpc::PhaseManagerBase& base = m;
  rtc::mpc::ReferenceTrace trace;
  ASSERT_TRUE(base.LastReferenceTrace(trace));
  EXPECT_EQ(trace.anchor_engaged, -1) << "no Update yet";

  m.SetCommand(WalkCommand());
  ASSERT_NE(Tick(m, snap, 1.1).horizon, nullptr);
  ASSERT_TRUE(base.LastReferenceTrace(trace));
  EXPECT_GE(trace.anchor_engaged, 0);
  EXPECT_TRUE(std::isfinite(trace.psi1));
  EXPECT_TRUE(std::isfinite(trace.base_height_ref0));

  // A tick the scheduler refuses never reaches Build: no value, not the last tick's.
  ASSERT_EQ(Tick(m, snap, 1.05).horizon, nullptr);
  ASSERT_TRUE(base.LastReferenceTrace(trace));
  EXPECT_EQ(trace.anchor_engaged, -1);
  EXPECT_TRUE(std::isnan(trace.psi1));
}

// The step planner reads the tick and changes nothing in it: the horizons are
// the same bytes with it on and off, while it proposes in every single support.
TEST_F(LocomotionPhaseManagerTest, TheStepPlannerOnlyReports) {
  LocomotionPhaseManager off(handler_, tu::ShippedContactNames());
  LocomotionPhaseManager on(handler_, tu::ShippedContactNames());
  ASSERT_EQ(off.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
  ASSERT_EQ(on.Load(tu::LocomotionYamlWithStepPlanner()), LocomotionPhaseError::kNoError);
  // Never a shorter swing, so its landings compare one to one.
  LocomotionPhaseManager probe(handler_, tu::ShippedContactNames());
  YAML::Node uncut = tu::LocomotionYamlWithStepPlanner();
  uncut["step_planner"]["max_cut_nodes"] = 0;
  ASSERT_EQ(probe.Load(uncut), LocomotionPhaseError::kNoError);
  auto plan = std::make_unique<rtc::mpc::MPCSolution>();
  plan->horizon_length = tu::kKinoNodes;
  plan->state_epoch = 3;
  plan->node_mode.fill(0b11);
  for (auto& lambda : plan->lambda_traj) {
    lambda[2] = lambda[8] = 300.0;
    lambda[4] = lambda[10] = -300.0 * 0.05;  // 5 cm ahead of either sole's centre
  }
  rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
  snap.state_epoch = 3;
  snap.v[0] = 0.8;  // thrown forward
  for (LocomotionPhaseManager* m : {&off, &on, &probe}) {
    m->SetCommand(WalkCommand());
    m->RequestGait(2);
  }
  int swings = 0;
  int proposed = 0;
  rtc::mpc::ReferenceTrace trace;
  const auto step_of = [&](LocomotionPhaseManager& m, double t) {
    EXPECT_NE(Tick(m, snap, t).horizon, nullptr);
    EXPECT_TRUE(m.LastReferenceTrace(trace));
    return trace.step;
  };
  for (int k = 0; k < 120; ++k) {
    const double t = 5.0 + k * tu::kKinoDt;
    const PhaseContext a = Tick(off, snap, t);
    const PhaseContext b = Tick(on, snap, t);
    ASSERT_NE(a.horizon, nullptr);
    ASSERT_NE(b.horizon, nullptr);
    ASSERT_EQ(std::memcmp(a.horizon, b.horizon, sizeof(*a.horizon)), 0) << k;
    ASSERT_TRUE(off.LastReferenceTrace(trace));
    EXPECT_EQ(trace.step.why, rtc::mpc::StepDecisionReason::kOff);
    EXPECT_EQ(trace.step.schedule_revision, 0U);
    ASSERT_TRUE(on.LastReferenceTrace(trace));
    const rtc::mpc::StepDecision step = trace.step;
    const bool swing = b.horizon->stages[0].mode != 0b11;
    ASSERT_EQ(step.why == rtc::mpc::StepDecisionReason::kNoSwing, !swing) << k;
    static_cast<void>(step_of(probe, t));
    if (!swing) {
      continue;
    }
    ++swings;
    proposed += step.why == rtc::mpc::StepDecisionReason::kProposed ? 1 : 0;
    EXPECT_EQ(step.schedule_id, b.horizon->schedule_id);
    // A plan of another state stream is not this walk's; one of this stream
    // pushing at the toes brings the landing back.
    const double centre = step_of(probe, t).dx_free;
    plan->state_epoch = 4;
    probe.ObservePlan(*plan);
    EXPECT_EQ(step_of(probe, t).dx_free, centre) << k;
    plan->state_epoch = 3;
    probe.ObservePlan(*plan);
    EXPECT_LT(step_of(probe, t).dx_free, centre) << k;
    plan->state_epoch = 4;
    probe.ObservePlan(*plan);
  }
  EXPECT_GT(swings, 60);
  EXPECT_GT(proposed, 20);

  YAML::Node bad = tu::LocomotionYamlWithStepPlanner();
  bad["step_planner"].remove("cop_limit");
  EXPECT_EQ(LoadWith(bad), LocomotionPhaseError::kInvalidStepPlanner);
}

// A walk a step planner may cut, solved every 2 nodes on a state thrown to the
// swing side. The RT side follows each plan by the next solve, or none of the
// plans made with a cut (`follow` off).
class StepTimingTest : public LocomotionPhaseManagerTest {
 protected:
  void Start(LocomotionPhaseManager& m, int max_cut = 5) {
    YAML::Node cfg = tu::LocomotionYamlWithStepPlanner();
    cfg["step_planner"]["adjust_timing"] = true;
    cfg["step_planner"]["max_cut_nodes"] = max_cut;
    ASSERT_EQ(m.Load(cfg), LocomotionPhaseError::kNoError);
    ASSERT_TRUE(m.adjusts_timing());
    m.SetSupportStretch({.grace_s = 0.0, .max_s = 1.0});
    m.SetCommand(WalkCommand());
    m.SetPolicyEnabled(false);
    snap_ = tu::SnapshotAt(model_, stand_);
    index_ = 0;
    Solve(m);
    m.RequestGait(2);
  }

  /// One solve at `index_`, then 2 nodes on.
  rtc::mpc::StepDecision Solve(LocomotionPhaseManager& m) {
    t_ = 5.0 + static_cast<double>(index_) * tu::kKinoDt;
    EXPECT_NE(Tick(m, snap_, t_).horizon, nullptr) << index_;
    index_ += 2;
    rtc::mpc::ReferenceTrace trace;
    EXPECT_TRUE(m.LastReferenceTrace(trace));
    return trace.step;
  }

  /// On to the solve that cuts. The state is thrown forward from then on.
  rtc::mpc::StepDecision RunToCut(LocomotionPhaseManager& m) {
    for (int k = 0; k < 200; ++k) {
      snap_.v[0] = m.contact_modes().current_gait() == 2U ? 0.8 : 0.0;
      const rtc::mpc::StepDecision d = Solve(m);
      if (d.shift_nodes != 0) {
        return d;
      }
      snap_.contacts.schedule_revision = m.builder().active().schedule_revision;
    }
    ADD_FAILURE() << "no cut";
    return {};
  }

  [[nodiscard]] double TouchDown(const LocomotionPhaseManager& m) const {
    return m.contact_modes().schedule().event_time[0];
  }

  rtc::mpc::MPCStateSnapshot snap_{};
  std::int64_t index_{0};
  double t_{0.0};
};

// A state Build refuses moves nothing: the cut would outlive the tick.
TEST_F(StepTimingTest, ARefusedStateTakesNoCut) {
  LocomotionPhaseManager good(handler_, tu::ShippedContactNames());
  Start(good);
  static_cast<void>(RunToCut(good));
  const std::int64_t at = index_ - 2;
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  Start(m);
  while (index_ < at) {
    snap_.v[0] = m.contact_modes().current_gait() == 2U ? 0.8 : 0.0;
    ASSERT_EQ(Solve(m).shift_nodes, 0);
    snap_.contacts.schedule_revision = m.builder().active().schedule_revision;
  }
  const std::uint64_t revision = m.contact_modes().View().revision;
  rtc::mpc::MPCStateSnapshot bad = snap_;
  bad.v[0] = 0.8;
  bad.q[6] *= 1.01;
  EXPECT_EQ(Tick(m, bad, 5.0 + static_cast<double>(at) * tu::kKinoDt).horizon, nullptr);
  EXPECT_EQ(m.contact_modes().View().revision, revision);
}

TEST_F(StepTimingTest, ACutIsInTheSameTicksPlanAndStandsOnceFollowed) {
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  Start(m);
  const rtc::mpc::StepDecision cut = RunToCut(m);
  ASSERT_LT(cut.shift_nodes, 0);
  EXPECT_EQ(cut.shift_nodes, -cut.cut_nodes);
  EXPECT_EQ(cut.awaiting, 1);
  const double t_td = TouchDown(m);
  EXPECT_NEAR(t_td - t_, cut.remaining_s - cut.cut_nodes * tu::kKinoDt, 1e-9);
  const rtc::mpc::HorizonReference& h = m.builder().active();
  EXPECT_EQ(h.schedule_revision, cut.schedule_revision);
  EXPECT_EQ(h.schedule_id, m.contact_modes().schedule().schedule_id);
  const auto down = static_cast<std::size_t>(std::llround((t_td - t_) / tu::kKinoDt));
  EXPECT_NE(h.stages[down - 1].mode, 0b11U);
  EXPECT_EQ(h.stages[down].mode, 0b11U);
  // Followed: it stands, whatever is followed after.
  snap_.contacts.schedule_revision = cut.schedule_revision;
  snap_.v[0] = 0.0;
  const rtc::mpc::StepDecision next = Solve(m);
  EXPECT_LE(next.shift_nodes, 0);
  snap_.contacts.schedule_revision = 0;
  double last = TouchDown(m);
  while (last - t_ > 1.5 * tu::kKinoDt) {
    const rtc::mpc::StepDecision d = Solve(m);
    if (d.awaiting != 0) {
      break;  // cut again: that one is not followed
    }
    EXPECT_EQ(d.shift_nodes, 0);
  }
  EXPECT_LE(last, t_td + 1e-9);
}

// The plans made with the cut are refused, all of them: the schedule goes back
// to the touch-down of the plan followed, and not before the last solve whose
// plan could still have brought the cut.
TEST_F(StepTimingTest, ACutNeverFollowedIsTakenBackInTime) {
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  Start(m);
  const rtc::mpc::StepDecision cut = RunToCut(m);
  const double planned = t_ + cut.remaining_s;
  // The push is over: the solve that takes the cut back has no reason for another.
  snap_.v[0] = 0.0;
  int waited = 0;
  for (;; ++waited) {
    ASSERT_LT(waited, 8);
    const double left = TouchDown(m) - (t_ + 2.0 * tu::kKinoDt);
    const rtc::mpc::StepDecision d = Solve(m);
    if (left > 2.0 * tu::kKinoDt + 1e-6) {
      EXPECT_EQ(d.shift_nodes, 0);
      EXPECT_EQ(d.awaiting, 1);
      continue;
    }
    EXPECT_GT(d.shift_nodes, 0);
    break;
  }
  EXPECT_GT(waited, 0);
  EXPECT_NEAR(TouchDown(m), planned, 1e-9);
}

// Cuts that stand and cuts taken back: the swing foot's reference has no jump —
// node 0 is where the last solve's plan had the foot by then, and where a cut is
// taken back, the last plan before it, which is the one followed.
TEST_F(StepTimingTest, TheSwingFootGoesOnFromWhereItsReferenceWas) {
  for (const bool followed : {true, false}) {
    SCOPED_TRACE(followed);
    LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
    Start(m);
    rtc::mpc::HorizonReference before{};
    rtc::mpc::HorizonReference uncut{};
    std::int64_t uncut_index = 0;
    int shifted = 0;
    int compared = 0;
    for (int k = 0; k < 240; ++k) {
      snap_.v[0] = m.contact_modes().current_gait() == 2U ? 0.8 : 0.0;
      const rtc::mpc::StepDecision d = Solve(m);
      const rtc::mpc::HorizonReference& now = m.builder().active();
      const std::uint32_t mode = now.stages[0].mode;
      shifted += d.shift_nodes != 0 ? 1 : 0;
      const std::int64_t index = index_ - 2;
      if (d.shift_nodes < 0) {
        std::memcpy(&uncut, &before, sizeof(uncut));
        uncut_index = index - 2;
      }
      const rtc::mpc::HorizonReference& from = d.shift_nodes > 0 ? uncut : before;
      const auto n = static_cast<std::size_t>(d.shift_nodes > 0 ? index - uncut_index : 2);
      if (k > 0 && mode != 0b11U && from.stages[n].mode == mode && from.stages[1].mode == mode) {
        const std::size_t foot = mode == 0b01U ? 1 : 0;
        for (std::size_t i = 0; i < 3; ++i) {
          EXPECT_NEAR(now.stages[0].contact_pose[7 * foot + i],
                      from.stages[n].contact_pose[7 * foot + i], i == 2 ? 2e-3 : 1e-9)
              << "solve " << k << ", axis " << i << ", shift " << d.shift_nodes;
          EXPECT_NEAR(now.stages[0].contact_twist[6 * foot + i],
                      from.stages[n].contact_twist[6 * foot + i], i == 2 ? 2e-2 : 1e-8)
              << "solve " << k << ", axis " << i << ", shift " << d.shift_nodes;
        }
        ++compared;
      }
      std::memcpy(&before, &now, sizeof(before));
      if (followed) {
        snap_.contacts.schedule_revision = now.schedule_revision;
      }
    }
    EXPECT_GT(shifted, 5);
    EXPECT_GT(compared, 60);
  }
}

// The wait of a landing brought forward lengthens the support it starts, and
// not the ones after it; that of any other landing does both.
TEST_F(StepTimingTest, ACutLandingsWaitIsNotExpectedOfTheNext) {
  for (const bool cut_one : {true, false}) {
    SCOPED_TRACE(cut_one);
    LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
    Start(m, cut_one ? 5 : 0);
    if (cut_one) {
      snap_.contacts.schedule_revision = RunToCut(m).schedule_revision;
    } else {
      while (m.contact_modes().current_gait() != 2U || m.contact_modes().schedule().mode[0] == 3U) {
        Solve(m);
      }
    }
    snap_.v[0] = 0.0;  // nothing more to cut
    const auto standing = [&m] { return m.contact_modes().schedule().mode[0] == 3U; };
    const auto solve = [&](double t_td) {
      const double t = 5.0 + static_cast<double>(index_) * tu::kKinoDt;
      if (t > t_td - 1e-6) {
        snap_.contacts.landings[0] = {.wait_s = 0.03,
                                      .contact = 0,
                                      .end = rtc::mpc::LandingEnd::kLoaded,
                                      .since_s = t - t_td};
      }
      Solve(m);
    };
    double t_td = 0.0;
    while (!standing()) {
      ASSERT_EQ(m.stretched_nodes(), 0);
      t_td = TouchDown(m);  // maybe cut again
      solve(t_td);
    }
    EXPECT_EQ(m.stretched_nodes(), 1) << "its own support";
    while (standing()) {
      EXPECT_EQ(m.stretched_nodes(), 1);
      solve(t_td);
    }
    EXPECT_EQ(m.stretched_nodes(), cut_one ? 1 : 2) << "the next one";
  }
}

TEST_F(LocomotionPhaseManagerTest, ACommandFromAnotherThreadReachesTheNextUpdate) {
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  ASSERT_EQ(m.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
  const rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
  std::thread([&] { m.SetCommand(WalkCommand(7)); }).join();
  const PhaseContext ctx = Tick(m, snap, 3.0);
  ASSERT_NE(ctx.horizon, nullptr);
  EXPECT_EQ(m.command().sequence, 7U);
  EXPECT_TRUE(m.command().valid);
  EXPECT_EQ(ctx.horizon->command_sequence, 7U);

  // A writer storing while the owner ticks: every command read is one whole
  // store (its v_x matches its sequence) and the sequence never goes back.
  std::atomic<bool> stop{false};
  std::thread writer([&] {
    for (std::uint64_t k = 8; !stop.load(std::memory_order_relaxed); ++k) {
      FilteredCommand c = WalkCommand(k);
      c.v_x = 1e-4 * static_cast<double>(k % 4000);
      m.SetCommand(c);
    }
  });
  std::uint64_t last = 7;
  int torn = 0;
  int back = 0;
  for (int i = 0; i < 200; ++i) {
    static_cast<void>(Tick(m, snap, 3.0 + 0.01 * (i + 1)));
    const FilteredCommand& c = m.command();
    // (sequence 7 is the command stored before the writer started)
    torn += c.sequence != 7 && c.v_x != 1e-4 * static_cast<double>(c.sequence % 4000);
    back += c.sequence < last;
    last = c.sequence;
  }
  stop.store(true, std::memory_order_relaxed);
  writer.join();
  EXPECT_EQ(torn, 0);
  EXPECT_EQ(back, 0);
  EXPECT_GT(last, 7U);
}

TEST_F(LocomotionPhaseManagerTest, RequestsReachTheScheduler) {
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  ASSERT_EQ(m.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
  m.SetCommand(WalkCommand());
  const rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
  ASSERT_NE(Tick(m, snap, 5.0).horizon, nullptr);
  EXPECT_TRUE(m.contact_modes().policy_enabled());

  m.SetPolicyEnabled(false);
  EXPECT_FALSE(m.contact_modes().policy_enabled());
  m.SetPolicyEnabled(true);
  EXPECT_TRUE(m.contact_modes().policy_enabled());

  // A forced gait: committed at the next tick (policy off), running after
  // its switch.
  m.ForcePhase(1);
  EXPECT_FALSE(m.contact_modes().policy_enabled());
  ASSERT_NE(Tick(m, snap, 5.1).horizon, nullptr);
  EXPECT_EQ(m.contact_modes().target_gait(), 1U);
  ASSERT_NE(Tick(m, snap, 8.0).horizon, nullptr);
  EXPECT_EQ(m.CurrentPhaseId(), 1);
  EXPECT_EQ(m.CurrentPhaseName(), "slow_walk");
  m.RequestGait(2);
  ASSERT_NE(Tick(m, snap, 8.1).horizon, nullptr);
  EXPECT_EQ(m.contact_modes().target_gait(), 2U);

  // A reset re-anchors gait 0.
  const std::uint64_t epoch = m.contact_modes().schedule().epoch;
  m.RequestReset();
  ASSERT_NE(Tick(m, snap, 8.2).horizon, nullptr);
  EXPECT_GT(m.contact_modes().schedule().epoch, epoch);
  EXPECT_EQ(m.CurrentPhaseId(), 0);

  m.ForcePhase(-1);  // dropped
  ASSERT_NE(Tick(m, snap, 8.3).horizon, nullptr);
  EXPECT_EQ(m.CurrentPhaseId(), 0);
}

// The snapshot's support extension on the shipped walk, as the lock-step runs
// it (a solve every 2 nodes): 20 control ticks of 2 ms (0.04 s) are 2 nodes.
// Against the same run without it, solved on the touch-down's node: the
// touch-down's node and all before it keep their mode; the 2 nodes from the
// planned lift-off on are full support, and the foot that was to lift has its
// sole at rest there (no swing reference); every node after them is the
// plan's 2 nodes earlier. Asked again it adds nothing.
TEST_F(LocomotionPhaseManagerTest, TheSnapshotsExtensionLengthensTheSupportAfterTheTouchDown) {
  const double dt = tu::kKinoDt;
  constexpr std::uint32_t kFull = 0b11U;
  LocomotionPhaseManager plain(handler_, tu::ShippedContactNames());
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
  for (LocomotionPhaseManager* p : {&plain, &m}) {
    ASSERT_EQ(p->Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
    p->SetCommand(WalkCommand());
    p->SetPolicyEnabled(false);
    ASSERT_NE(Tick(*p, snap, 5.0).horizon, nullptr);
    p->RequestGait(2);
  }
  m.SetSupportStretch({.grace_s = 0.0, .max_s = 1.0});
  // On to a tick whose node 0 is a touch-down's.
  std::int64_t index = 1;
  std::uint32_t before = kFull;
  for (;; ++index) {
    ASSERT_LT(index, 400);
    const double t = plain.grid().Time(index);
    ASSERT_NE(Tick(plain, snap, t).horizon, nullptr);
    const std::uint32_t mode = plain.builder().active().stages[0].mode;
    if (plain.contact_modes().current_gait() == 2U && !plain.contact_modes().switch_pending() &&
        mode == kFull && before != kFull) {
      break;
    }
    before = mode;
    ASSERT_NE(Tick(m, snap, t).horizon, nullptr);
  }
  const double t = plain.grid().Time(index);
  rtc::mpc::MPCStateSnapshot late = snap;
  late.contacts.waiting_s = 0.04;
  ASSERT_NE(Tick(m, late, t).horizon, nullptr);
  EXPECT_EQ(m.stretched_nodes(), 2);
  const rtc::mpc::HorizonReference& was = plain.builder().active();
  const rtc::mpc::HorizonReference& now = m.builder().active();
  std::uint32_t lift = 0;
  while (lift < was.n_stages && was.stages[lift].mode == kFull) {
    ++lift;
  }
  ASSERT_EQ(lift, 3U) << "0.105 s of support";
  const std::size_t foot = (was.stages[lift].mode & 1U) == 0 ? 0 : 1;
  for (std::uint32_t k = 0; k < now.n_stages; ++k) {
    const std::uint32_t expect =
        k < lift ? was.stages[k].mode : (k < lift + 2 ? kFull : was.stages[k - 2].mode);
    EXPECT_EQ(now.stages[k].mode, expect) << "node " << k;
  }
  for (std::uint32_t k = lift; k < lift + 2; ++k) {
    for (std::size_t i = 0; i < 6; ++i) {
      EXPECT_EQ(now.stages[k].contact_twist[foot * 6 + i], 0.0) << "node " << k;
    }
    for (std::size_t i = 0; i < 7; ++i) {
      EXPECT_EQ(now.stages[k].contact_pose[foot * 7 + i], now.stages[0].contact_pose[foot * 7 + i])
          << "node " << k;
    }
  }
  // The next solve: the same total again, then more, then none.
  ASSERT_NE(Tick(m, late, t + 2.0 * dt).horizon, nullptr);
  EXPECT_EQ(m.stretched_nodes(), 2) << "counted once";
  late.contacts.waiting_s = 0.072;
  ASSERT_NE(Tick(m, late, t + 4.0 * dt).horizon, nullptr);
  EXPECT_EQ(m.stretched_nodes(), 3) << "a longer wait: only what it adds";
  EXPECT_EQ(m.builder().active().stages[1].mode, kFull);
  EXPECT_NE(m.builder().active().stages[2].mode, kFull) << "3 + 3 nodes after the touch-down";
  for (const double none : {0.0, -0.1, std::numeric_limits<double>::quiet_NaN(), 1e-10}) {
    late.contacts.waiting_s = none;
    ASSERT_NE(Tick(m, late, t + 7.0 * dt).horizon, nullptr);
    EXPECT_EQ(m.stretched_nodes(), 3) << none;
  }
  // A longer wait under the rule off: none.
  m.SetSupportStretch({});
  late.contacts.waiting_s = 0.5;
  ASSERT_NE(Tick(m, late, t + 7.0 * dt).horizon, nullptr);
  EXPECT_EQ(m.stretched_nodes(), 3);
}

// The longest of the wait under way and the last two, within the bounds.
TEST(SupportExtension, IsTheLongestWaitPastTheGraceUpToTheMost) {
  constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
  constexpr double kInf = std::numeric_limits<double>::infinity();
  const auto extension = [](double waiting, double last, double before,
                            rtc::mpc::SupportStretch rule = {.grace_s = 0.02, .max_s = 0.14}) {
    rtc::mpc::ContactFacts facts;
    facts.waiting_s = waiting;
    facts.landings[0].wait_s = last;
    facts.landings[1].wait_s = before;
    return rtc::mpc::SupportExtension(facts, rule);
  };
  EXPECT_EQ(extension(0.0, 0.0, 0.0), 0.0);
  EXPECT_EQ(extension(0.02, 0.01, 0.02), 0.0);
  EXPECT_EQ(extension(0.022, 0.0, 0.0), 0.022);
  EXPECT_EQ(extension(0.03, 0.05, 0.04), 0.05);
  EXPECT_EQ(extension(0.0, 0.0, 0.06), 0.06);
  EXPECT_EQ(extension(0.2, 0.0, 0.0), 0.14);
  EXPECT_EQ(extension(kNan, 0.05, kInf), 0.05);
  EXPECT_EQ(extension(0.1, 0.1, 0.1, {}), 0.0);
  EXPECT_EQ(extension(0.1, 0.1, 0.1, {.grace_s = 0.0, .max_s = kNan}), 0.0);
}

// The scheduler's measured velocity: the LOCAL linear velocity on the
// yaw-aligned axes and the world yaw rate.
TEST(LocomotionPhaseManagerVelocity, TheSnapshotVelocityOnTheYawAlignedAxes) {
  rtc::mpc::MPCStateSnapshot s{};
  s.nq = 7;
  s.nv = 6;
  // A yawed base: the yaw-aligned axes are its own.
  const double psi = 0.3;
  s.q[3] = 0.0;
  s.q[4] = 0.0;
  s.q[5] = std::sin(0.5 * psi);
  s.q[6] = std::cos(0.5 * psi);
  s.v[0] = 0.2;
  s.v[1] = 0.1;
  s.v[2] = 0.05;
  s.v[5] = 0.4;
  rtc::mpc::PlanarVelocity m = LocomotionPhaseManager::MeasuredPlanarVelocity(s);
  EXPECT_NEAR(m.v_x, 0.2, 1e-15);
  EXPECT_NEAR(m.v_y, 0.1, 1e-15);
  EXPECT_NEAR(m.omega_z, 0.4, 1e-15);

  // A pitched base (θ about its y): a forward LOCAL velocity is cos θ forward
  // on the ground, and a LOCAL x rotation adds −sin θ to the world yaw rate.
  const double theta = 0.2;
  s.q[4] = std::sin(0.5 * theta);
  s.q[5] = 0.0;
  s.q[6] = std::cos(0.5 * theta);
  s.v = {};
  s.v[0] = 1.0;
  s.v[3] = 1.0;
  m = LocomotionPhaseManager::MeasuredPlanarVelocity(s);
  EXPECT_NEAR(m.v_x, std::cos(theta), 1e-15);
  EXPECT_NEAR(m.v_y, 0.0, 1e-15);
  EXPECT_NEAR(m.omega_z, -std::sin(theta), 1e-15);

  s.q = {};  // no rotation at all
  m = LocomotionPhaseManager::MeasuredPlanarVelocity(s);
  EXPECT_EQ(m.v_x, 0.0);
  EXPECT_EQ(m.omega_z, 0.0);
}

// Both soles on one surface (the shipped stand): the reference is the plan of
// that one surface — every stance sole on it, the base the commanded height
// over it, a swing from it to it. A flat floor needs no configured height.
TEST_F(LocomotionPhaseManagerTest, SolesOnOneSurfaceGiveThatSurfacesPlan) {
  const Eigen::VectorXd stand = tu::ShippedStand(model_);
  pinocchio::Data data(model_);
  pinocchio::framesForwardKinematics(model_, data, stand);
  double sole[2];
  for (std::size_t c = 0; c < 2; ++c) {
    sole[c] = data.oMf[static_cast<pinocchio::FrameIndex>(handler_.contact_frames()[c].frame_id)]
                  .translation()[2];
  }
  ASSERT_NEAR(sole[0], sole[1], 1e-12);
  const double surface = 0.5 * (sole[0] + sole[1]);
  const tu::ShippedWalkWindow window(model_, handler_, stand, 2.0, 0.5);
  const rtc::mpc::HorizonReference& h = window.horizon();
  const rtc::mpc::SwingConfig swing = tu::ShippedSwing();
  double apex = -1.0;
  int swing_nodes = 0;
  for (std::uint32_t k = 0; k < h.n_stages; ++k) {
    const rtc::mpc::StageReference& st = h.stages[k];
    ASSERT_NEAR(st.q[2], surface + window.cmd.base_height, 1e-12) << k;
    for (std::size_t c = 0; c < 2; ++c) {
      const double z = st.contact_pose[7 * c + 2];
      if ((st.mode & (1U << c)) != 0) {
        ASSERT_NEAR(z, surface, 1e-12) << k << " " << c;
      } else {
        ASSERT_GE(z, surface + swing.touch_down_offset - 1e-12) << k << " " << c;
        apex = std::max(apex, z - surface);
        ++swing_nodes;
      }
    }
  }
  ASSERT_GT(swing_nodes, 0);
  // The apex of the single-surface plan: the lower end + the swing height (a node may miss it).
  EXPECT_LE(apex, swing.touch_down_offset + swing.height + 1e-12);
  EXPECT_GT(apex, 0.5 * swing.height);
}

}  // namespace
