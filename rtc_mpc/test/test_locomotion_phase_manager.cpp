/// @file test_locomotion_phase_manager.cpp
/// @brief The gait phase manager on the public G1 with the shipped walk: its
///        loader (every refusal), the context it hands the OCP (the horizon
///        equal byte for byte to the scheduler and builder driven directly
///        with the same inputs, accepted by the kinodynamic OCP), the ticks
///        that give no horizon, the command slot written from another thread,
///        the step timing and stand step rules,
///        the forwarded requests, the measured planar velocity, and the node
///        grid the tick time is quantised to (node times from the grid index,
///        a node's time and mode the same on every tick that holds it, and a
///        tick time of whole nanoseconds given the integer cell and offset).

#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/ocp/kinodynamic_ocp.hpp"
#include "rtc_mpc/ocp/kinodynamic_ocp_config.hpp"
#include "rtc_mpc/phase/locomotion_phase_manager.hpp"
#include "rtc_mpc/reference/gait_scheduler.hpp"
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
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

namespace tu = rtc::mpc::test_utils;
using rtc::mpc::FilteredCommand;
using rtc::mpc::GaitSchedulerError;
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
  EXPECT_EQ(m.scheduler().table().n_gaits, 3U);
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

  rtc::mpc::GaitScheduler scheduler;
  rtc::mpc::StageReferenceBuilder builder;
  rtc::mpc::GaitTable table;
  ASSERT_EQ(
      rtc::mpc::LoadGaitTable(YAML::Load(tu::kShippedGaitYaml), tu::ShippedContactNames(), table),
      rtc::mpc::GaitTableError::kNoError);
  ASSERT_EQ(scheduler.Init(table, tu::kKinoNodes * tu::kKinoDt), GaitSchedulerError::kNoError);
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
              GaitSchedulerError::kNoError);
    ASSERT_EQ(builder.Build(scheduler, snap, cmd, grid, index), ReferenceError::kNoError);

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
    bad += !(m.scheduler().schedule().t0 == t0);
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
    if (have_prev && m.scheduler().current_gait() == 2U && !m.scheduler().switch_pending()) {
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
  EXPECT_EQ(m.scheduler().schedule().t0, 1.0) << "the scheduler advanced";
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
  EXPECT_TRUE(m.scheduler().policy_enabled());

  m.SetPolicyEnabled(false);
  EXPECT_FALSE(m.scheduler().policy_enabled());
  m.SetPolicyEnabled(true);
  EXPECT_TRUE(m.scheduler().policy_enabled());

  // A forced gait: committed at the next tick (policy off), running after
  // its switch.
  m.ForcePhase(1);
  EXPECT_FALSE(m.scheduler().policy_enabled());
  ASSERT_NE(Tick(m, snap, 5.1).horizon, nullptr);
  EXPECT_EQ(m.scheduler().target_gait(), 1U);
  ASSERT_NE(Tick(m, snap, 8.0).horizon, nullptr);
  EXPECT_EQ(m.CurrentPhaseId(), 1);
  EXPECT_EQ(m.CurrentPhaseName(), "slow_walk");
  m.RequestGait(2);
  ASSERT_NE(Tick(m, snap, 8.1).horizon, nullptr);
  EXPECT_EQ(m.scheduler().target_gait(), 2U);

  // A reset re-anchors gait 0.
  const std::uint64_t epoch = m.scheduler().schedule().epoch;
  m.RequestReset();
  ASSERT_NE(Tick(m, snap, 8.2).horizon, nullptr);
  EXPECT_GT(m.scheduler().schedule().epoch, epoch);
  EXPECT_EQ(m.CurrentPhaseId(), 0);

  m.ForcePhase(-1);  // dropped
  ASSERT_NE(Tick(m, snap, 8.3).horizon, nullptr);
  EXPECT_EQ(m.CurrentPhaseId(), 0);
}

// The snapshot's clock hold: whole nodes, rounded down (a hold a hair short
// of a node is on it), each gain moving the scheduler's tiling by that many
// node intervals. A hold that goes down (the RT side's count started anew) is
// counted from there; one seen unchanged drops its part short of a node; a
// reset counts it anew.
TEST_F(LocomotionPhaseManagerTest, TheSnapshotsClockHoldRunsTheGaitWholeNodesLater) {
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  ASSERT_EQ(m.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
  m.SetCommand(WalkCommand());
  const double dt = m.dt();
  rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
  snap.schedule_delay_s = 0.3;  // what the RT side held before: not this stream's
  ASSERT_NE(Tick(m, snap, 5.0).horizon, nullptr);
  rtc::mpc::GaitPhaseInfo info;
  ASSERT_TRUE(m.scheduler().PhaseInfo(info));
  const double anchor0 = info.anchor;
  EXPECT_EQ(m.held_nodes(), 0);

  struct Step {
    double delay_s;
    std::int64_t held;
  };

  const Step steps[] = {
      {0.3 + 0.5 * dt, 0},          // half a node: none yet
      {0.3 + 1.4 * dt, 1},          // rounded down
      {0.3 + 2.0 * dt - 1e-10, 2},  // a hair short of a node: on it
      {0.0, 2},                     // the count started anew: nothing moves
      {1.2 * dt, 3},                // and goes on from there
      {1.2 * dt, 3},                // unchanged: its 0.2 node is dropped
      {2.1 * dt, 3},                // so 0.9 node more is none
      {3.0 * dt, 4},                // and 1.8 nodes one
  };
  double t = 5.0;
  for (const Step& st : steps) {
    snap.schedule_delay_s = st.delay_s;
    t += 0.07;
    ASSERT_NE(Tick(m, snap, t).horizon, nullptr) << st.delay_s;
    EXPECT_EQ(m.held_nodes(), st.held) << st.delay_s;
    ASSERT_TRUE(m.scheduler().PhaseInfo(info));
    EXPECT_NEAR(info.anchor, anchor0 + static_cast<double>(st.held) * dt, 1e-9) << st.delay_s;
  }
  m.RequestReset();
  snap.schedule_delay_s = 5.0;
  ASSERT_NE(Tick(m, snap, t + 0.07).horizon, nullptr);
  EXPECT_EQ(m.held_nodes(), 0) << "counted anew at the reset";
  snap.schedule_delay_s = 5.0 + dt;
  ASSERT_NE(Tick(m, snap, t + 0.14).horizon, nullptr);
  EXPECT_EQ(m.held_nodes(), 1);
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
  // On to a tick whose node 0 is a touch-down's.
  std::int64_t index = 1;
  std::uint32_t before = kFull;
  for (;; ++index) {
    ASSERT_LT(index, 400);
    const double t = plain.grid().Time(index);
    ASSERT_NE(Tick(plain, snap, t).horizon, nullptr);
    const std::uint32_t mode = plain.builder().active().stages[0].mode;
    if (plain.scheduler().current_gait() == 2U && !plain.scheduler().switch_pending() &&
        mode == kFull && before != kFull) {
      break;
    }
    before = mode;
    ASSERT_NE(Tick(m, snap, t).horizon, nullptr);
  }
  const double t = plain.grid().Time(index);
  rtc::mpc::MPCStateSnapshot late = snap;
  late.support_extension_s = 0.04;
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
  late.support_extension_s = 0.072;
  ASSERT_NE(Tick(m, late, t + 4.0 * dt).horizon, nullptr);
  EXPECT_EQ(m.stretched_nodes(), 3) << "a longer wait: only what it adds";
  EXPECT_EQ(m.builder().active().stages[1].mode, kFull);
  EXPECT_NE(m.builder().active().stages[2].mode, kFull) << "3 + 3 nodes after the touch-down";
  for (const double none : {0.0, -0.1, std::numeric_limits<double>::quiet_NaN(), 1e-10}) {
    late.support_extension_s = none;
    ASSERT_NE(Tick(m, late, t + 7.0 * dt).horizon, nullptr);
    EXPECT_EQ(m.stretched_nodes(), 3) << none;
  }
}

// The scheduler's measured velocity: the LOCAL linear velocity on the
// yaw-aligned axes and the world yaw rate.
// ── Step timing (the header's step 3c) ───────────────────────────────────────

constexpr const char* kStepTimingOn =
    "{enabled: true, dcm_outward_threshold: 0.02, cut_nodes: 4, min_swing_nodes: 8, "
    "lead_nodes: 2, arrival_delay: 0.07}";

YAML::Node WithStepTiming(const char* section) {
  YAML::Node n = tu::ShippedLocomotionYaml();
  n["step_timing"] = YAML::Load(section);
  return n;
}

TEST_F(LocomotionPhaseManagerTest, StepTimingIsOptionalAndRefusedNextToAnAcceptedTwin) {
  EXPECT_EQ(LoadWith(WithStepTiming(kStepTimingOn)), LocomotionPhaseError::kNoError);
  const auto with = [](const char* key, const char* value) {
    YAML::Node n = WithStepTiming(kStepTimingOn);
    n["step_timing"][key] = YAML::Load(value);
    return n;
  };
  EXPECT_EQ(LoadWith(with("enabled", "false")), LocomotionPhaseError::kNoError);
  EXPECT_EQ(LoadWith(with("min_swing_nodes", "3")), LocomotionPhaseError::kNoError)
      << "0.105 s: the table's shortest phase";
  for (const auto& [key, value] : std::vector<std::pair<const char*, const char*>>{
           {"min_swing_nodes", "2"},  // 0.07 s: under the shortest phase
           {"cut_nodes", "0"},
           {"lead_nodes", "0"},
           {"cut_nodes", "1.5"},
           {"arrival_delay", "-0.01"},
           {"dcm_outward_threshold", ".nan"},
           {"enabled", "1.0"},
           {"spare", "1"}}) {
    EXPECT_EQ(LoadWith(with(key, value)), LocomotionPhaseError::kInvalidStepTiming)
        << key << ": " << value;
  }
  for (const char* key : {"enabled", "dcm_outward_threshold", "cut_nodes", "min_swing_nodes",
                          "lead_nodes", "arrival_delay"}) {
    YAML::Node n = WithStepTiming(kStepTimingOn);
    n["step_timing"].remove(key);
    EXPECT_EQ(LoadWith(n), LocomotionPhaseError::kInvalidStepTiming) << key;
  }
  // Off, the values are still read; the setup checks are the enabled rule's.
  YAML::Node off = with("enabled", "false");
  off["step_timing"]["min_swing_nodes"] = 2;
  EXPECT_EQ(LoadWith(off), LocomotionPhaseError::kNoError);
}

class StepTimingTest : public LocomotionPhaseManagerTest {
 protected:
  static constexpr std::uint32_t kFull = 0b11U;

  /// Managers walking (gait 2) in step, on to the first tick whose node 0 has
  /// `stance` alone down; returns that tick's grid index.
  std::int64_t WalkTo(const std::vector<LocomotionPhaseManager*>& all, std::uint32_t stance) {
    const rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
    for (LocomotionPhaseManager* p : all) {
      p->SetCommand(WalkCommand());
      p->SetPolicyEnabled(false);
      EXPECT_NE(Tick(*p, snap, 5.0).horizon, nullptr);
      p->RequestGait(2);
    }
    for (std::int64_t index = 1; index < 400; ++index) {
      const double t = all.front()->grid().Time(index);
      for (LocomotionPhaseManager* p : all) {
        EXPECT_NE(Tick(*p, snap, t).horizon, nullptr);
      }
      const LocomotionPhaseManager& m = *all.front();
      if (m.scheduler().current_gait() == 2U && !m.scheduler().switch_pending() &&
          m.builder().active().stages[0].mode == (1U << stance)) {
        return index;
      }
    }
    ADD_FAILURE() << "no single support of contact " << stance;
    return 0;
  }

  /// The standing snapshot with the base moving sideways at `v_y` (the base is level).
  [[nodiscard]] rtc::mpc::MPCStateSnapshot Pushed(double v_y) const {
    rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
    snap.v[1] = v_y;
    return snap;
  }

  /// +1 when contact `c` stands on the +y side of the other at the standing pose.
  [[nodiscard]] double Side(std::uint32_t c) const {
    pinocchio::Data data(model_);
    pinocchio::forwardKinematics(model_, data, stand_);
    std::array<double, 2> y{};
    for (std::size_t i = 0; i < 2; ++i) {
      const auto fid = static_cast<pinocchio::FrameIndex>(handler_.contact_frames()[i].frame_id);
      y[i] = pinocchio::updateFramePlacement(model_, data, fid).translation()[1];
    }
    return (y[c] > y[1 - c]) ? 1.0 : -1.0;
  }

  [[nodiscard]] static rtc::mpc::ReferenceTrace Trace(const LocomotionPhaseManager& m) {
    rtc::mpc::ReferenceTrace trace;
    EXPECT_TRUE(m.LastReferenceTrace(trace));
    return trace;
  }
};

// Off — the section absent or `enabled: false` — is the manager without it,
// and so is the rule enabled on a walk that never crosses the threshold.
TEST_F(StepTimingTest, OffAndNeverTriggeredGiveTheSameHorizonByteForByte) {
  LocomotionPhaseManager absent(handler_, tu::ShippedContactNames());
  LocomotionPhaseManager off(handler_, tu::ShippedContactNames());
  LocomotionPhaseManager on(handler_, tu::ShippedContactNames());
  YAML::Node off_yaml = WithStepTiming(kStepTimingOn);
  off_yaml["step_timing"]["enabled"] = false;
  ASSERT_EQ(absent.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
  ASSERT_EQ(off.Load(off_yaml), LocomotionPhaseError::kNoError);
  ASSERT_EQ(on.Load(WithStepTiming(kStepTimingOn)), LocomotionPhaseError::kNoError);
  const rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
  const std::int64_t from = WalkTo({&absent, &off, &on}, 0);
  int below = 0;
  for (std::int64_t index = from + 1; index < from + 100; ++index) {
    const double t = absent.grid().Time(index);
    const PhaseContext a = Tick(absent, snap, t);
    const PhaseContext b = Tick(off, snap, t);
    const PhaseContext c = Tick(on, snap, t);
    ASSERT_NE(a.horizon, nullptr);
    ASSERT_NE(b.horizon, nullptr);
    ASSERT_NE(c.horizon, nullptr);
    const std::size_t size = sizeof(rtc::mpc::HorizonReference);
    ASSERT_EQ(std::memcmp(a.horizon, b.horizon, size), 0) << "index " << index;
    ASSERT_EQ(std::memcmp(a.horizon, c.horizon, size), 0) << "index " << index;
    EXPECT_EQ(Trace(off).step_cut_nodes, -1);
    EXPECT_TRUE(std::isnan(Trace(off).step_dcm_outward));
    EXPECT_EQ(Trace(absent).step_cut_nodes, -1);
    below += Trace(on).step_cut_nodes == 0;
    EXPECT_LE(Trace(on).step_dcm_outward, 0.02);
  }
  EXPECT_EQ(below, 99) << "the rule ran on every tick and stayed under the threshold";
  EXPECT_EQ(on.cut_nodes(), 0);
}

// With one contact down and the centre of mass heading past it on its outward
// side, that contact's next swing comes down `cut_nodes` earlier — its lift-off
// where it was, the support after it as long — once; heading inward, nothing.
// For each contact, and with the swing leg crossed over to the stance side.
TEST_F(StepTimingTest, AnOutwardDcmShortensTheStanceContactsNextSwingOnce) {
  const double dt = tu::kKinoDt;
  const pinocchio::JointIndex left_roll = model_.getJointId("left_hip_roll_joint");
  const pinocchio::JointIndex right_roll = model_.getJointId("right_hip_roll_joint");
  ASSERT_LT(left_roll, static_cast<pinocchio::JointIndex>(model_.njoints));
  ASSERT_LT(right_roll, static_cast<pinocchio::JointIndex>(model_.njoints));
  for (const std::uint32_t stance : {0U, 1U}) {
    for (const bool crossed : {false, true}) {
      SCOPED_TRACE(::testing::Message() << "stance " << stance << ", crossed " << crossed);
      LocomotionPhaseManager plain(handler_, tu::ShippedContactNames());
      LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
      ASSERT_EQ(plain.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
      ASSERT_EQ(m.Load(WithStepTiming(kStepTimingOn)), LocomotionPhaseError::kNoError);
      const std::int64_t index = WalkTo({&plain, &m}, stance);
      ASSERT_GT(index, 0);
      const double side = Side(stance);
      rtc::mpc::MPCStateSnapshot out = Pushed(side * 1.0);
      rtc::mpc::MPCStateSnapshot in = Pushed(-side * 1.0);
      if (crossed) {
        // The swing leg's hip rolled 0.5 rad toward the stance leg: its sole is
        // past the stance sole's.
        const pinocchio::JointIndex roll = stance == 0 ? right_roll : left_roll;
        const auto iq = static_cast<std::size_t>(model_.joints[roll].idx_q());
        for (rtc::mpc::MPCStateSnapshot* s : {&out, &in}) {
          s->q[iq] += side * 0.5;
        }
      }

      double t = plain.grid().Time(index + 1);
      ASSERT_NE(Tick(m, in, t).horizon, nullptr);
      EXPECT_EQ(Trace(m).step_cut_nodes, 0) << "heading inward";
      EXPECT_LT(Trace(m).step_dcm_outward, 0.0);
      EXPECT_EQ(m.cut_nodes(), 0);
      ASSERT_NE(Tick(plain, out, t).horizon, nullptr);

      t = plain.grid().Time(index + 2);
      ASSERT_NE(Tick(plain, out, t).horizon, nullptr);
      ASSERT_NE(Tick(m, out, t).horizon, nullptr);
      const rtc::mpc::ReferenceTrace trace = Trace(m);
      EXPECT_EQ(trace.step_cut_nodes, 4);
      EXPECT_EQ(trace.step_cut_total, 4);
      EXPECT_EQ(m.cut_nodes(), 4);
      // The measure, from the state: world y is the level sole's lateral axis.
      {
        pinocchio::Data data(model_);
        const Eigen::Map<const Eigen::VectorXd> q(out.q.data(), model_.nq);
        const Eigen::Map<const Eigen::VectorXd> v(out.v.data(), model_.nv);
        pinocchio::centerOfMass(model_, data, q, v, false);
        const auto fid =
            static_cast<pinocchio::FrameIndex>(handler_.contact_frames()[stance].frame_id);
        const pinocchio::SE3 sole = pinocchio::updateFramePlacement(model_, data, fid);
        const Eigen::Vector3d d = data.com[0] - sole.translation();
        const double omega = std::sqrt(9.81 / d.z());
        const Eigen::Vector3d axis = sole.rotation().col(1);
        const double level = std::hypot(axis.x(), axis.y());
        const double y = (axis.x() * d.x() + axis.y() * d.y()) / level;
        const double vy = (axis.x() * data.vcom[0].x() + axis.y() * data.vcom[0].y()) / level;
        EXPECT_NEAR(trace.step_dcm_outward, side * (y + vy / omega) * std::exp(omega * 0.07), 1e-9);
        EXPECT_GT(trace.step_dcm_outward, 0.02);
      }

      // The stance contact's next swing in the plain horizon: lift-off at node
      // `lift`, touch-down at `land`.
      const rtc::mpc::HorizonReference& was = plain.builder().active();
      const rtc::mpc::HorizonReference& now = m.builder().active();
      const std::uint32_t bit = 1U << stance;
      std::uint32_t lift = 0;
      while (lift < was.n_stages && (was.stages[lift].mode & bit) != 0) {
        ++lift;
      }
      std::uint32_t land = lift;
      while (land < was.n_stages && (was.stages[land].mode & bit) == 0) {
        ++land;
      }
      ASSERT_LT(land + 4, was.n_stages);
      ASSERT_EQ(land - lift, 13U) << "the shipped swing";
      for (std::uint32_t k = 0; k + 4 < now.n_stages; ++k) {
        const std::uint32_t want = k < land - 4 ? was.stages[k].mode : was.stages[k + 4].mode;
        EXPECT_EQ(now.stages[k].mode, want) << "node " << k;
      }

      // Still over the threshold on the next tick: the cut stands, and no second one.
      t = plain.grid().Time(index + 3);
      ASSERT_NE(Tick(m, out, t).horizon, nullptr);
      EXPECT_EQ(Trace(m).step_cut_nodes, -4);
      EXPECT_EQ(m.cut_nodes(), 4);
      EXPECT_NEAR(m.scheduler().pending_cut(), 4 * dt, 1e-12);
    }
  }
}

// Over the threshold with both contacts down, the rule records it and waits.
TEST_F(StepTimingTest, InFullSupportTheRuleOnlyRecords) {
  LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
  ASSERT_EQ(m.Load(WithStepTiming(kStepTimingOn)), LocomotionPhaseError::kNoError);
  std::int64_t index = WalkTo({&m}, 0);
  ASSERT_GT(index, 0);
  const rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
  while (m.builder().active().stages[0].mode != kFull) {
    ++index;
    ASSERT_NE(Tick(m, snap, m.grid().Time(index)).horizon, nullptr);
  }
  // Contact 0 was down alone: contact 1 landed, contact 0 lifts next.
  ASSERT_NE(Tick(m, Pushed(Side(0) * 1.0), m.grid().Time(index + 1)).horizon, nullptr);
  EXPECT_EQ(Trace(m).step_cut_nodes, -2);
  EXPECT_GT(Trace(m).step_dcm_outward, 0.02);
  EXPECT_EQ(m.cut_nodes(), 0);
  EXPECT_EQ(m.scheduler().pending_cut(), 0.0);
}

// ── Stand step (the header's step 3d) ────────────────────────────────────────

constexpr const char* kStandStepOn =
    "{enabled: true, support_front: 0.2, support_back: 0.2, rearm_margin: 0.05, "
    "arrival_delay: 0.07, lead_nodes: 5, swing_nodes: 8, cooldown_nodes: 4, max_steps: 1}";

YAML::Node WithStandStep(const char* section) {
  YAML::Node n = tu::ShippedLocomotionYaml();
  n["stand_step"] = YAML::Load(section);
  return n;
}

TEST_F(LocomotionPhaseManagerTest, StandStepIsOptionalAndRefusedNextToAnAcceptedTwin) {
  EXPECT_EQ(LoadWith(WithStandStep(kStandStepOn)), LocomotionPhaseError::kNoError);
  const auto with = [](const char* key, const char* value) {
    YAML::Node n = WithStandStep(kStandStepOn);
    n["stand_step"][key] = YAML::Load(value);
    return n;
  };
  EXPECT_EQ(LoadWith(with("enabled", "false")), LocomotionPhaseError::kNoError);
  EXPECT_EQ(LoadWith(with("support_back", "0.0")), LocomotionPhaseError::kNoError);
  EXPECT_EQ(LoadWith(with("cooldown_nodes", "0")), LocomotionPhaseError::kNoError);
  EXPECT_EQ(LoadWith(with("max_steps", "8")), LocomotionPhaseError::kNoError);
  for (const auto& [key, value] : std::vector<std::pair<const char*, const char*>>{
           {"support_front", "-0.01"},
           {"support_back", ".nan"},
           {"rearm_margin", "0.0"},
           {"rearm_margin", "0.2"},  // twice it is the region's whole length
           {"arrival_delay", "-0.01"},
           {"arrival_delay", "1.5"},
           {"lead_nodes", "0"},
           {"swing_nodes", "0"},
           {"swing_nodes", "1.5"},
           {"cooldown_nodes", "-1"},
           {"max_steps", "0"},
           {"max_steps", "9"},
           {"enabled", "1.0"},
           {"spare", "1"}}) {
    EXPECT_EQ(LoadWith(with(key, value)), LocomotionPhaseError::kInvalidStandStep)
        << key << ": " << value;
  }
  for (const char* key :
       {"enabled", "support_front", "support_back", "rearm_margin", "arrival_delay", "lead_nodes",
        "swing_nodes", "cooldown_nodes", "max_steps"}) {
    YAML::Node n = WithStandStep(kStandStepOn);
    n["stand_step"].remove(key);
    EXPECT_EQ(LoadWith(n), LocomotionPhaseError::kInvalidStandStep) << key;
  }
}

class StandStepTest : public LocomotionPhaseManagerTest {
 protected:
  static constexpr std::uint32_t kFull = 0b11U;
  static constexpr double kT0 = 5.0;

  /// Managers standing in step (the policy off, a still command), the grid
  /// anchored at kT0 (index 0).
  void Stand(const std::vector<LocomotionPhaseManager*>& all) const {
    FilteredCommand still = WalkCommand();
    still.v_x = 0.0;
    const rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
    for (LocomotionPhaseManager* p : all) {
      p->SetCommand(still);
      p->SetPolicyEnabled(false);
      ASSERT_NE(Tick(*p, snap, kT0).horizon, nullptr);
    }
  }

  [[nodiscard]] PhaseContext TickAt(LocomotionPhaseManager& m,
                                    const rtc::mpc::MPCStateSnapshot& snap,
                                    std::int64_t index) const {
    return Tick(m, snap, m.grid().Time(index));
  }

  /// The standing snapshot with the base moving at (`v_x`, `v_y`); the base is
  /// level and faces world x.
  [[nodiscard]] rtc::mpc::MPCStateSnapshot Pushed(double v_x, double v_y = 0.0) const {
    rtc::mpc::MPCStateSnapshot snap = tu::SnapshotAt(model_, stand_);
    snap.v[0] = v_x;
    snap.v[1] = v_y;
    return snap;
  }

  /// The measure from the state: at the standing pose the soles are level and
  /// face world x, so the forward axis is world x and the lateral one world y.
  struct Measure {
    double forward;             ///< the DCM ahead of the soles' mean origin [m]
    std::uint32_t far_contact;  ///< the contact farther sideways from the DCM
  };

  [[nodiscard]] Measure MeasureOf(const rtc::mpc::MPCStateSnapshot& snap) const {
    pinocchio::Data data(model_);
    const Eigen::Map<const Eigen::VectorXd> q(snap.q.data(), model_.nq);
    const Eigen::Map<const Eigen::VectorXd> v(snap.v.data(), model_.nv);
    pinocchio::centerOfMass(model_, data, q, v, false);
    std::array<Eigen::Vector3d, 2> sole;
    for (std::size_t c = 0; c < 2; ++c) {
      const auto fid = static_cast<pinocchio::FrameIndex>(handler_.contact_frames()[c].frame_id);
      sole[c] = pinocchio::updateFramePlacement(model_, data, fid).translation();
    }
    const Eigen::Vector3d origin = 0.5 * (sole[0] + sole[1]);
    const Eigen::Vector3d d = data.com[0] - origin;
    const double omega = std::sqrt(9.81 / d.z());
    const double carry = std::exp(omega * 0.07) / omega;
    const double y = d.y() + data.vcom[0].y() * carry;
    Measure out{};
    out.forward = d.x() + data.vcom[0].x() * carry;
    out.far_contact = std::abs(y - sole[0].y()) >= std::abs(y - sole[1].y()) ? 0U : 1U;
    return out;
  }

  [[nodiscard]] static rtc::mpc::ReferenceTrace Trace(const LocomotionPhaseManager& m) {
    rtc::mpc::ReferenceTrace trace;
    EXPECT_TRUE(m.LastReferenceTrace(trace));
    return trace;
  }
};

// Off — the section absent or `enabled: false` — is the manager without it
// whatever the state; enabled, so is a DCM that stays inside the region. The
// twin: the push that the off managers ignore changes the enabled one's horizon.
TEST_F(StandStepTest, OffAndInsideGiveTheSameHorizonByteForByte) {
  LocomotionPhaseManager absent(handler_, tu::ShippedContactNames());
  LocomotionPhaseManager off(handler_, tu::ShippedContactNames());
  LocomotionPhaseManager on(handler_, tu::ShippedContactNames());
  YAML::Node off_yaml = WithStandStep(kStandStepOn);
  off_yaml["stand_step"]["enabled"] = false;
  ASSERT_EQ(absent.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
  ASSERT_EQ(off.Load(off_yaml), LocomotionPhaseError::kNoError);
  ASSERT_EQ(on.Load(WithStandStep(kStandStepOn)), LocomotionPhaseError::kNoError);
  Stand({&absent, &off, &on});
  const std::size_t size = sizeof(rtc::mpc::HorizonReference);
  const rtc::mpc::MPCStateSnapshot still = tu::SnapshotAt(model_, stand_);
  ASSERT_LT(std::abs(MeasureOf(still).forward), 0.15) << "standing is inside the region";
  for (std::int64_t index = 1; index < 40; ++index) {
    const PhaseContext a = TickAt(absent, still, index);
    const PhaseContext b = TickAt(off, still, index);
    const PhaseContext c = TickAt(on, still, index);
    ASSERT_NE(a.horizon, nullptr);
    ASSERT_NE(b.horizon, nullptr);
    ASSERT_NE(c.horizon, nullptr);
    ASSERT_EQ(std::memcmp(a.horizon, b.horizon, size), 0) << "index " << index;
    ASSERT_EQ(std::memcmp(a.horizon, c.horizon, size), 0) << "index " << index;
    EXPECT_EQ(Trace(absent).stand_step, -1);
    EXPECT_EQ(Trace(off).stand_step, -1);
    EXPECT_TRUE(std::isnan(Trace(off).stand_step_dcm));
    EXPECT_EQ(Trace(on).stand_step, 0);
    EXPECT_EQ(Trace(on).stand_step_outside_nodes, -1);
  }
  const rtc::mpc::MPCStateSnapshot pushed = Pushed(1.0);
  ASSERT_GT(MeasureOf(pushed).forward, 0.2);
  const PhaseContext a = TickAt(absent, pushed, 40);
  const PhaseContext b = TickAt(off, pushed, 40);
  const PhaseContext c = TickAt(on, pushed, 40);
  ASSERT_NE(a.horizon, nullptr);
  ASSERT_NE(b.horizon, nullptr);
  ASSERT_NE(c.horizon, nullptr);
  EXPECT_EQ(std::memcmp(a.horizon, b.horizon, size), 0);
  EXPECT_NE(std::memcmp(a.horizon, c.horizon, size), 0);
  EXPECT_EQ(off.stand_steps(), 0);
  EXPECT_EQ(on.stand_steps(), 1);
}

// The DCM past the region's front (or rear) edge puts one step of the contact
// farther sideways from it into standing — `lead_nodes` of full support, then
// `swing_nodes` with that contact off — once per excursion, and again only
// after the DCM was back inside and the cooldown is over.
TEST_F(StandStepTest, ADcmOutsideTheRegionStepsOncePerExcursion) {
  for (const double v_x : {1.0, -1.0}) {
    for (const double v_y : {0.3, -0.3}) {
      SCOPED_TRACE(::testing::Message() << "v_x " << v_x << ", v_y " << v_y);
      LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
      ASSERT_EQ(m.Load(WithStandStep(kStandStepOn)), LocomotionPhaseError::kNoError);
      Stand({&m});
      const rtc::mpc::MPCStateSnapshot still = tu::SnapshotAt(model_, stand_);
      const rtc::mpc::MPCStateSnapshot pushed = Pushed(v_x, v_y);
      const Measure want = MeasureOf(pushed);
      ASSERT_GT(std::abs(want.forward), 0.2);
      ASSERT_EQ(want.forward > 0.0, v_x > 0.0);

      ASSERT_NE(TickAt(m, still, 1).horizon, nullptr);
      EXPECT_EQ(Trace(m).stand_step, 0);
      EXPECT_NEAR(Trace(m).stand_step_dcm, MeasureOf(still).forward, 1e-9);

      ASSERT_NE(TickAt(m, pushed, 2).horizon, nullptr);
      {
        const rtc::mpc::ReferenceTrace trace = Trace(m);
        EXPECT_EQ(trace.stand_step, 1);
        EXPECT_EQ(trace.stand_step_total, 1);
        EXPECT_EQ(trace.stand_step_outside_nodes, 0);
        EXPECT_NEAR(trace.stand_step_dcm, want.forward, 1e-9);
        rtc::mpc::GaitScheduler::StepInfo step;
        ASSERT_TRUE(m.scheduler().PendingStep(step));
        EXPECT_EQ(step.contact, want.far_contact);
        const rtc::mpc::HorizonReference& ref = m.builder().active();
        const std::uint32_t swing = kFull & ~(1U << want.far_contact);
        ASSERT_GT(ref.n_stages, 13U);
        for (std::uint32_t k = 0; k < ref.n_stages; ++k) {
          EXPECT_EQ(ref.stages[k].mode, k >= 5 && k < 13 ? swing : kFull) << "node " << k;
        }
      }
      // Under way: no second step, through the tick of its touch-down (index 15).
      for (std::int64_t index = 3; index <= 15; ++index) {
        ASSERT_NE(TickAt(m, pushed, index).horizon, nullptr);
        EXPECT_EQ(Trace(m).stand_step, 2) << "index " << index;
        EXPECT_EQ(Trace(m).stand_step_outside_nodes, index - 2);
      }
      EXPECT_FALSE(m.scheduler().step_pending());
      // Still outside: this excursion's one step is used up.
      ASSERT_NE(TickAt(m, pushed, 16).horizon, nullptr);
      EXPECT_EQ(Trace(m).stand_step, -5);
      // Back inside, then outside again within the cooldown (it ends at index
      // 2 + 5 + 8 + 4 = 19), then after it.
      ASSERT_NE(TickAt(m, still, 17).horizon, nullptr);
      EXPECT_EQ(Trace(m).stand_step, 0);
      EXPECT_EQ(Trace(m).stand_step_outside_nodes, -1);
      ASSERT_NE(TickAt(m, pushed, 18).horizon, nullptr);
      EXPECT_EQ(Trace(m).stand_step, -5);
      EXPECT_EQ(m.stand_steps(), 1);
      ASSERT_NE(TickAt(m, pushed, 19).horizon, nullptr);
      EXPECT_EQ(Trace(m).stand_step, 1);
      EXPECT_EQ(Trace(m).stand_step_outside_nodes, 1);
      EXPECT_EQ(m.stand_steps(), 2);
    }
  }
}

// A step under way outlives the inhibit (it was right when it was asked for),
// and ends with the stand it belongs to: a state with another stand epoch drops
// it, before its lift-off and in the air alike. The reset flag alone does not do
// it: a solve on a state from before the restart can take the flag, and the next
// one, on such a state too, ask for a step again.
TEST_F(StandStepTest, AStepRunsOnUnderTheInhibitAndEndsWithItsStand) {
  const rtc::mpc::MPCStateSnapshot pushed = Pushed(1.0);
  for (const std::int64_t end : {3, 8}) {  // lead 5 nodes: before the lift-off, in the air
    SCOPED_TRACE("restart at index " + std::to_string(end));
    LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
    ASSERT_EQ(m.Load(WithStandStep(kStandStepOn)), LocomotionPhaseError::kNoError);
    Stand({&m});
    m.RequestReset();
    ASSERT_NE(TickAt(m, pushed, 1).horizon, nullptr);  // an old state takes the flag
    ASSERT_FALSE(m.scheduler().step_pending());
    ASSERT_NE(TickAt(m, pushed, 2).horizon, nullptr);  // and the next one steps
    ASSERT_TRUE(m.scheduler().step_pending());
    rtc::mpc::MPCStateSnapshot held = pushed;
    held.step_inhibit = true;
    for (std::int64_t index = 3; index < end; ++index) {
      ASSERT_NE(TickAt(m, held, index).horizon, nullptr);
      EXPECT_TRUE(m.scheduler().step_pending()) << "the inhibit alone, index " << index;
    }
    rtc::mpc::MPCStateSnapshot anew = held;
    ++anew.stand_epoch;
    ASSERT_NE(TickAt(m, anew, end).horizon, nullptr);
    EXPECT_FALSE(m.scheduler().step_pending());
    EXPECT_EQ(m.scheduler().schedule().n_events, 0U) << "both contacts on throughout";
    EXPECT_EQ(m.scheduler().schedule().mode[0], 0b11U);
    EXPECT_EQ(Trace(m).stand_step, -2);
    anew.step_inhibit = false;
    ASSERT_NE(TickAt(m, anew, end + 1).horizon, nullptr);
    EXPECT_EQ(Trace(m).stand_step, 1) << "free to step again: neither counted nor cooling down";
  }
}

// What keeps a DCM outside the region from stepping: the snapshot's inhibit
// (the horizon is the manager's without the rule), a gait with a stride or a
// pending switch, and a reset — which also drops the step under way.
TEST_F(StandStepTest, TheInhibitAGaitWithAStrideAndAResetKeepItFromStepping) {
  const std::size_t size = sizeof(rtc::mpc::HorizonReference);
  const rtc::mpc::MPCStateSnapshot pushed = Pushed(1.0);
  {
    LocomotionPhaseManager plain(handler_, tu::ShippedContactNames());
    LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
    ASSERT_EQ(plain.Load(tu::ShippedLocomotionYaml()), LocomotionPhaseError::kNoError);
    ASSERT_EQ(m.Load(WithStandStep(kStandStepOn)), LocomotionPhaseError::kNoError);
    Stand({&plain, &m});
    rtc::mpc::MPCStateSnapshot held = pushed;
    held.step_inhibit = true;
    for (std::int64_t index = 1; index < 4; ++index) {
      const PhaseContext a = TickAt(plain, held, index);
      const PhaseContext b = TickAt(m, held, index);
      ASSERT_NE(a.horizon, nullptr);
      ASSERT_NE(b.horizon, nullptr);
      EXPECT_EQ(std::memcmp(a.horizon, b.horizon, size), 0);
      EXPECT_EQ(Trace(m).stand_step, -2);
      EXPECT_EQ(Trace(m).stand_step_outside_nodes, index - 1);
    }
    EXPECT_EQ(m.stand_steps(), 0);
    ASSERT_NE(TickAt(m, pushed, 4).horizon, nullptr);  // the twin
    EXPECT_EQ(Trace(m).stand_step, 1);
    EXPECT_EQ(Trace(m).stand_step_outside_nodes, 3);
  }
  {
    LocomotionPhaseManager w(handler_, tu::ShippedContactNames());
    ASSERT_EQ(w.Load(WithStandStep(kStandStepOn)), LocomotionPhaseError::kNoError);
    Stand({&w});
    w.RequestGait(2);
    ASSERT_NE(TickAt(w, pushed, 1).horizon, nullptr);
    EXPECT_EQ(Trace(w).stand_step, -4) << "a gait request waits: the scheduler refuses the step";
    ASSERT_TRUE(w.scheduler().switch_pending());
    for (std::int64_t index = 2; index < 80; ++index) {
      ASSERT_NE(TickAt(w, pushed, index).horizon, nullptr);
      EXPECT_EQ(Trace(w).stand_step, -6) << "index " << index;
      EXPECT_TRUE(std::isnan(Trace(w).stand_step_dcm));
    }
    EXPECT_EQ(w.scheduler().current_gait(), 2U);
    EXPECT_EQ(w.stand_steps(), 0);
  }
  {
    LocomotionPhaseManager m(handler_, tu::ShippedContactNames());
    ASSERT_EQ(m.Load(WithStandStep(kStandStepOn)), LocomotionPhaseError::kNoError);
    Stand({&m});
    ASSERT_NE(TickAt(m, pushed, 1).horizon, nullptr);
    ASSERT_TRUE(m.scheduler().step_pending());
    m.RequestReset();
    ASSERT_NE(TickAt(m, pushed, 2).horizon, nullptr);
    EXPECT_EQ(Trace(m).stand_step, -6);
    EXPECT_FALSE(m.scheduler().step_pending());
    const rtc::mpc::HorizonReference& ref = m.builder().active();
    for (std::uint32_t k = 0; k < ref.n_stages; ++k) {
      EXPECT_EQ(ref.stages[k].mode, kFull) << "node " << k;
    }
    ASSERT_NE(TickAt(m, pushed, 3).horizon, nullptr);
    EXPECT_EQ(Trace(m).stand_step, 1) << "a new excursion, no cooldown left";
  }
}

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
