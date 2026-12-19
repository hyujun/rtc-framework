// RT-1 for TSIDController::Compute on a floating base: everything our code
// does on the tick — the formulation's assembly and the τ recovery — makes no
// heap allocation. ProxQP's own allocations inside the solve are a recorded,
// accepted violation (invariants.md §RT Path, known violation 4): counted and
// recorded here, not asserted to be zero.
//
// The gate is rtc_base's C-level malloc gate (it defines malloc in this
// executable, so it sees allocations made inside librtc_tsid, pinocchio and
// ProxQP too) — hence a binary of its own.
//
//   * assembly: a controller whose last constraint asks for one row more than
//     it reported stops after assembling everything else (kRowBudgetExceeded,
//     no solve) — that whole tick must allocate nothing;
//   * τ recovery: two identical controllers, run identically, then one
//     measures its formulation's Solve alone and the other a full Compute —
//     the same count means the recovery around the solve adds nothing.
//
// Both gates run on the WQP and on the HQP (#1015). The HQP's assembly gate
// moves a task's priority first, so that one level holds more tasks than on
// any earlier tick: its per-level index buffers are written in place on the
// tick and must have been sized at AddTask. That tick stops before the level
// loop, so a third HQP gate covers the per-level assembly: the HQP's Solve
// allocates exactly `levels` × what the WQP's single solve does — ProxQP's
// own count per solve, which does not depend on the problem's dimensions
// (both have equality and inequality rows) — so the cost, cascade and Jz
// assembly around each level adds nothing.

#include <gtest/gtest.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/multibody/data.hpp>
#pragma GCC diagnostic pop

#include "g1_fixture.hpp"
#include "g1_wqp_fixture.hpp"
#include "loco_wbc_fixture.hpp"
#include "rtc_base/testing/malloc_gate.hpp"
#include "rtc_tsid/constraints/contact_constraint.hpp"
#include "rtc_tsid/constraints/eom_constraint.hpp"
#include "rtc_tsid/constraints/friction_cone_constraint.hpp"
#include "rtc_tsid/constraints/joint_limit_constraint.hpp"
#include "rtc_tsid/constraints/torque_limit_constraint.hpp"
#include "rtc_tsid/controller/tsid_controller.hpp"
#include "rtc_tsid/tasks/posture_task.hpp"

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace rtc::tsid {
namespace {

using test::OneRowTooMany;

YAML::Node ControllerYaml(const char* formulation_type) {
  YAML::Node cfg;
  // The HQP runs on its solver defaults (10 outer iterations per level): they
  // converge this two-level stack on the first tick, checked when a raise to
  // 200 added in #1015 was found unnecessary (#1017).
  cfg["formulation_type"] = formulation_type;
  for (const char* foot : {test::kG1LeftFoot, test::kG1RightFoot}) {
    YAML::Node c;
    c["name"] = foot;
    c["frame"] = foot;
    c["type"] = "surface";
    c["mu"] = 0.7;
    c["n_faces"] = 4;
    c["patch_half_length_x"] = 0.12;
    c["patch_half_length_y"] = 0.05;
    c["torsional_friction_coeff"] = 0.5;
    cfg["contacts"].push_back(c);
  }
  return cfg;
}

// A G1 TSID stack on both feet: posture (one task per level 0..n−1) + eom,
// contact, friction, torque and joint limits; the state, cache and reference
// it is run with.
struct Rig {
  explicit Rig(bool trip_row_budget, const char* formulation_type = "wqp", int n_posture_tasks = 1,
               bool locomotion_terms = false) {
    model = test::SharedG1Model();
    info.Build(*model, YAML::Node{});
    YAML::Node cfg = ControllerYaml(formulation_type);
    if (locomotion_terms) {
      // The extra terms need more than the shipped 20 outer steps on a cold
      // start; the gate measures allocations, not the iteration budget.
      cfg["wqp"]["solver"]["max_iter"] = 200;
      cfg["wqp"]["solver"]["max_iter_in"] = 500;
    }
    mgr.Load(cfg, *model);
    ctrl.Init(*model, info, cfg);

    auto& f = ctrl.Formulation();
    for (int k = 0; k < n_posture_tasks; ++k) {
      auto posture = std::make_unique<PostureTask>();
      YAML::Node pcfg;
      pcfg["kp"] = 100.0;
      pcfg["kd"] = 20.0;
      pcfg["priority"] = k;
      posture->Init(*model, info, cache, pcfg);
      tasks.push_back(posture.get());
      f.AddTask(std::move(posture));
    }
    auto eom = std::make_unique<EomConstraint>();
    eom->Init(*model, info, cache, YAML::Node{});
    eom->SetContactManager(&mgr);
    f.AddConstraint(std::move(eom));
    // The locomotion terms (W6-F01 PR A): Baumgarte with latch, the torque
    // rate (needs an applied torque), the acceleration box.
    YAML::Node ccfg, tcfg, jcfg;
    if (locomotion_terms) {
      ccfg["baumgarte"]["kp"] = 10.0;
      ccfg["baumgarte"]["kd"] = 2.0;
      tcfg["rate_max"] = 1e5;  // ±200 N·m per tick: a bound the support change can meet
      tcfg["dt"] = 0.002;
      jcfg["acceleration_max"] = 500.0;
    }
    auto cc = std::make_unique<ContactConstraint>();
    cc->Init(*model, info, cache, ccfg);
    cc->SetContactManager(&mgr);
    f.AddConstraint(std::move(cc));
    auto fc = std::make_unique<FrictionConeConstraint>();
    fc->Init(*model, info, cache, YAML::Node{});
    fc->SetContactManager(&mgr);
    f.AddConstraint(std::move(fc));
    auto tl = std::make_unique<TorqueLimitConstraint>();
    tl->Init(*model, info, cache, tcfg);
    tl->SetContactManager(&mgr);
    f.AddConstraint(std::move(tl));
    auto jl = std::make_unique<JointLimitConstraint>();
    jl->Init(*model, info, cache, jcfg);
    f.AddConstraint(std::move(jl));
    if (trip_row_budget) {
      f.AddConstraint(std::make_unique<OneRowTooMany>());
    }

    cache.Init(model, ContactFrameIds(mgr));
    contacts.Init(mgr.max_contacts);
    contacts.SeedNormals(mgr);
    for (auto& c : contacts.contacts) {
      c.active = true;
    }
    contacts.RecomputeActive(mgr);

    state.q = pinocchio::neutral(*model);
    state.q(2) = 0.8;
    state.v = Eigen::VectorXd::Zero(model->nv);
    state.v(6 + 3) = 0.2;
    cache.Update(state.q, state.v);
    ref.Init(info.nq, info.nv, info.n_actuated, mgr.max_contact_vars);
    ref.q_des = state.q;
    ref.q_des.tail(info.n_actuated).array() += 0.05;
  }

  std::shared_ptr<const pinocchio::Model> model;
  RobotModelInfo info;
  ContactManagerConfig mgr;
  TSIDController ctrl;
  std::vector<TaskBase*> tasks;  // owned by the formulation
  PinocchioCache cache;
  ContactState contacts;
  ControlState state;
  ControlReference ref;
};

// Contract item 4 of the gate: it sees an allocation made inside a library.
TEST(TsidComputeMallocTest, TheGateSeesAllocationsMadeInsideALibrary) {
  const auto model = test::SharedG1Model();
  std::size_t count = 0;
  {
    rtc::testing::ScopedMallocGate gate;
    const pinocchio::Data data(*model);
    count = gate.count();
  }
  EXPECT_GT(count, 0U);
}

TEST(TsidComputeMallocTest, AssemblingTheQpAllocatesNothing) {
  Rig rig(/*trip_row_budget=*/true);
  for (int i = 0; i < 3; ++i) {
    (void)rig.ctrl.Compute(rig.state, rig.ref, rig.cache, rig.contacts);
  }
  std::size_t count = 0;
  int status = 0;
  {
    rtc::testing::ScopedMallocGate gate;
    status = rig.ctrl.Compute(rig.state, rig.ref, rig.cache, rig.contacts).qp_status;
    count = gate.count();
  }
  EXPECT_EQ(status, kRowBudgetExceeded) << "premise: every row assembled, then no solve";
  EXPECT_EQ(count, 0U);
}

// Every locomotion term on, on a tick that latches an anchor (contact 1 comes
// back active) with a previous valid torque bounding the rate: the recovery,
// the latch and the notification around the solve add nothing to ProxQP's own
// count (the twin rig measures its Solve alone on the same tick).
TEST(TsidComputeMallocTest, TheLocomotionTermsAddNothingOnAnEdgeTick) {
  Rig a(false, "wqp", 1, /*locomotion_terms=*/true);
  Rig b(false, "wqp", 1, /*locomotion_terms=*/true);
  for (Rig* r : {&a, &b}) {
    for (int i = 0; i < 3; ++i) {
      ASSERT_TRUE(r->ctrl.Compute(r->state, r->ref, r->cache, r->contacts).tau_valid);
    }
    r->contacts.contacts[1].active = false;
    r->contacts.RecomputeActive(r->mgr);
    ASSERT_TRUE(r->ctrl.Compute(r->state, r->ref, r->cache, r->contacts).tau_valid);
    r->contacts.contacts[1].active = true;  // the measured tick latches it again
    r->contacts.RecomputeActive(r->mgr);
  }
  std::size_t solve_only = 0;
  {
    rtc::testing::ScopedMallocGate gate;
    (void)a.ctrl.Formulation().Solve(a.cache, a.ref, a.contacts, a.info);
    solve_only = gate.count();
  }
  std::size_t compute = 0;
  bool valid = false;
  {
    rtc::testing::ScopedMallocGate gate;
    valid = b.ctrl.Compute(b.state, b.ref, b.cache, b.contacts).tau_valid;
    compute = gate.count();
  }
  EXPECT_TRUE(valid);
  EXPECT_EQ(compute, solve_only);
  RecordProperty("proxqp_solve_mallocs", std::to_string(solve_only));
}

// The humanoid QP the locomotion builder assembles (W6-F01 PR B: three SE3
// tasks, force, posture; PrimalDualLDLT): on the tick a foot leaves the ground
// (its task switches on, the force rows shrink, the reference kinematics run)
// UpdateReferences allocates nothing, and the whole Compute adds nothing to
// ProxQP's own count (the twin measures its Solve alone on the same tick).
TEST(TsidComputeMallocTest, TheLocomotionBuilderAddsNothingOnALiftOffTick) {
  test::LocoRig a, b;
  const Eigen::VectorXd q = test::QStand(*a.model);
  for (test::LocoRig* r : {&a, &b}) {
    r->Set(q, Eigen::VectorXd::Zero(r->model->nv));
    r->ref.v_des(6 + 9) = 0.3;
    r->ref.a_des(6 + 9) = 1.0;
    for (int i = 0; i < 3; ++i) {
      ASSERT_TRUE(r->Solve().tau_valid);
    }
    r->Release(1);
  }
  std::size_t update = 0;
  bool updated = false;
  std::size_t solve_only = 0;
  {
    rtc::testing::ScopedMallocGate gate;
    updated = a.b.UpdateReferences(a.ref, a.contacts);
    update = gate.count();
  }
  {
    rtc::testing::ScopedMallocGate gate;
    (void)a.b.Controller().Formulation().Solve(a.cache, a.ref, a.contacts, a.info);
    solve_only = gate.count();
  }
  std::size_t compute = 0;
  bool valid = false;
  {
    rtc::testing::ScopedMallocGate gate;
    valid = b.Solve().tau_valid;
    compute = gate.count();
  }
  EXPECT_TRUE(updated);
  EXPECT_TRUE(a.b.FootTask(1)->IsActive()) << "premise: the measured tick switched the task on";
  EXPECT_EQ(update, 0U);
  EXPECT_TRUE(valid);
  EXPECT_EQ(compute, solve_only);
  RecordProperty("proxqp_solve_mallocs_loco", std::to_string(solve_only));
}

TEST(TsidComputeMallocTest, TorqueRecoveryAroundTheSolveAllocatesNothing) {
  Rig a(/*trip_row_budget=*/false);
  Rig b(/*trip_row_budget=*/false);
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(a.ctrl.Compute(a.state, a.ref, a.cache, a.contacts).qp_converged);
    ASSERT_TRUE(b.ctrl.Compute(b.state, b.ref, b.cache, b.contacts).qp_converged);
  }

  std::size_t solve_only = 0;
  {
    rtc::testing::ScopedMallocGate gate;
    (void)a.ctrl.Formulation().Solve(a.cache, a.ref, a.contacts, a.info);
    solve_only = gate.count();
  }
  std::size_t compute = 0;
  bool converged = false;
  {
    rtc::testing::ScopedMallocGate gate;
    converged = b.ctrl.Compute(b.state, b.ref, b.cache, b.contacts).qp_converged;
    compute = gate.count();
  }
  ::testing::Test::RecordProperty("proxqp_allocations_per_solve", std::to_string(solve_only));
  EXPECT_TRUE(converged);
  EXPECT_EQ(compute, solve_only) << "the τ recovery around the solve allocated";
}

// HQP: after three ticks with the two posture tasks on levels 0 and 1, both
// move to level 1 — that level then holds two tasks, more than on any earlier
// tick — and the tick that rebuilds the level indices and assembles the
// shared constraint rows (then stops at the row budget, no solve) allocates
// nothing. A twin without the trip shows the move took effect: only level 1
// is solved.
TEST(TsidComputeMallocTest, HqpAssemblingTheQpAllocatesNothingWhenALevelGrows) {
  Rig rig(/*trip_row_budget=*/true, "hqp", /*n_posture_tasks=*/2);
  Rig twin(/*trip_row_budget=*/false, "hqp", /*n_posture_tasks=*/2);
  for (int i = 0; i < 3; ++i) {
    (void)rig.ctrl.Compute(rig.state, rig.ref, rig.cache, rig.contacts);
    ASSERT_EQ(twin.ctrl.Compute(twin.state, twin.ref, twin.cache, twin.contacts).solve_levels, 2);
  }
  rig.tasks[0]->SetPriority(1);
  twin.tasks[0]->SetPriority(1);
  const CommandOutput& moved = twin.ctrl.Compute(twin.state, twin.ref, twin.cache, twin.contacts);
  ASSERT_TRUE(moved.qp_converged);
  ASSERT_EQ(moved.solve_levels, 1) << "premise: level 0 is empty, level 1 holds both tasks";

  std::size_t count = 0;
  int status = 0;
  {
    rtc::testing::ScopedMallocGate gate;
    status = rig.ctrl.Compute(rig.state, rig.ref, rig.cache, rig.contacts).qp_status;
    count = gate.count();
  }
  EXPECT_EQ(status, kRowBudgetExceeded) << "premise: every row assembled, then no solve";
  EXPECT_EQ(count, 0U);
}

TEST(TsidComputeMallocTest, HqpLevelAssemblyAddsNothingToProxQpsOwnAllocations) {
  Rig wqp(/*trip_row_budget=*/false);
  Rig hqp(/*trip_row_budget=*/false, "hqp", /*n_posture_tasks=*/2);
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(wqp.ctrl.Compute(wqp.state, wqp.ref, wqp.cache, wqp.contacts).qp_converged);
    ASSERT_EQ(hqp.ctrl.Compute(hqp.state, hqp.ref, hqp.cache, hqp.contacts).solve_levels, 2);
  }
  std::size_t one_solve = 0;
  {
    rtc::testing::ScopedMallocGate gate;
    (void)wqp.ctrl.Formulation().Solve(wqp.cache, wqp.ref, wqp.contacts, wqp.info);
    one_solve = gate.count();
  }
  std::size_t two_levels = 0;
  int levels = 0;
  {
    rtc::testing::ScopedMallocGate gate;
    levels = hqp.ctrl.Formulation().Solve(hqp.cache, hqp.ref, hqp.contacts, hqp.info).levels_solved;
    two_levels = gate.count();
  }
  ASSERT_EQ(levels, 2);
  ASSERT_GT(one_solve, 0U) << "premise: ProxQP allocates inside a solve (known violation 4)";
  EXPECT_EQ(two_levels, 2 * one_solve) << "the per-level assembly around ProxQP allocated";
}

TEST(TsidComputeMallocTest, HqpTorqueRecoveryAroundTheSolveAllocatesNothing) {
  Rig a(/*trip_row_budget=*/false, "hqp", /*n_posture_tasks=*/2);
  Rig b(/*trip_row_budget=*/false, "hqp", /*n_posture_tasks=*/2);
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(a.ctrl.Compute(a.state, a.ref, a.cache, a.contacts).qp_converged);
    ASSERT_TRUE(b.ctrl.Compute(b.state, b.ref, b.cache, b.contacts).qp_converged);
  }

  std::size_t solve_only = 0;
  {
    rtc::testing::ScopedMallocGate gate;
    (void)a.ctrl.Formulation().Solve(a.cache, a.ref, a.contacts, a.info);
    solve_only = gate.count();
  }
  std::size_t compute = 0;
  bool converged = false;
  int levels = 0;
  {
    rtc::testing::ScopedMallocGate gate;
    const CommandOutput& out = b.ctrl.Compute(b.state, b.ref, b.cache, b.contacts);
    converged = out.qp_converged;
    levels = out.solve_levels;
    compute = gate.count();
  }
  ::testing::Test::RecordProperty("hqp_proxqp_allocations_per_solve", std::to_string(solve_only));
  EXPECT_TRUE(converged);
  EXPECT_EQ(levels, 2) << "premise: both levels were solved";
  EXPECT_EQ(compute, solve_only) << "the τ recovery around the solve allocated";
}

// The reset-μ warm start with zero inactive forces (the locomotion profile's
// pair) on the three kinds of tick it treats differently — a steady tick (the
// previous result with the proximal step reset), a lift-off (the zero rows
// switch on) and the tick after a miss (the equality-constrained start):
// UpdateReferences allocates nothing and Compute adds nothing to ProxQP's own
// count, measured on a twin's Solve alone.
TEST(TsidComputeMallocTest, TheResetMuWarmStartAddsNothingOnAnyKindOfTick) {
  YAML::Node wbq = YAML::Load(test::kLocoWbq);
  wbq["solver"]["warm_start"] = "previous_result_reset_mu";
  wbq["constraints"]["contact"]["inactive_lambda"] = "zero";
  enum class Kind { kSteady, kLiftOff, kAfterMiss };
  for (const Kind kind : {Kind::kSteady, Kind::kLiftOff, Kind::kAfterMiss}) {
    SCOPED_TRACE(static_cast<int>(kind));
    test::LocoRig a(wbq);
    test::LocoRig b(wbq);
    const Eigen::VectorXd q = test::QStand(*a.model);
    for (test::LocoRig* r : {&a, &b}) {
      r->Set(q, Eigen::VectorXd::Zero(r->model->nv));
      r->WeightOn({0, 1});
      for (int i = 0; i < 3; ++i) {
        ASSERT_TRUE(r->Solve().tau_valid);
      }
      if (kind == Kind::kLiftOff) {
        r->Release(1);
        r->WeightOn({0});
      } else if (kind == Kind::kAfterMiss) {
        r->ref.lambda_des(2) = std::numeric_limits<double>::quiet_NaN();
        const CommandOutput& miss = r->Solve();
        ASSERT_FALSE(miss.tau_valid);
        ASSERT_TRUE(miss.qp_non_finite) << "premise: the solve itself missed";
        r->WeightOn({0, 1});
      }
    }
    std::size_t update = 0;
    std::size_t solve_only = 0;
    bool warm = false;
    {
      rtc::testing::ScopedMallocGate gate;
      EXPECT_TRUE(a.b.UpdateReferences(a.ref, a.contacts));
      update = gate.count();
    }
    {
      rtc::testing::ScopedMallocGate gate;
      warm = a.b.Controller().Formulation().Solve(a.cache, a.ref, a.contacts, a.info).warm_started;
      solve_only = gate.count();
    }
    std::size_t compute = 0;
    bool valid = false;
    {
      rtc::testing::ScopedMallocGate gate;
      valid = b.Solve().tau_valid;
      compute = gate.count();
    }
    EXPECT_EQ(warm, kind != Kind::kAfterMiss) << "premise: the start this kind of tick takes";
    EXPECT_EQ(update, 0U);
    EXPECT_TRUE(valid);
    EXPECT_EQ(compute, solve_only);
    const char* names[] = {"steady", "lift_off", "after_miss"};
    RecordProperty(std::string("proxqp_solve_mallocs_reset_mu_") + names[static_cast<int>(kind)],
                   std::to_string(solve_only));
  }
}

// Soft contact rotation rows (their cost task re-latching the anchor) and the
// viability joint box add nothing: on a steady tick, the tick a foot leaves
// the ground and the tick it lands again (the task latches the anchor),
// UpdateReferences allocates nothing and Compute adds nothing to ProxQP's own
// count, measured on a twin's Solve alone.
TEST(TsidComputeMallocTest, SoftContactRowsAndTheViabilityBoxAddNothingOnAnyKindOfTick) {
  YAML::Node wbq = YAML::Load(test::kLocoWbq);
  wbq["constraints"]["contact"]["soft_axes"] = YAML::Load("[0, 0, 0, 1, 1, 0]");
  wbq["tasks"]["contact_soft"]["weight"] = 1.0e3;
  wbq["constraints"]["joint_limit"]["viability_acceleration"] = 50.0;
  enum class Kind { kSteady, kLiftOff, kTouchDown };
  for (const Kind kind : {Kind::kSteady, Kind::kLiftOff, Kind::kTouchDown}) {
    SCOPED_TRACE(static_cast<int>(kind));
    test::LocoRig a(wbq);
    test::LocoRig b(wbq);
    const Eigen::VectorXd q = test::QStand(*a.model);
    for (test::LocoRig* r : {&a, &b}) {
      r->Set(q, Eigen::VectorXd::Zero(r->model->nv));
      r->WeightOn({0, 1});
      if (kind == Kind::kTouchDown) {
        r->Release(1);
        r->WeightOn({0});
      }
      for (int i = 0; i < 3; ++i) {
        ASSERT_TRUE(r->Solve().tau_valid);
      }
      if (kind == Kind::kLiftOff) {
        r->Release(1);
        r->WeightOn({0});
      } else if (kind == Kind::kTouchDown) {
        r->contacts.contacts[1].active = true;
        r->contacts.contacts[1].activation = 1.0;
        r->contacts.contacts[1].activation_target = 1.0;
        r->contacts.RecomputeActive(r->b.Contacts());
        r->WeightOn({0, 1});
      }
    }
    ASSERT_NE(a.b.ContactSoft(), nullptr);
    ASSERT_TRUE(a.b.JointLimits()->ViabilityEnabled());
    std::size_t update = 0;
    std::size_t solve_only = 0;
    {
      rtc::testing::ScopedMallocGate gate;
      EXPECT_TRUE(a.b.UpdateReferences(a.ref, a.contacts));
      update = gate.count();
    }
    {
      rtc::testing::ScopedMallocGate gate;
      (void)a.b.Controller().Formulation().Solve(a.cache, a.ref, a.contacts, a.info);
      solve_only = gate.count();
    }
    std::size_t compute = 0;
    std::size_t residual = 0;
    const CommandOutput* out = nullptr;
    double res = 0.0;
    {
      rtc::testing::ScopedMallocGate gate;
      out = &b.Solve();
      compute = gate.count();
    }
    const bool valid = out->tau_valid;
    {
      rtc::testing::ScopedMallocGate gate;
      res = b.b.ContactSoft()->ResidualNorm(b.cache, b.contacts, out->a_opt, 0);
      residual = gate.count();
    }
    if (kind == Kind::kTouchDown) {
      EXPECT_TRUE(b.b.ContactRows()->AnchorLatched(1)) << "premise: the tick latched the anchor";
    }
    EXPECT_EQ(update, 0U);
    EXPECT_TRUE(valid);
    EXPECT_EQ(compute, solve_only);
    EXPECT_TRUE(std::isfinite(res));
    EXPECT_EQ(residual, 0U);
    const char* names[] = {"steady", "lift_off", "touch_down"};
    RecordProperty(std::string("proxqp_solve_mallocs_soft_") + names[static_cast<int>(kind)],
                   std::to_string(solve_only));
  }
}

// The margins and the health classification after the solve add nothing: on
// a valid tick (row slacks gathered, health updated) Compute allocates what
// the solve alone does, and a refused tick (SkipTick, margins kept and marked
// stale, health degraded) allocates nothing.
TEST(TsidComputeMallocTest, TheMarginsAndTheHealthAddNothing) {
  YAML::Node wbq = YAML::Load(test::kLocoWbq);
  wbq["health"] = YAML::Load("{max_invalid_ticks: 2, min_torque_margin: 0.0}");
  test::LocoRig a(wbq);
  test::LocoRig b(wbq);
  const Eigen::VectorXd q = test::QStand(*a.model);
  for (test::LocoRig* r : {&a, &b}) {
    r->Set(q, Eigen::VectorXd::Zero(r->model->nv));
    r->WeightOn({0, 1});
    for (int i = 0; i < 3; ++i) {
      ASSERT_TRUE(r->Solve().tau_valid);
    }
  }
  std::size_t solve_only = 0;
  {
    rtc::testing::ScopedMallocGate gate;
    EXPECT_TRUE(a.b.UpdateReferences(a.ref, a.contacts));
    (void)a.b.Controller().Formulation().Solve(a.cache, a.ref, a.contacts, a.info);
    solve_only = gate.count();
  }
  std::size_t compute = 0;
  bool valid = false;
  {
    rtc::testing::ScopedMallocGate gate;
    valid = b.Solve().tau_valid;
    compute = gate.count();
  }
  EXPECT_TRUE(valid);
  EXPECT_FALSE(b.b.Margins().stale) << "premise: the margins were gathered";
  EXPECT_EQ(compute, solve_only);

  b.ref.q_des.segment<4>(3).setZero();  // refused: SkipTick
  std::size_t skipped = 0;
  {
    rtc::testing::ScopedMallocGate gate;
    valid = b.Solve().tau_valid;
    skipped = gate.count();
  }
  EXPECT_FALSE(valid);
  EXPECT_EQ(b.b.Health().State(), SolveHealthState::kDegraded) << "premise: health updated";
  EXPECT_EQ(skipped, 0U);
}

}  // namespace
}  // namespace rtc::tsid
