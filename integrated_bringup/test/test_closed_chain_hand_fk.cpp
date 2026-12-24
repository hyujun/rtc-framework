// ── test_closed_chain_hand_fk — the controllers' closed-chain hand FK (#121 2c)
// ClosedChainHandFk: closure detection, topology gate, name bridge (frame + q_a),
// hand-root-relative fingertip FK against a converged ClosedChainHandle oracle,
// mixed hands, construction failure, the hand_root requirement and hold on
// status/validity. (RtClosedChainHandle's projection is rtc_urdf_bridge's test.)
#include "closure_test_fixtures.hpp"  // rtc_urdf_bridge/test (include dir via CMake)
#include "integrated_bringup/support/closed_chain_hand_fk.hpp"
#include "rtc_urdf_bridge/closed_chain_handle.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace ib = integrated_bringup;
namespace rub = rtc_urdf_bridge;

namespace {

// crank-rocker: independent = j_crank (device0/ch0); base_link is the hand root.
constexpr const char* kHandRoot = "base_link";

// 1-device state with device0.positions[0] = q.
rtc::ControllerState MakeState(double q, bool valid = true) {
  rtc::ControllerState state;
  state.num_devices = 1;
  state.devices[0].num_channels = 1;
  state.devices[0].valid = valid;
  state.devices[0].positions[0] = q;
  return state;
}

// Warm-start seed: the converged configuration at a non-singular crank angle.
Eigen::VectorXd ConvergedSeed(const rub::ClosedChainModel& ccm,
                              const std::shared_ptr<pinocchio::Model>& model) {
  rub::ClosedChainHandle h(model, ccm.constraints, ccm.actuated_joint_ids, {});
  h.Update(std::vector<double>{0.2});
  return h.GetFullConfiguration();
}

struct Rig {
  rub::ClosedChainModel ccm;
  std::shared_ptr<pinocchio::Model> model;
  Eigen::VectorXd seed;
};

Rig MakeRig() {
  rub::ClosedChainModel ccm = rtc::test::CrankRocker();
  auto model = std::make_shared<pinocchio::Model>(ccm.model);
  Eigen::VectorXd seed = ConvergedSeed(ccm, model);
  return {std::move(ccm), std::move(model), std::move(seed)};
}

}  // namespace

// ── Active path: fingertip c1 relative to the hand root == converged oracle ──
TEST(ClosedChainHandFk, ActiveFingertipMatchesConvergedOracle) {
  const auto [ccm, model, seed] = MakeRig();

  rub::ClosedChainHandle oracle(model, ccm.constraints, ccm.actuated_joint_ids, {});
  oracle.Update(std::vector<double>{0.2});

  ib::ClosedChainHandFk fk;
  const auto res = fk.Configure(model, ccm.constraints, ccm.actuated_joint_ids, seed, {{"j_crank"}},
                                std::vector<std::string>{"c1"}, kHandRoot);
  ASSERT_EQ(res, ib::HandFkWiringResult::kActive);

  const auto fid_c1 = oracle.GetFrameId("c1");
  const auto fid_root = oracle.GetFrameId(kHandRoot);
  ASSERT_NE(fid_c1, 0u);
  ASSERT_NE(fid_root, 0u);

  constexpr double kDt = 1.0 / 500.0;
  constexpr int kTicks = 1500;
  constexpr double kCenter = 0.2, kAmp = 0.08, kPeakV = 3.0;
  const double freq = kPeakV / (2.0 * M_PI * kAmp);

  double max_err = 0.0;
  int n = 0;
  for (int t = 0; t < kTicks; ++t) {
    const double q = kCenter + kAmp * std::sin(2.0 * M_PI * freq * (t * kDt));
    fk.Update(MakeState(q));
    const auto st_ref = oracle.Update(std::vector<double>{q});
    if (!st_ref.converged || st_ref.singular) {
      continue;
    }
    pinocchio::SE3 T_ft;
    ASSERT_TRUE(fk.GetFingertipHandRootPose(0, T_ft));
    // The oracle is compared relative to the hand root (base_link) too.
    const pinocchio::SE3 ref =
        oracle.GetFramePlacement(fid_root).actInv(oracle.GetFramePlacement(fid_c1));
    max_err = std::max(max_err, (T_ft.translation() - ref.translation()).norm());
    ++n;
  }
  ASSERT_GT(n, 100);
  EXPECT_LT(max_err, 1e-3);
}

// ── The bridge reads by device index, independent joint on a third lane (#715)
// One sidecar closes the whole model, so on a two-hand robot the second hand's
// actuated joint is independent too and arrives on device 2: with only devices
// 0 and 1 the result is kInactiveBridgeIncomplete (serial path).
TEST(ClosedChainHandFk, IndependentJointOnAThirdLaneIsBridged) {
  const auto [ccm, model, seed] = MakeRig();
  rub::ClosedChainHandle oracle(model, ccm.constraints, ccm.actuated_joint_ids, {});

  ib::ClosedChainHandFk fk;
  // Absent from device 0 · 1's rosters, on channel 1 of device 2 only.
  const std::vector<std::vector<std::string>> lanes{
      {"body_a"}, {"other_hand"}, {"filler", "j_crank"}};
  ASSERT_EQ(fk.Configure(model, ccm.constraints, ccm.actuated_joint_ids, seed, lanes,
                         std::vector<std::string>{"c1"}, kHandRoot),
            ib::HandFkWiringResult::kActive);

  // With two lanes only the bridge is incomplete — the boundary pinned here.
  ib::ClosedChainHandFk two_lanes;
  EXPECT_EQ(
      two_lanes.Configure(model, ccm.constraints, ccm.actuated_joint_ids, seed,
                          {{"body_a"}, {"other_hand"}}, std::vector<std::string>{"c1"}, kHandRoot),
      ib::HandFkWiringResult::kInactiveBridgeIncomplete);
  EXPECT_EQ(two_lanes.missing_joint(), "j_crank");

  const auto fid_c1 = oracle.GetFrameId("c1");
  const auto fid_root = oracle.GetFrameId(kHandRoot);
  rtc::ControllerState state;
  state.num_devices = 3;
  for (std::size_t d = 0; d < 3; ++d) {
    state.devices[d].num_channels = 2;
    state.devices[d].valid = true;
  }
  constexpr double kQ = 0.23;
  state.devices[2].positions[1] = kQ;
  state.devices[2].positions[0] = 9.0;  // the filler channel must not be read as q
  for (int t = 0; t < 50; ++t) {
    fk.Update(state);
  }
  const auto st_ref = oracle.Update(std::vector<double>{kQ});
  ASSERT_TRUE(st_ref.converged);
  pinocchio::SE3 T_ft;
  ASSERT_TRUE(fk.GetFingertipHandRootPose(0, T_ft));
  const pinocchio::SE3 ref =
      oracle.GetFramePlacement(fid_root).actInv(oracle.GetFramePlacement(fid_c1));
  EXPECT_LT((T_ft.translation() - ref.translation()).norm(), 1e-3);
}

// ── #1: a mixed hand also serves the loop-upstream fingertip ─────────────────
TEST(ClosedChainHandFk, MixedHandServesUpstreamFingertip) {
  const auto [ccm, model, seed] = MakeRig();
  rub::ClosedChainHandle oracle(model, ccm.constraints, ccm.actuated_joint_ids, {});
  oracle.Update(std::vector<double>{0.2});

  ib::ClosedChainHandFk fk;
  // c1 is downstream of the loop, crank_link upstream: both are served.
  const auto res = fk.Configure(model, ccm.constraints, ccm.actuated_joint_ids, seed, {{"j_crank"}},
                                std::vector<std::string>{"c1", "crank_link"}, kHandRoot);
  ASSERT_EQ(res, ib::HandFkWiringResult::kActive);

  fk.Update(MakeState(0.2));
  oracle.Update(std::vector<double>{0.2});

  const auto fid_root = oracle.GetFrameId(kHandRoot);
  pinocchio::SE3 p_c1, p_crank;
  EXPECT_TRUE(fk.GetFingertipHandRootPose(0, p_c1)) << "loop-하류 fingertip 서비스";
  EXPECT_TRUE(fk.GetFingertipHandRootPose(1, p_crank)) << "#1: 비하류 fingertip 도 서비스";

  const pinocchio::SE3 ref_crank = oracle.GetFramePlacement(fid_root).actInv(
      oracle.GetFramePlacement(oracle.GetFrameId("crank_link")));
  EXPECT_LT((p_crank.translation() - ref_crank.translation()).norm(), 1e-9)
      << "비하류 fingertip 은 full-model FK(serial 등가)";
}

// ── #4/#5: an untrustworthy tick (source device invalid) holds the last pose ─
TEST(ClosedChainHandFk, UntrustworthyTickHoldsLastGood) {
  const auto [ccm, model, seed] = MakeRig();

  ib::ClosedChainHandFk fk;
  ASSERT_EQ(fk.Configure(model, ccm.constraints, ccm.actuated_joint_ids, seed, {{"j_crank"}},
                         std::vector<std::string>{"c1"}, kHandRoot),
            ib::HandFkWiringResult::kActive);

  fk.Update(MakeState(0.2));  // trusted tick fills the cache
  pinocchio::SE3 good;
  ASSERT_TRUE(fk.GetFingertipHandRootPose(0, good));

  // Source device invalid → untrustworthy → hold.
  fk.Update(MakeState(0.25, /*valid=*/false));
  pinocchio::SE3 held;
  ASSERT_TRUE(fk.GetFingertipHandRootPose(0, held));
  EXPECT_LT((held.translation() - good.translation()).norm(), 1e-15) << "hold 직전 유효 해";
}

// ── #284: a source slot not written by this message is untrustworthy too ─────
// The device is `valid` with enough channels, but the reorder map left the slot
// holding the previous value: finite and plausible, so the projection would
// succeed and commit a stale warm-start seed. The value is changed to 0.25, so
// an update instead of a hold moves the pose.
TEST(ClosedChainHandFk, HoledSourceSlotHoldsLastGood) {
  const auto [ccm, model, seed] = MakeRig();

  ib::ClosedChainHandFk fk;
  ASSERT_EQ(fk.Configure(model, ccm.constraints, ccm.actuated_joint_ids, seed, {{"j_crank"}},
                         std::vector<std::string>{"c1"}, kHandRoot),
            ib::HandFkWiringResult::kActive);

  fk.Update(MakeState(0.2));
  pinocchio::SE3 good;
  ASSERT_TRUE(fk.GetFingertipHandRootPose(0, good));

  rtc::ControllerState holed = MakeState(0.25);
  holed.devices[0].hole_mask = 1ULL << 0;  // slot 0 was not written this tick
  ASSERT_TRUE(holed.devices[0].valid) << "폭·유효성 축은 통과해야 이 테스트가 구멍 축을 잰다";
  ASSERT_GE(holed.devices[0].num_channels, 1);

  fk.Update(holed);
  pinocchio::SE3 held;
  ASSERT_TRUE(fk.GetFingertipHandRootPose(0, held));
  EXPECT_LT((held.translation() - good.translation()).norm(), 1e-15)
      << "구멍 난 슬롯의 직전 값을 측정값으로 사영했다";
}

// ── review #3: non-downstream fingertips stay live on an untrustworthy loop ──
// Their pose depends on the actuated q only. threshold=0 makes every tick
// loop-untrustworthy: downstream holds, non-downstream is live.
TEST(ClosedChainHandFk, NonDownstreamServedWhenLoopUntrustworthy) {
  const auto [ccm, model, seed] = MakeRig();
  rub::ClosedChainHandle oracle(model, ccm.constraints, ccm.actuated_joint_ids, {});
  oracle.Update(std::vector<double>{0.2});

  ib::ClosedChainHandFk fk;
  // c1 downstream, crank_link not; threshold 0 = loop always untrustworthy.
  ASSERT_EQ(fk.Configure(model, ccm.constraints, ccm.actuated_joint_ids, seed, {{"j_crank"}},
                         std::vector<std::string>{"c1", "crank_link"}, kHandRoot,
                         /*closure_error_threshold=*/0.0),
            ib::HandFkWiringResult::kActive);

  fk.Update(MakeState(0.2));
  pinocchio::SE3 p_c1, p_crank;
  EXPECT_FALSE(fk.GetFingertipHandRootPose(0, p_c1)) << "하류 c1: loop-untrustworthy → hold(무효)";
  ASSERT_TRUE(fk.GetFingertipHandRootPose(1, p_crank))
      << "#3: 비하류 crank_link 는 finite tick 이면 live";

  const auto fid_root = oracle.GetFrameId(kHandRoot);
  const pinocchio::SE3 ref_crank = oracle.GetFramePlacement(fid_root).actInv(
      oracle.GetFramePlacement(oracle.GetFrameId("crank_link")));
  EXPECT_LT((p_crank.translation() - ref_crank.translation()).norm(), 1e-9);
}

// ── #3: valid closure and downstream tip, unresolved hand_root → inactive ────
TEST(ClosedChainHandFk, NoHandRootInactive) {
  const rub::ClosedChainModel ccm = rtc::test::CrankRocker();
  auto model = std::make_shared<pinocchio::Model>(ccm.model);

  ib::ClosedChainHandFk fk;
  EXPECT_EQ(fk.Configure(model, ccm.constraints, ccm.actuated_joint_ids, ccm.q_ref, {{"j_crank"}},
                         std::vector<std::string>{"c1"}, /*hand_root=*/""),
            ib::HandFkWiringResult::kInactiveNoHandRoot);
  EXPECT_FALSE(fk.active());
  EXPECT_EQ(fk.Configure(model, ccm.constraints, ccm.actuated_joint_ids, ccm.q_ref, {{"j_crank"}},
                         std::vector<std::string>{"c1"}, /*hand_root=*/"no_such_link"),
            ib::HandFkWiringResult::kInactiveNoHandRoot);
}

// ── #2: ill-posed closure (no actuated joint): construction fails gracefully ─
TEST(ClosedChainHandFk, ConstructionFailedInactive) {
  const rub::ClosedChainModel ccm = rtc::test::CrankRocker();
  auto model = std::make_shared<pinocchio::Model>(ccm.model);

  ib::ClosedChainHandFk fk;
  // Constraints but no actuated ids → the handle's constructor throws.
  EXPECT_EQ(fk.Configure(model, ccm.constraints, /*actuated=*/{}, ccm.q_ref, {{"j_crank"}},
                         std::vector<std::string>{"c1"}, kHandRoot),
            ib::HandFkWiringResult::kInactiveConstructionFailed);
  EXPECT_FALSE(fk.active());
}

// ── Topology gate: no fingertip downstream of the loop → inactive ────────────
TEST(ClosedChainHandFk, NoDownstreamInactive) {
  const rub::ClosedChainModel ccm = rtc::test::CrankRocker();
  auto model = std::make_shared<pinocchio::Model>(ccm.model);

  ib::ClosedChainHandFk fk;
  EXPECT_EQ(fk.Configure(model, ccm.constraints, ccm.actuated_joint_ids, ccm.q_ref, {{"j_crank"}},
                         std::vector<std::string>{"crank_link"}, kHandRoot),
            ib::HandFkWiringResult::kInactiveNoDownstream);
  EXPECT_FALSE(fk.active());
}

// ── Bridge incomplete: independent joint in no joint_state_names → inactive ──
TEST(ClosedChainHandFk, BridgeIncompleteInactive) {
  const rub::ClosedChainModel ccm = rtc::test::CrankRocker();
  auto model = std::make_shared<pinocchio::Model>(ccm.model);

  ib::ClosedChainHandFk fk;
  const auto res = fk.Configure(model, ccm.constraints, ccm.actuated_joint_ids, ccm.q_ref,
                                {{"some_other_joint"}}, std::vector<std::string>{"c1"}, kHandRoot);
  EXPECT_EQ(res, ib::HandFkWiringResult::kInactiveBridgeIncomplete);
  EXPECT_FALSE(fk.active());
  EXPECT_EQ(fk.missing_joint(), "j_crank");
}

// ── No closure (plain URDF): inactive, serial path (byte-for-byte) ───────────
TEST(ClosedChainHandFk, NoClosureInactive) {
  const rub::ClosedChainModel ccm = rtc::test::CrankRocker();
  auto model = std::make_shared<pinocchio::Model>(ccm.model);

  ib::ClosedChainHandFk fk;
  const auto res = fk.Configure(model, /*constraints=*/{}, /*actuated=*/{}, /*seed=*/{},
                                {{"j_crank"}}, std::vector<std::string>{"c1"}, kHandRoot);
  EXPECT_EQ(res, ib::HandFkWiringResult::kInactiveNoClosure);
  EXPECT_FALSE(fk.active());

  // An inactive Update / query is a safe no-op.
  fk.Update(MakeState(0.2));
  pinocchio::SE3 out;
  EXPECT_FALSE(fk.GetFingertipHandRootPose(0, out));
}

// ── (#175) borrowed mode: another handle projects, the wrapper applies policy

// Both modes give bit-identical fingertip poses on the same trajectory (#175);
// a difference means the policy code forked. Not covered: the two modes' input
// provenance (the same q is fed by hand here; a controller-level test's job).
TEST(ClosedChainHandFk, BorrowedMatchesOwningBitForBit) {
  const auto [ccm, model, seed] = MakeRig();

  ib::ClosedChainHandFk owning;
  ASSERT_EQ(owning.Configure(model, ccm.constraints, ccm.actuated_joint_ids, seed, {{"j_crank"}},
                             std::vector<std::string>{"c1", "crank_link"}, kHandRoot),
            ib::HandFkWiringResult::kActive);
  EXPECT_TRUE(owning.owns_projection());

  // borrowed: a test-owned external handle projects (the provider in production).
  rub::RtClosedChainHandle external(model, ccm.constraints, ccm.actuated_joint_ids, seed);
  ib::ClosedChainHandFk borrowed;
  ASSERT_EQ(
      borrowed.ConfigureBorrowed(external, std::vector<std::string>{"c1", "crank_link"}, kHandRoot),
      ib::HandFkWiringResult::kActive);
  EXPECT_FALSE(borrowed.owns_projection()) << "borrowed 는 핸들을 소유하지 않는다";

  constexpr int kTicks = 200;
  constexpr double kCenter = 0.2, kAmp = 0.05;
  for (int t = 0; t < kTicks; ++t) {
    const double q = kCenter + kAmp * std::sin(0.05 * t);
    owning.Update(MakeState(q));
    // The lender projects; the status right after is the kinematics snapshot.
    const auto kin = external.Update(std::vector<double>{q});
    borrowed.UpdateFromProjection(external, /*projection_fresh=*/true, kin);

    for (std::size_t f = 0; f < 2; ++f) {
      pinocchio::SE3 a, b;
      ASSERT_EQ(owning.GetFingertipHandRootPose(f, a), borrowed.GetFingertipHandRootPose(f, b))
          << "tick " << t << " fingertip " << f << ": 유효성 판정이 갈렸다";
      EXPECT_EQ(a.translation(), b.translation()) << "tick " << t << " fingertip " << f;
      EXPECT_EQ(a.rotation(), b.rotation()) << "tick " << t << " fingertip " << f;
    }
  }

  // #175: owning projects every tick, borrowed never does.
  EXPECT_EQ(owning.projection_count(), static_cast<std::uint32_t>(kTicks));
  EXPECT_EQ(borrowed.projection_count(), 0U) << "borrowed 가 사영하면 2→1 이 무너진다";
}

// borrowed applies the same policy: an untrustworthy projection holds the pose.
TEST(ClosedChainHandFk, BorrowedHoldsWhenProjectionNotFresh) {
  const auto [ccm, model, seed] = MakeRig();

  rub::RtClosedChainHandle external(model, ccm.constraints, ccm.actuated_joint_ids, seed);
  ib::ClosedChainHandFk fk;
  ASSERT_EQ(fk.ConfigureBorrowed(external, std::vector<std::string>{"c1"}, kHandRoot),
            ib::HandFkWiringResult::kActive);

  const auto kin0 = external.Update(std::vector<double>{0.2});
  fk.UpdateFromProjection(external, true, kin0);
  pinocchio::SE3 good;
  ASSERT_TRUE(fk.GetFingertipHandRootPose(0, good));

  // Projection fine but input provenance not → hold: this is what keeps a
  // projection fed from the controller's cache-hold block from being taken as
  // fresh (#175). The step stays inside the seed clamp
  // (kDefaultActuatedIncrement = 0.05), or the walk-in would mark it held and
  // the test would measure the clamp instead of provenance.
  constexpr double kStep = 0.23;  // |0.23 - 0.2| = 0.03 < 0.05
  const auto kin1 = external.Update(std::vector<double>{kStep});
  ASSERT_FALSE(kin1.held) << "클램프에 걸리면 이 테스트는 provenance 축을 재지 못한다";
  fk.UpdateFromProjection(external, /*projection_fresh=*/false, kin1);
  pinocchio::SE3 held;
  ASSERT_TRUE(fk.GetFingertipHandRootPose(0, held));
  EXPECT_EQ(held.translation(), good.translation())
      << "provenance 가 아니면 사영이 신선해도 채택하면 안 된다";

  // Provenance back → taken at once (the hold does not latch).
  const auto kin2 = external.Update(std::vector<double>{kStep});
  ASSERT_FALSE(kin2.held);
  fk.UpdateFromProjection(external, true, kin2);
  pinocchio::SE3 fresh;
  ASSERT_TRUE(fk.GetFingertipHandRootPose(0, fresh));
  EXPECT_NE(fresh.translation(), good.translation());

  // A held kinematics snapshot (e.g. non-finite input) also keeps the last pose.
  const auto kin_held = external.Update(std::vector<double>{std::nan("")});
  ASSERT_TRUE(kin_held.held);
  fk.UpdateFromProjection(external, true, kin_held);
  pinocchio::SE3 after_nan;
  ASSERT_TRUE(fk.GetFingertipHandRootPose(0, after_nan));
  EXPECT_EQ(after_nan.translation(), fresh.translation()) << "held 사영은 채택하지 않는다";
}

// A frame resolution failure makes borrowed inactive for the same reason.
TEST(ClosedChainHandFk, BorrowedFrameResolutionFailures) {
  const auto [ccm, model, seed] = MakeRig();
  rub::RtClosedChainHandle external(model, ccm.constraints, ccm.actuated_joint_ids, seed);

  {
    ib::ClosedChainHandFk fk;
    EXPECT_EQ(fk.ConfigureBorrowed(external, std::vector<std::string>{"c1"}, "no_such_link"),
              ib::HandFkWiringResult::kInactiveNoHandRoot);
    EXPECT_FALSE(fk.active());
  }
  {
    ib::ClosedChainHandFk fk;
    // crank_link is not downstream: serial is already exact.
    EXPECT_EQ(fk.ConfigureBorrowed(external, std::vector<std::string>{"crank_link"}, kHandRoot),
              ib::HandFkWiringResult::kInactiveNoDownstream);
    EXPECT_FALSE(fk.active());
  }
}

// ── A borrowed wrapper is not driven by the shared dispatch (PR #374) ────────
// `RunHandForwardKinematics` is owning-only: a borrowed wrapper has no way to
// project, so returning true would publish a frozen pose cache as a valid TF
// (silent stale). It must withhold.
TEST(ClosedChainHandFk, SharedDispatchWithholdsForABorrowedWrapper) {
  const auto [ccm, model, seed] = MakeRig();
  rub::RtClosedChainHandle external(model, ccm.constraints, ccm.actuated_joint_ids, seed);

  ib::ClosedChainHandFk borrowed;
  ASSERT_EQ(borrowed.ConfigureBorrowed(external, std::vector<std::string>{"c1"}, kHandRoot),
            ib::HandFkWiringResult::kActive);
  ASSERT_TRUE(borrowed.active());
  ASSERT_FALSE(borrowed.owns_projection());

  // hand_handle is only the dispatch entry condition (closed path ignores it).
  rub::RtModelHandle hand_handle(model);
  Eigen::VectorXd hand_q = Eigen::VectorXd::Zero(model->nq);
  EXPECT_FALSE(RunHandForwardKinematics(borrowed, &hand_handle, hand_q, MakeState(0.2)))
      << "borrowed 를 공용 dispatch 로 구동하면 조용한 stale 이 된다 — withhold 여야 한다";
  EXPECT_EQ(borrowed.projection_count(), 0U) << "dispatch 가 borrowed 를 사영시켰다";

  // Control: an owning wrapper is driven by the same dispatch.
  ib::ClosedChainHandFk owning;
  ASSERT_EQ(owning.Configure(model, ccm.constraints, ccm.actuated_joint_ids, seed, {{"j_crank"}},
                             std::vector<std::string>{"c1"}, kHandRoot),
            ib::HandFkWiringResult::kActive);
  EXPECT_TRUE(RunHandForwardKinematics(owning, &hand_handle, hand_q, MakeState(0.2)));
  EXPECT_EQ(owning.projection_count(), 1U);
}

// ── Rewiring resets the projection counter (PR #374) ─────────────────────────
// Consumers ask about the current wiring: leftovers from a previous one must not
// make "borrowed never projects" look broken.
TEST(ClosedChainHandFk, RewiringResetsTheProjectionCounter) {
  const auto [ccm, model, seed] = MakeRig();

  ib::ClosedChainHandFk fk;
  ASSERT_EQ(fk.Configure(model, ccm.constraints, ccm.actuated_joint_ids, seed, {{"j_crank"}},
                         std::vector<std::string>{"c1"}, kHandRoot),
            ib::HandFkWiringResult::kActive);
  constexpr int kTicks = 3;
  for (int t = 0; t < kTicks; ++t) {
    fk.Update(MakeState(0.2 + 0.001 * t));
  }
  ASSERT_EQ(fk.projection_count(), static_cast<std::uint32_t>(kTicks));

  rub::RtClosedChainHandle external(model, ccm.constraints, ccm.actuated_joint_ids, seed);
  ASSERT_EQ(fk.ConfigureBorrowed(external, std::vector<std::string>{"c1"}, kHandRoot),
            ib::HandFkWiringResult::kActive);
  EXPECT_EQ(fk.projection_count(), 0U)
      << "owning 시절의 잔량이 남아 borrowed 계측 단언이 잘못된 이유로 진다";

  const auto kin = external.Update(std::vector<double>{0.2});
  fk.UpdateFromProjection(external, true, kin);
  EXPECT_EQ(fk.projection_count(), 0U) << "borrowed 는 사영하지 않는다";
}
