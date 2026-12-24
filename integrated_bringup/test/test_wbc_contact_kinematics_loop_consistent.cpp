// WbcReducedDynamicsProvider::FillReducedFrameKinematics: with a closed chain,
// loop-downstream contact frames get loop-consistent J / oMf / dJv instead of
// the frozen-loop (open-chain) values: (1) matches a converged
// RtClosedChainHandle and differs from frozen-loop, (2) dJv is the consistent
// drift (L2-exact, #173), (3) a held tick keeps all three last-good, (4) no
// constraint (serial) → no override. Integrated path: PinocchioCache::Update.
#include "closure_test_fixtures.hpp"  // rtc_urdf_bridge/test (include dir via CMake)
#include "integrated_bringup/support/wbc_reduced_dynamics_provider.hpp"
#include "rtc_urdf_bridge/closed_chain_handle.hpp"
#include "rtc_urdf_bridge/pinocchio_cache.hpp"
#include "rtc_urdf_bridge/rt_closed_chain_handle.hpp"

// Pinocchio headers (warnings suppressed)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/multibody/model.hpp>
#pragma GCC diagnostic pop

#include <Eigen/Core>
#include <gtest/gtest.h>

#include <cstddef>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace rub = rtc_urdf_bridge;
namespace ib = integrated_bringup;

namespace {

// Control (actuated-equivalent) model: every movable joint but @p keep locked at seed.
pinocchio::Model MakeControlModel(const pinocchio::Model& full, const Eigen::VectorXd& seed,
                                  const std::string& keep) {
  std::vector<pinocchio::JointIndex> to_lock;
  for (int j = 1; j < full.njoints; ++j) {
    const auto jidx = static_cast<std::size_t>(j);
    if (full.nvs[jidx] > 0 && full.names[jidx] != keep) {
      to_lock.push_back(static_cast<pinocchio::JointIndex>(j));
    }
  }
  pinocchio::Model reduced;
  pinocchio::buildReducedModel(full, to_lock, seed, reduced);
  return reduced;
}

// Loop-consistent seed at crank = seed_crank.
Eigen::VectorXd LoopConsistentSeed(const std::shared_ptr<pinocchio::Model>& full,
                                   const rub::ClosedChainModel& ccm, double seed_crank) {
  rub::ClosedChainHandle seedh(full, ccm.constraints, ccm.actuated_joint_ids, {});
  seedh.Update(std::vector<double>{seed_crank});
  return seedh.GetFullConfiguration();
}

// [#248] seed 0.2 → eval 0.3 exceeds the handle's per-tick seed increment (0.05),
// so tick 1 is held. `ref` and the provider's handle must run the SAME number of
// ticks so both projections are compared at one configuration.
constexpr int kWalkInTicks = 8;  // ⌈0.1/0.05⌉=2 + settle

}  // namespace

// (1) Downstream override matches the converged handle, not frozen-loop (seed at
//     crank 0.2, evaluated at 0.3).
TEST(WbcContactKinematicsLoopConsistent, DownstreamOverrideMatchesConvergedNotFrozen) {
  const rub::ClosedChainModel ccm = rtc::test::CrankRocker();
  auto full = std::make_shared<pinocchio::Model>(ccm.model);
  const double seed_crank = 0.2;
  const double eval_crank = 0.3;
  const double crank_vel = 0.37;
  const Eigen::VectorXd seed = LoopConsistentSeed(full, ccm, seed_crank);

  const pinocchio::Model control = MakeControlModel(*full, seed, "j_crank");
  ASSERT_EQ(control.nv, 1);
  ASSERT_TRUE(control.existFrame("c1")) << "c1 contact frame 이 control 모델에 보존돼야 한다";
  const pinocchio::FrameIndex c1_ctrl = control.getFrameId("c1");

  // Reference: loop-consistent J·oMf from an identical handle (full model).
  rub::RtClosedChainHandle ref(full, ccm.constraints, ccm.actuated_joint_ids, seed, 2);
  rub::RtClosedChainHandle::Status st_ref{};
  for (int t = 0; t < kWalkInTicks; ++t) {  // seed 증분 클램프 walk-in (#248)
    st_ref = ref.Update(std::vector<double>{eval_crank});
  }
  ASSERT_FALSE(st_ref.held) << kWalkInTicks << " tick 뒤에도 held — walk-in 미완료";
  ASSERT_FALSE(st_ref.singular);
  const pinocchio::FrameIndex c1_full = ref.GetFrameId("c1");
  ASSERT_NE(c1_full, static_cast<pinocchio::FrameIndex>(0));
  ASSERT_TRUE(ref.IsFrameDownstreamOfLoop(c1_full)) << "c1 은 loop-하류";
  Eigen::MatrixXd J_ref(6, 1);
  ref.GetFrameJacobian(c1_full, pinocchio::LOCAL_WORLD_ALIGNED, J_ref);
  const pinocchio::SE3 oMf_ref = ref.GetFramePlacement(c1_full);
  // Consistent drift from the same tick (same order as the provider).
  ASSERT_FALSE(ref.UpdateDynamics(std::vector<double>{crank_vel}).held);
  Eigen::Matrix<double, 6, 1> dJv_ref;
  ref.GetFrameClassicalAccelerationDrift(c1_full, pinocchio::LOCAL_WORLD_ALIGNED, dJv_ref);

  // Provider (M/h/g + contact frame mapping).
  ib::WbcReducedDynamicsProvider provider;
  ASSERT_TRUE(provider.Configure(full, ccm.constraints, ccm.actuated_joint_ids, seed, control));
  provider.ConfigureContactFrames(control, std::vector<pinocchio::FrameIndex>{c1_ctrl});

  // PinocchioCache on the control model computes open-chain; the provider overrides.
  auto control_ptr = std::make_shared<pinocchio::Model>(control);
  rub::PinocchioCache cache;
  cache.Init(control_ptr, std::vector<pinocchio::FrameIndex>{c1_ctrl});

  const auto jid = control.getJointId("j_crank");
  Eigen::VectorXd q = pinocchio::neutral(control);
  Eigen::VectorXd v = Eigen::VectorXd::Zero(control.nv);
  q[static_cast<Eigen::Index>(control.idx_qs[jid])] = eval_crank;
  v[static_cast<Eigen::Index>(control.idx_vs[jid])] = crank_vel;

  // Without the provider: the frozen-loop snapshot.
  cache.Update(q, v);
  const Eigen::MatrixXd J_open = cache.contact_frames[0].J;
  const pinocchio::SE3 oMf_open = cache.contact_frames[0].oMf;
  ASSERT_GT(cache.contact_frames[0].dJv.norm(), 1e-9) << "open-chain dJv 는 v≠0 에서 비영";

  // With the provider: walked in like `ref` (#248).
  cache.reduced_provider = &provider;
  for (int t = 0; t < kWalkInTicks; ++t) {
    cache.Update(q, v);
  }
  const Eigen::MatrixXd J_after = cache.contact_frames[0].J;
  const pinocchio::SE3 oMf_after = cache.contact_frames[0].oMf;

  // control.nv == 1 → the column permutation is identity.
  EXPECT_LT((J_after - J_ref).norm(), 1e-9) << "override J 가 수렴 핸들과 일치";
  EXPECT_LT((oMf_after.translation() - oMf_ref.translation()).norm(), 1e-9) << "override oMf 일치";
  EXPECT_LT((oMf_after.rotation() - oMf_ref.rotation()).norm(), 1e-9) << "override oMf 회전 일치";

  // Meaningfully different from frozen-loop.
  const double dJ = (J_after - J_open).norm();
  const double dp = (oMf_after.translation() - oMf_open.translation()).norm();
  std::cout << "[ Phase3   ] frozen-loop vs loop-consistent @crank=" << eval_crank
            << " (seed=" << seed_crank << "): Δ‖J‖=" << dJ << ", Δp=" << dp << " m\n";
  EXPECT_GT(dJ, 1e-4) << "loop-consistent J 가 frozen-loop 과 유의미하게 다름 (Δ‖J‖=" << dJ << ")";
  EXPECT_GT(dp, 1e-4) << "loop-consistent oMf 가 frozen-loop 과 유의미하게 다름 (Δp=" << dp << ")";

  // (2) L2-exact (#173): downstream dJv is the loop-consistent drift J̇_a·v_a.
  EXPECT_GT(dJv_ref.norm(), 1e-9) << "v≠0 → loop-consistent drift 비영 (공허 통과 방지)";
  EXPECT_LT((cache.contact_frames[0].dJv - dJv_ref).norm(), 1e-9)
      << "하류 dJv 가 수렴 핸들 drift 와 일치 (L2-exact)";
}

// (3) Held tick (non-finite q) keeps the last good J / oMf / dJv (L1+F3).
TEST(WbcContactKinematicsLoopConsistent, HeldHoldsLastGoodNotFrozen) {
  const rub::ClosedChainModel ccm = rtc::test::CrankRocker();
  auto full = std::make_shared<pinocchio::Model>(ccm.model);
  const Eigen::VectorXd seed = LoopConsistentSeed(full, ccm, 0.2);
  const pinocchio::Model control = MakeControlModel(*full, seed, "j_crank");
  const pinocchio::FrameIndex c1_ctrl = control.getFrameId("c1");

  ib::WbcReducedDynamicsProvider provider;
  ASSERT_TRUE(provider.Configure(full, ccm.constraints, ccm.actuated_joint_ids, seed, control));
  provider.ConfigureContactFrames(control, std::vector<pinocchio::FrameIndex>{c1_ctrl});

  auto control_ptr = std::make_shared<pinocchio::Model>(control);
  rub::PinocchioCache cache;
  cache.Init(control_ptr, std::vector<pinocchio::FrameIndex>{c1_ctrl});
  cache.reduced_provider = &provider;

  const auto jid = control.getJointId("j_crank");
  const int qi = static_cast<int>(control.idx_qs[jid]);
  Eigen::VectorXd q = pinocchio::neutral(control);
  Eigen::VectorXd v = Eigen::VectorXd::Zero(control.nv);
  q[qi] = 0.3;
  v[static_cast<Eigen::Index>(control.idx_vs[jid])] = 0.37;  // 비영 → dJv last-good 이 비자명

  // Fresh tick → last-good snapshot, after the walk-in (#248).
  for (int t = 0; t < kWalkInTicks; ++t) {
    cache.Update(q, v);
  }
  const Eigen::MatrixXd J_good = cache.contact_frames[0].J;
  const pinocchio::SE3 oMf_good = cache.contact_frames[0].oMf;
  const Eigen::Matrix<double, 6, 1> dJv_good = cache.contact_frames[0].dJv;
  ASSERT_GT(dJv_good.norm(), 1e-9) << "비영 v → fresh dJv 비영 (hold 검증이 비자명하도록)";

  // Non-finite q → handle held → last-good, not open-chain frozen-loop.
  q[qi] = std::numeric_limits<double>::quiet_NaN();
  cache.Update(q, v);
  // Open-chain has NaNs, the override covers them.
  EXPECT_TRUE(cache.contact_frames[0].J.allFinite()) << "held tick J 유한 (NaN 누출 없음)";
  EXPECT_LT((cache.contact_frames[0].J - J_good).norm(), 1e-12) << "held → 직전 유효 J 유지";
  EXPECT_LT((cache.contact_frames[0].oMf.translation() - oMf_good.translation()).norm(), 1e-12)
      << "held → 직전 유효 oMf 유지";
  EXPECT_TRUE(cache.contact_frames[0].dJv.allFinite()) << "held tick dJv 유한 (NaN 누출 없음)";
  EXPECT_LT((cache.contact_frames[0].dJv - dJv_good).norm(), 1e-12)
      << "held → 직전 유효 dJv 유지 (J/oMf/dJv 3값 snapshot 단위, #173 F3)";
}

// (4) No constraint (serial) → no override, contact frame byte-for-byte unchanged.
TEST(WbcContactKinematicsLoopConsistent, SerialNoOverrideByteForByte) {
  const rub::ClosedChainModel ccm = rtc::test::CrankRocker();
  auto full = std::make_shared<pinocchio::Model>(ccm.model);

  // Configured without constraints → inactive.
  ib::WbcReducedDynamicsProvider provider;
  EXPECT_FALSE(provider.Configure(full, /*constraints=*/{}, /*actuated=*/{}, {}, *full));
  provider.ConfigureContactFrames(*full,
                                  std::vector<pinocchio::FrameIndex>{full->getFrameId("c1")});

  // Sentinel frame: FillReducedFrameKinematics must not touch it.
  std::vector<rub::PinocchioCache::FrameCache> frames(1);
  frames[0].frame_id = full->getFrameId("c1");
  frames[0].J = Eigen::MatrixXd::Constant(6, full->nv, -99.0);
  frames[0].oMf = pinocchio::SE3::Identity();
  frames[0].oMf.translation() = Eigen::Vector3d(1.0, 2.0, 3.0);
  frames[0].dJv.setConstant(-7.0);
  const Eigen::MatrixXd J_before = frames[0].J;

  const Eigen::VectorXd q = pinocchio::neutral(*full);
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(full->nv);
  EXPECT_FALSE(provider.FillReducedFrameKinematics(q, v, frames)) << "비활성 → override 없음";
  EXPECT_EQ((frames[0].J - J_before).norm(), 0.0) << "serial → J byte-for-byte 미변경";
  EXPECT_EQ(frames[0].oMf.translation(), Eigen::Vector3d(1.0, 2.0, 3.0)) << "oMf 미변경";
  EXPECT_EQ(frames[0].dJv.sum(), -7.0 * 6.0) << "dJv 미변경";
}
