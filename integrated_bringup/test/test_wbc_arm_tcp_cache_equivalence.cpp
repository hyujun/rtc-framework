// Unified kin&dyn Phase 2: the WBC controller reads the arm TCP from the shared
// PinocchioCache registered-frame oMf instead of recomputing FK on arm_handle_.
// It registers ARM-sub-model frame ids on the COMBINED arm+hand model, so this
// proves, for equal arm configs (hand neutral), that
//     arm_handle FK(tip/root) == cache.registered_frames[tip/root].oMf
// and that the arm columns of the tip Jacobian agree, on the serial (iiwa7_leap)
// and closed-chain (ur5e_p1b) configs; arm tip/root are upstream of any loop.
#include <gtest/gtest.h>

#include <span>
#include <string>
#include <vector>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/multibody/model.hpp>
#pragma GCC diagnostic pop

#include "arm_cache_equivalence_fixture.hpp"
#include "rtc_tsid/types/wbc_types.hpp"
#include "rtc_urdf_bridge/pinocchio_model_builder.hpp"
#include "rtc_urdf_bridge/rt_model_handle.hpp"
#include "rtc_urdf_bridge/types.hpp"

namespace rub = rtc_urdf_bridge;

namespace {

using integrated_bringup::testfx::CombinedControlModel;
using integrated_bringup::testfx::EquivConfig;
using integrated_bringup::testfx::ExpectSe3Equal;
using integrated_bringup::testfx::MakeModelConfig;
using integrated_bringup::testfx::SetMatchedArmConfig;

void RunEquivalence(const EquivConfig& ec) {
  rub::ModelConfig cfg = MakeModelConfig(ec);
  auto builder = std::make_shared<rub::PinocchioModelBuilder>(cfg);

  // Arm-only reduced model — exactly what DemoWbcController::arm_handle_ wraps.
  auto arm_model = builder->GetReducedModel(ec.arm_submodel);
  rub::RtModelHandle arm_handle(arm_model);
  const pinocchio::FrameIndex tip_fid = arm_handle.GetFrameId(ec.tip_frame);
  const pinocchio::FrameIndex root_fid = arm_handle.GetFrameId(ec.root_link);
  ASSERT_NE(tip_fid, 0U) << ec.label << ": tip frame '" << ec.tip_frame << "' unresolved";
  ASSERT_NE(root_fid, 0U) << ec.label << ": root frame '" << ec.root_link << "' unresolved";

  // Combined model pinocchio_cache_ runs on (actuated, or the "wbc" tree).
  const std::shared_ptr<const pinocchio::Model> combined = CombinedControlModel(*builder);

  rtc::tsid::PinocchioCache cache;
  rtc::tsid::ContactManagerConfig contact_cfg;  // no contacts
  cache.Init(combined, rtc::tsid::ContactFrameIds(contact_cfg));

  // The controller's clik_tcp / clik_base registration (InitClik): ARM-model
  // frame ids on the combined cache. This is the frame-id-consistency check.
  const int tip_idx = cache.RegisterFrame("clik_tcp", tip_fid);
  const int root_idx = cache.RegisterFrame("clik_base", root_fid);
  ASSERT_GE(tip_idx, 0) << ec.label << ": clik_tcp registration failed";
  ASSERT_GE(root_idx, 0) << ec.label << ": clik_base registration failed";

  Eigen::VectorXd q_arm = pinocchio::neutral(arm_handle.GetModel());
  Eigen::VectorXd q_comb = pinocchio::neutral(*combined);
  Eigen::VectorXd v_comb = Eigen::VectorXd::Zero(combined->nv);
  SetMatchedArmConfig(arm_handle.GetModel(), q_arm, *combined, q_comb);

  // Arm-model path: FK + tip Jacobian through arm_handle_.
  const pinocchio::Model& arm = arm_handle.GetModel();
  arm_handle.ComputeJacobians(
      std::span<const double>(q_arm.data(), static_cast<std::size_t>(q_arm.size())));
  Eigen::MatrixXd J_arm = Eigen::MatrixXd::Zero(6, arm.nv);
  arm_handle.GetFrameJacobian(tip_fid, pinocchio::LOCAL_WORLD_ALIGNED, J_arm);
  const pinocchio::SE3 fk_tip = arm_handle.GetFramePlacement(tip_fid);
  const pinocchio::SE3 fk_root = arm_handle.GetFramePlacement(root_fid);

  // New path: shared cache oMf (what Phase 2 makes them read).
  cache.Update(q_comb, v_comb);
  const pinocchio::SE3& cache_tip = cache.registered_frames[static_cast<std::size_t>(tip_idx)].oMf;
  const pinocchio::SE3& cache_root =
      cache.registered_frames[static_cast<std::size_t>(root_idx)].oMf;

  ExpectSe3Equal(fk_tip, cache_tip, std::string(ec.label) + " tip(world)");
  ExpectSe3Equal(fk_root, cache_root, std::string(ec.label) + " root(world)");

  // Base-relative TCP (published when use_root_frame_).
  const pinocchio::SE3 rel_old = fk_root.actInv(fk_tip);
  const pinocchio::SE3 rel_new = cache_root.actInv(cache_tip);
  ExpectSe3Equal(rel_old, rel_new, std::string(ec.label) + " tcp(base-relative)");

  // DemoTaskController's arm-column extraction on the same cache.
  const Eigen::MatrixXd& J_comb = cache.registered_frames[static_cast<std::size_t>(tip_idx)].J;
  int checked = 0;
  for (pinocchio::JointIndex jid = 1; jid < arm.joints.size(); ++jid) {
    if (arm.joints[jid].nv() != 1) {
      continue;
    }
    const std::string& jname = arm.names[jid];
    ASSERT_TRUE(combined->existJointName(jname))
        << ec.label << ": arm joint '" << jname << "' missing in combined model";
    const auto cjid = combined->getJointId(jname);
    ASSERT_EQ(combined->joints[cjid].nv(), 1)
        << ec.label << ": arm joint '" << jname << "' not 1-DoF in combined model";
    const double col_diff =
        (J_arm.col(arm.idx_vs[jid]) - J_comb.col(combined->idx_vs[cjid])).cwiseAbs().maxCoeff();
    EXPECT_LT(col_diff, 1e-12) << ec.label << " J column for '" << jname << "' max|Δ|=" << col_diff;
    ++checked;
  }
  EXPECT_GT(checked, 0) << ec.label << ": no arm Jacobian columns checked";
}

}  // namespace

// iiwa7_leap — 23-DoF serial/mimic (combined = wbc tree, GetActuatedModel null).
TEST(WbcArmTcpCacheEquivalence, Iiwa7Leap) {
  RunEquivalence(integrated_bringup::testfx::kIiwa7LeapEquiv);
}

// ur5e_p1b — 16-DoF closed-chain (arm tip is upstream of the loop).
TEST(WbcArmTcpCacheEquivalence, Ur5eP1b) {
  RunEquivalence(integrated_bringup::testfx::kUr5eP1bEquiv);
}
