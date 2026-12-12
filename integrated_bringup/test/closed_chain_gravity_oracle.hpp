// The independent oracle for a closed-chain group's gravity at a tilted,
// translated free-flyer root (#1289): ∂V/∂q_a by central differences of the
// potential energy over the loop-consistent configuration.
//
// Independent of ClosedChainGravity on purpose: the projection is the non-RT
// ClosedChainHandle (converged while-loop, SVD), and the root pose is not
// substituted — the handle holds a free-flyer root at its SEED (WD-38), so the
// oracle is built with the root pose IN the seed and reads the energy of the
// configuration it projected. Only the requested joints are perturbed (no
// quaternion difference).
#pragma once

#include "rtc_urdf_bridge/closed_chain_handle.hpp"
#include "rtc_urdf_bridge/pinocchio_model_builder.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/algorithm/energy.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/multibody/data.hpp>
#pragma GCC diagnostic pop

#include <Eigen/Core>
#include <gtest/gtest.h>

#include <array>
#include <map>
#include <string>
#include <vector>

namespace integrated_bringup::testfx {

/// Root pose as the free-flyer stores it: x y z qx qy qz qw.
using RootPose = std::array<double, 7>;

/// @param q_by_name a value for every independent joint of the closure
/// @param wrt       the joints to differentiate over
/// @return ∂V/∂q for each of `wrt` [N·m]
inline std::map<std::string, double> GravityByPotentialGradient(
    const rtc_urdf_bridge::PinocchioModelBuilder& builder, const RootPose& root,
    const std::map<std::string, double>& q_by_name, const std::vector<std::string>& wrt) {
  const auto model = builder.GetFullModel();
  Eigen::VectorXd seed = builder.GetClosureReferenceConfig();
  if (seed.size() != model->nq) {
    seed = pinocchio::neutral(*model);
  }
  for (Eigen::Index i = 0; i < 7; ++i) {
    seed[i] = root[static_cast<std::size_t>(i)];
  }
  rtc_urdf_bridge::ClosedChainHandle oracle(model, builder.GetConstraintModels(),
                                            builder.GetClosureActuatedJointIds(), seed);
  const std::vector<std::string> indep = oracle.GetIndependentJointNames();
  std::vector<double> q_a(indep.size());
  for (std::size_t k = 0; k < indep.size(); ++k) {
    q_a[k] = q_by_name.at(indep[k]);
  }
  pinocchio::Data data(*model);
  auto energy = [&](const std::vector<double>& q) {
    const auto st = oracle.Update(q);
    EXPECT_TRUE(st.converged) << "oracle projection did not converge";
    return pinocchio::computePotentialEnergy(*model, data, oracle.GetFullConfiguration());
  };
  constexpr double h = 1e-5;
  std::map<std::string, double> grad;
  for (const auto& name : wrt) {
    std::size_t k = 0;
    while (k < indep.size() && indep[k] != name) {
      ++k;
    }
    EXPECT_LT(k, indep.size()) << name << " is not an independent joint";
    if (k == indep.size()) {
      continue;
    }
    std::vector<double> plus = q_a;
    std::vector<double> minus = q_a;
    plus[k] += h;
    minus[k] -= h;
    grad[name] = (energy(plus) - energy(minus)) / (2.0 * h);
  }
  return grad;
}

}  // namespace integrated_bringup::testfx
