// position_margin vs the CLIK position box (#473).
//
// `integration.position_margin` applies to both ends of every joint, so a joint
// narrower than twice the margin inverts. The refusal is #468's; this pins
// ATTRIBUTION: the downstream consumer sees only post-margin numbers and an
// index, so LoadConfig must report the joint NAME, raw range, margin applied and
// the largest margin that fits. The margin and joint are derived from the URDF,
// so a limit change cannot silently stop the inversion.
#include "integrated_bringup/controllers/demo_wbc_controller.hpp"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
#include <pinocchio/parsers/urdf.hpp>
#pragma GCC diagnostic pop

#include <limits>
#include <memory>
#include <string>

namespace {

using integrated_bringup::DemoWbcController;

/// The narrowest joint of the loaded model. Finite spans only (a continuous
/// joint's ±inf limits cannot invert).
struct NarrowestJoint {
  std::string name;
  double width{std::numeric_limits<double>::infinity()};
};

NarrowestJoint FindNarrowestJoint() {
  pinocchio::Model model;
  pinocchio::urdf::buildModel(RTC_UR5E_URDF_PATH, model);
  NarrowestJoint out;
  for (std::size_t j = 1; j < static_cast<std::size_t>(model.njoints); ++j) {
    const auto first = static_cast<Eigen::Index>(model.joints[j].idx_q());
    for (Eigen::Index i = first;
         i < first + static_cast<Eigen::Index>(model.joints[j].nq()) && i < model.nq; ++i) {
      const double w = model.upperPositionLimit[i] - model.lowerPositionLimit[i];
      if (std::isfinite(w) && w < out.width) {
        out.width = w;
        out.name = model.names[j];
      }
    }
  }
  return out;
}

/// The shipped config with one key replaced (see test_wbc_layout_profile_gate);
/// `tsid` names hand contact frames absent from the arm-only model.
YAML::Node ConfigWithMargin(double margin) {
  YAML::Node cfg = YAML::LoadFile(RTC_WBC_CONFIG_PATH)["demo_wbc_controller"];
  cfg.remove("tsid");
  cfg["integration"]["position_margin"] = margin;
  return cfg;
}

TEST(WbcPositionMarginBox, AnInvertingMarginIsRefusedByNameAndNotByIndex) {
  const NarrowestJoint narrow = FindNarrowestJoint();
  ASSERT_FALSE(narrow.name.empty()) << "no finitely-limited joint in the fixture URDF";

  // Just past where the ends cross: inverts only the narrowest joint.
  const double margin = 0.5 * narrow.width + 0.01;
  DemoWbcController ctrl(RTC_UR5E_URDF_PATH);

  try {
    ctrl.LoadConfig(ConfigWithMargin(margin));
    ADD_FAILURE() << "a margin of " << margin << " inverts joint '" << narrow.name << "' (width "
                  << narrow.width << ") and was accepted";
  } catch (const std::runtime_error& e) {
    const std::string msg = e.what();
    // The four things the operator cannot recover from the downstream message.
    EXPECT_NE(msg.find(narrow.name), std::string::npos)
        << "the message does not name the joint — the operator is left with an index: " << msg;
    EXPECT_NE(msg.find("position_margin"), std::string::npos)
        << "the message does not name the key that produced the box: " << msg;
    EXPECT_NE(msg.find(std::to_string(margin)), std::string::npos)
        << "the message does not carry the margin that was applied: " << msg;
    EXPECT_NE(msg.find(std::to_string(0.5 * narrow.width)), std::string::npos)
        << "the message does not say what margin would fit: " << msg;
    // Attribution: this is the binding's box, not the downstream consumer's.
    EXPECT_NE(msg.find("demo_wbc_controller"), std::string::npos) << msg;
    EXPECT_EQ(msg.find("ClikReferenceGenerator"), std::string::npos)
        << "the downstream gate answered first, so the message still cannot name the cause: "
        << msg;
  }
}

TEST(WbcPositionMarginBox, AMarginThatPinsAJointExactlyIsStillAccepted) {
  // q_min == q_max is a legitimate pinned joint, not an inversion (#468);
  // refusing it would fail a working bring-up.
  const NarrowestJoint narrow = FindNarrowestJoint();
  ASSERT_FALSE(narrow.name.empty());

  DemoWbcController ctrl(RTC_UR5E_URDF_PATH);
  EXPECT_NO_THROW(ctrl.LoadConfig(ConfigWithMargin(0.5 * narrow.width)))
      << "a margin that pins joint '" << narrow.name << "' exactly was refused as an inversion";
}

TEST(WbcPositionMarginBox, TheShippedMarginLeavesEveryJointABox) {
  // The shipped margin must fit inside every joint of the shipped model.
  const YAML::Node cfg = YAML::LoadFile(RTC_WBC_CONFIG_PATH)["demo_wbc_controller"];
  const double shipped = cfg["integration"]["position_margin"].as<double>(0.02);
  const NarrowestJoint narrow = FindNarrowestJoint();

  EXPECT_LT(shipped, 0.5 * narrow.width)
      << "the SHIPPED margin " << shipped << " inverts joint '" << narrow.name << "' (width "
      << narrow.width << ") — this is a shipped-config regression, not a test failure";

  DemoWbcController ctrl(RTC_UR5E_URDF_PATH);
  EXPECT_NO_THROW(ctrl.LoadConfig(ConfigWithMargin(shipped)));
}

}  // namespace
