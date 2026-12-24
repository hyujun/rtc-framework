// Unit tests for the shared pull-estimator wiring helper (#167 P3):
// tip-link → fingertip-slot resolve, degenerate-config gating, pinch-geometry
// plane normal, and baseline arming on the grasp_detected rising edge.
//
// Configs are built through ApplyPullEstimatorBlock (the production YAML
// parser) so key names cannot drift from demo_shared.yaml.

#include "integrated_bringup/support/pull_estimator_wiring.hpp"

#include <Eigen/Core>
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using integrated_bringup::ConfigurePullEstimatorWiring;
using integrated_bringup::DemoSharedConfig;
using integrated_bringup::PullEstimatorWiring;
using integrated_bringup::UpdatePullEstimator;

constexpr double kRateHz = 500.0;
constexpr double kDt = 1.0 / kRateHz;

// tree-model tip_links order for ur5e_p1a (_base.yaml) — slot indices 0..3.
const std::vector<std::string> kTipLinks = {"thumb_tip_link", "index_tip_link", "middle_tip_link",
                                            "ring_tip_link"};

DemoSharedConfig ParseShared(const std::string& yaml) {
  DemoSharedConfig cfg;
  integrated_bringup::ApplyDemoSharedConfig(YAML::Load(yaml)["demo_shared"], cfg);
  return cfg;
}

// Minimal production-shaped pull_estimator block. The gate normal is derived
// per tick from the signed plane normal (thumb −n, opposing fingers +n), so an
// opposing squeeze cancels and f_n is positive for both.
DemoSharedConfig MakeSharedConfig(const std::string& extra_yaml = "") {
  return ParseShared(R"(
demo_shared:
  pull_estimator:
    enabled: true
    min_valid_contacts: 2
    plane_normal_source: "fixed"
    plane_normal: [0.0, 0.0, 1.0]
    required_roles: ["thumb"]
    tips:
      tip_names: ["thumb", "index", "middle"]
      thumb:
        link: "thumb_tip_link"
        force_sign: 1.0
      index:
        link: "index_tip_link"
        force_sign: 1.0
      middle:
        link: "middle_tip_link"
        force_sign: 1.0
)" + extra_yaml);
}

// Configure and require an enabled estimator.
void ConfigureEnabled(const DemoSharedConfig& cfg, PullEstimatorWiring& w) {
  ConfigurePullEstimatorWiring(cfg, kRateHz, kTipLinks, w);
  ASSERT_TRUE(w.enabled());
}

// Stage a 3-contact opposing pinch: forces are finger-on-object (force_sign
// +1 in MakeSharedConfig), squeeze along ±z cancels, `pull` rides in-plane.
void StagePinchInputs(PullEstimatorWiring& w, const Eigen::Vector3d& pull) {
  for (int k = 0; k < w.num_contacts; ++k) {
    const auto ki = static_cast<std::size_t>(k);
    auto& in = w.inputs[ki];
    in.valid = true;
    in.rotation = Eigen::Matrix3d::Identity();
    const double fz = (k == w.thumb_contact) ? 2.0 : -1.0;  // opposing squeeze
    in.force = Eigen::Vector3d(-pull.x() / 3.0, -pull.y() / 3.0, fz);
    w.positions[ki] = Eigen::Vector3d::Zero();
    w.position_valid[ki] = true;
  }
  // Pinch geometry positions: thumb at origin, index/middle above.
  if (w.thumb_contact >= 0) {
    int opposing = 0;
    for (int k = 0; k < w.num_contacts; ++k) {
      if (k == w.thumb_contact) {
        continue;
      }
      const double y = (opposing == 0) ? 0.01 : -0.01;
      w.positions[static_cast<std::size_t>(k)] = Eigen::Vector3d(0.0, y, 0.02);
      ++opposing;
    }
  }
}

const rtc::grasp::PullEstimate& SettleTicks(PullEstimatorWiring& w, bool grasp_detected,
                                            int ticks) {
  const rtc::grasp::PullEstimate* est = nullptr;
  for (int i = 0; i < ticks; ++i) {
    est = &UpdatePullEstimator(w, grasp_detected, kDt);
  }
  return *est;
}

// ── E-STOP tick (#234 P-1) ─────────────────────────────────────────────────

TEST(PullEstimatorWiring, EstopTickInvalidatesAndDecaysTheEstimate) {
  const DemoSharedConfig cfg = MakeSharedConfig();
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(cfg, w));

  StagePinchInputs(w, Eigen::Vector3d(3.0, 0.0, 0.0));
  const rtc::grasp::PullEstimate& live = SettleTicks(w, /*grasp_detected=*/true, 200);
  ASSERT_TRUE(live.valid);
  const double live_magnitude = live.magnitude;
  ASSERT_GT(live_magnitude, 0.1);

  // Inputs stay staged from the last live tick: the E-STOP tick must ignore
  // them, or a frozen valid=1 estimate is published under its stamp.
  rtc::grasp::PullEstimateData out{};
  integrated_bringup::StageEstopPullTick(w, kDt, out);

  EXPECT_FALSE(out.valid);
  EXPECT_FALSE(out.slip_risk);
  EXPECT_EQ(out.valid_contact_count, 0);
  EXPECT_EQ(w.opposing_mask, 0);
  // Bounded decay, not a hard zero: same policy as transient contact loss.
  EXPECT_LT(static_cast<double>(out.magnitude), live_magnitude);
  EXPECT_GT(static_cast<double>(out.magnitude), 0.0);

  // Held E-STOP keeps decaying toward zero.
  for (int i = 0; i < 500; ++i) {
    integrated_bringup::StageEstopPullTick(w, kDt, out);
  }
  EXPECT_FALSE(out.valid);
  EXPECT_LT(static_cast<double>(out.magnitude), 1e-3);
}

TEST(PullEstimatorWiring, EstopTickIsANoOpOnADisabledWiring) {
  PullEstimatorWiring w;  // never configured → disabled
  ASSERT_FALSE(w.enabled());
  rtc::grasp::PullEstimateData out{};
  out.magnitude = 7.0F;
  out.valid = true;
  integrated_bringup::StageEstopPullTick(w, kDt, out);
  // A disabled wiring leaves the caller's field as found, not zeroed.
  EXPECT_TRUE(out.valid);
  EXPECT_FLOAT_EQ(out.magnitude, 7.0F);
}

TEST(PullEstimatorWiring, EstopTickClearsTheBaselineArmingEdge) {
  // A grasp detected before the E-STOP must not arm a baseline against the
  // stopped tick's forces: the rising edge is re-required after release.
  const DemoSharedConfig cfg = MakeSharedConfig(R"(
    use_baseline_subtraction: true
)");
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(cfg, w));
  ASSERT_TRUE(w.use_baseline);

  StagePinchInputs(w, Eigen::Vector3d(2.0, 0.0, 0.0));
  SettleTicks(w, /*grasp_detected=*/true, 10);
  ASSERT_TRUE(w.prev_grasp_detected);

  rtc::grasp::PullEstimateData out{};
  integrated_bringup::StageEstopPullTick(w, kDt, out);
  EXPECT_FALSE(w.prev_grasp_detected);
}

TEST(PullEstimatorWiring, ConfigureResolvesSlotsAndThumbRole) {
  const DemoSharedConfig cfg = MakeSharedConfig();
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(cfg, w));
  EXPECT_EQ(w.num_contacts, 3);
  EXPECT_EQ(w.slot[0], 0);  // thumb → tip_links[0]
  EXPECT_EQ(w.slot[1], 1);
  EXPECT_EQ(w.slot[2], 2);
  EXPECT_EQ(w.thumb_contact, 0);
  EXPECT_FALSE(w.use_baseline);
  EXPECT_EQ(w.normal_source, integrated_bringup::PullPlaneNormalSource::kFixed);
}

TEST(PullEstimatorWiring, ConfigureThrowsOnUnknownTipLink) {
  const DemoSharedConfig cfg = MakeSharedConfig();
  PullEstimatorWiring w;
  const std::vector<std::string> wrong_links = {"thumb_tip_link", "index_tip_link",
                                                "pinky_tip_link"};
  EXPECT_THROW(ConfigurePullEstimatorWiring(cfg, kRateHz, wrong_links, w), std::runtime_error);
}

TEST(PullEstimatorWiring, ConfigureStaysDisabledWithoutLinksOrBlock) {
  const DemoSharedConfig cfg = MakeSharedConfig();
  PullEstimatorWiring w;
  ConfigurePullEstimatorWiring(cfg, kRateHz, {}, w);  // no FK-backed slots
  EXPECT_FALSE(w.enabled());

  DemoSharedConfig no_block;  // pull_estimator block absent
  ConfigurePullEstimatorWiring(no_block, kRateHz, kTipLinks, w);
  EXPECT_FALSE(w.enabled());

  DemoSharedConfig disabled = MakeSharedConfig();
  disabled.pull_estimator_enabled = false;
  ConfigurePullEstimatorWiring(disabled, kRateHz, kTipLinks, w);
  EXPECT_FALSE(w.enabled());
}

TEST(PullEstimatorWiring, ConfigureThrowsWithoutThumbRole) {
  // The per-contact gate normal is derived from the thumb-opposition axis, so a
  // 'thumb' role is mandatory for BOTH plane_normal sources.
  for (const auto source : {integrated_bringup::PullPlaneNormalSource::kPinchGeometry,
                            integrated_bringup::PullPlaneNormalSource::kFixed}) {
    DemoSharedConfig cfg = MakeSharedConfig();
    cfg.pull_plane_normal_source = source;
    cfg.pull_tip_roles[0] = "palm";  // no "thumb" role anywhere
    PullEstimatorWiring w;
    EXPECT_THROW(ConfigurePullEstimatorWiring(cfg, kRateHz, kTipLinks, w), std::runtime_error);
  }
}

TEST(PullEstimatorWiring, DerivesSignedPinchNormalPerContact) {
  const DemoSharedConfig cfg = MakeSharedConfig();  // fixed plane_normal [0,0,1]
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(cfg, w));

  StagePinchInputs(w, Eigen::Vector3d(1.0, 0.0, 0.0));
  (void)UpdatePullEstimator(w, /*grasp_detected=*/true, kDt);

  // Thumb normal = −plane_normal, opposing = +plane_normal: the FK-derived gate
  // normal, independent of the fingertip rotation (hemispherical tips).
  EXPECT_NEAR((w.inputs[0].contact_normal - Eigen::Vector3d(0.0, 0.0, -1.0)).norm(), 0.0, 1e-9);
  EXPECT_NEAR((w.inputs[1].contact_normal - Eigen::Vector3d(0.0, 0.0, 1.0)).norm(), 0.0, 1e-9);
  EXPECT_NEAR((w.inputs[2].contact_normal - Eigen::Vector3d(0.0, 0.0, 1.0)).norm(), 0.0, 1e-9);
}

TEST(PullEstimatorWiring, FixedNormalInPlanePull) {
  const DemoSharedConfig cfg = MakeSharedConfig();
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(cfg, w));

  StagePinchInputs(w, Eigen::Vector3d(1.5, 0.0, 0.0));
  const rtc::grasp::PullEstimate& est = SettleTicks(w, /*grasp_detected=*/true, 1000);
  ASSERT_TRUE(est.valid);
  EXPECT_NEAR(est.force_filtered.x(), 1.5, 1e-3);
  EXPECT_NEAR(est.force_filtered.y(), 0.0, 1e-6);
  EXPECT_NEAR(est.force_filtered.z(), 0.0, 1e-6);  // squeeze + P∥ cancel z
}

TEST(PullEstimatorWiring, PinchGeometryNormalMatchesFixed) {
  DemoSharedConfig cfg = MakeSharedConfig();
  cfg.pull_plane_normal_source = integrated_bringup::PullPlaneNormalSource::kPinchGeometry;
  cfg.pull_plane_normal = Eigen::Vector3d::UnitX();  // must be ignored
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(cfg, w));

  // StagePinchInputs geometry: index/middle midpoint (0,0,0.02) − thumb (0,0,0)
  // → normal +z, identical to the fixed-normal test.
  StagePinchInputs(w, Eigen::Vector3d(0.0, 2.0, 0.0));
  const rtc::grasp::PullEstimate& est = SettleTicks(w, true, 1000);
  ASSERT_TRUE(est.valid);
  EXPECT_NEAR(est.force_filtered.y(), 2.0, 1e-3);
  EXPECT_NEAR(est.force_filtered.z(), 0.0, 1e-6);
}

TEST(PullEstimatorWiring, PinchGeometryInvalidWithoutThumbPosition) {
  DemoSharedConfig cfg = MakeSharedConfig();
  cfg.pull_plane_normal_source = integrated_bringup::PullPlaneNormalSource::kPinchGeometry;
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(cfg, w));

  StagePinchInputs(w, Eigen::Vector3d(1.0, 0.0, 0.0));
  w.position_valid[static_cast<std::size_t>(w.thumb_contact)] = false;  // thumb FK dropout
  const rtc::grasp::PullEstimate& est = SettleTicks(w, true, 10);
  EXPECT_FALSE(est.valid);  // degenerate normal → invalid tick + decay
}

TEST(PullEstimatorWiring, BaselineArmsOnGraspRisingEdge) {
  DemoSharedConfig cfg = MakeSharedConfig();
  cfg.pull_use_baseline_subtraction = true;
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(cfg, w));

  // Constant in-plane bias present before the grasp is established.
  StagePinchInputs(w, Eigen::Vector3d(1.0, 0.0, 0.0));
  (void)SettleTicks(w, /*grasp_detected=*/false, 500);

  // Rising edge arms the snapshot: the bias is captured and subtracted.
  const rtc::grasp::PullEstimate& zeroed = SettleTicks(w, /*grasp_detected=*/true, 1000);
  ASSERT_TRUE(zeroed.valid);
  EXPECT_TRUE(zeroed.baseline_applied);
  EXPECT_NEAR(zeroed.force_filtered.norm(), 0.0, 1e-3);

  // Extra pull on top of the captured bias is what remains.
  StagePinchInputs(w, Eigen::Vector3d(2.0, 0.0, 0.0));
  const rtc::grasp::PullEstimate& extra = SettleTicks(w, true, 1000);
  ASSERT_TRUE(extra.valid);
  EXPECT_NEAR(extra.force_filtered.x(), 1.0, 1e-3);
}

// ── Observed grasp shape ────────────────────────────────────────────────────
// The symmetric fixture above cannot tell a touch-selected axis from an all-tips
// centroid. These use four asymmetric tips where no candidate opposing set
// shares an axis (the three-tip centroid is no single tip's position).

// Enough ticks to latch the touch hysteresis and converge the axis (the
// filtered estimate is not settled yet).
constexpr int kShapeSettleTicks = 50;
// ~1 s at 500 Hz — long enough for the 5 Hz output filter to settle.
constexpr int kFilterSettleTicks = 500;

const Eigen::Vector3d kThumbPos(0.0, 0.0, 0.0);
const Eigen::Vector3d kIndexPos(0.0, 0.03, 0.02);
const Eigen::Vector3d kMiddlePos(0.0, 0.0, 0.025);
const Eigen::Vector3d kRingPos(0.0, -0.04, 0.015);
const std::array<Eigen::Vector3d, 4> kTipPos = {kThumbPos, kIndexPos, kMiddlePos, kRingPos};

// Contact-index bitmask over {thumb=0, index=1, middle=2, ring=3}, matching
// PullEstimatorWiring::opposing_mask (which never sets the thumb's bit).
constexpr std::uint8_t kThumb = 1U << 0U;
constexpr std::uint8_t kIndex = 1U << 1U;
constexpr std::uint8_t kMiddle = 1U << 2U;
constexpr std::uint8_t kRing = 1U << 3U;

DemoSharedConfig MakeFourTipPinchConfig() {
  const std::string yaml = R"(
demo_shared:
  pull_estimator:
    enabled: true
    min_valid_contacts: 2
    plane_normal_source: "pinch_geometry"
    required_roles: ["thumb"]
    tips:
      tip_names: ["thumb", "index", "middle", "ring"]
      thumb:
        link: "thumb_tip_link"
        force_sign: 1.0
      index:
        link: "index_tip_link"
        force_sign: 1.0
      middle:
        link: "middle_tip_link"
        force_sign: 1.0
      ring:
        link: "ring_tip_link"
        force_sign: 1.0
)";
  return ParseShared(yaml);
}

bool Touches(std::uint8_t touching, int k) {
  return (touching & (1U << static_cast<unsigned>(k))) != 0U;
}

// Un-normalized pinch axis (opposing centroid − thumb) for a touching set.
Eigen::Vector3d ExpectedAxis(std::uint8_t touching) {
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  int n = 0;
  for (int k = 1; k < 4; ++k) {
    if (Touches(touching, k)) {
      sum += kTipPos[static_cast<std::size_t>(k)];
      ++n;
    }
  }
  return sum / static_cast<double>(n) - kThumbPos;
}

// -P∥(total) — what the estimator must report pre-filter for a given plane.
Eigen::Vector3d ExpectedRaw(const Eigen::Vector3d& total, const Eigen::Vector3d& axis) {
  const Eigen::Vector3d n = axis.normalized();
  return -(total - n * n.dot(total));
}

// FK valid on all four tips, force only on the contacts in `touching`: the
// others read zero (FK-valid but not gripping). The squeeze deliberately does
// not cancel (thumb +3, opposing −1.5 each) so the residual shows the projection
// plane. `pull` is shared over the touching tips, summing to the external load.
void StageFourTipInputs(PullEstimatorWiring& w, std::uint8_t touching,
                        const Eigen::Vector3d& pull = Eigen::Vector3d::Zero()) {
  int n_touching = 0;
  for (int k = 0; k < 4; ++k) {
    if (Touches(touching, k)) {
      ++n_touching;
    }
  }
  for (int k = 0; k < w.num_contacts; ++k) {
    const auto ki = static_cast<std::size_t>(k);
    const bool touches = Touches(touching, k);
    auto& in = w.inputs[ki];
    in.valid = true;  // sensor is healthy either way; only the force differs
    in.rotation = Eigen::Matrix3d::Identity();
    const double fz = (k == w.thumb_contact) ? 3.0 : -1.5;
    const Eigen::Vector3d share =
        (n_touching > 0) ? Eigen::Vector3d(-pull / static_cast<double>(n_touching)) : pull;
    in.force = touches ? Eigen::Vector3d(share.x(), share.y(), fz) : Eigen::Vector3d::Zero();
    w.positions[ki] = kTipPos[ki];
    w.position_valid[ki] = true;
  }
}

TEST(PullEstimatorWiring, PinchAxisFollowsTheTouchingTipsOnly) {
  struct Case {
    const char* name;
    std::uint8_t touching;
    std::uint8_t expected_mask;
    int expected_contacts;
  };

  const std::array<Case, 4> cases = {
      Case{"thumb+index", kThumb | kIndex, kIndex, 2},
      Case{"thumb+middle", kThumb | kMiddle, kMiddle, 2},
      Case{"thumb+index+middle", kThumb | kIndex | kMiddle, kIndex | kMiddle, 3},
      Case{"thumb+index+middle+ring", kThumb | kIndex | kMiddle | kRing, kIndex | kMiddle | kRing,
           4},
  };

  // The fixture must tell the four axes apart, or a wrong opposing set passes.
  for (std::size_t a = 0; a < cases.size(); ++a) {
    for (std::size_t b = a + 1; b < cases.size(); ++b) {
      ASSERT_GT((ExpectedAxis(cases[a].touching).normalized() -
                 ExpectedAxis(cases[b].touching).normalized())
                    .norm(),
                0.1)
          << cases[a].name << " vs " << cases[b].name;
    }
  }

  for (const Case& c : cases) {
    SCOPED_TRACE(c.name);
    PullEstimatorWiring w;
    ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(MakeFourTipPinchConfig(), w));

    StageFourTipInputs(w, c.touching);
    const rtc::grasp::PullEstimate& est =
        SettleTicks(w, /*grasp_detected=*/true, kShapeSettleTicks);
    ASSERT_TRUE(est.valid);

    // The axis is observable through the gate normal: opposing +n̂, thumb −n̂.
    const Eigen::Vector3d expected = ExpectedAxis(c.touching).normalized();
    EXPECT_EQ(w.opposing_mask, c.expected_mask);
    EXPECT_NEAR(
        (w.inputs[static_cast<std::size_t>(w.thumb_contact)].contact_normal + expected).norm(), 0.0,
        1e-9);
    for (int k = 1; k < 4; ++k) {
      if (Touches(c.expected_mask, k)) {
        EXPECT_NEAR((w.inputs[static_cast<std::size_t>(k)].contact_normal - expected).norm(), 0.0,
                    1e-9)
            << "contact " << k;
      }
    }
    // Only the touching tips are summed, so the count matches the shape.
    EXPECT_EQ(est.valid_contact_count, c.expected_contacts);
  }
}

TEST(PullEstimatorWiring, IdleTipDoesNotSkewTheAxisOrTheEstimate) {
  // Regression: an idle middle/ring finger hovering nearby must not tilt the
  // pinch plane, and with it the published force.
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(MakeFourTipPinchConfig(), w));

  StageFourTipInputs(w, kThumb | kIndex);
  const rtc::grasp::PullEstimate& est = SettleTicks(w, true, kShapeSettleTicks);
  ASSERT_TRUE(est.valid);

  const Eigen::Vector3d pinch_axis = ExpectedAxis(kIndex);
  const Eigen::Vector3d all_tips_axis = ExpectedAxis(kIndex | kMiddle | kRing);
  ASSERT_GT((all_tips_axis.normalized() - pinch_axis.normalized()).norm(), 0.1);
  EXPECT_NEAR((w.inputs[1].contact_normal - pinch_axis.normalized()).norm(), 0.0, 1e-9);

  // thumb +3 z, index -1.5 z (the idle tips contribute nothing).
  const Eigen::Vector3d total(0.0, 0.0, 1.5);
  const Eigen::Vector3d want = ExpectedRaw(total, pinch_axis);
  const Eigen::Vector3d skewed = ExpectedRaw(total, all_tips_axis);
  ASSERT_GT((want - skewed).norm(),
            0.1);  // the estimate can tell them apart too
  EXPECT_NEAR((est.force_raw - want).norm(), 0.0, 1e-9);
}

TEST(PullEstimatorWiring, NoAxisIsInventedBeforeTheFirstTouch) {
  // Touch selection is axis-independent, so there is no circular cold start: the
  // first tick is invalid, the second has the real axis, none uses a guess.
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(MakeFourTipPinchConfig(), w));

  StageFourTipInputs(w, kThumb | kIndex);
  const rtc::grasp::PullEstimate& first = UpdatePullEstimator(w, true, kDt);
  EXPECT_EQ(w.opposing_mask, 0);
  EXPECT_FALSE(first.valid);  // no axis ⇒ no estimate, rather than a provisional one

  const rtc::grasp::PullEstimate& second = UpdatePullEstimator(w, true, kDt);
  EXPECT_EQ(w.opposing_mask, kIndex);
  EXPECT_TRUE(second.valid);
  EXPECT_NEAR((w.inputs[1].contact_normal - ExpectedAxis(kIndex).normalized()).norm(), 0.0, 1e-9);
}

TEST(PullEstimatorWiring, ShapeChangeRetargetsTheAxis) {
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(MakeFourTipPinchConfig(), w));

  StageFourTipInputs(w, kThumb | kIndex);
  (void)SettleTicks(w, true, kShapeSettleTicks);
  EXPECT_EQ(w.opposing_mask, kIndex);

  // Regrip onto the middle finger: the index lets go, middle takes over.
  StageFourTipInputs(w, kThumb | kMiddle);
  const rtc::grasp::PullEstimate& est = SettleTicks(w, true, kShapeSettleTicks);
  ASSERT_TRUE(est.valid);
  EXPECT_EQ(w.opposing_mask, kMiddle);
  EXPECT_NEAR((w.inputs[2].contact_normal - ExpectedAxis(kMiddle).normalized()).norm(), 0.0, 1e-9);
}

TEST(PullEstimatorWiring, TipParkedInTheHysteresisBandDoesNotChatter) {
  // Regression: selecting the opposing set from contact_active made axis and
  // latch depend on each other, so a marginal tip could flap every tick. A tip
  // parked between the thresholds is decided once by its own hysteresis.
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(MakeFourTipPinchConfig(), w));

  // middle at |f| = 0.3 N: inside the band (off 0.2, on 0.5), never latched.
  StageFourTipInputs(w, kThumb | kIndex | kMiddle);
  w.inputs[2].force = Eigen::Vector3d(0.0, 0.0, -0.3);
  (void)SettleTicks(w, true, kShapeSettleTicks);
  EXPECT_EQ(w.opposing_mask, kIndex) << "a tip below the ON threshold must not join";

  const std::uint8_t settled_mask = w.opposing_mask;
  for (int i = 0; i < 200; ++i) {
    (void)UpdatePullEstimator(w, true, kDt);
    ASSERT_EQ(w.opposing_mask, settled_mask) << "mask changed on tick " << i;
  }
}

TEST(PullEstimatorWiring, BaselineArmsOnTheEdgeAndFollowsTheAxis) {
  // The baseline stores the UNPROJECTED wrench, so a regrip that rotates the
  // plane carries the subtraction; a pre-projected snapshot leaves a residual.
  DemoSharedConfig cfg = MakeFourTipPinchConfig();
  cfg.pull_use_baseline_subtraction = true;
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(cfg, w));

  // Tick 1 has no axis yet; tick 2 is the first valid one and snapshots.
  StageFourTipInputs(w, kThumb | kIndex);
  const rtc::grasp::PullEstimate& armed = SettleTicks(w, /*grasp_detected=*/true, 2);
  ASSERT_TRUE(armed.valid);
  EXPECT_TRUE(armed.baseline_applied);
  EXPECT_NEAR(armed.force_raw.norm(), 0.0, 1e-12);

  // Regrip ~34 deg away, same wrench sum: any residual is the baseline failing.
  StageFourTipInputs(w, kThumb | kMiddle);
  const rtc::grasp::PullEstimate& after = SettleTicks(w, true, kShapeSettleTicks);
  ASSERT_TRUE(after.valid);
  EXPECT_EQ(w.opposing_mask, kMiddle);
  EXPECT_NEAR(after.force_raw.norm(), 0.0, 1e-12);

  // The fixture discriminates: a pre-projected snapshot would leave this much.
  const Eigen::Vector3d total(0.0, 0.0, 1.5);
  const Eigen::Vector3d stale_residual =
      ExpectedRaw(total, ExpectedAxis(kMiddle)) - ExpectedRaw(total, ExpectedAxis(kIndex));
  ASSERT_GT(stale_residual.norm(), 0.1);
}

TEST(PullEstimatorWiring, PullIsRecoveredUnderAChangingContactSet) {
  // The gate normal is only half the story — the same axis drives the in-plane
  // projection that produces the published number.
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(MakeFourTipPinchConfig(), w));

  // +x is in-plane for every candidate axis (all in y-z), so the load must be
  // recovered whatever the shape.
  const Eigen::Vector3d pull(1.0, 0.0, 0.0);

  StageFourTipInputs(w, kThumb | kIndex, pull);
  const rtc::grasp::PullEstimate& pinch = SettleTicks(w, true, kFilterSettleTicks);
  ASSERT_TRUE(pinch.valid);
  EXPECT_EQ(w.opposing_mask, kIndex);
  EXPECT_NEAR(pinch.force_filtered.x(), pull.x(), 1e-3);

  StageFourTipInputs(w, kThumb | kIndex | kMiddle | kRing, pull);
  const rtc::grasp::PullEstimate& four = SettleTicks(w, true, kFilterSettleTicks);
  ASSERT_TRUE(four.valid);
  EXPECT_EQ(w.opposing_mask, kIndex | kMiddle | kRing);
  EXPECT_NEAR(four.force_filtered.x(), pull.x(), 1e-3);
}

TEST(PullEstimatorWiring, ResetRtStateDropsTheGraspEdgeAndTheContactSet) {
  DemoSharedConfig cfg = MakeFourTipPinchConfig();
  cfg.pull_use_baseline_subtraction = true;
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(cfg, w));

  StageFourTipInputs(w, kThumb | kIndex);
  const rtc::grasp::PullEstimate& settled = SettleTicks(w, true, kShapeSettleTicks);
  ASSERT_TRUE(settled.valid);
  ASSERT_EQ(w.opposing_mask, kIndex);
  ASSERT_TRUE(w.prev_grasp_detected);
  ASSERT_TRUE(settled.baseline_applied);

  integrated_bringup::ResetPullEstimatorRtState(w);
  EXPECT_FALSE(w.prev_grasp_detected);
  EXPECT_EQ(w.opposing_mask, 0);
  EXPECT_FALSE(w.estimator->estimate().baseline_applied);

  // Re-activation: a grasp_detected high from tick one must read as a fresh edge.
  StageFourTipInputs(w, kThumb | kIndex);
  const rtc::grasp::PullEstimate& first = UpdatePullEstimator(w, true, kDt);
  EXPECT_EQ(w.opposing_mask, 0) << "touch hysteresis must start from cold";
  EXPECT_FALSE(first.valid);
  const rtc::grasp::PullEstimate& second = UpdatePullEstimator(w, true, kDt);
  EXPECT_TRUE(second.valid);
  EXPECT_TRUE(second.baseline_applied) << "the edge re-armed after the reset";
}

TEST(PullEstimatorWiring, ConfigureThrowsWithoutAnOpposingTipUnderPinchGeometry) {
  // A thumb-only pinch_geometry config can never form a pair: fail at configure.
  // min_valid_contacts is 1 to isolate this rule from the contact-count check in
  // PullForceEstimator::Init (#234 P-6).
  const std::string yaml = R"(
demo_shared:
  pull_estimator:
    enabled: true
    min_valid_contacts: 1
    plane_normal_source: "pinch_geometry"
    tips:
      tip_names: ["thumb"]
      thumb:
        link: "thumb_tip_link"
)";
  const DemoSharedConfig cfg = ParseShared(yaml);
  PullEstimatorWiring w;
  EXPECT_THROW(ConfigurePullEstimatorWiring(cfg, kRateHz, kTipLinks, w), std::runtime_error);
  // A throw must leave the wiring disabled, not "enabled with zero contacts".
  EXPECT_FALSE(w.enabled());
}

TEST(PullEstimatorWiring, ConfigureAllowsASingleTipUnderAFixedNormal) {
  // The fixed normal never consults the opposing set.
  const std::string yaml = R"(
demo_shared:
  pull_estimator:
    enabled: true
    min_valid_contacts: 1
    plane_normal_source: "fixed"
    plane_normal: [0.0, 0.0, 1.0]
    tips:
      tip_names: ["thumb"]
      thumb:
        link: "thumb_tip_link"
)";
  const DemoSharedConfig cfg = ParseShared(yaml);
  PullEstimatorWiring w;
  ASSERT_NO_THROW(ConfigurePullEstimatorWiring(cfg, kRateHz, kTipLinks, w));
  EXPECT_TRUE(w.enabled());
  EXPECT_EQ(w.num_contacts, 1);
}

TEST(PullEstimatorWiring, ConfigureThrowsOnRepeatedRole) {
  // Roles key the tip blocks and pick the thumb: a repeat double-counts a tip,
  // and a repeated "thumb" leaves the pinch axis identically zero.
  const std::string yaml = R"(
demo_shared:
  pull_estimator:
    enabled: true
    plane_normal_source: "pinch_geometry"
    tips:
      tip_names: ["thumb", "thumb"]
      thumb:
        link: "thumb_tip_link"
)";
  const DemoSharedConfig cfg = ParseShared(yaml);
  PullEstimatorWiring w;
  EXPECT_THROW(ConfigurePullEstimatorWiring(cfg, kRateHz, kTipLinks, w), std::runtime_error);
  EXPECT_FALSE(w.enabled());
}

// ── #234: configure-time gates and the mask bit-order record ────────────────

TEST(PullEstimatorWiring, ConfigureThrowsOnADegenerateFixedNormal) {
  // A zero fixed normal would make every estimate invalid with no signal.
  for (const char* normal : {"[0.0, 0.0, 0.0]", "[.nan, 0.0, 1.0]"}) {
    const std::string yaml = std::string(R"(
    plane_normal: )") + normal +
                             "\n";
    DemoSharedConfig cfg = MakeSharedConfig();
    // MakeSharedConfig already pins a valid fixed normal; overwrite it.
    integrated_bringup::ApplyDemoSharedConfig(
        YAML::Load(std::string("demo_shared:\n  pull_estimator:") + yaml)["demo_shared"], cfg);
    PullEstimatorWiring w;
    EXPECT_THROW(ConfigurePullEstimatorWiring(cfg, kRateHz, kTipLinks, w), std::runtime_error)
        << "plane_normal=" << normal;
    EXPECT_FALSE(w.enabled());
  }
}

TEST(PullEstimatorWiring, ADegenerateFixedNormalIsIgnoredUnderPinchGeometry) {
  // Pinch geometry derives its own normal, so an unused one must not fail.
  const std::string yaml = R"(
demo_shared:
  pull_estimator:
    enabled: true
    min_valid_contacts: 2
    plane_normal_source: "pinch_geometry"
    plane_normal: [0.0, 0.0, 0.0]
    tips:
      tip_names: ["thumb", "index"]
      thumb:
        link: "thumb_tip_link"
      index:
        link: "index_tip_link"
)";
  const DemoSharedConfig cfg = ParseShared(yaml);
  PullEstimatorWiring w;
  EXPECT_NO_THROW(ConfigurePullEstimatorWiring(cfg, kRateHz, kTipLinks, w));
  EXPECT_TRUE(w.enabled());
}

TEST(PullEstimatorWiring, PinchDerivedBasisIsReconstructableFromThePublishedFields) {
  // The wire contract through the FK-derived normal: plane_normal + basis_x +
  // force_inplane must rebuild the in-plane force (#234 AC-1).
  const DemoSharedConfig cfg = MakeSharedConfig(R"(
    plane_normal_source: "pinch_geometry"
)");
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(cfg, w));

  StagePinchInputs(w, Eigen::Vector3d(1.2, -0.4, 0.0));
  const rtc::grasp::PullEstimate& est = SettleTicks(w, /*grasp_detected=*/true, 1000);
  ASSERT_TRUE(est.valid);
  ASSERT_NE(est.basis_source, rtc::grasp::PullBasisSource::kNone);

  const Eigen::Vector3d e_y = est.plane_normal.cross(est.basis_x);
  const Eigen::Vector3d rebuilt = est.basis_x * est.force_inplane.x() + e_y * est.force_inplane.y();
  const Eigen::Vector3d in_plane =
      est.force_filtered - est.plane_normal * (est.plane_normal.dot(est.force_filtered));
  EXPECT_NEAR((rebuilt - in_plane).norm(), 0.0, 1e-9)
      << "rebuilt=" << rebuilt.transpose() << " in_plane=" << in_plane.transpose();
  // The normal really is the observed pinch axis, not the YAML fixed vector.
  EXPECT_NEAR(est.plane_normal.norm(), 1.0, 1e-12);
}

TEST(PullEstimatorWiring, ConfigureRecordsTheRoleOrderForTheMaskBits) {
  // The contact/touch/opposing masks are indexed by contact index; this is the
  // record that lets the CSV header name those bits (#234 P-14).
  const DemoSharedConfig cfg = MakeSharedConfig();
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(cfg, w));
  EXPECT_EQ(w.roles, (std::vector<std::string>{"thumb", "index", "middle"}));
  EXPECT_EQ(static_cast<int>(w.roles.size()), w.num_contacts);
}

TEST(PullEstimatorWiring, AFailedConfigureLeavesNoStaleRoleOrder) {
  // A throw must not leave the previous run's bit order for the CSV header.
  PullEstimatorWiring w;
  ConfigurePullEstimatorWiring(MakeSharedConfig(), kRateHz, kTipLinks, w);
  ASSERT_FALSE(w.roles.empty());

  const std::string yaml = R"(
demo_shared:
  pull_estimator:
    enabled: true
    min_valid_contacts: 1
    plane_normal_source: "fixed"
    plane_normal: [0.0, 0.0, 1.0]
    tips:
      tip_names: ["thumb"]
      thumb:
        link: "no_such_link"
)";
  const DemoSharedConfig bad = ParseShared(yaml);
  EXPECT_THROW(ConfigurePullEstimatorWiring(bad, kRateHz, kTipLinks, w), std::runtime_error);
  EXPECT_FALSE(w.enabled());
  EXPECT_TRUE(w.roles.empty());
}

TEST(PullEstimatorWiring, StagedInputsAreClearedWhenTheSensorIsInvalid) {
  // An invalid slot must not keep last tick's force/rotation (#234 P-20).
  struct FtData {
    bool valid{false};
    std::array<float, 3> force{};
  };

  const DemoSharedConfig cfg = MakeSharedConfig();
  PullEstimatorWiring w;
  ASSERT_NO_FATAL_FAILURE(ConfigureEnabled(cfg, w));

  std::array<FtData, 4> ft{};
  std::array<Eigen::Matrix3d, 4> rot{};
  std::array<Eigen::Vector3d, 4> pos{};
  std::array<bool, 4> pose_ok{};
  for (std::size_t i = 0; i < 4; ++i) {
    ft[i] = FtData{true, {1.0F, 2.0F, 3.0F}};
    rot[i] = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    pos[i] = Eigen::Vector3d(0.0, 0.0, 0.01 * static_cast<double>(i));
    pose_ok[i] = true;
  }

  rtc::grasp::PullEstimateData out{};
  integrated_bringup::StageFkPullTickAndPublish<FtData>(
      w, ft, rot, pos, pose_ok, /*num_active_fingertips=*/4, /*grasp_detected=*/true, kDt, out);
  ASSERT_TRUE(w.inputs[0].valid);
  ASSERT_GT(w.inputs[0].force.norm(), 0.0);

  // Now drop every sensor and re-stage.
  for (auto& f : ft) {
    f.valid = false;
  }
  integrated_bringup::StageFkPullTickAndPublish<FtData>(
      w, ft, rot, pos, pose_ok, /*num_active_fingertips=*/4, /*grasp_detected=*/true, kDt, out);
  for (int k = 0; k < w.num_contacts; ++k) {
    const auto ki = static_cast<std::size_t>(k);
    EXPECT_FALSE(w.inputs[ki].valid);
    EXPECT_EQ(w.inputs[ki].force.norm(), 0.0) << "contact " << k << " kept a stale force";
    EXPECT_TRUE(w.inputs[ki].rotation.isIdentity(1e-12)) << "contact " << k << " kept a stale R";
  }
}

}  // namespace
