// Wiring for #135 Layer 1: DeviceState + Pinocchio handle → the four nv-vectors
// the momentum observer consumes.
//
// The gate cases are pure logic. The dynamics cases run the observer against an
// actual arm sub-model, because mixing the model's joint order with the device
// order produces a finite, smooth, wrong residual that no gate or NaN check
// catches — only "a known external torque comes back out" does.
//
// Fixture: iiwa7_leap, whose URDF ships in this repo (`hand_description` of
// ur5e_p1b does not, so CI cannot resolve it). Any fixture used here must resolve
// only in-repo packages; closed-chain cases belong in
// test_wbc_closed_chain_projection_sharing.cpp. Its 7 DOF also over-determine the
// payload least-squares, so `max_fit_error` can fire (6-DOF Jᵀ is square).
#include "iiwa7_leap_test_fixture.hpp"
#include "integrated_bringup/support/momentum_observer_wiring.hpp"
#include "max_abs.hpp"
#include "rtc_urdf_bridge/pinocchio_model_builder.hpp"
#include "rtc_urdf_bridge/rt_model_handle.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

namespace {

namespace rub = rtc_urdf_bridge;
using integrated_bringup::MomentumObserverInputsReadable;
using integrated_bringup::MomentumObserverWiring;

constexpr int kArmDof = integrated_bringup::testfx::kArmDof;  // 7
constexpr double kDt = 0.001;

// External torques to recover. Distinct per joint, so a wiring that permutes the
// residual cannot pass by symmetry. Deduced extent + static_assert: a fixed-size
// std::array would zero-fill a short list.
constexpr double kQuasiStaticTauExt[]{2.0, -3.0, 1.0, 0.5, -0.25, 0.75, -1.5};
static_assert(std::size(kQuasiStaticTauExt) == static_cast<std::size_t>(kArmDof),
              "one quasi-static external torque per DOF");

// Moving case: small distal components — the arm is gravity-compensated and
// undamped, so a light joint would otherwise hit the divergence guard.
constexpr double kMovingTauExt[]{0.5, -0.8, 0.3, 0.2, 0.05, -0.03, 0.02};
static_assert(std::size(kMovingTauExt) == static_cast<std::size_t>(kArmDof),
              "one moving-case external torque per DOF");

// ── Gate fixtures (no model) ─────────────────────────────────────────────────

/// A device reporting all three lanes cleanly over `dof` slots.
rtc::DeviceState FullyReadableDevice(int dof = kArmDof) {
  rtc::DeviceState dev;
  dev.valid = true;
  dev.num_channels = dof;
  dev.hole_mask = 0;
  dev.velocity_hole_mask = 0;
  dev.effort_hole_mask = 0;
  for (int i = 0; i < dof; ++i) {
    const auto u = static_cast<std::size_t>(i);
    dev.positions[u] = 0.1 * i;
    dev.velocities[u] = 0.0;
    dev.efforts[u] = 0.0;
  }
  return dev;
}

rtc::ControllerState StateWith(const rtc::DeviceState& dev) {
  rtc::ControllerState s;
  s.num_devices = 1;
  s.devices[0] = dev;
  s.dt = kDt;
  return s;
}

// ── Model fixtures ───────────────────────────────────────────────────────────

std::shared_ptr<const pinocchio::Model> ArmModel() {
  return integrated_bringup::testfx::SharedIiwa7LeapBuilder()->GetReducedModel("iiwa7");
}

/// Arm joint names in the model's own order.
std::vector<std::string> ArmJointNames(const rub::RtModelHandle& h) {
  return h.GetPinocchioJointNames();
}

using integrated_bringup::testfx::MaxAbsDiff;

/// g(q) in DEVICE order — what a resting arm's joint torque sensor would read
/// while holding this posture against gravity with nothing in its hand.
std::vector<double> GravityInDeviceOrder(rub::RtModelHandle& h, const std::vector<double>& q_dev) {
  h.ComputeGeneralizedGravity(q_dev);
  std::vector<double> g_dev(static_cast<std::size_t>(kArmDof), 0.0);
  h.ReorderOutput(h.GetGeneralizedGravity(), std::span<double>(g_dev.data(), g_dev.size()));
  return g_dev;
  return g_dev;
}

std::vector<double> HomeQ() {
  return {integrated_bringup::testfx::kArmHome.begin(), integrated_bringup::testfx::kArmHome.end()};
}

/// A still arm at `q` reporting joint torques `tau`, every lane readable.
rtc::DeviceState RestingDevice(const std::vector<double>& q, const std::vector<double>& tau) {
  rtc::DeviceState dev = FullyReadableDevice();
  for (int i = 0; i < kArmDof; ++i) {
    const auto u = static_cast<std::size_t>(i);
    dev.positions[u] = q[u];
    dev.velocities[u] = 0.0;
    dev.efforts[u] = tau[u];
  }
  return dev;
}

std::vector<double> Minus(std::vector<double> a, const std::vector<double>& b) {
  for (std::size_t i = 0; i < a.size(); ++i)
    a[i] -= b[i];
  return a;
}

/// Configure `w` on the arm sub-model with a uniform observer gain.
void ConfigureArm(MomentumObserverWiring& w, const std::vector<std::string>& names, double gain) {
  integrated_bringup::ConfigureMomentumObserverWiring(ArmModel(), names, 0,
                                                      std::vector<double>(kArmDof, gain), w);
}

/// 3000 ticks, each of which the observer must accept.
void RunAccepted(const rtc::ControllerState& state, MomentumObserverWiring& w) {
  for (int k = 0; k < 3000; ++k)
    ASSERT_TRUE(integrated_bringup::UpdateMomentumObserver(state, w)) << "tick " << k;
}

}  // namespace

// ── The lane gate ────────────────────────────────────────────────────────────

// [MO-3a] reads all three lanes. Each sub-case punches ONE hole, so a gate that
// forgot a lane fails exactly that sub-case.

// ── The lane gate ────────────────────────────────────────────────────────────

// All three lanes, because [MO-3a] reads all three. Each sub-case punches ONE
// hole, so a gate that forgot a lane fails exactly the sub-case for that lane
// rather than failing everything or nothing.
TEST(MomentumObserverGate, AsksEveryLaneItReads) {
  EXPECT_TRUE(MomentumObserverInputsReadable(FullyReadableDevice(), kArmDof));

  {
    rtc::DeviceState dev = FullyReadableDevice();
    dev.valid = false;
    EXPECT_FALSE(MomentumObserverInputsReadable(dev, kArmDof)) << "device not reporting";
  }
  {
    rtc::DeviceState dev = FullyReadableDevice();
    dev.hole_mask = 1ULL << 2;
    EXPECT_FALSE(MomentumObserverInputsReadable(dev, kArmDof)) << "position hole";
  }
  {
    rtc::DeviceState dev = FullyReadableDevice();
    dev.velocity_hole_mask = 1ULL << 4;
    EXPECT_FALSE(MomentumObserverInputsReadable(dev, kArmDof)) << "velocity hole";
  }
  {
    rtc::DeviceState dev = FullyReadableDevice();
    dev.effort_hole_mask = 1ULL << 0;
    EXPECT_FALSE(MomentumObserverInputsReadable(dev, kArmDof)) << "effort hole";
  }
  {
    // The field case: a driver that never publishes JointState.effort.
    rtc::DeviceState dev = FullyReadableDevice();
    dev.effort_hole_mask = ~0ULL;
    EXPECT_FALSE(MomentumObserverInputsReadable(dev, kArmDof)) << "effort lane absent";
  }
  {
    rtc::DeviceState dev = FullyReadableDevice();
    dev.num_channels = kArmDof - 1;
    EXPECT_FALSE(MomentumObserverInputsReadable(dev, kArmDof)) << "too narrow";
  }
  {
    // A hole above the model width must not close the gate (only [0, dof) is read).
    rtc::DeviceState dev = FullyReadableDevice();
    dev.num_channels = kArmDof + 2;
    dev.effort_hole_mask = 1ULL << (kArmDof + 1);
    EXPECT_TRUE(MomentumObserverInputsReadable(dev, kArmDof)) << "hole outside the model width";
  }
}

// ── Configure validation ─────────────────────────────────────────────────────

TEST(MomentumObserverWiringTest, ConfigureRejectsBadArguments) {
  rub::RtModelHandle h(ArmModel());
  const std::vector<std::string> names = ArmJointNames(h);
  const std::vector<double> gains(kArmDof, 30.0);
  MomentumObserverWiring w;

  EXPECT_THROW(integrated_bringup::ConfigureMomentumObserverWiring(nullptr, names, 0, gains, w),
               std::invalid_argument);
  EXPECT_THROW(integrated_bringup::ConfigureMomentumObserverWiring(ArmModel(), names, -1, gains, w),
               std::invalid_argument);
  EXPECT_THROW(integrated_bringup::ConfigureMomentumObserverWiring(
                   ArmModel(), names, rtc::ControllerState::kMaxDevices, gains, w),
               std::invalid_argument);
  // dof must equal nv — truncating would observe part of the arm and report the
  // rest of it as external torque.
  {
    std::vector<std::string> short_names(names.begin(), names.end() - 1);
    EXPECT_THROW(
        integrated_bringup::ConfigureMomentumObserverWiring(ArmModel(), short_names, 0, gains, w),
        std::invalid_argument);
  }
  // An unknown name must be rejected, not fall back to the memcpy (identity) reorder.
  {
    std::vector<std::string> wrong = names;
    wrong.back() = "not_a_joint_on_this_arm";
    EXPECT_THROW(
        integrated_bringup::ConfigureMomentumObserverWiring(ArmModel(), wrong, 0, gains, w),
        std::invalid_argument);
  }
  EXPECT_FALSE(w.configured) << "a rejected configure left a tickable wiring";
  EXPECT_FALSE(w.enabled());

  EXPECT_NO_THROW(
      integrated_bringup::ConfigureMomentumObserverWiring(ArmModel(), names, 0, gains, w));
  EXPECT_TRUE(w.configured);
  EXPECT_TRUE(w.enabled());
  EXPECT_EQ(w.dof, kArmDof);
  ASSERT_NE(w.handle, nullptr);
  EXPECT_EQ(w.handle->nv(), kArmDof);

  // A failed reconfigure must not leave the previous observer tickable.
  EXPECT_THROW(integrated_bringup::ConfigureMomentumObserverWiring(nullptr, names, 0, gains, w),
               std::invalid_argument);
  EXPECT_FALSE(w.enabled());
}

// ── AC5 glue half — a closed gate freezes the observer ───────────────────────

TEST(MomentumObserverWiringTest, ClosedLaneGateHoldsTheObserverAndFreezesTheResidual) {
  rub::RtModelHandle h(ArmModel());
  MomentumObserverWiring w;
  ConfigureArm(w, ArmJointNames(h), 40.0);

  const std::vector<double> q_dev = HomeQ();
  const std::vector<double> g_dev = GravityInDeviceOrder(h, q_dev);
  const std::vector<double> tau_ext(std::begin(kQuasiStaticTauExt), std::end(kQuasiStaticTauExt));

  rtc::ControllerState state = StateWith(RestingDevice(q_dev, Minus(g_dev, tau_ext)));
  ASSERT_NO_FATAL_FAILURE(RunAccepted(state, w));

  const std::vector<double> frozen = w.residual_device;
  ASSERT_GT(MaxAbsDiff(frozen, std::vector<double>(kArmDof, 0.0)), 0.5)
      << "residual never grew, so freezing it proves nothing";

  // Effort lane loses one slot — everything else stays perfect.
  state.devices[0].effort_hole_mask = 1ULL << 3;
  for (int k = 0; k < 100; ++k) {
    EXPECT_FALSE(integrated_bringup::UpdateMomentumObserver(state, w));
    EXPECT_FALSE(w.observer.valid());
    EXPECT_EQ(w.observer.invalid_reason(), rtc::estimation::MomentumInvalidReason::kHeld);
    EXPECT_EQ(w.residual_device, frozen) << "held tick moved the residual";
  }

  // Velocity lane alone closes it too.
  state.devices[0].effort_hole_mask = 0;
  state.devices[0].velocity_hole_mask = 1ULL << 1;
  EXPECT_FALSE(integrated_bringup::UpdateMomentumObserver(state, w));
  EXPECT_EQ(w.observer.invalid_reason(), rtc::estimation::MomentumInvalidReason::kHeld);
  EXPECT_EQ(w.residual_device, frozen);
}

// ── Dynamics assembly, quasi-static ──────────────────────────────────────────

// Holding its own weight must report nothing — catches a dropped or sign-flipped
// g(q), which is tens of N·m at this posture.
TEST(MomentumObserverWiringTest, GravityHoldAloneProducesNoResidual) {
  rub::RtModelHandle h(ArmModel());
  MomentumObserverWiring w;
  ConfigureArm(w, ArmJointNames(h), 40.0);

  const std::vector<double> q_dev = HomeQ();
  const std::vector<double> g_dev = GravityInDeviceOrder(h, q_dev);
  ASSERT_GT(MaxAbsDiff(g_dev, std::vector<double>(kArmDof, 0.0)), 5.0)
      << "posture is gravity-neutral, so this case would be vacuous";

  const rtc::ControllerState state = StateWith(RestingDevice(q_dev, g_dev));
  ASSERT_NO_FATAL_FAILURE(RunAccepted(state, w));
  EXPECT_LT(MaxAbsDiff(w.residual_device, std::vector<double>(kArmDof, 0.0)), 1e-9);
}

// Positive control: a known external torque comes back out in device order.
TEST(MomentumObserverWiringTest, KnownExternalTorqueIsRecovered) {
  rub::RtModelHandle h(ArmModel());
  MomentumObserverWiring w;
  ConfigureArm(w, ArmJointNames(h), 40.0);

  const std::vector<double> q_dev = HomeQ();
  const std::vector<double> g_dev = GravityInDeviceOrder(h, q_dev);
  const std::vector<double> tau_ext(std::begin(kQuasiStaticTauExt), std::end(kQuasiStaticTauExt));

  const rtc::ControllerState state = StateWith(RestingDevice(q_dev, Minus(g_dev, tau_ext)));
  ASSERT_NO_FATAL_FAILURE(RunAccepted(state, w));

  EXPECT_LT(MaxAbsDiff(w.residual_device, tau_ext), 1e-9);
}

// ── The coordinate-order oracle ──────────────────────────────────────────────

// THE case this wiring exists for: the device order differs from the model's, so
// every reorder in UpdateMomentumObserver must be present and point the right
// way. A mixed-order assembly converges to a wrong vector, hence the per-joint
// assertion on WHICH torque comes out.
TEST(MomentumObserverWiringTest, PermutedDeviceOrderStillRecoversTheTorquePerJoint) {
  rub::RtModelHandle h(ArmModel());

  std::vector<std::string> names = ArmJointNames(h);
  ASSERT_EQ(names.size(), static_cast<std::size_t>(kArmDof));
  // Reverse the model's order — a permutation with no fixed point except the
  // middle pair, so a forgotten reorder cannot pass by accident.
  std::reverse(names.begin(), names.end());
  ASSERT_TRUE(h.SetJointOrder(names));
  ASSERT_TRUE(h.HasJointReorder());

  MomentumObserverWiring w;
  // The wiring pins `names` on ITS OWN handle — nothing about `h` reaches it.
  integrated_bringup::ConfigureMomentumObserverWiring(ArmModel(), names, 0,
                                                      std::vector<double>(kArmDof, 40.0), w);
  ASSERT_TRUE(w.handle->HasJointReorder()) << "wiring did not pin the device order";

  // Posture and torques are now stated in the REVERSED (device) order.
  std::vector<double> q_dev(integrated_bringup::testfx::kArmHome.begin(),
                            integrated_bringup::testfx::kArmHome.end());
  std::reverse(q_dev.begin(), q_dev.end());

  const std::vector<double> g_dev = GravityInDeviceOrder(h, q_dev);
  const std::vector<double> tau_ext(std::begin(kQuasiStaticTauExt), std::end(kQuasiStaticTauExt));

  rtc::DeviceState dev = FullyReadableDevice();
  for (int i = 0; i < kArmDof; ++i) {
    const auto u = static_cast<std::size_t>(i);
    dev.positions[u] = q_dev[u];
    dev.velocities[u] = 0.0;
    dev.efforts[u] = g_dev[u] - tau_ext[u];
  }

  const rtc::ControllerState state = StateWith(dev);
  ASSERT_NO_FATAL_FAILURE(RunAccepted(state, w));

  EXPECT_LT(MaxAbsDiff(w.residual_device, tau_ext), 1e-9)
      << "residual is not in the caller's joint order";
}

// ── Moving arm: the momentum term actually participates ──────────────────────

// With q̇ == 0, p is constant and a wrong momentum cancels in [MO-3b]'s p - p_0.
// Here the arm is simulated forward under a constant external torque so M q̇ has
// to be right.
//
// Plant (explicit Euler) and observer (backward Euler) discretise differently, so
// the recovered torque has an O(dt) bias; the tolerance is that bias, checked
// against the no-load run, which must stay an order of magnitude smaller.
//
// Horizon 0.6 s = 36 observer time constants at K_I = 60. Do not lengthen it: the
// undamped plant diverges, and plant damping would be an unmodelled force the
// observer correctly reports as external torque. Hence the boundedness guard.
TEST(MomentumObserverWiringTest, RecoversTorqueWhileTheArmIsMoving) {
  const std::vector<double> tau_ext(std::begin(kMovingTauExt), std::end(kMovingTauExt));

  auto run = [&](const std::vector<double>& applied_ext) {
    rub::RtModelHandle h(ArmModel());
    MomentumObserverWiring w;
    ConfigureArm(w, ArmJointNames(h), 60.0);

    std::vector<double> q = HomeQ();
    std::vector<double> v(static_cast<std::size_t>(kArmDof), 0.0);
    std::vector<double> tau_total(static_cast<std::size_t>(kArmDof), 0.0);

    rtc::DeviceState dev = FullyReadableDevice();
    rtc::ControllerState state = StateWith(dev);

    for (int k = 0; k < 300; ++k) {
      // Commanded torque: gravity compensation plus a swing on joint 1. This is
      // what the joint torque sensor reports (tau_m); the external torque is
      // NOT part of it.
      const std::vector<double> g_dev = GravityInDeviceOrder(h, q);
      std::vector<double> tau_m = g_dev;
      tau_m[1] += 4.0 * std::sin(2.0 * 3.14159265358979 * 0.5 * (k * kDt));

      for (int i = 0; i < kArmDof; ++i) {
        const auto u = static_cast<std::size_t>(i);
        tau_total[u] = tau_m[u] + applied_ext[u];
        dev.positions[u] = q[u];
        dev.velocities[u] = v[u];
        dev.efforts[u] = tau_m[u];
      }
      state.devices[0] = dev;
      integrated_bringup::UpdateMomentumObserver(state, w);

      // Plant: q̈ = ABA(q, v, tau_m + tau_ext), explicit Euler.
      h.ComputeForwardDynamics(q, v, tau_total);
      std::vector<double> a_dev(static_cast<std::size_t>(kArmDof), 0.0);
      h.ReorderOutput(h.GetDdq(), std::span<double>(a_dev.data(), a_dev.size()));
      for (int i = 0; i < kArmDof; ++i) {
        const auto u = static_cast<std::size_t>(i);
        v[u] += a_dev[u] * kDt;
        q[u] += v[u] * kDt;
        // Guard the ORACLE, not the observer: past this the forward simulation
        // has left the regime where it models an arm at all.
        if (!std::isfinite(q[u]) || !std::isfinite(v[u]) || std::fabs(v[u]) > 50.0) {
          ADD_FAILURE() << "plant diverged at tick " << k << " joint " << i << " v=" << v[u];
          return w.residual_device;
        }
      }
    }
    return w.residual_device;
  };

  const std::vector<double> zero(kArmDof, 0.0);
  const std::vector<double> r_unloaded = run(zero);
  const std::vector<double> r_loaded = run(tau_ext);

  const double unloaded_err = MaxAbsDiff(r_unloaded, zero);
  const double loaded_err = MaxAbsDiff(r_loaded, tau_ext);

  // Catches a wrong M q̇ or C^T q̇: no gravity torque to hide behind.
  EXPECT_LT(unloaded_err, 0.05) << "moving unloaded arm produced a residual (err=" << unloaded_err
                                << ")";
  EXPECT_LT(loaded_err, 0.25) << "external torque not recovered while moving (err=" << loaded_err
                              << ")";
  EXPECT_GT(MaxAbsDiff(r_loaded, zero), 0.2) << "loaded run produced no residual at all";
}

// ── Layer 2A: payload estimation through the wiring (#135) ──────────────────
//
// Full path (lanes → reorder → observer → Jacobian → [WRENCH-A]/[MASS-A]):
// GetFrameJacobian's columns are in Pinocchio order while residual() is in DEVICE
// order, and pairing them yields a smooth, wrong wrench that no estimator unit
// test sees. Only a REVERSED device order can tell the two wirings apart.

namespace {

constexpr char kPayloadFrame[] = "ee_link";
using Wrench = Eigen::Matrix<double, 6, 1>;

/// The arm model, a probe handle on it, and its joint names in model order.
struct ProbeArm {
  std::shared_ptr<const pinocchio::Model> model = ArmModel();
  rub::RtModelHandle probe{model};
  std::vector<std::string> names = ArmJointNames(probe);
};

/// A wiring with Layer 2A armed.
integrated_bringup::MomentumObserverParams PayloadParams(double gain = 10.0) {
  integrated_bringup::MomentumObserverParams p;
  p.has_block = true;
  p.enabled = true;
  p.gains.assign(1, gain);
  p.payload.has_block = true;
  p.payload.enabled = true;
  p.payload.frame = kPayloadFrame;
  p.payload.max_arm_velocity = 1e-3;
  p.payload.max_peripheral_velocity = 1e-4;
  p.payload.settle_time_constants = 5.0;
  p.payload.sigma0 = 1e-3;
  p.payload.lambda_max = 0.05;
  p.payload.min_sigma = 1e-4;
  p.payload.max_fit_error = 1e-6;
  p.payload.min_gravity = 1e-3;
  return p;
}

/// τ_m of a resting arm with `w` applied at the payload frame: at rest
/// g = τ_m + J_pᵀw. In DEVICE order, which is what a device reports.
std::vector<double> MeasuredTorqueUnderPayload(rub::RtModelHandle& h,
                                               const std::vector<double>& q_dev, const Wrench& w) {
  const std::vector<double> g_dev = GravityInDeviceOrder(h, q_dev);

  h.ComputeJacobians(q_dev);
  Eigen::MatrixXd J(6, kArmDof);
  h.GetFrameJacobian(h.GetFrameId(kPayloadFrame), pinocchio::LOCAL_WORLD_ALIGNED, J);
  const Eigen::VectorXd tau_ext_pin = J.transpose() * w;

  std::vector<double> tau_ext_dev(static_cast<std::size_t>(kArmDof), 0.0);
  h.ReorderOutput(tau_ext_pin, std::span<double>(tau_ext_dev.data(), tau_ext_dev.size()));

  std::vector<double> tau(static_cast<std::size_t>(kArmDof), 0.0);
  for (std::size_t i = 0; i < tau.size(); ++i)
    tau[i] = g_dev[i] - tau_ext_dev[i];
  return tau;
}

/// Drive the wiring to steady state under a constant payload and return it.
void SettleUnderPayload(MomentumObserverWiring& wir, const std::vector<double>& q_dev,
                        const std::vector<double>& tau_dev, int ticks = 4000) {
  const rtc::ControllerState st = StateWith(RestingDevice(q_dev, tau_dev));
  for (int k = 0; k < ticks; ++k)
    (void)integrated_bringup::UpdateMomentumObserver(st, wir);
}

/// Wrench of `mass` hanging at the frame origin.
Wrench HangingWeight(const ProbeArm& arm, double mass) {
  Wrench w;
  w.head<3>() = mass * arm.model->gravity.linear();
  w.tail<3>().setZero();
  return w;
}

}  // namespace

// Positive control and order test in one: a 3 kg payload must come back as +3 kg
// with the device order reversed relative to the model.
TEST(PayloadEstimatorWiring, RecoversHangingMassUnderReversedDeviceOrder) {
  ProbeArm arm;
  std::reverse(arm.names.begin(), arm.names.end());  // device order != model order
  ASSERT_TRUE(arm.probe.SetJointOrder(arm.names));

  const std::vector<double> q_dev = HomeQ();
  const double mass = 3.0;
  const std::vector<double> tau =
      MeasuredTorqueUnderPayload(arm.probe, q_dev, HangingWeight(arm, mass));

  MomentumObserverWiring wir;
  integrated_bringup::BuildMomentumObserverWiring(PayloadParams(), arm.model, arm.names, 0, wir);
  ASSERT_TRUE(wir.payload_enabled());

  SettleUnderPayload(wir, q_dev, tau);

  ASSERT_TRUE(wir.payload.valid()) << "reason " << static_cast<int>(wir.payload.invalid_reason());
  EXPECT_NEAR(wir.payload.estimate().mass, mass, 1e-3)
      << "a reversed device order must not change the recovered mass";
  EXPECT_GT(wir.payload.estimate().mass, 0.0);
}

// Negative control for the same path: an unloaded arm must read ~0 kg.
TEST(PayloadEstimatorWiring, UnloadedArmReportsNoPayload) {
  ProbeArm arm;
  ASSERT_TRUE(arm.probe.SetJointOrder(arm.names));

  const std::vector<double> q_dev = HomeQ();
  const std::vector<double> tau = GravityInDeviceOrder(arm.probe, q_dev);  // holding only itself

  MomentumObserverWiring wir;
  integrated_bringup::BuildMomentumObserverWiring(PayloadParams(), arm.model, arm.names, 0, wir);
  SettleUnderPayload(wir, q_dev, tau);

  ASSERT_TRUE(wir.payload.valid());
  EXPECT_NEAR(wir.payload.estimate().mass, 0.0, 1e-3);
}

// D14: a moving hand is an external torque to an arm sub-model that pins the hand
// joints, so a SECOND device's motion must close the gate.
TEST(PayloadEstimatorWiring, PeripheralDeviceMotionClosesTheGate) {
  ProbeArm arm_model;
  ASSERT_TRUE(arm_model.probe.SetJointOrder(arm_model.names));

  const std::vector<double> q_dev = HomeQ();
  const std::vector<double> tau = GravityInDeviceOrder(arm_model.probe, q_dev);

  MomentumObserverWiring wir;
  integrated_bringup::BuildMomentumObserverWiring(PayloadParams(), arm_model.model, arm_model.names,
                                                  0, wir);
  SettleUnderPayload(wir, q_dev, tau);
  ASSERT_TRUE(wir.payload.valid()) << "precondition: gate open with one still device";

  rtc::ControllerState st = StateWith(RestingDevice(q_dev, tau));
  st.num_devices = 2;
  st.devices[1] = FullyReadableDevice(4);
  st.devices[1].velocities[2] = 0.05;  // a finger moving, arm untouched

  (void)integrated_bringup::UpdateMomentumObserver(st, wir);

  EXPECT_FALSE(wir.payload.valid());
  EXPECT_EQ(wir.payload.invalid_reason(), rtc::estimation::PayloadInvalidReason::kHandMoving);
  EXPECT_NEAR(wir.payload.estimate().mass, 0.0, 1e-3) << "the last estimate must freeze, not zero";
}

TEST(PayloadEstimatorWiring, ArmMotionClosesTheGate) {
  ProbeArm arm_model;
  ASSERT_TRUE(arm_model.probe.SetJointOrder(arm_model.names));

  const std::vector<double> q_dev = HomeQ();
  const std::vector<double> tau = GravityInDeviceOrder(arm_model.probe, q_dev);

  MomentumObserverWiring wir;
  integrated_bringup::BuildMomentumObserverWiring(PayloadParams(), arm_model.model, arm_model.names,
                                                  0, wir);
  SettleUnderPayload(wir, q_dev, tau);
  ASSERT_TRUE(wir.payload.valid());

  rtc::DeviceState arm = RestingDevice(q_dev, tau);
  arm.velocities[1] = 0.5;
  (void)integrated_bringup::UpdateMomentumObserver(StateWith(arm), wir);

  EXPECT_EQ(wir.payload.invalid_reason(), rtc::estimation::PayloadInvalidReason::kArmMoving);
}

// The residual re-converges from zero after a re-seed; an early read measures the
// filter, not the load.
TEST(PayloadEstimatorWiring, EstimateIsWithheldUntilTheResidualHasSettled) {
  ProbeArm arm;
  ASSERT_TRUE(arm.probe.SetJointOrder(arm.names));

  const std::vector<double> q_dev = HomeQ();
  const std::vector<double> tau = GravityInDeviceOrder(arm.probe, q_dev);

  MomentumObserverWiring wir;
  integrated_bringup::BuildMomentumObserverWiring(PayloadParams(), arm.model, arm.names, 0, wir);

  SettleUnderPayload(wir, q_dev, tau, 10);  // 10 ticks << 5 tau (= 500 at K_I=10, dt=1ms)
  EXPECT_FALSE(wir.payload.valid());
  EXPECT_EQ(wir.payload.invalid_reason(), rtc::estimation::PayloadInvalidReason::kNotConverged);
}

// pinocchio returns frame 0 (universe) for an unknown name — an all-zero Jacobian
// that would look like "no payload, ever". Must be refused.
TEST(PayloadEstimatorWiring, UnknownPayloadFrameIsRejected) {
  ProbeArm arm;

  auto params = PayloadParams();
  params.payload.frame = "no_such_frame";
  MomentumObserverWiring wir;
  EXPECT_THROW(
      integrated_bringup::BuildMomentumObserverWiring(params, arm.model, arm.names, 0, wir),
      std::invalid_argument);
}

// Absent sub-block ⇒ Layer 1b behaviour exactly: residual, no payload.
TEST(PayloadEstimatorWiring, AbsentBlockLeavesTheObserverUntouched) {
  ProbeArm arm;

  integrated_bringup::MomentumObserverParams params;
  params.has_block = true;
  params.enabled = true;
  params.gains.assign(1, 10.0);

  MomentumObserverWiring wir;
  integrated_bringup::BuildMomentumObserverWiring(params, arm.model, arm.names, 0, wir);
  EXPECT_TRUE(wir.enabled());
  EXPECT_FALSE(wir.payload_enabled());
}

// ── Layer 2A: the payload estimate must freeze with the residual ────────────
//
// The estimate is a function of `r`: a tick that did not advance `r` must drop
// payload_valid, or the last estimate is republished as if just measured. Three
// ways, each its own case because each runs different code: the caller's explicit
// hold (E-STOP), the observer rejecting its tick, and the input-lane gate.

namespace {

/// A wiring settled under a 3 kg hanging payload (`payload.valid()` expected).
void ArmWithASettledPayload(MomentumObserverWiring& wir, std::vector<double>& q_dev_out,
                            std::vector<double>& tau_out) {
  ProbeArm arm;

  q_dev_out = HomeQ();
  tau_out = MeasuredTorqueUnderPayload(arm.probe, q_dev_out, HangingWeight(arm, 3.0));

  integrated_bringup::BuildMomentumObserverWiring(PayloadParams(), arm.model, arm.names, 0, wir);
  // 1500, not 4000: only a valid non-trivial estimate is needed (settle gate
  // opens at 500 ticks, observer τ = 100 ticks), and the longer run put the
  // binary over its ctest bound under Debug+gcov.
  SettleUnderPayload(wir, q_dev_out, tau_out, 1500);
}

}  // namespace

TEST(PayloadEstimatorWiring, ExplicitHoldFreezesThePayloadWithTheResidual) {
  MomentumObserverWiring wir;
  std::vector<double> q_dev;
  std::vector<double> tau;
  ArmWithASettledPayload(wir, q_dev, tau);
  ASSERT_TRUE(wir.payload.valid()) << "nothing to freeze";
  const double before = wir.payload.estimate().mass;

  integrated_bringup::HoldMomentumObserver(wir);

  EXPECT_FALSE(wir.payload.valid()) << "an E-STOP tick kept republishing the last payload";
  EXPECT_EQ(wir.payload.invalid_reason(), rtc::estimation::PayloadInvalidReason::kObserverInvalid);
  // Frozen, not cleared: the last value stays readable for the log.
  EXPECT_DOUBLE_EQ(wir.payload.estimate().mass, before);
}

// The observer's own gate, reached through dt = 0.
TEST(PayloadEstimatorWiring, AnObserverThatRejectsItsOwnTickTakesThePayloadDown) {
  MomentumObserverWiring wir;
  std::vector<double> q_dev;
  std::vector<double> tau;
  ArmWithASettledPayload(wir, q_dev, tau);
  ASSERT_TRUE(wir.payload.valid());

  rtc::ControllerState st = StateWith(RestingDevice(q_dev, tau));
  st.dt = 0.0;

  EXPECT_FALSE(integrated_bringup::UpdateMomentumObserver(st, wir));
  EXPECT_FALSE(wir.observer.valid());
  EXPECT_FALSE(wir.payload.valid())
      << "the observer rejected the tick but the payload stayed valid";
  EXPECT_EQ(wir.payload.invalid_reason(), rtc::estimation::PayloadInvalidReason::kObserverInvalid);
}

// The lane gate never reaches the observer's Update(), so it needs its own
// payload hold.
TEST(PayloadEstimatorWiring, AClosedLaneGateTakesThePayloadDownToo) {
  MomentumObserverWiring wir;
  std::vector<double> q_dev;
  std::vector<double> tau;
  ArmWithASettledPayload(wir, q_dev, tau);
  ASSERT_TRUE(wir.payload.valid());

  rtc::DeviceState dev = RestingDevice(q_dev, tau);
  dev.effort_hole_mask = 1ULL << 3;  // one slot stops reporting torque
  const rtc::ControllerState st = StateWith(dev);

  EXPECT_FALSE(integrated_bringup::UpdateMomentumObserver(st, wir));
  EXPECT_FALSE(wir.observer.valid()) << "the lane gate did not freeze the residual";
  EXPECT_FALSE(wir.payload.valid())
      << "the residual froze but the payload kept reporting the last estimate";
  EXPECT_EQ(wir.payload.invalid_reason(), rtc::estimation::PayloadInvalidReason::kObserverInvalid);
}

// A payload estimate must not survive a deactivate / activate cycle.
TEST(PayloadEstimatorWiring, ResetRtStateClearsThePayloadEstimate) {
  MomentumObserverWiring wir;
  std::vector<double> q_dev;
  std::vector<double> tau;
  ArmWithASettledPayload(wir, q_dev, tau);
  ASSERT_TRUE(wir.payload.valid());
  ASSERT_GT(wir.payload.estimate().mass, 1.0);

  integrated_bringup::ResetMomentumObserverRtState(wir);

  EXPECT_FALSE(wir.payload.valid());
  EXPECT_DOUBLE_EQ(wir.payload.estimate().mass, 0.0) << "a stale mass survived the reset";
}

// ── #135 D12: the two channel lanes ──────────────────────────────────────────
//
// UpdateMomentumObserverChannels feeds a CSV handle and a publish SeqLock from
// ONE fill: the lanes carry identical numbers and are guarded independently (an
// unregistered CSV channel must not take the topic off the wire).

TEST(MomentumObserverChannels, StoresTheRowForThePublisherWithNoCsvChannelBound) {
  ProbeArm arm;

  integrated_bringup::MomentumObserverParams params;
  params.has_block = true;
  params.enabled = true;
  params.gains.assign(1, 10.0);

  MomentumObserverWiring wir;
  integrated_bringup::BuildMomentumObserverWiring(params, arm.model, arm.names, 0, wir);
  ASSERT_TRUE(wir.enabled());

  rtc::DeviceState dev = FullyReadableDevice();
  dev.efforts[0] = 1.25;
  const rtc::ControllerState st = StateWith(dev);
  for (int k = 0; k < 50; ++k) {
    (void)integrated_bringup::UpdateMomentumObserver(st, wir);
  }

  // Deliberately unbound, as in a session that registered no channel.
  rtc::LogHandle<integrated_bringup::MomentumObserverLogPod> unbound_csv;
  rtc::SeqLock<integrated_bringup::MomentumObserverLogPod> slot;
  ASSERT_FALSE(unbound_csv);

  integrated_bringup::UpdateMomentumObserverChannels(unbound_csv, slot, wir, 3.5, 77);

  const auto row = slot.Load();
  EXPECT_EQ(row.tick, 77U);
  EXPECT_DOUBLE_EQ(row.t_relative_s, 3.5);
  EXPECT_TRUE(row.valid);
  // The actual residual, not a stored default-constructed POD.
  const auto r = wir.residual();
  ASSERT_GE(r.size(), 1U);
  EXPECT_DOUBLE_EQ(row.residual[0], r[0]);
  EXPECT_GT(row.residual_inf_norm, 0.0);
}

TEST(MomentumObserverChannels, LeavesTheSlotAloneWhenTheWiringIsDisabled) {
  MomentumObserverWiring wir;  // never configured
  ASSERT_FALSE(wir.enabled());

  rtc::LogHandle<integrated_bringup::MomentumObserverLogPod> unbound_csv;
  rtc::SeqLock<integrated_bringup::MomentumObserverLogPod> slot;
  integrated_bringup::MomentumObserverLogPod sentinel{};
  sentinel.tick = 999;
  slot.Store(sentinel);

  integrated_bringup::UpdateMomentumObserverChannels(unbound_csv, slot, wir, 1.0, 5);

  // Overwriting with zeros would publish tick 0 forever.
  EXPECT_EQ(slot.Load().tick, 999U);
}

// ── Layer 2B: payload inertial regression through the wiring (#455) ──────────
//
// Two facts invisible to a unit test of the estimator:
//
//   1. SIGN. `r` ≈ Jᵀw while Y_L·φ is the payload's contribution to the gravity
//      torque — exact negatives at rest. Forwarding `r` unchanged recovers −φ,
//      which [C3] reports as kNonPositiveMass, not as a sign flip. Only a known
//      positive mass end-to-end tells them apart.
//   2. POSE DIVERSITY. One pose pins 3 of 4 parameters.

namespace {

constexpr double kPayloadMass = 2.0;
const Eigen::Vector3d kPayloadCom(0.0, 0.0, 0.08);

/// PayloadParams() with Layer 2B armed on top.
integrated_bringup::MomentumObserverParams InertialParams(double gain = 10.0) {
  integrated_bringup::MomentumObserverParams p = PayloadParams(gain);
  p.payload.inertial.has_block = true;
  p.payload.inertial.enabled = true;
  p.payload.inertial.forgetting_factor = 1.0;
  p.payload.inertial.min_param_sigma = 1e-9;
  p.payload.inertial.min_mass = 1e-3;
  p.payload.inertial.max_com_offset = 1.0;
  p.payload.inertial.max_inertia_column = 1e-6;
  return p;
}

/// Wrench of a payload of `mass` with CoM at `com` (PAYLOAD-FRAME coordinates),
/// LOCAL_WORLD_ALIGNED: `com` is rotated into world axes before the moment.
Eigen::Matrix<double, 6, 1> PayloadWrench(rub::RtModelHandle& h, const std::vector<double>& q_dev,
                                          double mass, const Eigen::Vector3d& com,
                                          const Eigen::Vector3d& g_world) {
  h.ComputeForwardKinematics(q_dev);
  const Eigen::Matrix3d R = h.GetFrameRotation(h.GetFrameId(kPayloadFrame));
  const Eigen::Vector3d force = mass * g_world;
  Eigen::Matrix<double, 6, 1> w;
  w.head<3>() = force;
  w.tail<3>() = (R * com).cross(force);
  return w;
}

/// Settle the wiring at `q_dev` while the given payload hangs from the frame.
void SettleWithPayloadAt(MomentumObserverWiring& wir, rub::RtModelHandle& probe,
                         const std::vector<double>& q_dev, double mass, const Eigen::Vector3d& com,
                         const Eigen::Vector3d& g_world, int ticks = 4000) {
  const Eigen::Matrix<double, 6, 1> w = PayloadWrench(probe, q_dev, mass, com, g_world);
  const std::vector<double> tau = MeasuredTorqueUnderPayload(probe, q_dev, w);
  SettleUnderPayload(wir, q_dev, tau, ticks);
}

/// A pose that differs from home enough to rotate gravity in the frame.
std::vector<double> ArmPoseB() {
  std::vector<double> q(static_cast<std::size_t>(kArmDof));
  for (int i = 0; i < kArmDof; ++i) {
    q[static_cast<std::size_t>(i)] =
        integrated_bringup::testfx::kArmHome[static_cast<std::size_t>(i)] + 0.6;
  }
  return q;
}

/// The arm with Layer 2B settled at home, then at pose B.
void SettleTwoPoses(MomentumObserverWiring& wir, ProbeArm& arm) {
  const Eigen::Vector3d g_world = arm.model->gravity.linear();
  integrated_bringup::BuildMomentumObserverWiring(InertialParams(), arm.model, arm.names, 0, wir);
  SettleWithPayloadAt(wir, arm.probe, HomeQ(), kPayloadMass, kPayloadCom, g_world);
  SettleWithPayloadAt(wir, arm.probe, ArmPoseB(), kPayloadMass, kPayloadCom, g_world);
}

}  // namespace

// Positive control: a 2 kg payload 8 cm off the frame must come back with the
// right mass AND lever arm, device order reversed.
TEST(InertialEstimatorWiring, RecoversHangingPayloadPose) {
  ProbeArm arm;
  std::reverse(arm.names.begin(), arm.names.end());
  ASSERT_TRUE(arm.probe.SetJointOrder(arm.names));

  const Eigen::Vector3d g_world = arm.model->gravity.linear();

  MomentumObserverWiring wir;
  integrated_bringup::BuildMomentumObserverWiring(InertialParams(), arm.model, arm.names, 0, wir);
  ASSERT_TRUE(wir.inertial_enabled());

  // Pose A alone: rank 3, withheld — structural, not a warm-up.
  SettleWithPayloadAt(wir, arm.probe, HomeQ(), kPayloadMass, kPayloadCom, g_world);
  EXPECT_FALSE(wir.inertial.valid());
  EXPECT_EQ(wir.inertial.invalid_reason(),
            rtc::estimation::InertialInvalidReason::kInsufficientPoseDiversity);
  EXPECT_EQ(wir.inertial.estimate().param_rank, 3);

  // Pose B completes the rank.
  SettleWithPayloadAt(wir, arm.probe, ArmPoseB(), kPayloadMass, kPayloadCom, g_world);

  ASSERT_TRUE(wir.inertial.valid()) << "reason " << static_cast<int>(wir.inertial.invalid_reason());
  EXPECT_EQ(wir.inertial.estimate().param_rank, 4);

  // A forwarded-`r` sign error lands here.
  EXPECT_GT(wir.inertial.estimate().mass, 0.0) << "negative mass means the sign flipped";
  EXPECT_NEAR(wir.inertial.estimate().mass, kPayloadMass, 5e-2);
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(wir.inertial.estimate().com[static_cast<std::size_t>(i)], kPayloadCom[i], 5e-2)
        << "component " << i;
  }
}

// Both layers' shared gates must take BOTH lanes down: a stale RLS estimate looks
// steadier the longer it is stale.
TEST(InertialEstimatorWiring, HeldObserverTakesTheInertialLaneDownToo) {
  ProbeArm arm;
  ASSERT_TRUE(arm.probe.SetJointOrder(arm.names));

  MomentumObserverWiring wir;
  SettleTwoPoses(wir, arm);
  ASSERT_TRUE(wir.inertial.valid());

  integrated_bringup::HoldMomentumObserver(wir);

  EXPECT_FALSE(wir.inertial.valid());
  EXPECT_EQ(wir.inertial.invalid_reason(),
            rtc::estimation::InertialInvalidReason::kUpstreamInvalid);
  EXPECT_FALSE(wir.payload.valid());
}

// The CSV/topic row must carry the 2B block, not a default-constructed one.
TEST(InertialEstimatorWiring, LogPodCarriesTheInertialBlock) {
  ProbeArm arm;
  ASSERT_TRUE(arm.probe.SetJointOrder(arm.names));

  MomentumObserverWiring wir;
  SettleTwoPoses(wir, arm);
  ASSERT_TRUE(wir.inertial.valid());

  integrated_bringup::MomentumObserverLogPod pod{};
  integrated_bringup::FillMomentumObserverLogPod(wir, 1.0, 7, pod);

  EXPECT_TRUE(pod.inertial_valid);
  EXPECT_EQ(pod.inertial_rank, 4);
  EXPECT_DOUBLE_EQ(pod.inertial_mass, wir.inertial.estimate().mass);
  EXPECT_DOUBLE_EQ(pod.inertial_com[2], wir.inertial.estimate().com[2]);
  EXPECT_GT(pod.inertial_sigma_min, 0.0);
}

// A wiring without the 2B block runs Layer 2A as shipped.
TEST(InertialEstimatorWiring, AbsentBlockLeavesLayer2AUntouched) {
  ProbeArm arm;
  ASSERT_TRUE(arm.probe.SetJointOrder(arm.names));

  const std::vector<double> q_dev = HomeQ();

  MomentumObserverWiring wir;
  integrated_bringup::BuildMomentumObserverWiring(PayloadParams(), arm.model, arm.names, 0, wir);
  ASSERT_TRUE(wir.payload_enabled());
  ASSERT_FALSE(wir.inertial_enabled());

  SettleUnderPayload(wir, q_dev,
                     MeasuredTorqueUnderPayload(arm.probe, q_dev, HangingWeight(arm, 3.0)));

  EXPECT_TRUE(wir.payload.valid());
  EXPECT_NEAR(wir.payload.estimate().mass, 3.0, 1e-3);
  // And the 2B lane names itself "never asked for" rather than "gate closed".
  EXPECT_EQ(wir.inertial.invalid_reason(), rtc::estimation::InertialInvalidReason::kNotInitialized);
}
