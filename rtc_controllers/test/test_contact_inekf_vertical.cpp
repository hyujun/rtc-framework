// ── Contact InEKF core: a direction known to be the world vertical ──────────
//
// H of ν = −(R̂ û)_xy against central finite differences of the true state's
// error, the update against a dense textbook Kalman step built here (gain,
// injection, Joseph covariance), the direction's length and the world yaw
// leaving the tilt step unchanged, what the update tells the stationary
// filter's accelerometer bias, the gate and every refusal leaving the filter
// bit-identical, and a long run of updates keeping P positive definite.
// ReleaseTilt: P widened by a rank-2 term along a direction that keeps the
// stationary specific force −Rᵀg + b_a, the legs' kinematics and the anchors'
// mean height (checked by moving the state along it, not by the formula), the
// mean untouched, a later vertical replacing an earlier one at once with it
// (and only at the gyro bias' pace without), and every refusal leaving the
// filter bit-identical.
#include "contact_inekf_testing.hpp"

#include <Eigen/Eigenvalues>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

namespace rtc::estimation::testing {
namespace {

using Access = ContactInekfTestAccess;
constexpr double kDt = 2e-3;
constexpr double kSigma = 1e-3;  // [rad]
constexpr double kGate = 13.82;  // χ²(2), 99.9 %

/// A correlated filter: `active` anchors, then propagation.
void Warm(ContactInekf& f, std::uint64_t seed, int active) {
  StartFilter(f, seed, active, 3.0);
  std::mt19937_64 rng(seed + 11);
  std::normal_distribution<double> nd(0.0, 1.0);
  for (int k = 0; k < 20; ++k) {
    ASSERT_EQ(
        f.Propagate(Vec3(nd(rng), nd(rng), nd(rng)),
                    f.rotation().transpose() * Vec3(0, 0, kG0) + Vec3(nd(rng), nd(rng), nd(rng)),
                    kDt),
        InekfStatus::kOk);
  }
}

/// H, 2 × dim().
Eigen::MatrixXd VerticalRows(const ContactInekf& f) {
  Eigen::MatrixXd h = Eigen::MatrixXd::Zero(2, f.dim());
  h(0, 1) = 1.0;
  h(1, 0) = -1.0;
  return h;
}

/// The vertical as the IMU of a filter tilted by `tilt` (W, small) would see it.
Vec3 VerticalSeenFrom(const ContactInekf& f, const Vec3& tilt) {
  const Mat3 Rt = rtc::math::se3::exp3(tilt) * f.rotation();
  return Rt.transpose() * Vec3::UnitZ();
}

double MaxAbs(const Eigen::Ref<const Eigen::MatrixXd>& m) {
  return m.cwiseAbs().maxCoeff();
}

// ── H ────────────────────────────────────────────────────────────────────────

TEST(ContactInekfVertical, MeasurementJacobianMatchesFiniteDifference) {
  double worst = 0.0;
  for (int seed = 0; seed < 32; ++seed) {
    ContactInekf f;
    Warm(f, static_cast<std::uint64_t>(seed), 2);
    constexpr double kStep = 1e-6;
    for (int j = 0; j < 3; ++j) {
      Eigen::Vector2d nu[2];
      for (int sgn = 0; sgn < 2; ++sgn) {
        Vec3 xi = Vec3::Zero();
        xi(j) = sgn == 0 ? kStep : -kStep;
        // The truth is Exp(ξ) X̂; the measurement is its vertical in I.
        const Vec3 u = VerticalSeenFrom(f, xi);
        nu[sgn] = -(f.rotation() * u).head<2>();
      }
      const Eigen::Vector2d fd = (nu[0] - nu[1]) / (2.0 * kStep);
      worst = std::max(worst, (fd - VerticalRows(f).col(j)).cwiseAbs().maxCoeff());
    }
  }
  EXPECT_LT(worst, 1e-9);
}

// ── The update against a dense reference ─────────────────────────────────────

TEST(ContactInekfVertical, UpdateMatchesTheDenseKalmanStep) {
  for (int seed = 0; seed < 16; ++seed) {
    ContactInekf f;
    Warm(f, static_cast<std::uint64_t>(100 + seed), 2);
    const Vec3 u = 3.0 * VerticalSeenFrom(f, Vec3(1e-3 * (seed % 5 - 2), -7e-4, 0.3));
    const Eigen::MatrixXd P = f.covariance();
    const Eigen::MatrixXd H = VerticalRows(f);
    const Eigen::Vector2d nu = -(f.rotation() * u.normalized()).head<2>();
    const Eigen::Matrix2d S = H * P * H.transpose() + kSigma * kSigma * Eigen::Matrix2d::Identity();
    const Eigen::MatrixXd K = P * H.transpose() * S.inverse();
    const Eigen::VectorXd delta = K * nu;
    const Eigen::MatrixXd IKH = Eigen::MatrixXd::Identity(f.dim(), f.dim()) - K * H;
    const Eigen::MatrixXd want_P = IKH * P * IKH.transpose() + kSigma * kSigma * K * K.transpose();
    Mat3 R = f.rotation();
    std::vector<Vec3> cols{f.velocity(), f.position()};
    for (int i = 0; i < f.num_slots(); ++i) {
      cols.push_back(f.contact_position(i));
    }
    ApplyExpLeft(delta.head(9 + 3 * f.num_slots()), R, cols);
    const Vec3 bg = f.gyro_bias() + delta.segment<3>(f.BiasOffset());
    const Vec3 ba = f.accel_bias() + delta.segment<3>(f.BiasOffset() + 3);

    VerticalUpdateReport rep;
    ASSERT_EQ(f.UpdateVertical(u, kSigma, kGate, rep), InekfStatus::kOk);
    ASSERT_TRUE(rep.used);
    EXPECT_LT((rep.innovation - nu).norm(), 1e-15);
    const double nis = nu.dot(S.inverse() * nu);
    EXPECT_NEAR(rep.nis, nis, 1e-10 * (1.0 + nis));
    EXPECT_LT(MaxAbs(f.rotation() - R), 1e-12);
    EXPECT_LT((f.velocity() - cols[0]).norm(), 1e-12);
    EXPECT_LT((f.position() - cols[1]).norm(), 1e-11);
    for (int i = 0; i < 2; ++i) {
      EXPECT_LT((f.contact_position(i) - cols[2 + static_cast<std::size_t>(i)]).norm(), 1e-11);
    }
    EXPECT_LT((f.gyro_bias() - bg).norm(), 1e-14);
    EXPECT_LT((f.accel_bias() - ba).norm(), 1e-14);
    const Eigen::MatrixXd got_P = f.covariance();
    EXPECT_LT(MaxAbs(got_P - want_P) / MaxAbs(want_P), 1e-11);
  }
}

// ── What the update does ─────────────────────────────────────────────────────

TEST(ContactInekfVertical, ATightUpdateRemovesTheTiltErrorAndLeavesYaw) {
  ContactInekf f;
  Warm(f, 3, 2);
  const Vec3 tilt(8e-4, -5e-4, 0.0);
  const Mat3 Rt = rtc::math::se3::exp3(tilt) * f.rotation();
  const Vec3 u = Rt.transpose() * Vec3::UnitZ();
  const double yaw_before = std::atan2(f.rotation()(1, 0), f.rotation()(0, 0));
  VerticalUpdateReport rep;
  ASSERT_EQ(f.UpdateVertical(u, 1e-7, kGate, rep), InekfStatus::kOk);
  ASSERT_TRUE(rep.used);
  // ν = (ξ_y, −ξ_x) of the truth's error.
  EXPECT_NEAR(rep.innovation.x(), tilt.y(), 1e-9);
  EXPECT_NEAR(rep.innovation.y(), -tilt.x(), 1e-9);
  const Vec3 left = rtc::math::se3::log3(Rt * f.rotation().transpose());
  EXPECT_LT(left.head<2>().norm(), 1e-8);
  // No yaw row in H: the yaw moves only through P's tilt–yaw correlation.
  const double yaw_after = std::atan2(f.rotation()(1, 0), f.rotation()(0, 0));
  EXPECT_LT(std::abs(yaw_after - yaw_before), 1e-3);
  const Eigen::MatrixXd P = f.covariance();
  EXPECT_LT(P(0, 0), 2e-14);
  EXPECT_LT(P(1, 1), 2e-14);
}

TEST(ContactInekfVertical, TheDirectionsLengthDoesNotMatter) {
  ContactInekf a;
  Warm(a, 5, 2);
  ContactInekf b = a;
  const Vec3 u = VerticalSeenFrom(a, Vec3(3e-4, 2e-4, 0.0));
  VerticalUpdateReport ra;
  VerticalUpdateReport rb;
  ASSERT_EQ(a.UpdateVertical(u, kSigma, kGate, ra), InekfStatus::kOk);
  ASSERT_EQ(b.UpdateVertical(1024.0 * u, kSigma, kGate, rb), InekfStatus::kOk);
  EXPECT_LT((ra.innovation - rb.innovation).norm(), 1e-15);
  EXPECT_LT(MaxAbs(a.rotation() - b.rotation()), 1e-15);
}

/// A filter standing still on two anchors: the tilt and the horizontal
/// accelerometer bias are one unknown until a vertical direction separates them.
TEST(ContactInekfVertical, SeparatesTheStationaryTiltFromTheAccelerometerBias) {
  ContactInekf f;
  // How well a mean specific force is known bounds the bias: σ_a / √T. A
  // 0.6 mm/s²/√Hz accelerometer over the 1.5 s stood here gives 0.5 mm/s².
  ContactInekf::Config config = FixtureConfig();
  config.accel_noise_density = 6e-4;
  f.Init(config, 4);
  const Vec3 bias(0.04, -0.03, 0.0);              // true, [m/s²]
  const Vec3 accel = Vec3(0.0, 0.0, kG0) + bias;  // level IMU
  ASSERT_EQ(f.Initialize(Vec3::Zero(), accel, 0.002, 0.0, {}), InekfStatus::kOk);
  std::array<ContactKinematics, 4> kin{};
  std::array<ContactUpdateReport, 4> rep{};
  for (int j = 0; j < 2; ++j) {
    kin[static_cast<std::size_t>(j)] = Kin(FootPoint(j));
    ASSERT_EQ(f.InsertContact(j, kin[static_cast<std::size_t>(j)]), InekfStatus::kOk);
  }
  const auto stand = [&](int ticks, bool level) {
    for (int k = 0; k < ticks; ++k) {
      ASSERT_EQ(f.Propagate(Vec3::Zero(), accel, kDt), InekfStatus::kOk);
      ASSERT_EQ(f.UpdateContacts(kin, rep), InekfStatus::kOk);
      if (level) {
        VerticalUpdateReport v;
        ASSERT_EQ(f.UpdateVertical(Vec3::UnitZ(), 5e-5 * std::sqrt(250.0), kGate, v),
                  InekfStatus::kOk);
        ASSERT_TRUE(v.used);
      }
    }
  };
  stand(500, false);
  // Standing alone leaves the bias where the initialisation put it: in the tilt.
  EXPECT_GT((f.accel_bias() - bias).head<2>().norm(), 0.02);
  const int ba = f.BiasOffset() + 3;
  const double sd_before = std::sqrt(f.covariance()(ba, ba));
  stand(250, true);
  EXPECT_LT((f.accel_bias() - bias).head<2>().norm(), 2e-3);
  const Vec3 tilt = rtc::math::se3::log3(f.rotation());
  EXPECT_LT(tilt.head<2>().norm(), 2e-4);
  const double sd_after = std::sqrt(f.covariance()(ba, ba));
  // What is left is how fast a standing filter can tell a bias from its anchors'
  // random walk, not the direction's σ.
  EXPECT_LT(sd_after, 0.1 * sd_before);
}

// ── Gate and refusals ────────────────────────────────────────────────────────

TEST(ContactInekfVertical, AGatedUpdateLeavesTheFilterBitIdentical) {
  ContactInekf f;
  Warm(f, 9, 2);
  const Snapshot before = Capture(f);
  const Vec3 u = VerticalSeenFrom(f, Vec3(0.3, 0.0, 0.0));  // far outside P's tilt
  VerticalUpdateReport rep;
  ASSERT_EQ(f.UpdateVertical(u, 1e-4, kGate, rep), InekfStatus::kOk);
  EXPECT_FALSE(rep.used);
  EXPECT_GT(rep.nis, kGate);
  EXPECT_TRUE(BitEqual(before, Capture(f)));
}

TEST(ContactInekfVertical, RefusalsLeaveTheFilterBitIdentical) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  VerticalUpdateReport rep;
  ContactInekf raw;
  EXPECT_EQ(raw.UpdateVertical(Vec3::UnitZ(), kSigma, kGate, rep), InekfStatus::kNotConfigured);
  raw.Init(FixtureConfig(), 4);
  EXPECT_EQ(raw.UpdateVertical(Vec3::UnitZ(), kSigma, kGate, rep), InekfStatus::kNotInitialized);

  ContactInekf f;
  Warm(f, 13, 1);
  const Snapshot before = Capture(f);

  struct Case {
    Vec3 u;
    double sigma, gate;
  };

  const Case cases[] = {
      {Vec3(nan, 0, 1), kSigma, kGate},
      {Vec3(0, inf, 1), kSigma, kGate},
      {Vec3::Zero(), kSigma, kGate},
      {Vec3(0, 0, 1e-7), kSigma, kGate},
      {Vec3(0, 0, 1e200), kSigma, kGate},  // the norm overflows
      {Vec3::UnitZ(), 0.0, kGate},
      {Vec3::UnitZ(), -kSigma, kGate},
      {Vec3::UnitZ(), nan, kGate},
      {Vec3::UnitZ(), inf, kGate},
      {Vec3::UnitZ(), 1e-170, kGate},
      {Vec3::UnitZ(), 1e200, kGate},
      {Vec3::UnitZ(), kSigma, 0.0},
      {Vec3::UnitZ(), kSigma, -1.0},
      {Vec3::UnitZ(), kSigma, nan},
      // Not above the estimate's horizontal: the model's sign holds only there.
      {-VerticalSeenFrom(f, Vec3::Zero()), kSigma, kGate},
      {f.rotation().transpose() * Vec3(1.0, 0.0, -1e-3), kSigma, kGate},
  };
  for (const Case& c : cases) {
    rep.nis = 42.0;
    EXPECT_EQ(f.UpdateVertical(c.u, c.sigma, c.gate, rep), InekfStatus::kBadVerticalModel)
        << c.u.transpose() << ' ' << c.sigma << ' ' << c.gate;
    EXPECT_EQ(rep.nis, 42.0);  // the report is written only on kOk
    EXPECT_TRUE(BitEqual(before, Capture(f)));
  }
  // A non-finite covariance entry on the rows is refused, not used.
  Cov P = f.covariance();
  P(5, 1) = nan;
  P(1, 5) = nan;
  Access::SetCovariance(f, P);
  const Snapshot poisoned = Capture(f);
  EXPECT_NE(f.UpdateVertical(Vec3::UnitZ(), kSigma, inf, rep), InekfStatus::kOk);
  EXPECT_TRUE(BitEqual(poisoned, Capture(f)));
}

TEST(ContactInekfVertical, ALongRunKeepsTheCovariancePositiveDefinite) {
  ContactInekf f;
  Warm(f, 21, 2);
  std::mt19937_64 rng(77);
  std::normal_distribution<double> nd(0.0, 1.0);
  for (int k = 0; k < 5000; ++k) {
    ASSERT_EQ(f.Propagate(Vec3::Zero(), f.rotation().transpose() * Vec3(0, 0, kG0), kDt),
              InekfStatus::kOk);
    const Vec3 u = VerticalSeenFrom(f, Vec3(1e-5 * nd(rng), 1e-5 * nd(rng), 0.0));
    VerticalUpdateReport rep;
    ASSERT_EQ(f.UpdateVertical(u, 1e-5, std::numeric_limits<double>::infinity(), rep),
              InekfStatus::kOk)
        << k;
  }
  const std::vector<int> idx = ActiveIndex(f);
  const Eigen::MatrixXd P = Gather(f.covariance(), idx);
  const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(P);
  EXPECT_GT(es.eigenvalues().minCoeff(), 0.0);
  EXPECT_LT(MaxAbs(P - P.transpose()), 1e-300);
}

// ── Releasing the tilt ──────────────────────────────────────────────────────

TEST(ContactInekfVertical, ReleaseTiltWidensOnlyWhatTheStandingAccelerometerCannotSee) {
  constexpr double kRelease = 3e-3;  // [rad]
  for (int seed = 0; seed < 8; ++seed) {
    ContactInekf f;
    Warm(f, 40 + static_cast<std::uint64_t>(seed), 2);
    const Snapshot before = Capture(f);
    const Cov P0 = f.covariance();
    ASSERT_EQ(f.ReleaseTilt(kRelease), InekfStatus::kOk);
    const Eigen::MatrixXd dP = (f.covariance() - P0) / (kRelease * kRelease);
    // ΔP = J Jᵀ with J = I₂ on the tilt's x, y rows: J is ΔP's first two columns.
    const Eigen::MatrixXd J = dP.leftCols(2);
    EXPECT_LT(MaxAbs(dP - J * J.transpose()), 1e-9);
    EXPECT_LT(MaxAbs(J.topRows(2) - Eigen::Matrix2d::Identity()), 1e-12);
    // Nothing on yaw, velocity, inactive anchors or the gyro bias, exactly.
    const int bg = f.BiasOffset();
    std::vector<int> still{2, 3, 4, 5, bg, bg + 1, bg + 2};
    for (int i = 0; i < f.num_slots(); ++i) {
      if (!f.contact_active(i)) {
        for (int r = 0; r < 3; ++r) {
          still.push_back(ContactInekf::SlotOffset(i) + r);
        }
      }
    }
    for (int r : still) {
      ASSERT_EQ(dP.row(r).cwiseAbs().maxCoeff(), 0.0) << seed << ' ' << r;
    }
    // Moving the state by ε J (the right-invariant error) keeps, to first order,
    // the stationary specific force −Rᵀg + b_a, every leg's kinematics
    // Rᵀ(d − p), and the active anchors' mean height.
    const Vec3 g(0.0, 0.0, -kG0);
    const Mat3 R = f.rotation();
    constexpr double kStep = 1e-6;  // second order ~1e-12 per metre
    for (int c = 0; c < 2; ++c) {
      const Eigen::VectorXd e = kStep * J.col(c);
      const Mat3 dR = rtc::math::se3::exp3(e.head<3>());
      const Mat3 R1 = dR * R;
      const Vec3 p1 = dR * f.position() + e.segment<3>(6);
      const Vec3 f0 = -R.transpose() * g + f.accel_bias();
      const Vec3 f1 = -R1.transpose() * g + f.accel_bias() + e.segment<3>(bg + 3);
      EXPECT_LT((f1 - f0).norm(), 1e-9) << seed << ' ' << c;  // first order: ~1e-5
      double mean_z0 = 0.0;
      double mean_z1 = 0.0;
      int n = 0;
      for (int i = 0; i < f.num_slots(); ++i) {
        if (!f.contact_active(i)) {
          continue;
        }
        const Vec3 d0 = f.contact_position(i);
        const Vec3 d1 = dR * d0 + e.segment<3>(ContactInekf::SlotOffset(i));
        const Vec3 r0 = R.transpose() * (d0 - f.position());
        const Vec3 r1 = R1.transpose() * (d1 - p1);
        EXPECT_LT((r1 - r0).norm(), 1e-9) << seed << ' ' << c << ' ' << i;
        mean_z0 += d0.z();
        mean_z1 += d1.z();
        ++n;
      }
      ASSERT_GT(n, 0);
      EXPECT_LT(std::abs(mean_z1 - mean_z0) / n, 1e-9) << seed << ' ' << c;
    }
    // The mean is untouched.
    Access::SetCovariance(f, P0);
    EXPECT_TRUE(BitEqual(before, Capture(f)));
  }
}

/// A standing filter whose gyro is as quiet as a real one (0.5 mrad/s per 2 ms
/// sample). A first window measured a sole leaning by kLean, a second measures
/// it level. With the release in between the second replaces the first from
/// its first updates (and takes the bias with it); without it the tilt comes
/// back only as fast as the gyro bias' uncertainty lets the tilt move.
TEST(ContactInekfVertical, ReleaseTiltLetsALaterVerticalReplaceAnEarlierOne) {
  constexpr double kLean = 4e-3;  // [rad]
  constexpr int kWindow = 250;
  constexpr int kEarly = 25;  // ticks into the second window
  const double tick_sigma = 1e-4 * std::sqrt(static_cast<double>(kWindow));
  ContactInekf::Config config = FixtureConfig();
  config.gyro_noise_density = 5e-4 * std::sqrt(kDt);
  config.accel_noise_density = 6e-4;
  const Vec3 bias(0.04, -0.03, 0.0);              // true, [m/s²]
  const Vec3 accel = Vec3(0.0, 0.0, kG0) + bias;  // level IMU
  const Vec3 leaning = rtc::math::se3::exp3(Vec3(kLean, 0.0, 0.0)) * Vec3::UnitZ();
  const Vec3 level = Vec3::UnitZ();
  std::array<ContactInekf, 2> f;  // released, kept
  std::array<ContactKinematics, 4> kin{};
  std::array<ContactUpdateReport, 4> rep{};
  for (ContactInekf& x : f) {
    x.Init(config, 4);
    ASSERT_EQ(x.Initialize(Vec3::Zero(), accel, 0.002, 0.0, {}), InekfStatus::kOk);
    for (int j = 0; j < 2; ++j) {
      kin[static_cast<std::size_t>(j)] = Kin(FootPoint(j));
      ASSERT_EQ(x.InsertContact(j, kin[static_cast<std::size_t>(j)]), InekfStatus::kOk);
    }
  }
  const auto stand = [&](ContactInekf& x, int ticks, const Vec3* up) {
    for (int k = 0; k < ticks; ++k) {
      ASSERT_EQ(x.Propagate(Vec3::Zero(), accel, kDt), InekfStatus::kOk);
      ASSERT_EQ(x.UpdateContacts(kin, rep), InekfStatus::kOk);
      if (up != nullptr) {
        VerticalUpdateReport v;
        ASSERT_EQ(x.UpdateVertical(*up, tick_sigma, kGate, v), InekfStatus::kOk);
        ASSERT_TRUE(v.used);
      }
    }
  };
  const auto tilt = [](const ContactInekf& x) {
    return rtc::math::se3::log3(x.rotation()).head<2>().norm();
  };
  std::array<double, 2> early{};
  for (std::size_t i = 0; i < f.size(); ++i) {
    stand(f[i], 500, nullptr);
    stand(f[i], kWindow, &leaning);
    EXPECT_NEAR(tilt(f[i]), kLean, 0.1 * kLean);  // the lean, taken as level
    stand(f[i], 100, nullptr);
    if (i == 0) {
      ASSERT_EQ(f[i].ReleaseTilt(1e-2), InekfStatus::kOk);
    }
    stand(f[i], kEarly, &level);
    early[i] = tilt(f[i]);
    stand(f[i], kWindow - kEarly, &level);
  }
  EXPECT_LT(early[0], 0.05 * kLean);
  EXPECT_GT(early[1], 0.5 * kLean);
  EXPECT_LT(tilt(f[0]), 0.05 * kLean);
  EXPECT_LT((f[0].accel_bias() - bias).head<2>().norm(), 0.1 * kG0 * kLean);
}

TEST(ContactInekfVertical, ReleaseTiltRefusalsLeaveTheFilterBitIdentical) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  ContactInekf raw;
  EXPECT_EQ(raw.ReleaseTilt(kSigma), InekfStatus::kNotConfigured);
  raw.Init(FixtureConfig(), 4);
  EXPECT_EQ(raw.ReleaseTilt(kSigma), InekfStatus::kNotInitialized);

  ContactInekf f;
  Warm(f, 17, 2);
  const Snapshot before = Capture(f);
  for (double sigma : {0.0, -kSigma, nan, inf, 1e-170, kMaxReleaseSigma * (1.0 + 1e-12)}) {
    EXPECT_EQ(f.ReleaseTilt(sigma), InekfStatus::kBadVerticalModel) << sigma;
    EXPECT_TRUE(BitEqual(before, Capture(f))) << sigma;
  }
  // A non-finite covariance entry on the released rows is refused, not used.
  Cov P = f.covariance();
  P(1, 0) = nan;
  P(0, 1) = nan;
  Access::SetCovariance(f, P);
  const Snapshot poisoned = Capture(f);
  EXPECT_NE(f.ReleaseTilt(kSigma), InekfStatus::kOk);
  EXPECT_TRUE(BitEqual(poisoned, Capture(f)));
}

}  // namespace
}  // namespace rtc::estimation::testing
