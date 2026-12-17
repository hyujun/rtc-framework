// The single-arm MPC core from APPROACH to the stop — the pre-catch grid and
// the catch terms of MpcSegmentCore (mpc_segment_core.hpp). The stop-segment
// behaviour pinned stays in test_catching_mpc_segment_core.cpp; this suite owns what is new,
// plus the regression that the new code leaves the old problem alone.
//
// The allocation gates: like the stop-segment suite, this binary links THREE sensors
// (CMakeLists note); rtc_base's malloc_gate.hpp is the one that sees
// pinocchio's and ProxQP's own allocations.
#include "rtc_base/testing/malloc_gate.hpp"
#include "rtc_base/types/types.hpp"
#include "rtc_controllers/catching/jerk_segment.hpp"
#include "rtc_controllers/catching/mpc_segment_core.hpp"
#include "rtc_controllers/catching/mpc_segment_core_catch.hpp"
#include "rtc_controllers/testing/alloc_gate.hpp"
#include "rtc_controllers/testing/mpc_segment_core_fixture.hpp"
#include "rtc_controllers/testing/mpc_warm_up_fixture.hpp"
#include "rtc_math/se3/axis_align.hpp"

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <gtest/gtest.h>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <initializer_list>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace {

using rtc::catching::MpcSegmentCore;
using rtc::catching::MpcSegmentCoreInput;
using rtc::catching::MpcSegmentCoreLimits;
using rtc::catching::MpcSegmentCoreParams;
using rtc::catching::MpcSegmentCoreReason;
using rtc::catching::MpcSegmentCoreReasonName;
using rtc::catching::MpcSegmentCoreResult;
using rtc::testing::mpc_segment_core::ArmModel;
using rtc::testing::mpc_segment_core::LimitsFromModel;
using rtc::testing::mpc_segment_core::Rank;
using rtc::testing::mpc_segment_core::RealArm6;
using rtc::testing::mpc_segment_core::RealArm7;
using rtc::testing::mpc_segment_core::RestInput;
using rtc::testing::mpc_segment_core::Synthetic6R;
using rtc::testing::mpc_segment_core::UseAsReference;

// ── Golden regression: the stop-segment problem is untouched ─────────────────
// The values below were captured from the build of `main` at edc0fa4e, BEFORE
// any change to the core, by running this test with
// RTC_MPC_SEGMENT_CORE_GOLDEN_PRINT=1. They pin what "the new parameters default to
// off" has to mean: with defaults the core assembles the SAME QP and returns
// the same stop.
//
// Two tolerances, for two different things:
//   • the assembled QP (H, g, A, b, C, l, u of both problems) at RELATIVE 1e-12
//     — assembly is plain arithmetic, so a refactor that keeps the uniform grid
//     bit-compatible stays far inside this, and anything that changes the
//     problem does not;
//   • the solution at 1e-5 — ProxQP stops at eps_abs = 1e-6, so the iterate
//     path (and the last digits of the answer) may move for reasons that are
//     not a regression.
// A matrix is pinned through six numbers: four fixed pseudo-random projections,
// the sum of |entries|, and a signature of where the ±inf bounds sit.
//
// Regenerating these constants is a change of an existing assertion (PROC-6):
// it needs its own commit and a reason. Once so far: #857 (one torque slack
// per node) changed the QP's size, so the assembled-QP fingerprints were
// re-taken; the jerk block those QPs share with the old ones is pinned on its
// own (JerkBlockIsTheSameForBothSlackLayouts), and the solutions did not move.

struct Probe {
  std::vector<double> tight;  // matrix fingerprints
  std::vector<double> scale;  // per-entry comparison scale
  std::vector<double> loose;  // solution values
};

void AddMatrix(Probe& p, const Eigen::Ref<const Eigen::MatrixXd>& m) {
  double proj[4] = {0.0, 0.0, 0.0, 0.0};
  double abs_sum = 0.0;
  double inf_sig = 0.0;
  for (Eigen::Index c = 0; c < m.cols(); ++c) {
    for (Eigen::Index r = 0; r < m.rows(); ++r) {
      const double v = m(r, c);
      const double idx = static_cast<double>(c * m.rows() + r + 1);
      if (!std::isfinite(v)) {
        inf_sig += v > 0.0 ? idx : -idx;
        continue;
      }
      abs_sum += std::abs(v);
      for (int i = 0; i < 4; ++i) {
        proj[i] += v * std::sin(0.7 + 1.3 * i + 0.37 * static_cast<double>(r) +
                                0.91 * static_cast<double>(c));
      }
    }
  }
  for (const double v : proj) {
    p.tight.push_back(v);
    p.scale.push_back(abs_sum);
  }
  p.tight.push_back(abs_sum);
  p.scale.push_back(abs_sum);
  p.tight.push_back(inf_sig);
  p.scale.push_back(0.0);  // exact
}

void AddQp(Probe& p, const rtc::tsid::QPData& qp) {
  AddMatrix(p, qp.H);
  AddMatrix(p, qp.g);
  AddMatrix(p, qp.A);
  AddMatrix(p, qp.b);
  AddMatrix(p, qp.C);
  AddMatrix(p, qp.l);
  AddMatrix(p, qp.u);
}

void AddSolution(Probe& p, const MpcSegmentCoreResult& r) {
  const Eigen::Index N = r.q.cols() - 1;
  for (const Eigen::Index k : {N / 2, N}) {
    for (Eigen::Index j = 0; j < r.q.rows(); ++j) {
      p.loose.push_back(r.q(j, k));
    }
  }
  for (Eigen::Index j = 0; j < r.qd.rows(); ++j) {
    p.loose.push_back(r.qd(j, N / 2));
  }
  p.loose.push_back(r.slack_max);
  p.loose.push_back(r.tau_ratio_max);
}

[[nodiscard]] bool GoldenPrintMode() {
  const char* e = std::getenv("RTC_MPC_SEGMENT_CORE_GOLDEN_PRINT");
  return e != nullptr && e[0] != '\0' && e[0] != '0';
}

void PrintGolden(const char* name, const Probe& p) {
  std::printf("// %s\nconst std::vector<double> kGolden_%s_tight = {\n", name, name);
  for (std::size_t i = 0; i < p.tight.size(); ++i) {
    std::printf("    %.17g,%s", p.tight[i], (i % 3 == 2) ? "\n" : "");
  }
  std::printf("};\nconst std::vector<double> kGolden_%s_loose = {\n", name);
  for (std::size_t i = 0; i < p.loose.size(); ++i) {
    std::printf("    %.17g,%s", p.loose[i], (i % 3 == 2) ? "\n" : "");
  }
  std::printf("};\n");
}

void ExpectGolden(const char* name, const Probe& p, const std::vector<double>& tight,
                  const std::vector<double>& loose) {
  if (GoldenPrintMode()) {
    PrintGolden(name, p);
    return;
  }
  ASSERT_EQ(p.tight.size(), tight.size()) << name << ": golden is missing or stale";
  ASSERT_EQ(p.loose.size(), loose.size()) << name << ": golden is missing or stale";
  for (std::size_t i = 0; i < tight.size(); ++i) {
    EXPECT_LE(std::abs(p.tight[i] - tight[i]), 1e-12 * p.scale[i])
        << name << " matrix fingerprint " << i << " (matrix " << i / 6 << ", entry " << i % 6
        << "): " << p.tight[i] << " vs golden " << tight[i];
  }
  for (std::size_t i = 0; i < loose.size(); ++i) {
    EXPECT_NEAR(p.loose[i], loose[i], 1e-5) << name << " solution value " << i;
  }
}

// A solved trajectory shifted by `t_shift` onto the same uniform grid (the
// warm start), x_0 on it.
void ShiftUniform(const MpcSegmentCoreResult& r, double dt, double t_shift,
                  MpcSegmentCoreInput& in) {
  const Eigen::Index n = r.q.rows();
  const Eigen::Index cols = r.q.cols();
  in.q_ref.resize(n, cols);
  in.qd_ref.resize(n, cols);
  in.qdd_ref.resize(n, cols);
  Eigen::VectorXd q(n), qd(n), qdd(n);
  for (Eigen::Index k = 0; k < cols; ++k) {
    ASSERT_TRUE(rtc::catching::SampleJerkTrajectory(
        r.q, r.qd, r.qdd, dt, t_shift + static_cast<double>(k) * dt, q, qd, qdd));
    in.q_ref.col(k) = q;
    in.qd_ref.col(k) = qd;
    in.qdd_ref.col(k) = qdd;
  }
  in.reference_valid = true;
  in.q0 = in.q_ref.col(0);
  in.qd0 = in.qd_ref.col(0);
  in.qdd0 = in.qdd_ref.col(0);
}

// GOLDEN-CONSTANTS-BEGIN (main edc0fa4e, Release, 2026-10-01; the _tight
// fingerprints re-taken at #857 — one torque slack per node changes the QP's
// size — Release, 2026-10-18. The _loose solution values stayed within 5.2e-8
// of edc0fa4e's and are kept.)
// clang-format off
const std::vector<double> kGolden_kinematic_6r_tight = {
    2.0975223758848318,    2.7779410800051276,    -0.61133040610582645,
    -3.1050014150769387,    72,    0,
    0,    0,    0,
    0,    0,    0,
    -59.38174127892043,    265.83283673065381,    201.60168614972119,
    -157.97640694307051,    4680,    0,
    -0.92880220269491764,    -0.27344680166202939,    0.7825088044234525,
    0.6920871788054288,    6.6100000000000012,    0,
    -48.036823097639264,    14.156405595820914,    55.610466926473016,
    15.595063928374016,    5791.4999999999982,    0,
    -11.868524095846992,    2.770794872940336,    13.350892861588102,
    4.3719015301940214,    379.14125000000001,    -31176,
    10.102816417685368,    -3.9644701962100481,    -12.223798684891936,
    -2.5752334628926681,    348.05875000000015,    31176,
    -130.07049534937607,    142.66874043045968,    206.39793724236256,
    -32.246327544735337,    17613.536458333318,    0,
    -14.18551470968977,    -40.546758544569265,    -7.506906120702693,
    36.530581356803793,    183.14268426073994,    0,
    -59.38174127892043,    265.83283673065381,    201.60168614972119,
    -157.97640694307051,    4680,    0,
    -0.92880220269491764,    -0.27344680166202939,    0.7825088044234525,
    0.6920871788054288,    6.6100000000000012,    0,
    -40.685712407490719,    16.240557098138204,    49.374372407416423,
    10.174616467977229,    6020.1136838575658,    0,
    -1.6849979155651313,    5.9263525914139139,    4.8555826680041481,
    -3.3286272394520235,    241.73210783102456,    -12996,
    -0.30093980165202872,    -10.385672670115063,    -5.2553707458163412,
    7.5740616331274948,    239.3589697650076,    21714,
};
const std::vector<double> kGolden_kinematic_6r_loose = {
    0.29304347827120991, -0.57077898550867301, 0.96473188434607815,
    -0.43638586877565005, 0.66057427535957158, 0.035336956519668374,
    0.31782608699112119, -0.58855072467436809, 0.98240579681597517,
    -0.44445652284699633, 0.66903623187851069, 0.022652173906903616,
    0.21847826096056278, -0.15815217393229861, 0.15521739089000494,
    -0.073369565796760558, 0.085108695633854953, -0.11804347828152421,
    9.9153826788695908e-10, 0.15826776759386685,
};
const std::vector<double> kGolden_perp_7r_warm_tight = {
    2801.3844460561686,    812.00863622460827,    -2366.9617280099101,
    -2078.3276155083795,    97010.8200708433,    0,
    -17.191906368549475,    31.380436473102606,    33.980366365115884,
    -13.201020075297,    176.93957856121736,    0,
    -581.89921998457589,    -568.08604116270158,    277.97451884657289,
    716.80175752058472,    5460,    0,
    -1.6856807429837173,    -1.7819803116451216,    0.73232545098942226,
    2.173772712268407,    10.777017578951254,    0,
    -191.71085767936472,    -110.17586427190409,    132.76702840849262,
    181.20591343038265,    7206.5938096016307,    0,
    -0.6453393671005333,    1.985452296802934,    1.7075516944701348,
    -1.0719161406295927,    258.261694143032,    -17682,
    -0.98432331710625909,    -3.1253706218507835,    -0.68774264361935211,
    2.7574299187241262,    244.71751335440237,    28848,
};
const std::vector<double> kGolden_perp_7r_warm_loose = {
    0.041480331310868312, 0.60932859159018793, 0.031904729961790786,
    -1.1321943400897407, -0.099206589481820401, 1.0468901356426472,
    0.050230860680266803, 0.044609656871085306, 0.61235768085460585,
    0.025590225409024083, -1.1233776422020949, -0.12357193560195749,
    1.0889197253091853, 0.059565808107798462, -0.047770274510690464,
    0.11453451680123873, -0.087831031975010757, 0.0057225133662009292,
    -0.22289881502152767, 0.36905517939029348, 0.08746208059266776,
    1.0690346466812067e-19, 0.25913673094721879,
};
const std::vector<double> kGolden_torque_6r_shipped_tight = {
    3.2347628215285917,    4.2330258732956212,    -0.97010389624027171,
    -4.7520291850724652,    84,    0,
    0,    0,    0,
    0,    0,    0,
    -51.490194366363788,    150.07842905745466,    131.78180231573768,
    -79.575473550461822,    2467.5,    0,
    -2.0767861445900437,    -0.60824766145748344,    1.7513750706830005,
    1.5452292212374961,    3.8999999999999995,    0,
    17.632693929050767,    3.7887531385535622,    -15.605719876029267,
    -12.137776711916626,    2257.3906249999964,    0,
    1.9468471742839515,    7.6442714678225432,    2.1428201523778587,
    -6.4978677063941657,    732.21186240929228,    -42420,
    -1.7776094797471198,    -7.7296437623382461,    -2.3577318244745555,
    6.4682627598226539,    728.39686240929416,    42420,
    -0.1940816098776379,    7.9939403756395437,    4.4708209830344146,
    -5.6020616237357697,    860.86747233072936,    0,
    -18.087230400378562,    -25.51391689238427,    4.4373446357028641,
    27.88788587689244,    153.8532551567146,    0,
    -51.490194366363788,    150.07842905745466,    131.78180231573768,
    -79.575473550461822,    2467.5,    0,
    -2.0767861445900437,    -0.60824766145748344,    1.7513750706830005,
    1.5452292212374961,    3.8999999999999995,    0,
    15.712328510743603,    21.522732955684873,    -4.1977168018527662,
    -23.768501610471983,    3039.1215106139766,    0,
    -0.12206112941742753,    3.5573733582133986,    2.0252475420222815,
    -2.4738706678818825,    356.5874231716374,    -17682,
    0.37089731444078111,    -2.7755130442413325,    -1.8557902907744894,
    1.7826695863312865,    279.9213647816191,    29547,
};
const std::vector<double> kGolden_torque_6r_shipped_loose = {
    0.16859800818720766, -1.284430544142992, 1.412748293515969,
    -1.529527408444711, -1.513626786963971, 0.056381895561385335,
    0.20723669591725716, -1.3032159792697957, 1.4375108958600751,
    -1.5140558260540979, -1.5012248551643173, 0.068752721063892755,
    0.59035817515702815, -0.29103943270132687, 0.3862614989009,
    0.24138846019385102, 0.19330582448190434, 0.19306985684777545,
    7.8335270652385944e-11, 0.69999989417309105,
};
// clang-format on
// GOLDEN-CONSTANTS-END

// Default parameters, the pre-solve path: both QPs and the stop.
TEST(MpcSegmentCoreGolden, DefaultCoreOnThePresolvePath) {
  const ArmModel arm = Synthetic6R();
  const MpcSegmentCoreParams p;
  MpcSegmentCore mpc;
  ASSERT_EQ(mpc.Init(*arm.model, arm.frame, p, LimitsFromModel(*arm.model)),
            MpcSegmentCoreReason::kNone);
  MpcSegmentCoreResult res;
  mpc.ResizeResult(res);
  MpcSegmentCoreInput in = RestInput(arm.q_nominal);
  in.qd0 << 0.30, -0.25, 0.20, -0.15, 0.35, -0.30;
  in.qdd0 << 1.0, -0.5, 0.8, 0.0, -1.2, 0.4;
  ASSERT_TRUE(mpc.Solve(in, res)) << MpcSegmentCoreReasonName(res.reason);
  ASSERT_TRUE(res.presolved);
  Probe probe;
  AddQp(probe, mpc.PresolveQp());
  AddQp(probe, mpc.MainQp());
  AddSolution(probe, res);
  ExpectGolden("kinematic_6r", probe, kGolden_kinematic_6r_tight, kGolden_kinematic_6r_loose);
}

// w_⊥ on (the frame-Jacobian path the dense oracle cannot check,
// because both assemblies share AssemblePerp), a warm cycle on a shifted
// reference, armature added.
TEST(MpcSegmentCoreGolden, PerpendicularTermOnAWarmCycle) {
  const ArmModel arm = RealArm7();
  MpcSegmentCoreParams p;
  p.w_perp = 10.0;
  MpcSegmentCore mpc;
  ASSERT_EQ(mpc.Init(*arm.model, arm.frame, p, LimitsFromModel(*arm.model, 0.2)),
            MpcSegmentCoreReason::kNone);
  MpcSegmentCoreResult res;
  mpc.ResizeResult(res);
  MpcSegmentCoreInput in = RestInput(arm.q_nominal);
  in.qd0 << 0.6, -0.4, 0.5, 0.7, -0.3, 0.4, 0.2;
  pinocchio::Data data(*arm.model);
  pinocchio::framesForwardKinematics(*arm.model, data, arm.q_nominal);
  in.p_c = data.oMf[arm.frame].translation() + Eigen::Vector3d(0.02, -0.01, 0.03);
  in.d_hat = Eigen::Vector3d(0.3, -0.4, 0.2).normalized();
  ASSERT_TRUE(mpc.Solve(in, res)) << MpcSegmentCoreReasonName(res.reason);
  MpcSegmentCoreInput warm = in;
  ShiftUniform(res, p.dt, 0.02, warm);
  ASSERT_TRUE(mpc.Solve(warm, res)) << MpcSegmentCoreReasonName(res.reason);
  ASSERT_FALSE(res.presolved);
  Probe probe;
  AddQp(probe, mpc.MainQp());
  AddSolution(probe, res);
  ExpectGolden("perp_7r_warm", probe, kGolden_perp_7r_warm_tight, kGolden_perp_7r_warm_loose);
}

// The shipped stop horizon with a torque row that binds.
TEST(MpcSegmentCoreGolden, ShippedHorizonWithABindingTorqueRow) {
  const ArmModel arm = RealArm6();
  MpcSegmentCoreParams p;
  p.n_nodes = 14;
  p.dt = 0.025;
  p.n_blocks = 6;
  p.block_sizes = {1, 1, 2, 2, 4, 4};
  MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model, 0.1);
  // Fixed numbers, not a search: the first joint's limit sits below what this
  // stop asks of it, so its rows bind and the slack is exercised.
  lim.tau_max *= 10.0;
  lim.tau_max[0] = 15.0;
  MpcSegmentCore mpc;
  ASSERT_EQ(mpc.Init(*arm.model, arm.frame, p, lim), MpcSegmentCoreReason::kNone);
  MpcSegmentCoreResult res;
  mpc.ResizeResult(res);
  MpcSegmentCoreInput in = RestInput(arm.q_nominal);
  in.qd0 << 1.2, -0.6, 0.8, 0.5, 0.4, 0.4;
  ASSERT_TRUE(mpc.Solve(in, res)) << MpcSegmentCoreReasonName(res.reason);
  // The premise: a torque row is at (or past) its bound.
  ASSERT_GE(res.tau_ratio_max, p.eta_tau - 1e-3) << "the torque rows are not active";
  Probe probe;
  AddQp(probe, mpc.PresolveQp());
  AddQp(probe, mpc.MainQp());
  AddSolution(probe, res);
  ExpectGolden("torque_6r_shipped", probe, kGolden_torque_6r_shipped_tight,
               kGolden_torque_6r_shipped_loose);
}

// ── Approach-grid fixtures ───────────────────────────────────────────────────

using Mat3X = Eigen::Matrix<double, 3, Eigen::Dynamic>;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

struct Grid {
  int n_pre;
  double dt_pre;
  int n_stop;
  double dt;
  int pre_block;                 // nodes per pre-catch block
  std::vector<int> stop_blocks;  // Σ = n_stop
};

// Two spacings, the catch node strictly inside: every "is the grid uniform?"
// shortcut gives a different answer here.
const Grid kSmallGrid{4, 0.05, 6, 0.025, 1, {1, 2, 3}};

MpcSegmentCoreParams GridParams(const Grid& g) {
  MpcSegmentCoreParams p;
  p.n_pre = g.n_pre;
  p.dt_pre = g.dt_pre;
  p.n_nodes = g.n_stop;
  p.dt = g.dt;
  p.block_sizes.fill(0);
  std::size_t b = 0;
  for (int k = 0; k < g.n_pre; k += g.pre_block) {
    p.block_sizes[b++] = std::min(g.pre_block, g.n_pre - k);
  }
  for (const int s : g.stop_blocks) {
    p.block_sizes[b++] = s;
  }
  p.n_blocks = static_cast<int>(b);
  return p;
}

// Node instants, computed here and not read from the core.
std::vector<double> NodeTimes(const Grid& g) {
  std::vector<double> t;
  for (int k = 0; k <= g.n_pre + g.n_stop; ++k) {
    t.push_back(k <= g.n_pre ? k * g.dt_pre : g.n_pre * g.dt_pre + (k - g.n_pre) * g.dt);
  }
  return t;
}

// The catch frame's position, +z axis and velocity from pinocchio's forward
// kinematics — none of the core's Jacobian code.
struct CatchPose {
  Eigen::Vector3d p, z, v;
};

CatchPose CatchPoseAt(const ArmModel& arm, pinocchio::Data& data, const Eigen::VectorXd& q,
                      const Eigen::VectorXd& qd) {
  pinocchio::forwardKinematics(*arm.model, data, q, qd);
  pinocchio::updateFramePlacements(*arm.model, data);
  CatchPose c;
  c.p = data.oMf[arm.frame].translation();
  c.z = data.oMf[arm.frame].rotation().col(2);
  c.v = pinocchio::getFrameVelocity(*arm.model, data, arm.frame, pinocchio::LOCAL_WORLD_ALIGNED)
            .linear();
  return c;
}

// z tilted by theta toward (the part of `hint` across z).
Eigen::Vector3d TiltedAxis(const Eigen::Vector3d& z, double theta, const Eigen::Vector3d& hint) {
  const Eigen::Vector3d u = (hint - hint.dot(z) * z).normalized();
  return std::cos(theta) * z + std::sin(theta) * u;
}

// Symmetric positive definite with no axis aligned to the world's: a weight
// that is silently treated as diagonal, or transposed against a non-symmetric
// factor, changes the answer.
Eigen::Matrix3d SkewWeight(double a, double b, double c) {
  const Eigen::Matrix3d r =
      Eigen::AngleAxisd(0.7, Eigen::Vector3d(1.0, 2.0, 3.0).normalized()).toRotationMatrix();
  const Eigen::Matrix3d m = r * Eigen::Vector3d(a, b, c).asDiagonal() * r.transpose();
  return 0.5 * (m + m.transpose());
}

// Rest-to-rest minimum-jerk reach from q0 to q1 arriving AT the catch node,
// held after it; x_0 on it. What a planner would hand the first solve of a plan.
void ReachReference(const MpcSegmentCore& mpc, const Eigen::VectorXd& q0, const Eigen::VectorXd& q1,
                    MpcSegmentCoreInput& in) {
  const int N = mpc.NumNodes();
  const double T = mpc.NodeTime(mpc.CatchNode());
  const Eigen::Index n = q0.size();
  const Eigen::VectorXd d = q1 - q0;
  in.q_ref.resize(n, N + 1);
  in.qd_ref.resize(n, N + 1);
  in.qdd_ref.resize(n, N + 1);
  for (int k = 0; k <= N; ++k) {
    const double s = std::min(mpc.NodeTime(k) / T, 1.0);
    const double s2 = s * s;
    in.q_ref.col(k) = q0 + d * (10.0 * s2 * s - 15.0 * s2 * s2 + 6.0 * s2 * s2 * s);
    in.qd_ref.col(k) = d * ((30.0 * s2 - 60.0 * s2 * s + 30.0 * s2 * s2) / T);
    in.qdd_ref.col(k) = d * ((60.0 * s - 180.0 * s2 + 120.0 * s2 * s) / (T * T));
  }
  in.reference_valid = true;
  in.q0 = q0;
  in.qd0 = Eigen::VectorXd::Zero(n);
  in.qdd0 = Eigen::VectorXd::Zero(n);
}

// ── #857: the jerk block of the main QP under both torque slack layouts ─────
// Everything of the main QP that does not touch a torque slack — H, g and A
// over the jerk columns, b, the position / velocity / torque rows' jerk
// columns with their bounds, the velocity slack's rows and column — is the
// same whether the torque slack is one per joint and node or one per node
// (#857 (a)): the golden was captured with one per joint, both layouts
// matched it to the bit (#857 stage 1), and the per-node core is held to it.
// The input is a reference no solve made (ReachReference), so no pre-solve
// feeds the main QP. Regenerating it is a change of an existing assertion
// (PROC-6).

void AddJerkBlock(Probe& p, const rtc::tsid::QPData& qp, Eigen::Index nu, Eigen::Index nN) {
  constexpr Eigen::Index kSvRows = 7;  // this case has the velocity slack
  AddMatrix(p, qp.H.topLeftCorner(nu, nu));
  AddMatrix(p, qp.H.bottomLeftCorner(1, nu));
  AddMatrix(p, qp.H.bottomRightCorner(1, 1));
  AddMatrix(p, qp.g.head(nu));
  AddMatrix(p, qp.g.tail(1));
  AddMatrix(p, qp.A.leftCols(nu));
  AddMatrix(p, qp.b);
  AddMatrix(p, qp.C.topLeftCorner(4 * nN, nu));
  AddMatrix(p, qp.l.head(4 * nN));
  AddMatrix(p, qp.u.head(4 * nN));
  AddMatrix(p, qp.C.bottomLeftCorner(kSvRows, nu));
  AddMatrix(p, qp.C.bottomRightCorner(kSvRows, 1));
  AddMatrix(p, qp.l.tail(kSvRows));
  AddMatrix(p, qp.u.tail(kSvRows));
}

// GOLDEN-CONSTANTS (#857 stage 1: the per-joint layout = the problem of main
// cd1282d5, captured with RTC_MPC_SEGMENT_CORE_GOLDEN_PRINT=1, Release, 2026-10-18)
// clang-format off
const std::vector<double> kGolden_jerk_block_7r_catch_tight = {
    1397492.5949514259,    447342.94874463481,    -1158165.1653861178,
    -1066958.5989338134,    24364616.60429683,    0,
    0,    0,    0,
    0,    0,    0,
    0,    0,    0,
    0,    0,    0,
    -5089.4643421116734,    -3449.9874110046817,    3243.7291596850214,
    5185.3749121870042,    38948.540371957868,    0,
    0.64421768723769102,    0.90929742682568171,    -0.15774569414324821,
    -0.99369100363346452,    1,    0,
    -695.48968985399119,    -701.41129769977636,    320.23628881650893,
    872.73696198277787,    9808.75,    0,
    0,    0,    0,
    0,    0,    0,
    32.445612319873717,    -303.39489920334211,    -194.76117261500988,
    199.19812813121047,    25043.186725500625,    0,
    5.5732446102380218,    9.3734151648997486,    -0.55848945659270377,
    -9.6722057157751955,    275.34965877677445,    -20748,
    -9.0483057974439891,    -5.0657699823762448,    6.3381307247094556,
    8.4566550714348523,    280.95664950855144,    29029,
    335.30481115734079,    149.4853612306126,    -255.33049310591639,
    -286.08657686655391,    2403.6818151627176,    0,
    0.056221693356164615,    -3.8296888966618448,    -2.1050962810634286,
    2.7034673180089617,    7,    0,
    9.8377674978780014,    -2.3321086572673657,    -11.08544016596656,
    -3.5985758611006364,    11.791847391387073,    -6,
    14.014356356246884,    12.682756367997696,    -7.2291114119060627,
    -16.550314037360714,    17.791847391387073,    22,
};
// clang-format on

TEST(MpcSegmentCoreGolden, JerkBlockIsTheSameForBothSlackLayouts) {
  const ArmModel arm = RealArm7();
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model, 0.2);
  const int n = arm.model->nv;
  pinocchio::Data data(*arm.model);
  Probe probe;
  {
    // The shipped-like grid (C1 of the timing table) with every term on.
    MpcSegmentCoreParams p = GridParams({6, 0.1, 7, 0.05, 1, {1, 1, 2, 3}});
    p.w_perp = 10.0;
    p.catch_terms = true;
    p.w_axis = 100.0;
    p.w_v_par = 1.0;
    p.w_v_perp = 20.0;
    p.rho_v = 1.0;
    p.v_rel_allow = 0.5;
    MpcSegmentCore mpc;
    ASSERT_EQ(mpc.Init(*arm.model, arm.frame, p, lim), MpcSegmentCoreReason::kNone);
    MpcSegmentCoreResult res;
    mpc.ResizeResult(res);
    Eigen::VectorXd q_t = arm.q_nominal;
    q_t += (Eigen::VectorXd(n) << 0.25, -0.2, 0.2, -0.25, 0.15, -0.15, 0.1).finished();
    const CatchPose target = CatchPoseAt(arm, data, q_t, Eigen::VectorXd::Zero(n));
    MpcSegmentCoreInput in;
    ReachReference(mpc, arm.q_nominal, q_t, in);
    in.p_b = target.p + Eigen::Vector3d(0.004, -0.003, 0.002);
    in.a_d = target.z;
    in.v_b = -5.0 * target.z;
    ASSERT_TRUE(
        rtc::catching::CatchPositionWeight(SkewWeight(1e-4, 4e-4, 2.5e-5), 1.0, 0.01, 1e4, in.w_p));
    in.p_c = target.p;
    in.d_hat = Eigen::Vector3d(0.3, -0.4, 0.2).normalized();
    in.w_delta_scale = 0.5;
    in.cold_start = true;
    ASSERT_TRUE(mpc.Solve(in, res)) << MpcSegmentCoreReasonName(res.reason);
    ASSERT_FALSE(res.presolved);
    const rtc::tsid::QPData& qp = mpc.MainQp();
    const Eigen::Index N = mpc.NumNodes();
    const Eigen::Index nN = static_cast<Eigen::Index>(n) * N;
    const Eigen::Index nu = mpc.Layout().nu;
    const Eigen::Index n_s = N;
    const Eigen::Index sv = nu + n_s;  // the velocity slack's column
    ASSERT_EQ(qp.H.rows(), nu + n_s + 1);
    ASSERT_EQ(qp.C.rows(), 4 * nN + n_s + 7);
    AddJerkBlock(probe, qp, nu, nN);
    // The slack block: −1 / +1 on the torque rows of its node,
    // nothing on the other rows but its own s ≥ 0 row, ρ_τ in g, no H or A.
    for (Eigen::Index k0 = 0; k0 < N; ++k0) {
      for (Eigen::Index j = 0; j < n; ++j) {
        const Eigen::Index r = k0 * n + j;
        const Eigen::Index own = nu + k0;
        for (Eigen::Index c = nu; c < sv; ++c) {
          const double e = c == own ? 1.0 : 0.0;
          ASSERT_EQ(qp.C(2 * nN + r, c), -e) << "upper torque row " << r << " col " << c;
          ASSERT_EQ(qp.C(3 * nN + r, c), e) << "lower torque row " << r << " col " << c;
        }
        ASSERT_EQ(qp.C(2 * nN + r, sv), 0.0);
        ASSERT_EQ(qp.C(3 * nN + r, sv), 0.0);
      }
    }
    EXPECT_TRUE(qp.C.block(0, nu, 2 * nN, n_s + 1).isZero(0.0));
    EXPECT_TRUE(qp.C.block(4 * nN, 0, n_s, nu).isZero(0.0));
    EXPECT_TRUE(qp.C.block(4 * nN, nu, n_s, n_s).isIdentity(0.0));
    EXPECT_TRUE(qp.C.block(4 * nN, sv, n_s, 1).isZero(0.0));
    EXPECT_TRUE(qp.C.block(4 * nN + n_s, nu, 7, n_s).isZero(0.0));
    EXPECT_TRUE(qp.l.segment(4 * nN, n_s).isZero(0.0));
    EXPECT_TRUE((qp.u.segment(4 * nN, n_s).array() == kInf).all());
    EXPECT_TRUE((qp.g.segment(nu, n_s).array() == p.rho_tau).all());
    EXPECT_TRUE(qp.H.middleRows(nu, n_s).isZero(0.0));
    EXPECT_TRUE(qp.H.middleCols(nu, n_s).isZero(0.0));
    EXPECT_TRUE(qp.A.middleCols(nu, n_s).isZero(0.0));
  }
  ExpectGolden("jerk_block_7r_catch", probe, kGolden_jerk_block_7r_catch_tight, {});
}

// ── 1. Grid ──────────────────────────────────────────────────────────────────

// Response of the scalar triple integrator at instant t to unit jerk on
// [t0, t1] — the integral form on ARBITRARY instants.
double UnitJerkResponseAt(int m, double t, double t0, double t1) {
  if (t0 >= t) {
    return 0.0;
  }
  const double a = t - t0;
  const double b = t - std::min(t1, t);
  switch (m) {
    case 0:
      return (a * a * a - b * b * b) / 6.0;
    case 1:
      return (a * a - b * b) / 2.0;
    default:
      return std::min(t1, t) - t0;
  }
}

TEST(MpcSegmentCoreApproach, StageGainsMatchTheIntegralOracleOnAMixedGrid) {
  const ArmModel arm = Synthetic6R();
  for (const Grid& g : {kSmallGrid, Grid{5, 0.04, 6, 0.025, 2, {2, 2, 2}}}) {
    const MpcSegmentCoreParams p = GridParams(g);
    MpcSegmentCore mpc;
    ASSERT_EQ(mpc.Init(*arm.model, arm.frame, p, LimitsFromModel(*arm.model)),
              MpcSegmentCoreReason::kNone);
    const std::vector<double> t = NodeTimes(g);
    const int N = g.n_pre + g.n_stop;
    ASSERT_EQ(mpc.NumNodes(), N);
    ASSERT_EQ(mpc.CatchNode(), g.n_pre);
    for (int k = 0; k <= N; ++k) {
      EXPECT_NEAR(mpc.NodeTime(k), t[static_cast<std::size_t>(k)], 1e-15);
    }
    for (int m = 0; m < 3; ++m) {
      for (int k = 0; k <= N; ++k) {
        int k0 = 0;
        for (int b = 0; b < p.n_blocks; ++b) {
          const int size = p.block_sizes[static_cast<std::size_t>(b)];
          double oracle = 0.0;
          for (int i = k0; i < k0 + size; ++i) {
            oracle += UnitJerkResponseAt(m, t[static_cast<std::size_t>(k)],
                                         t[static_cast<std::size_t>(i)],
                                         t[static_cast<std::size_t>(i + 1)]);
          }
          k0 += size;
          EXPECT_NEAR(mpc.StageGain(m, k, b), p.u_scale * oracle,
                      1e-12 * p.u_scale + 1e-9 * std::abs(p.u_scale * oracle))
              << "m=" << m << " k=" << k << " b=" << b;
        }
      }
    }
    EXPECT_EQ(mpc.TerminalRank(), 2 * arm.model->nv);
  }
}

// The jerk cost is a time integral: a block's weight is Σ Δ_k/Δ_s, so two
// 0.05 s nodes before the catch weigh four 0.025 s nodes after it.
TEST(MpcSegmentCoreApproach, JerkCostIsWeightedByTheIntervalLength) {
  const ArmModel arm = Synthetic6R();
  const int n = arm.model->nv;
  MpcSegmentCoreParams p = GridParams(Grid{4, 0.05, 6, 0.025, 2, {1, 2, 3}});  // blocks 2,2 | 1,2,3
  p.w_delta = 0.0;
  Eigen::VectorXd r(n);
  r << 1.0, 2.0, 0.5, 3.0, 1.5, 0.7;
  p.jerk_weight = r;
  MpcSegmentCore mpc;
  ASSERT_EQ(mpc.Init(*arm.model, arm.frame, p, LimitsFromModel(*arm.model)),
            MpcSegmentCoreReason::kNone);
  const Eigen::MatrixXd& h = mpc.MainQp().H;
  const double expected[5] = {2.0 * (0.05 / 0.025), 2.0 * (0.05 / 0.025), 1.0, 2.0, 3.0};
  for (int b = 0; b < 5; ++b) {
    for (int j = 0; j < n; ++j) {
      EXPECT_NEAR(h(b * n + j, b * n + j), r[j] * expected[b], 1e-12) << "b=" << b << " j=" << j;
    }
  }
}

TEST(MpcSegmentCoreApproach, InitValidatesTheGridAndTheCatchParameters) {
  const ArmModel arm = Synthetic6R();
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model);
  const auto init = [&](const MpcSegmentCoreParams& p) {
    MpcSegmentCore mpc;
    return mpc.Init(*arm.model, arm.frame, p, lim);
  };
  ASSERT_EQ(init(GridParams(kSmallGrid)), MpcSegmentCoreReason::kNone);

  // A block across the catch node (pre-catch nodes 0..3, a 2-node block on 3..4).
  MpcSegmentCoreParams across = GridParams(kSmallGrid);
  across.n_blocks = 5;
  across.block_sizes = {1, 2, 2, 2, 3};
  EXPECT_EQ(init(across), MpcSegmentCoreReason::kBlocksAcrossCatch);

  // Six blocks in all, but only two after the catch node: the terminal
  // equality would fix both. The Init rank self-check cannot see this.
  MpcSegmentCoreParams two_after = GridParams(Grid{4, 0.05, 6, 0.025, 1, {3, 3}});
  ASSERT_EQ(two_after.n_blocks, 6);
  EXPECT_EQ(init(two_after), MpcSegmentCoreReason::kBlocksTooFew);

  // Capacities: the stop segment keeps the payload's bound, the horizon has
  // the core's own, and the block array has kMaxSegmentNodes slots.
  MpcSegmentCoreParams long_stop = GridParams(kSmallGrid);
  long_stop.n_nodes = rtc::catching::kMaxSegmentNodes + 1;
  EXPECT_EQ(init(long_stop), MpcSegmentCoreReason::kParamsInvalid);
  const int max_pre = rtc::catching::kMaxMpcNodes - 6;
  EXPECT_EQ(init(GridParams(Grid{max_pre, 0.05, 6, 0.025, 2, {1, 2, 3}})),
            MpcSegmentCoreReason::kNone);
  EXPECT_EQ(init(GridParams(Grid{max_pre + 1, 0.05, 6, 0.025, 3, {1, 2, 3}})),
            MpcSegmentCoreReason::kParamsInvalid);
  MpcSegmentCoreParams many_blocks = GridParams(Grid{12, 0.05, 14, 0.025, 1, {1, 1, 2, 2, 4, 4}});
  ASSERT_EQ(init(many_blocks), MpcSegmentCoreReason::kNone);  // 18 blocks, 26 nodes
  many_blocks = GridParams(Grid{12, 0.05, 14, 0.025, 1, {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2}});
  many_blocks.n_blocks = rtc::catching::kMaxSegmentNodes + 1;  // 25 > the array
  EXPECT_EQ(init(many_blocks), MpcSegmentCoreReason::kParamsInvalid);

  MpcSegmentCoreParams p = GridParams(kSmallGrid);
  p.dt_pre = 0.0;
  EXPECT_EQ(init(p), MpcSegmentCoreReason::kParamsInvalid) << "dt_pre";
  p = GridParams(kSmallGrid);
  p.dt_pre = kNan;
  EXPECT_EQ(init(p), MpcSegmentCoreReason::kParamsInvalid) << "dt_pre NaN";
  // dt_pre enters the node times even when no pre-catch node uses it: a core
  // that accepted a non-finite one would report a good Init and fail every Solve.
  ASSERT_EQ(init(MpcSegmentCoreParams{}), MpcSegmentCoreReason::kNone);
  for (const double bad : {kNan, kInf, -0.05}) {
    p = MpcSegmentCoreParams{};
    p.dt_pre = bad;
    EXPECT_EQ(init(p), MpcSegmentCoreReason::kParamsInvalid)
        << "dt_pre " << bad << " with n_pre = 0";
  }
  p = MpcSegmentCoreParams{};
  p.catch_terms = true;  // no pre-catch node: the catch node would be x_0
  EXPECT_EQ(init(p), MpcSegmentCoreReason::kParamsInvalid) << "catch_terms without n_pre";
  for (double MpcSegmentCoreParams::*field :
       {&MpcSegmentCoreParams::w_axis, &MpcSegmentCoreParams::w_v_par,
        &MpcSegmentCoreParams::w_v_perp, &MpcSegmentCoreParams::rho_v,
        &MpcSegmentCoreParams::v_rel_allow}) {
    for (const double bad : {-1.0, kNan, kInf}) {
      p = GridParams(kSmallGrid);
      p.catch_terms = true;
      p.*field = bad;
      EXPECT_EQ(init(p), MpcSegmentCoreReason::kParamsInvalid) << bad;
    }
  }
  p = GridParams(kSmallGrid);
  p.catch_terms = true;
  p.rho_v = 1.0;  // slack on, no bound to be slack against
  p.v_rel_allow = 0.0;
  EXPECT_EQ(init(p), MpcSegmentCoreReason::kParamsInvalid) << "rho_v without v_rel_allow";
  for (const double bad : {0.0, -0.1, 3.2, kNan}) {
    p = GridParams(kSmallGrid);
    p.axis_theta_max = bad;
    EXPECT_EQ(init(p), MpcSegmentCoreReason::kParamsInvalid) << "axis_theta_max " << bad;
  }
}

// ── 2. The linearisation seam ────────────────────────────────────────────────

struct Seam {
  Eigen::MatrixXd j6;
  Mat3X j_v, j_w, l_a, h_v, dv;
  rtc::catching::CatchLinearization lin;
  MpcSegmentCoreReason why{MpcSegmentCoreReason::kNone};
};

Seam Linearize(const ArmModel& arm, pinocchio::Data& data, const Eigen::VectorXd& q,
               const Eigen::VectorXd& v, const Eigen::Vector3d& a_d, double theta_max = 3.0) {
  const Eigen::Index n = arm.model->nv;
  Seam s;
  s.j6.setZero(6, n);
  for (Mat3X* m : {&s.j_v, &s.j_w, &s.l_a, &s.h_v, &s.dv}) {
    m->setZero(3, n);
  }
  s.why = rtc::catching::LinearizeCatchAt(*arm.model, data, arm.frame, q, v, a_d, theta_max, true,
                                          true, s.j6, s.j_v, s.j_w, s.l_a, s.h_v, s.dv, s.lin);
  return s;
}

// Each Jacobian against a central difference of the NONLINEAR output. The
// fixture is built to break the symmetries a wrong Jacobian hides behind: a
// catch frame with a lever arm and a tilt, v ≠ 0 (H_v ≡ 0 otherwise), and a
// target axis off every world axis and off z.
TEST(CatchLinearization, JacobiansMatchCentralDifferences) {
  for (const ArmModel& arm : {Synthetic6R(), RealArm7()}) {
    const Eigen::Index n = arm.model->nv;
    pinocchio::Data data(*arm.model);
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> uni(-1.0, 1.0);
    for (int trial = 0; trial < 5; ++trial) {
      Eigen::VectorXd q = arm.q_nominal;
      Eigen::VectorXd v(n);
      for (Eigen::Index j = 0; j < n; ++j) {
        q[j] += 0.5 * uni(rng);
        v[j] = uni(rng);
      }
      const CatchPose at = CatchPoseAt(arm, data, q, v);
      const Eigen::Vector3d a_d =
          TiltedAxis(at.z, 0.3 + 0.1 * trial, Eigen::Vector3d(0.3, -0.5, 0.8));
      const Seam s = Linearize(arm, data, q, v, a_d);
      ASSERT_EQ(s.why, MpcSegmentCoreReason::kNone) << arm.name;
      EXPECT_LE((s.lin.p - at.p).norm(), 1e-12);
      EXPECT_LE((s.lin.z - at.z).norm(), 1e-12);
      EXPECT_NEAR(s.lin.e_a.norm(), 0.3 + 0.1 * trial, 1e-9);
      // J_v is also the velocity map.
      EXPECT_LE((s.j_v * v - at.v).norm(), 1e-10) << arm.name;
      ASSERT_GT(s.h_v.norm(), 1e-2) << "H_v vanished: the fixture does not exercise it";

      const double h = 1e-6;
      for (Eigen::Index j = 0; j < n; ++j) {
        Eigen::VectorXd qp = q;
        Eigen::VectorXd qm = q;
        qp[j] += h;
        qm[j] -= h;
        const CatchPose cp = CatchPoseAt(arm, data, qp, v);
        const CatchPose cm = CatchPoseAt(arm, data, qm, v);
        const Eigen::Vector3d dp = (cp.p - cm.p) / (2.0 * h);
        const Eigen::Vector3d de = (rtc::math::se3::AxisAlignError(cp.z, a_d).error -
                                    rtc::math::se3::AxisAlignError(cm.z, a_d).error) /
                                   (2.0 * h);
        const Eigen::Vector3d dv = (cp.v - cm.v) / (2.0 * h);
        const auto tol = [](const Eigen::Vector3d& x) { return 1e-6 * std::max(1.0, x.norm()); };
        EXPECT_LE((s.j_v.col(j) - dp).norm(), tol(dp)) << arm.name << " J_v col " << j;
        EXPECT_LE((s.l_a.col(j) - de).norm(), tol(de)) << arm.name << " L_a col " << j;
        EXPECT_LE((s.h_v.col(j) - dv).norm(), tol(dv))
            << arm.name << " H_v col " << j << ": " << s.h_v.col(j).transpose() << " vs "
            << dv.transpose();
      }
    }
  }
}

// rtc_math returns J_a = 0 inside the aligned deadband; the seam substitutes
// the limit so the axis term keeps its curvature when the reference is aligned.
TEST(CatchLinearization, AxisJacobianIsContinuousThroughAlignment) {
  const ArmModel arm = Synthetic6R();
  pinocchio::Data data(*arm.model);
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(arm.model->nv);
  const Eigen::Vector3d z = CatchPoseAt(arm, data, arm.q_nominal, v).z;
  const Eigen::Vector3d hint(0.3, -0.5, 0.8);

  const Seam aligned = Linearize(arm, data, arm.q_nominal, v, z);
  ASSERT_EQ(aligned.why, MpcSegmentCoreReason::kNone);
  EXPECT_LE(aligned.lin.e_a.norm(), 1e-12);
  // The limit: [z]×[z]× J_ω = −(I − z zᵀ) J_ω — rank 2, not zero.
  const Eigen::MatrixXd limit = (z * z.transpose() - Eigen::Matrix3d::Identity()) * aligned.j_w;
  EXPECT_LE((aligned.l_a - limit).norm(), 1e-12);
  EXPECT_EQ(Rank(aligned.l_a), 2);

  // 1e-7 is INSIDE the deadband (sinθ < 1e-6), the others outside.
  for (const double theta : {1e-2, 1e-4, 1e-7}) {
    const Seam s = Linearize(arm, data, arm.q_nominal, v, TiltedAxis(z, theta, hint));
    ASSERT_EQ(s.why, MpcSegmentCoreReason::kNone) << theta;
    EXPECT_LE((s.l_a - aligned.l_a).norm(), 2.0 * theta * aligned.j_w.norm() + 1e-12)
        << "theta " << theta;
  }

  EXPECT_EQ(Linearize(arm, data, arm.q_nominal, v, TiltedAxis(z, 1.0, hint), 0.5).why,
            MpcSegmentCoreReason::kCatchAxisOutOfRange);
  EXPECT_EQ(Linearize(arm, data, arm.q_nominal, v, TiltedAxis(z, 0.4, hint), 0.5).why,
            MpcSegmentCoreReason::kNone);
  EXPECT_EQ(Linearize(arm, data, arm.q_nominal, v, -z, 3.1).why,
            MpcSegmentCoreReason::kCatchAxisOutOfRange)
      << "antiparallel";
  EXPECT_EQ(Linearize(arm, data, arm.q_nominal, v, 2.0 * z).why,
            MpcSegmentCoreReason::kCatchAxisOutOfRange)
      << "a_d not unit";
  Seam bad = Linearize(arm, data, arm.q_nominal, v, z);
  bad.j_v.resize(3, 2);
  EXPECT_EQ(rtc::catching::LinearizeCatchAt(*arm.model, data, arm.frame, arm.q_nominal, v, z, 3.0,
                                            true, true, bad.j6, bad.j_v, bad.j_w, bad.l_a, bad.h_v,
                                            bad.dv, bad.lin),
            MpcSegmentCoreReason::kDimMismatch);
}

// ── 3. The assembled catch cost against the nonlinear cost ───────────────────
// What the Jacobian test cannot see: the residual's CONSTANT part (the offset
// of the free response from the reference, the sign of p̂_b and of γ v̂_b), the
// weight, and the condensing through the stage gains. The catch terms'
// contribution to the QP is isolated as the difference between two cores that
// differ only in catch_terms; it is a quadratic F_lin(z). The reference is
// placed so that the trajectory of a chosen z* passes THROUGH it at the catch
// node — there the linear model is exact and its gradient is the nonlinear
// cost's gradient, so along z* + h·z_0 the two costs differ by O(h²) only. A
// wrong constant, sign or weight leaves an O(h) error and the ratio test fails.
struct TermCase {
  const char* name;
  bool pos, axis, vel;
};

class CatchCostOrder : public ::testing::TestWithParam<TermCase> {};

TEST_P(CatchCostOrder, MatchesTheNonlinearCostToSecondOrder) {
  const TermCase tc = GetParam();
  const ArmModel arm = Synthetic6R();
  const int n = arm.model->nv;
  MpcSegmentCoreParams off = GridParams(kSmallGrid);
  off.rho_tau = 0.0;
  off.w_delta = 0.0;
  off.delta_tr = kInf;
  MpcSegmentCoreParams on = off;
  on.catch_terms = true;
  on.w_axis = tc.axis ? 40.0 : 0.0;
  on.w_v_par = tc.vel ? 3.0 : 0.0;
  on.w_v_perp = tc.vel ? 25.0 : 0.0;
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model);
  MpcSegmentCore with, without;
  ASSERT_EQ(with.Init(*arm.model, arm.frame, on, lim), MpcSegmentCoreReason::kNone);
  ASSERT_EQ(without.Init(*arm.model, arm.frame, off, lim), MpcSegmentCoreReason::kNone);
  const int kc = with.CatchNode();
  const int N = with.NumNodes();
  const int nb = with.NumBlocks();
  const int nu = n * nb;

  MpcSegmentCoreInput in = RestInput(arm.q_nominal);
  in.qd0 << 0.20, -0.10, 0.15, -0.20, 0.10, 0.05;
  in.qdd0 << 0.5, -0.3, 0.4, 0.2, -0.5, 0.3;
  const double t = with.NodeTime(kc);
  const Eigen::VectorXd q_f = in.q0 + t * in.qd0 + 0.5 * t * t * in.qdd0;
  const Eigen::VectorXd v_f = in.qd0 + t * in.qdd0;
  const auto state_at_catch = [&](const Eigen::VectorXd& z, Eigen::VectorXd& q,
                                  Eigen::VectorXd& v) {
    q = q_f;
    v = v_f;
    for (int b = 0; b < nb; ++b) {
      q += with.StageGain(0, kc, b) * z.segment(b * n, n);
      v += with.StageGain(1, kc, b) * z.segment(b * n, n);
    }
  };
  Eigen::VectorXd z_star(nu), z_dir(nu);
  for (int b = 0; b < nb; ++b) {
    for (int j = 0; j < n; ++j) {
      z_star[b * n + j] = 0.02 * std::sin(0.9 * b + 0.5 * j + 0.3);
      z_dir[b * n + j] = 0.02 * std::cos(1.7 * b + 0.8 * j + 0.1);
    }
  }
  Eigen::VectorXd q_star(n), v_star(n);
  state_at_catch(z_star, q_star, v_star);
  ASSERT_GT((q_star - q_f).norm(), 5e-3) << "the reference must sit OFF the free response";
  ASSERT_GT(v_star.norm(), 0.1) << "H_v needs a moving reference";

  // The reference only has to pass through (q*, v*) at the catch node and end
  // at rest; it is a linearisation point, not a trajectory.
  in.q_ref = q_star.replicate(1, N + 1);
  in.qd_ref.setZero(n, N + 1);
  in.qd_ref.col(kc) = v_star;
  in.qdd_ref.setZero(n, N + 1);
  in.reference_valid = true;

  pinocchio::Data data(*arm.model);
  const CatchPose star = CatchPoseAt(arm, data, q_star, v_star);
  in.p_b = star.p + Eigen::Vector3d(0.03, -0.02, 0.04);
  in.a_d = TiltedAxis(star.z, 0.25, Eigen::Vector3d(0.3, -0.5, 0.8));
  in.v_b = Eigen::Vector3d(0.8, -0.5, 0.6);
  in.gamma_ref = 0.7;
  in.w_p = tc.pos ? SkewWeight(900.0, 2500.0, 400.0) : Eigen::Matrix3d(Eigen::Matrix3d::Zero());

  MpcSegmentCoreResult r_on, r_off;
  with.ResizeResult(r_on);
  without.ResizeResult(r_off);
  // The QP itself is not the subject; both are assembled before it runs.
  (void)with.Solve(in, r_on);
  (void)without.Solve(in, r_off);
  const Eigen::MatrixXd h_c =
      with.MainQp().H.topLeftCorner(nu, nu) - without.MainQp().H.topLeftCorner(nu, nu);
  const Eigen::VectorXd g_c = with.MainQp().g.head(nu) - without.MainQp().g.head(nu);
  ASSERT_GT(h_c.norm(), 0.0) << "the catch terms added nothing";
  EXPECT_EQ((with.MainQp().H - with.MainQp().H.transpose()).cwiseAbs().maxCoeff(), 0.0)
      << "H must be exactly symmetric";

  const Eigen::Vector3d d_hat = in.v_b.normalized();
  const Eigen::Matrix3d w_v =
      on.w_v_par * d_hat * d_hat.transpose() +
      on.w_v_perp * (Eigen::Matrix3d::Identity() - d_hat * d_hat.transpose());
  const auto f_nl = [&](const Eigen::VectorXd& z) {
    Eigen::VectorXd q(n), v(n);
    state_at_catch(z, q, v);
    const CatchPose c = CatchPoseAt(arm, data, q, v);
    double f = 0.0;
    if (tc.pos) {
      const Eigen::Vector3d r = c.p - in.p_b;
      f += 0.5 * r.dot(in.w_p * r);
    }
    if (tc.axis) {
      f += 0.5 * on.w_axis * rtc::math::se3::AxisAlignError(c.z, in.a_d).error.squaredNorm();
    }
    if (tc.vel) {
      const Eigen::Vector3d r = c.v - in.gamma_ref * in.v_b;
      f += 0.5 * r.dot(w_v * r);
    }
    return f;
  };
  const auto f_lin = [&](const Eigen::VectorXd& z) { return 0.5 * z.dot(h_c * z) + g_c.dot(z); };
  double change = 0.0;
  const auto error_at = [&](double h) {
    const Eigen::VectorXd z = z_star + h * z_dir;
    change = f_nl(z) - f_nl(z_star);
    return std::abs((f_lin(z) - f_lin(z_star)) - change);
  };
  const double e1 = error_at(1.0);
  const double change1 = std::abs(change);
  const double e2 = error_at(0.5);
  ASSERT_GT(change1, 1e-6) << tc.name << ": the cost did not move — nothing is being compared";
  ASSERT_GT(e1, 1e-10) << tc.name << ": the error is below what can be measured";
  EXPECT_LT(e1, 0.2 * change1) << tc.name << ": first-order mismatch";
  const double ratio = e1 / e2;
  EXPECT_GT(ratio, 3.0) << tc.name << " e(h)=" << e1 << " e(h/2)=" << e2;
  EXPECT_LT(ratio, 5.5) << tc.name << " e(h)=" << e1 << " e(h/2)=" << e2;
}

INSTANTIATE_TEST_SUITE_P(Terms, CatchCostOrder,
                         ::testing::Values(TermCase{"position", true, false, false},
                                           TermCase{"axis", false, true, false},
                                           TermCase{"velocity", false, false, true},
                                           TermCase{"all", true, true, true}),
                         [](const ::testing::TestParamInfo<TermCase>& i) {
                           return std::string(i.param.name);
                         });

// The stop-path term w_⊥ on a grid with pre-catch nodes. The cost it models is
// the off-line distance over the STOP segment only (nodes k_c..N): the line
// through p_c is where the hand stops, not how it approaches. Same construction
// as CatchCostOrder — the term is the difference of two cores, and the
// reference is the trajectory of z* itself, so every node's linear model is
// exact there and the two costs differ by O(h²). A term that also covered the
// pre-catch nodes leaves an O(h) error. The grid has a LONG pre-catch part so
// those nodes carry a measurable share of the cost change, and the step is
// small so the O(h²) error sits far below that share.
TEST(MpcSegmentCoreApproach, StopPathTermCoversTheStopSegmentOnly) {
  const ArmModel arm = Synthetic6R();
  const int n = arm.model->nv;
  MpcSegmentCoreParams off = GridParams(Grid{6, 0.1, 4, 0.05, 1, {1, 1, 2}});
  off.rho_tau = 0.0;
  off.w_delta = 0.0;
  off.delta_tr = kInf;
  MpcSegmentCoreParams on = off;
  on.w_perp = 300.0;
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model);
  MpcSegmentCore with, without;
  ASSERT_EQ(with.Init(*arm.model, arm.frame, on, lim), MpcSegmentCoreReason::kNone);
  ASSERT_EQ(without.Init(*arm.model, arm.frame, off, lim), MpcSegmentCoreReason::kNone);
  const int kc = with.CatchNode();
  const int N = with.NumNodes();
  const int nb = with.NumBlocks();
  const int nu = n * nb;
  ASSERT_GT(kc, 1);

  MpcSegmentCoreInput in = RestInput(arm.q_nominal);
  in.qd0 << 0.20, -0.10, 0.15, -0.20, 0.10, 0.05;
  in.qdd0 << 0.5, -0.3, 0.4, 0.2, -0.5, 0.3;
  const auto node_q = [&](const Eigen::VectorXd& z, int k) {
    const double t = with.NodeTime(k);
    Eigen::VectorXd q = in.q0 + t * in.qd0 + 0.5 * t * t * in.qdd0;
    for (int b = 0; b < nb; ++b) {
      q += with.StageGain(0, k, b) * z.segment(b * n, n);
    }
    return q;
  };
  Eigen::VectorXd z_star(nu), z_dir(nu);
  for (int b = 0; b < nb; ++b) {
    for (int j = 0; j < n; ++j) {
      z_star[b * n + j] = 0.004 * std::sin(0.9 * b + 0.5 * j + 0.3);
      z_dir[b * n + j] = 4e-6 * std::cos(1.7 * b + 0.8 * j + 0.1);
    }
  }
  in.q_ref.resize(n, N + 1);
  for (int k = 0; k <= N; ++k) {
    in.q_ref.col(k) = node_q(z_star, k);
  }
  in.qd_ref.setZero(n, N + 1);
  in.qdd_ref.setZero(n, N + 1);
  in.reference_valid = true;

  pinocchio::Data data(*arm.model);
  const Eigen::VectorXd zero = Eigen::VectorXd::Zero(n);
  in.p_c = CatchPoseAt(arm, data, node_q(z_star, kc), zero).p + Eigen::Vector3d(0.03, -0.02, 0.04);
  in.d_hat = Eigen::Vector3d(0.3, -0.5, 0.8).normalized();
  const Eigen::Matrix3d p_perp = Eigen::Matrix3d::Identity() - in.d_hat * in.d_hat.transpose();

  MpcSegmentCoreResult r_on, r_off;
  with.ResizeResult(r_on);
  without.ResizeResult(r_off);
  // The QP itself is not the subject; both are assembled before it runs.
  (void)with.Solve(in, r_on);
  (void)without.Solve(in, r_off);
  const Eigen::MatrixXd h_c =
      with.MainQp().H.topLeftCorner(nu, nu) - without.MainQp().H.topLeftCorner(nu, nu);
  const Eigen::VectorXd g_c = with.MainQp().g.head(nu) - without.MainQp().g.head(nu);
  ASSERT_GT(h_c.norm(), 0.0) << "the stop-path term added nothing";

  // The off-line cost summed over nodes k_first..N.
  const auto f_nl = [&](const Eigen::VectorXd& z, int k_first) {
    double f = 0.0;
    for (int k = k_first; k <= N; ++k) {
      const Eigen::Vector3d r = p_perp * (CatchPoseAt(arm, data, node_q(z, k), zero).p - in.p_c);
      f += 0.5 * on.w_perp * r.squaredNorm();
    }
    return f;
  };
  const auto f_lin = [&](const Eigen::VectorXd& z) { return 0.5 * z.dot(h_c * z) + g_c.dot(z); };
  double change = 0.0;
  const auto error_at = [&](double h) {
    const Eigen::VectorXd z = z_star + h * z_dir;
    change = f_nl(z, kc) - f_nl(z_star, kc);
    return std::abs((f_lin(z) - f_lin(z_star)) - change);
  };
  const double e1 = error_at(1.0);
  const double change1 = std::abs(change);
  const double e2 = error_at(0.5);
  // The pre-catch nodes' share of the cost change: the scale of the O(h) error
  // a term over ALL nodes leaves. It must be measurable, and the error must
  // sit far below it.
  const Eigen::VectorXd z1 = z_star + z_dir;
  const double pre_change =
      std::abs((f_nl(z1, 1) - f_nl(z_star, 1)) - (f_nl(z1, kc) - f_nl(z_star, kc)));
  ASSERT_GT(change1, 1e-6) << "the cost did not move — nothing is being compared";
  ASSERT_GT(e1, 1e-10) << "the error is below what can be measured";
  ASSERT_GT(pre_change, 1e-2 * change1) << "the pre-catch nodes barely move the cost";
  EXPECT_LT(e1, 0.1 * pre_change) << "the term reaches the pre-catch nodes (or is wrong at first "
                                     "order): e(h)="
                                  << e1 << " change=" << change1;
  const double ratio = e1 / e2;
  EXPECT_GT(ratio, 3.0) << "e(h)=" << e1 << " e(h/2)=" << e2;
  EXPECT_LT(ratio, 5.5) << "e(h)=" << e1 << " e(h/2)=" << e2;
}

// ── 4. Structured assembly == dense assembly, catch terms included ───────────

// A reach on the 7-dof arm with every term on. Shared by the oracle, the
// allocation and the fail-closed tests.
struct ReachFixture {
  ArmModel arm;
  MpcSegmentCoreParams params;
  MpcSegmentCoreLimits limits;
  Eigen::VectorXd q_target;
  MpcSegmentCoreInput input;  // catch inputs set; the reference is added per core
};

ReachFixture MakeReach7() {
  ReachFixture f{RealArm7(), GridParams(kSmallGrid), {}, {}, {}};
  f.params.catch_terms = true;
  f.params.w_axis = 50.0;
  f.params.w_v_par = 2.0;
  f.params.w_v_perp = 20.0;
  f.params.rho_v = 2.0;
  f.params.v_rel_allow = 0.3;
  f.limits = LimitsFromModel(*f.arm.model, 0.2);
  f.q_target = f.arm.q_nominal;
  Eigen::VectorXd d(7);
  d << 0.10, -0.08, 0.06, 0.09, -0.07, 0.10, 0.05;
  f.q_target += d;
  pinocchio::Data data(*f.arm.model);
  const CatchPose target =
      CatchPoseAt(f.arm, data, f.q_target, Eigen::VectorXd::Zero(f.arm.model->nv));
  f.input = RestInput(f.arm.q_nominal);
  f.input.p_b = target.p + Eigen::Vector3d(0.015, -0.010, 0.020);
  f.input.a_d = TiltedAxis(target.z, 0.10, Eigen::Vector3d(0.3, -0.5, 0.8));
  f.input.v_b = Eigen::Vector3d(0.9, -0.4, -0.6);
  f.input.gamma_ref = 0.6;
  f.input.w_p = SkewWeight(2000.0, 5000.0, 1000.0);
  f.input.w_delta_scale = 0.0;
  f.input.cold_start = true;
  return f;
}

bool MatricesClose(const Eigen::MatrixXd& x, const Eigen::MatrixXd& y) {
  if (x.rows() != y.rows() || x.cols() != y.cols()) {
    return false;
  }
  double scale = 1.0;
  double diff = 0.0;
  for (Eigen::Index i = 0; i < x.size(); ++i) {
    const double xi = x.data()[i];
    const double yi = y.data()[i];
    if (!std::isfinite(xi) || !std::isfinite(yi)) {
      if (xi != yi) {
        return false;
      }
      continue;
    }
    scale = std::max(scale, std::abs(xi));
    diff = std::max(diff, std::abs(xi - yi));
  }
  return diff <= 1e-9 * scale;
}

TEST(MpcSegmentCoreApproach, StructuredCatchAssemblyMatchesDense) {
  ReachFixture f = MakeReach7();
  f.params.w_perp = 10.0;  // the stop-path term stays compatible
  MpcSegmentCoreParams pd = f.params;
  pd.reference_assembly = true;
  MpcSegmentCore fast, dense;
  ASSERT_EQ(fast.Init(*f.arm.model, f.arm.frame, f.params, f.limits), MpcSegmentCoreReason::kNone);
  ASSERT_EQ(dense.Init(*f.arm.model, f.arm.frame, pd, f.limits), MpcSegmentCoreReason::kNone);
  // One slack variable and seven rows more than the stop-segment layout (one
  // torque slack per node).
  const int n = f.arm.model->nv;
  ASSERT_EQ(fast.MainQp().H.rows(), n * fast.NumBlocks() + fast.NumNodes() + 1);
  ASSERT_EQ(fast.MainQp().C.rows(), 4 * n * fast.NumNodes() + fast.NumNodes() + 7);
  MpcSegmentCoreResult rf, rd;
  fast.ResizeResult(rf);
  dense.ResizeResult(rd);
  MpcSegmentCoreInput in = f.input;
  in.p_c = in.p_b;
  in.d_hat = Eigen::Vector3d(1.0, 2.0, -0.5).normalized();
  ReachReference(fast, f.arm.q_nominal, f.q_target, in);
  for (int cycle = 0; cycle < 2; ++cycle) {
    if (cycle == 1) {
      UseAsReference(rf, in);
      in.w_delta_scale = 0.6;  // the scaled-w_Δ Hessian on both paths
      in.cold_start = false;
    }
    ASSERT_TRUE(fast.Solve(in, rf)) << MpcSegmentCoreReasonName(rf.reason);
    ASSERT_TRUE(dense.Solve(in, rd)) << MpcSegmentCoreReasonName(rd.reason);
    const rtc::tsid::QPData& a = fast.MainQp();
    const rtc::tsid::QPData& b = dense.MainQp();
    EXPECT_TRUE(MatricesClose(a.H, b.H)) << "H cycle " << cycle;
    EXPECT_TRUE(MatricesClose(a.g, b.g)) << "g cycle " << cycle;
    EXPECT_TRUE(MatricesClose(a.A, b.A)) << "A cycle " << cycle;
    EXPECT_TRUE(MatricesClose(a.b, b.b)) << "b cycle " << cycle;
    EXPECT_TRUE(MatricesClose(a.C, b.C)) << "C cycle " << cycle;
    EXPECT_TRUE(MatricesClose(a.l, b.l)) << "l cycle " << cycle;
    EXPECT_TRUE(MatricesClose(a.u, b.u)) << "u cycle " << cycle;
    EXPECT_EQ((a.H - a.H.transpose()).cwiseAbs().maxCoeff(), 0.0) << "H symmetric, cycle " << cycle;
    EXPECT_LE((rf.u - rd.u).cwiseAbs().maxCoeff(), 1e-6 * (1.0 + rd.u.cwiseAbs().maxCoeff()));
  }
}

// ── 5. Behaviour ─────────────────────────────────────────────────────────────

// Nothing to do ⇒ do nothing. A sanity check only — every
// residual is zero, so this cannot see a sign or a transpose (sections 2–4 do).
// It does run a_d == z exactly, i.e. the aligned-deadband branch, in a full solve.
TEST(MpcSegmentCoreApproach, ZeroSolutionWhenAlreadyAtTheCatch) {
  const ArmModel arm = Synthetic6R();
  const int n = arm.model->nv;
  MpcSegmentCoreParams p = GridParams(kSmallGrid);
  p.catch_terms = true;
  p.w_axis = 10.0;
  p.w_v_par = 5.0;
  p.w_v_perp = 5.0;
  p.rho_v = 1.0;
  p.v_rel_allow = 0.2;
  MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model);
  pinocchio::Data data(*arm.model);
  const Eigen::VectorXd zero = Eigen::VectorXd::Zero(n);
  const Eigen::VectorXd g = pinocchio::rnea(*arm.model, data, arm.q_nominal, zero, zero);
  lim.tau_max = lim.tau_max.cwiseMax(3.0 * g.cwiseAbs() / p.eta_tau);
  MpcSegmentCore mpc;
  ASSERT_EQ(mpc.Init(*arm.model, arm.frame, p, lim), MpcSegmentCoreReason::kNone);
  MpcSegmentCoreResult res;
  mpc.ResizeResult(res);
  MpcSegmentCoreInput in = RestInput(arm.q_nominal);
  in.q_ref = arm.q_nominal.replicate(1, mpc.NumNodes() + 1);
  in.qd_ref.setZero(n, mpc.NumNodes() + 1);
  in.qdd_ref.setZero(n, mpc.NumNodes() + 1);
  in.reference_valid = true;
  const CatchPose here = CatchPoseAt(arm, data, arm.q_nominal, zero);
  in.p_b = here.p;
  in.a_d = here.z;
  in.v_b.setZero();
  in.w_p = SkewWeight(1000.0, 3000.0, 500.0);
  ASSERT_TRUE(mpc.Solve(in, res)) << MpcSegmentCoreReasonName(res.reason);
  const double z_tol = 10.0 * p.solver.eps_abs;
  EXPECT_LE(res.u.cwiseAbs().maxCoeff(), z_tol * p.u_scale);
  EXPECT_TRUE(res.catch_evaluated);
  EXPECT_LE(res.catch_pos_err.norm(), 1e-6);
  EXPECT_LE(res.catch_axis_err, 1e-6);
  EXPECT_LE(res.catch_v_rel.norm(), 1e-6);
  EXPECT_EQ(res.catch_gamma, 0.0) << "a ball at rest has no direction: γ is reported as 0";
  EXPECT_LE(std::abs(res.slack_v), z_tol);
}

// A reach on the synthetic arm: the reference is aimed at a posture whose hand
// is a few cm and a few degrees off the catch pose, so the catch terms have
// work to do within the trust region.
struct Reach6 {
  ArmModel arm;
  MpcSegmentCoreParams params;
  MpcSegmentCoreLimits limits;
  Eigen::VectorXd q_target;
  Eigen::VectorXd q_seed;
  CatchPose target;
};

Reach6 MakeReach6() {
  Reach6 f{Synthetic6R(), GridParams(Grid{6, 0.05, 6, 0.025, 1, {1, 2, 3}}), {}, {}, {}, {}};
  f.params.catch_terms = true;
  f.params.w_axis = 200.0;
  f.limits = LimitsFromModel(*f.arm.model);
  f.limits.tau_max *= 10.0;  // torque rows present, not binding
  Eigen::VectorXd d(6), off(6);
  d << 0.25, -0.20, 0.30, 0.20, -0.25, 0.20;
  off << 0.06, -0.05, 0.07, -0.06, 0.08, -0.07;
  f.q_target = f.arm.q_nominal + d;
  f.q_seed = f.q_target + off;
  pinocchio::Data data(*f.arm.model);
  f.target = CatchPoseAt(f.arm, data, f.q_target, Eigen::VectorXd::Zero(6));
  return f;
}

// ½ Σ_k (Δ_k/Δ_s) Σ_j (u_kj/u_scale)² + the catch terms on the NONLINEAR pose.
double NonlinearObjective(const Reach6& f, const MpcSegmentCore& mpc, const MpcSegmentCoreInput& in,
                          const MpcSegmentCoreResult& r, pinocchio::Data& data) {
  const int kc = mpc.CatchNode();
  double j = 0.0;
  for (int k = 0; k < mpc.NumNodes(); ++k) {
    const double w = (mpc.NodeTime(k + 1) - mpc.NodeTime(k)) / f.params.dt;
    j += 0.5 * w * (r.u.col(k) / f.params.u_scale).squaredNorm();
  }
  const CatchPose c = CatchPoseAt(f.arm, data, r.q.col(kc), r.qd.col(kc));
  const Eigen::Vector3d rp = c.p - in.p_b;
  j += 0.5 * rp.dot(in.w_p * rp);
  j += 0.5 * f.params.w_axis * rtc::math::se3::AxisAlignError(c.z, in.a_d).error.squaredNorm();
  return j;
}

// Real-time iteration: one QP per cycle, the next reference is this solution.
// A fixed "< 1 mm after K cycles" would measure the weight ratio, not the
// iteration; what is asserted is that K cycles reach the CONVERGED solution
// (50 cycles) and that the nonlinear objective goes down on the way.
TEST(MpcSegmentCoreApproach, RtiConvergesOnAReach) {
  const Reach6 f = MakeReach6();
  MpcSegmentCore mpc;
  ASSERT_EQ(mpc.Init(*f.arm.model, f.arm.frame, f.params, f.limits), MpcSegmentCoreReason::kNone);
  MpcSegmentCoreResult res;
  mpc.ResizeResult(res);
  MpcSegmentCoreInput in;
  ReachReference(mpc, f.arm.q_nominal, f.q_seed, in);
  in.p_b = f.target.p;
  in.a_d = f.target.z;
  in.w_p = SkewWeight(2e4, 1e4, 3e4);
  in.w_delta_scale = 0.0;  // the pull toward a moving reference is not part of the objective
  in.cold_start = true;

  pinocchio::Data data(*f.arm.model);
  const int kc = mpc.CatchNode();
  const CatchPose seed = CatchPoseAt(f.arm, data, f.q_seed, Eigen::VectorXd::Zero(6));
  const double seed_pos = (seed.p - in.p_b).norm();
  const double seed_axis = rtc::math::se3::AxisAlignError(seed.z, in.a_d).error.norm();
  ASSERT_GT(seed_pos, 0.02) << "the reference already hits the target";
  ASSERT_GT(seed_axis, 0.05);

  double j_first = 0.0, j_eight = 0.0;
  MpcSegmentCoreResult eighth;
  for (int cycle = 1; cycle <= 50; ++cycle) {
    ASSERT_TRUE(mpc.Solve(in, res))
        << "cycle " << cycle << ": " << MpcSegmentCoreReasonName(res.reason);
    if (cycle == 1) {
      j_first = NonlinearObjective(f, mpc, in, res, data);
    }
    if (cycle == 8) {
      j_eight = NonlinearObjective(f, mpc, in, res, data);
      eighth = res;
    }
    UseAsReference(res, in);
    in.cold_start = false;
  }
  const double j_final = NonlinearObjective(f, mpc, in, res, data);
  RecordProperty("seed_pos_err_um", static_cast<int>(std::lround(1e6 * seed_pos)));
  RecordProperty("final_pos_err_um", static_cast<int>(std::lround(1e6 * res.catch_pos_err.norm())));
  RecordProperty("final_axis_err_urad", static_cast<int>(std::lround(1e6 * res.catch_axis_err)));
  std::printf(
      "[reach] seed %.1f mm / %.1f mrad -> converged %.3f mm / %.3f mrad; J %.4g -> %.4g "
      "-> %.4g\n",
      1e3 * seed_pos, 1e3 * seed_axis, 1e3 * res.catch_pos_err.norm(), 1e3 * res.catch_axis_err,
      j_first, j_eight, j_final);

  // Eight cycles are at the converged solution — in the objective and at the
  // catch node. (Not in every joint angle: the roll about the approach axis is
  // free and w_Δ is off here, so the iterates still drift along directions the
  // objective does not see.)
  EXPECT_NEAR(j_eight, j_final, 1e-3 * j_final);
  EXPECT_LE((eighth.catch_pos_err - res.catch_pos_err).norm(), 1e-4);
  EXPECT_NEAR(eighth.catch_axis_err, res.catch_axis_err, 1e-3);
  // …which is far closer to the catch pose than the reference was. How close
  // is the weights' trade against jerk, not a property of the iteration.
  EXPECT_LT(res.catch_pos_err.norm(), 0.1 * seed_pos);
  EXPECT_LT(res.catch_axis_err, 0.5 * seed_axis);
  // The objective goes down (the tolerance is the solver's, not a slope).
  EXPECT_LE(j_eight, j_first * (1.0 + 1e-6));
  EXPECT_LE(j_final, j_eight * (1.0 + 1e-6));
  // The reported catch residuals are the FK ones.
  const CatchPose at = CatchPoseAt(f.arm, data, res.q.col(kc), res.qd.col(kc));
  EXPECT_LE((res.catch_pos_err - (at.p - in.p_b)).norm(), 1e-12);
  EXPECT_NEAR(res.catch_axis_err, rtc::math::se3::AxisAlignError(at.z, in.a_d).error.norm(), 1e-9);
  // Limits at every node, rest at the end.
  for (int k = 1; k <= mpc.NumNodes(); ++k) {
    for (int j = 0; j < 6; ++j) {
      EXPECT_GE(res.q(j, k), f.limits.q_min[j] + f.params.m_q - 1e-6);
      EXPECT_LE(res.q(j, k), f.limits.q_max[j] - f.params.m_q + 1e-6);
      EXPECT_LE(std::abs(res.qd(j, k)), f.params.eta_v * f.limits.qd_max[j] + 1e-6);
    }
  }
  EXPECT_LE(res.qd.col(mpc.NumNodes()).cwiseAbs().maxCoeff(), 1e-5);
  EXPECT_LE(res.qdd.col(mpc.NumNodes()).cwiseAbs().maxCoeff(), 1e-5);
  EXPECT_LE(res.slack_max, 1e-5);
}

// The velocity target is γ_ref·v̂_b: the solution's γ follows it.
TEST(MpcSegmentCoreApproach, SolutionGammaFollowsGammaRef) {
  Reach6 f = MakeReach6();
  f.params.w_v_par = 2000.0;
  f.params.w_v_perp = 2000.0;
  pinocchio::Data data(*f.arm.model);
  double gamma[2] = {0.0, 0.0};
  int i = 0;
  for (const double gamma_ref : {1.0, 0.5}) {
    MpcSegmentCore mpc;
    ASSERT_EQ(mpc.Init(*f.arm.model, f.arm.frame, f.params, f.limits), MpcSegmentCoreReason::kNone);
    MpcSegmentCoreResult res;
    mpc.ResizeResult(res);
    MpcSegmentCoreInput in;
    ReachReference(mpc, f.arm.q_nominal, f.q_target, in);
    in.p_b = f.target.p;
    in.a_d = f.target.z;
    in.v_b = 0.5 * Eigen::Vector3d(0.6, 0.3, -0.74).normalized();
    in.gamma_ref = gamma_ref;
    in.w_p = 1e4 * Eigen::Matrix3d::Identity();
    in.w_delta_scale = 0.0;
    in.cold_start = true;
    for (int cycle = 0; cycle < 15; ++cycle) {
      ASSERT_TRUE(mpc.Solve(in, res)) << MpcSegmentCoreReasonName(res.reason);
      UseAsReference(res, in);
      in.cold_start = false;
    }
    const int kc = mpc.CatchNode();
    const CatchPose at = CatchPoseAt(f.arm, data, res.q.col(kc), res.qd.col(kc));
    // The reported γ and relative velocity are the FK ones.
    EXPECT_NEAR(res.catch_gamma, in.v_b.dot(at.v) / in.v_b.squaredNorm(), 1e-9);
    EXPECT_LE((res.catch_v_rel - (in.v_b - at.v)).norm(), 1e-9);
    EXPECT_NEAR(res.catch_gamma, gamma_ref, 0.1) << "gamma_ref " << gamma_ref;
    gamma[i++] = res.catch_gamma;
    std::printf("[gamma] ref %.2f -> %.3f, pos err %.2f mm\n", gamma_ref, res.catch_gamma,
                1e3 * res.catch_pos_err.norm());
  }
  EXPECT_GT(gamma[0] - gamma[1], 0.3) << "γ did not follow γ_ref";
}

// s_v is the worst axis' excess over v_rel_allow, as a fraction of it, and zero
// when the hand can match the ball.
TEST(MpcSegmentCoreApproach, VelocitySlackIsTheExcessOverTheAllowance) {
  Reach6 f = MakeReach6();
  f.params.w_v_par = 50.0;
  f.params.w_v_perp = 50.0;
  f.params.rho_v = 5.0;
  f.params.v_rel_allow = 0.2;
  const Eigen::Vector3d dir = Eigen::Vector3d(0.6, 0.3, -0.74).normalized();
  for (const double speed : {0.1, 6.0}) {
    MpcSegmentCore mpc;
    ASSERT_EQ(mpc.Init(*f.arm.model, f.arm.frame, f.params, f.limits), MpcSegmentCoreReason::kNone);
    MpcSegmentCoreResult res;
    mpc.ResizeResult(res);
    MpcSegmentCoreInput in;
    ReachReference(mpc, f.arm.q_nominal, f.q_target, in);
    in.p_b = f.target.p;
    in.a_d = f.target.z;
    in.v_b = speed * dir;
    in.w_p = 1e4 * Eigen::Matrix3d::Identity();
    in.w_delta_scale = 0.0;
    in.cold_start = true;
    for (int cycle = 0; cycle < 25; ++cycle) {
      ASSERT_TRUE(mpc.Solve(in, res))
          << "speed " << speed << ": " << MpcSegmentCoreReasonName(res.reason);
      UseAsReference(res, in);
      in.cold_start = false;
    }
    // At convergence the reference IS the solution, so the linear model the
    // slack rows use and the FK value reported agree.
    const double excess =
        std::max(0.0, res.catch_v_rel.cwiseAbs().maxCoeff() / f.params.v_rel_allow - 1.0);
    std::printf("[slack_v] ball %.1f m/s: s_v %.4f, excess %.4f, |v_rel|inf %.3f m/s\n", speed,
                res.slack_v, excess, res.catch_v_rel.cwiseAbs().maxCoeff());
    if (speed < 1.0) {
      EXPECT_LE(res.slack_v, 1e-4) << "a matchable ball needs no slack";
      EXPECT_LE(excess, 1e-4);
    } else {
      ASSERT_GT(excess, 1.0) << "the fixture's ball is not out of reach";
      EXPECT_NEAR(res.slack_v, excess, 1e-2 * excess);
    }
  }
}

// w_delta_scale multiplies w_Δ; cold_start discards the warm start.
TEST(MpcSegmentCoreApproach, DeltaScaleAndColdStart) {
  const ReachFixture f = MakeReach7();
  MpcSegmentCoreParams no_delta = f.params;
  no_delta.w_delta = 0.0;
  MpcSegmentCore scaled, plain, full;
  ASSERT_EQ(scaled.Init(*f.arm.model, f.arm.frame, f.params, f.limits),
            MpcSegmentCoreReason::kNone);
  ASSERT_EQ(plain.Init(*f.arm.model, f.arm.frame, no_delta, f.limits), MpcSegmentCoreReason::kNone);
  ASSERT_EQ(full.Init(*f.arm.model, f.arm.frame, f.params, f.limits), MpcSegmentCoreReason::kNone);
  MpcSegmentCoreResult rs, rp, rf;
  scaled.ResizeResult(rs);
  plain.ResizeResult(rp);
  full.ResizeResult(rf);
  MpcSegmentCoreInput in = f.input;
  // Aimed OFF the target, so the pull toward the reference and the catch terms disagree.
  Eigen::VectorXd aim = f.q_target;
  aim[1] += 0.06;
  aim[3] -= 0.06;
  ReachReference(scaled, f.arm.q_nominal, aim, in);

  // Scale 0 is the w_Δ = 0 problem …
  in.w_delta_scale = 0.0;
  ASSERT_TRUE(scaled.Solve(in, rs)) << MpcSegmentCoreReasonName(rs.reason);
  ASSERT_TRUE(plain.Solve(in, rp)) << MpcSegmentCoreReasonName(rp.reason);
  EXPECT_TRUE(MatricesClose(scaled.MainQp().H, plain.MainQp().H));
  EXPECT_TRUE(MatricesClose(scaled.MainQp().g, plain.MainQp().g));
  EXPECT_LE((rs.q - rp.q).cwiseAbs().maxCoeff(), 1e-6);
  // … and scale 1 is a different one, that stays nearer the reference.
  in.w_delta_scale = 1.0;
  ASSERT_TRUE(full.Solve(in, rf)) << MpcSegmentCoreReasonName(rf.reason);
  ASSERT_GT((rf.q - rs.q).cwiseAbs().maxCoeff(), 1e-4) << "w_Δ did not change the answer";
  EXPECT_LT((rf.q - in.q_ref).norm(), (rs.q - in.q_ref).norm());
  // Back at scale 1 after a scaled solve, the Hessian is the scale-1 one again.
  in.w_delta_scale = 0.3;
  ASSERT_TRUE(scaled.Solve(in, rs));
  in.w_delta_scale = 1.0;
  ASSERT_TRUE(scaled.Solve(in, rs));
  EXPECT_TRUE(MatricesClose(scaled.MainQp().H, full.MainQp().H));

  // cold_start: after an unrelated problem, the solve is the one a fresh core gives.
  MpcSegmentCore fresh;
  ASSERT_EQ(fresh.Init(*f.arm.model, f.arm.frame, f.params, f.limits), MpcSegmentCoreReason::kNone);
  MpcSegmentCoreResult r_fresh, r_cold, r_warm;
  fresh.ResizeResult(r_fresh);
  full.ResizeResult(r_cold);
  full.ResizeResult(r_warm);
  MpcSegmentCoreInput other = f.input;
  Eigen::VectorXd elsewhere = f.arm.q_nominal;
  elsewhere[0] -= 0.25;
  elsewhere[5] += 0.3;
  ReachReference(full, f.arm.q_nominal, elsewhere, other);
  other.p_b += Eigen::Vector3d(-0.2, 0.15, 0.1);
  in.cold_start = true;
  ASSERT_TRUE(fresh.Solve(in, r_fresh));
  ASSERT_TRUE(full.Solve(other, r_warm));  // leaves the other problem's iterates
  ASSERT_TRUE(full.Solve(in, r_cold));
  EXPECT_EQ(r_cold.iterations, r_fresh.iterations);
  EXPECT_EQ((r_cold.q - r_fresh.q).cwiseAbs().maxCoeff(), 0.0) << "cold_start is not a fresh start";
  // The control: without it the solver starts from the other problem.
  ASSERT_TRUE(full.Solve(other, r_warm));
  in.cold_start = false;
  ASSERT_TRUE(full.Solve(in, r_warm));
  EXPECT_TRUE(r_warm.iterations != r_fresh.iterations ||
              (r_warm.q - r_fresh.q).cwiseAbs().maxCoeff() > 0.0)
      << "a warm start that is identical to a cold one: the fixture cannot tell them apart";
}

// ── 5b. The first solve's reference and the trust region (#710) ──────────────
// The reference a planner hands the FIRST solve of a plan is a rest-to-rest
// reach whose displacement is cut, joint by joint, to what a speed cap allows
// (its minimum-jerk peak 1.875·d/T under ref_speed_fraction·η_v·q̇_max), and
// the trust region is centred on that curve. The tests below pin what the grid
// alone bounds, and what one linearisation reaches when the cut curve stops
// short of a catch posture the velocity box can reach.

constexpr double kRefSpeedFraction = 0.9;  // the planner's cap on the reference's peak speed
constexpr double kPublishGate = 0.02;      // the catch position error a planner publishes under [m]
constexpr double kPublishSlack = 0.1;      // … and the torque slack, fraction of τ_max

// The approach problem at the values a controller profile ships (2026-10-11):
// the pre-catch spacing, the stop grid, the catch weights, the box margins.
MpcSegmentCoreParams FirstSolveParams(int n_pre, double delta_tr) {
  MpcSegmentCoreParams p = GridParams(Grid{n_pre, 0.1, 7, 0.05, 1, {1, 1, 2, 3}});
  p.catch_terms = true;
  p.w_axis = 100.0;
  p.w_v_par = 1.0;
  p.w_v_perp = 20.0;
  p.eta_v = 0.9;
  p.eta_tau = 0.7;
  p.m_q = 0.05;
  p.delta_tr = delta_tr;
  return p;
}

struct FirstSolveCase {
  ArmModel arm;
  MpcSegmentCoreLimits limits;
  Eigen::VectorXd q_target;  // the catch posture
  Eigen::VectorXd q_cut;     // … cut to the reference's speed cap
  CatchPose target;          // the catch frame at q_target
  double t_reach{0.0};       // max_j |q_target − q_0|_j / (η_v q̇_max,j) [s]
};

// A catch posture `shortfall` [rad] beyond the cut on the joint that moves
// most (the others in proportion), over a pre-catch span of `t_span` [s].
FirstSolveCase MakeFirstSolveCase(ArmModel arm, double eta_v, double t_span, double shortfall) {
  FirstSolveCase c{std::move(arm), {}, {}, {}, {}, 0.0};
  c.limits = LimitsFromModel(*c.arm.model);
  const Eigen::Index n = c.arm.model->nv;
  c.q_target = c.arm.q_nominal;
  c.q_cut = c.arm.q_nominal;
  for (Eigen::Index j = 0; j < n; ++j) {
    const double v_box = eta_v * c.limits.qd_max[j];
    const double allowed = kRefSpeedFraction * v_box * t_span / 1.875;
    const double share = 1.0 - 0.1 * static_cast<double>(j);  // joint 0 moves most
    const double d = (j % 2 == 0 ? 1.0 : -1.0) * share * (allowed + shortfall);
    c.q_target[j] += d;
    c.q_cut[j] += std::clamp(d, -allowed, allowed);
    c.t_reach = std::max(c.t_reach, std::abs(d) / v_box);
  }
  pinocchio::Data data(*c.arm.model);
  c.target = CatchPoseAt(c.arm, data, c.q_target, Eigen::VectorXd::Zero(n));
  return c;
}

struct FirstSolveRun {
  bool solved{false};
  MpcSegmentCoreReason reason{MpcSegmentCoreReason::kNotInitialized};
  double pos_err{0.0};       // ‖p_C(q_kc) − p̂_b‖ [m]
  double slack_max{0.0};     // torque slack, fraction of τ_max
  Eigen::VectorXd catch_dq;  // q_kc − q_0
};

// `solves` linearisations: the first on the reach reference to `q_goal`, each
// later one on the solution before it (w_Δ off throughout — the first solve of
// a plan has no previous solution to stay near).
FirstSolveRun RunFirstSolve(const FirstSolveCase& c, const MpcSegmentCoreParams& params,
                            const Eigen::VectorXd& q_goal, int solves) {
  FirstSolveRun run;
  MpcSegmentCore mpc;
  run.reason = mpc.Init(*c.arm.model, c.arm.frame, params, c.limits);
  if (run.reason != MpcSegmentCoreReason::kNone) {
    return run;
  }
  MpcSegmentCoreResult res;
  mpc.ResizeResult(res);
  MpcSegmentCoreInput in;
  ReachReference(mpc, c.arm.q_nominal, q_goal, in);
  in.p_b = c.target.p;
  in.a_d = c.target.z;
  in.v_b = -5.0 * c.target.z;  // a_d = −v̂_b/‖v̂_b‖
  in.gamma_ref = 0.6;
  in.w_p = 2500.0 * Eigen::Matrix3d::Identity();
  in.w_delta_scale = 0.0;
  in.cold_start = true;
  for (int s = 0; s < solves; ++s) {
    if (!mpc.Solve(in, res)) {
      run.reason = res.reason;
      return run;
    }
    UseAsReference(res, in);
    in.cold_start = false;
  }
  run.solved = true;
  run.reason = res.reason;
  run.pos_err = res.catch_pos_err.norm();
  run.slack_max = res.slack_max;
  run.catch_dq = res.q.col(mpc.CatchNode()) - c.arm.q_nominal;
  return run;
}

// One table cell: the catch position error [mm] — starred when the torque slack
// is over what a planner publishes with — or that the solve was refused.
std::string FirstSolveCell(const FirstSolveRun& r) {
  char buf[32];
  if (r.solved) {
    std::snprintf(buf, sizeof(buf), "%6.1f%c", 1e3 * r.pos_err,
                  r.slack_max > kPublishSlack ? '*' : ' ');
  } else {
    std::snprintf(buf, sizeof(buf), "%7s", "refused");
  }
  return buf;
}

// The pre-catch grid is one interval of constant jerk when the catch is one
// spacing away. From rest that is q(T) − q_0 = jT³/6 with q̇(T) = jT²/2 inside
// the velocity box, so the catch node moves at most η_v·q̇_max·T/3 — less than
// the cut reference's own reach (0.48·η_v·q̇_max·T), whatever the trust region.
TEST(MpcSegmentCoreFirstSolve, OnePreCatchIntervalBoundsTheCatchDisplacement) {
  constexpr double kSpan = 0.1;
  constexpr double kEtaV = 0.9;
  for (const bool seven : {false, true}) {
    const FirstSolveCase c = MakeFirstSolveCase(seven ? RealArm7() : RealArm6(), kEtaV, kSpan, 0.2);
    const Eigen::VectorXd bound = kEtaV * c.limits.qd_max * kSpan / 3.0;
    int solved = 0;
    for (const double delta_tr : {0.1, 0.5, kInf}) {
      for (const bool cut : {true, false}) {
        SCOPED_TRACE(c.arm.name + (cut ? " cut" : " uncut") + " reference, delta_tr " +
                     std::to_string(delta_tr));
        const FirstSolveRun run =
            RunFirstSolve(c, FirstSolveParams(1, delta_tr), cut ? c.q_cut : c.q_target, 1);
        std::printf(
            "[first-solve] %s n_pre 1 %-5s tr %-4.1f : error [mm] %s, catch node moved %.3f of "
            "the cut reference's reach\n",
            c.arm.name.c_str(), cut ? "cut" : "uncut", delta_tr, FirstSolveCell(run).c_str(),
            run.solved ? std::abs(run.catch_dq[0] / (c.q_cut[0] - c.arm.q_nominal[0])) : 0.0);
        if (!run.solved) {
          continue;
        }
        ++solved;
        for (Eigen::Index j = 0; j < bound.size(); ++j) {
          EXPECT_LE(std::abs(run.catch_dq[j]), bound[j] + 1e-6) << "joint " << j;
        }
        // The catch posture is out of this grid's reach: the miss is not small.
        EXPECT_GT(run.pos_err, kPublishGate);
      }
    }
    EXPECT_GE(solved, 3) << c.arm.name << ": the bound was checked on too few solves";
  }
}

// How far the first solve lands from a catch posture the velocity box reaches,
// against how much of the way the cut reference leaves out. Columns: the cut
// reference under the shipped trust region and under wider ones; the reach
// reference left uncut; the cut reference re-linearised on its own solution.
// The last column is that iteration run long — it says the posture is reached
// at all, which is what makes the other columns a statement about the first
// solve and not about the target.
//
// Asserted on the longer span, where every case is well inside the velocity
// box. The shorter span is printed for the record only: its cases sit close to
// the box, where the converged solution is itself the weights' trade.
TEST(MpcSegmentCoreFirstSolve, CatchErrorAgainstTheReferenceShortfall) {
  constexpr double kEtaV = 0.9;
  std::printf("[first-solve] catch position error [mm]; publish gate %.0f mm\n",
              1e3 * kPublishGate);
  std::printf("[first-solve] %-9s %5s %9s %6s | %7s %7s %7s | %7s %7s | %7s %7s %7s | %7s\n", "arm",
              "n_pre", "shortfall", "reach", "cut", "tr 0.3", "tr inf", "uncut", "tr 0.3", "2 lin",
              "3 lin", "2@0.3", "20 lin");
  for (const bool seven : {false, true}) {
    for (const int n_pre : {4, 6}) {
      for (const double shortfall : {0.0, 0.1, 0.2, 0.3}) {
        const double t_span = 0.1 * n_pre;
        const FirstSolveCase c =
            MakeFirstSolveCase(seven ? RealArm7() : RealArm6(), kEtaV, t_span, shortfall);
        SCOPED_TRACE(c.arm.name + " n_pre " + std::to_string(n_pre) + " shortfall " +
                     std::to_string(shortfall));
        const MpcSegmentCoreParams shipped = FirstSolveParams(n_pre, 0.1);
        const MpcSegmentCoreParams wide = FirstSolveParams(n_pre, 0.3);
        const MpcSegmentCoreParams open = FirstSolveParams(n_pre, kInf);
        const FirstSolveRun cut = RunFirstSolve(c, shipped, c.q_cut, 1);
        const FirstSolveRun cut_wide = RunFirstSolve(c, wide, c.q_cut, 1);
        const FirstSolveRun cut_open = RunFirstSolve(c, open, c.q_cut, 1);
        const FirstSolveRun uncut = RunFirstSolve(c, shipped, c.q_target, 1);
        const FirstSolveRun uncut_wide = RunFirstSolve(c, wide, c.q_target, 1);
        const FirstSolveRun two = RunFirstSolve(c, shipped, c.q_cut, 2);
        const FirstSolveRun three = RunFirstSolve(c, shipped, c.q_cut, 3);
        const FirstSolveRun two_wide = RunFirstSolve(c, wide, c.q_cut, 2);
        const FirstSolveRun converged = RunFirstSolve(c, shipped, c.q_cut, 20);
        std::printf("[first-solve] %-9s %5d %9.2f %6.2f | %s %s %s | %s %s | %s %s %s | %s\n",
                    c.arm.name.c_str(), n_pre, shortfall, c.t_reach / t_span,
                    FirstSolveCell(cut).c_str(), FirstSolveCell(cut_wide).c_str(),
                    FirstSolveCell(cut_open).c_str(), FirstSolveCell(uncut).c_str(),
                    FirstSolveCell(uncut_wide).c_str(), FirstSolveCell(two).c_str(),
                    FirstSolveCell(three).c_str(), FirstSolveCell(two_wide).c_str(),
                    FirstSolveCell(converged).c_str());
        if (n_pre != 6) {
          continue;
        }
        for (const FirstSolveRun* run : {&cut, &cut_wide, &cut_open, &uncut, &uncut_wide, &two,
                                         &three, &two_wide, &converged}) {
          ASSERT_TRUE(run->solved) << MpcSegmentCoreReasonName(run->reason);
        }
        // The posture is reached: the iteration ends inside the gate.
        EXPECT_LT(converged.pos_err, kPublishGate);
        if (shortfall == 0.0) {
          // Nothing was cut: both references are the same curve.
          EXPECT_EQ(cut.pos_err, uncut.pos_err);
          EXPECT_LT(cut.pos_err, 0.5 * kPublishGate);
          if (seven) {
            // The trust region is not only a cost: on the redundant arm the
            // unbounded step lands worse even with nothing to make up.
            EXPECT_GT(cut_open.pos_err, 2.0 * cut.pos_err);
          }
          continue;
        }
        // One linearisation on the uncut reach is inside the gate…
        EXPECT_LT(uncut.pos_err, 0.5 * kPublishGate);
        if (shortfall <= 0.1) {
          // …and so is the cut one while the cut is about a trust region wide.
          EXPECT_LT(cut.pos_err, 0.5 * kPublishGate);
          continue;
        }
        // Beyond that the cut reference misses, and a wider trust region around
        // the same curve does not make up for where it was linearised.
        EXPECT_GT(cut.pos_err, 2.0 * uncut.pos_err);
        EXPECT_GT(cut_wide.pos_err, 2.0 * uncut.pos_err);
        EXPECT_GT(cut_open.pos_err, 2.0 * uncut.pos_err);
        // A second linearisation halves the miss or better; a third is inside
        // the gate where the second is not yet.
        EXPECT_LT(two.pos_err, 0.5 * cut.pos_err);
        EXPECT_LT(three.pos_err, kPublishGate);
        if (shortfall >= 0.3) {
          EXPECT_GT(cut.pos_err, 2.0 * kPublishGate);
        } else {
          EXPECT_LT(two.pos_err, kPublishGate);
        }
      }
    }
  }
}

// ── 6. Allocation ────────────────────────────────────────────────────────────

struct AllocCounts {
  std::size_t op_new{0};
  std::size_t c_malloc{0};
};

AllocCounts GatedSolve(MpcSegmentCore& mpc, const MpcSegmentCoreInput& in,
                       MpcSegmentCoreResult& res, bool& ok) {
  AllocCounts c;
  {
    rtc::testing::ScopedAllocGate new_gate;
    rtc::testing::ScopedMallocGate malloc_gate;
    ok = mpc.Solve(in, res);
    c.op_new = new_gate.count();
    c.c_malloc = malloc_gate.count();
  }
  return c;
}

TEST(MpcSegmentCoreApproach, TheAllocationGatesAreArmed) {
  {
    rtc::testing::ScopedAllocGate gate;
    std::vector<int> v(16);
    v[3] = 1;
    EXPECT_GT(gate.count(), 0U);
  }
  // Inside a shared library: pinocchio's explicitly instantiated Data constructor.
  {
    const ArmModel arm = RealArm7();
    rtc::testing::ScopedMallocGate gate;
    pinocchio::Data data(*arm.model);
    EXPECT_GT(gate.count(), 0U);
  }
}

// The core's own path allocates nothing; ProxQP's allocations are
// recorded. The trust-region rejection runs the catch linearisation
// (pinocchio's kinematics derivatives, the frame Jacobian, rtc_math) and the
// WHOLE condensing — catch terms and the slack rows included — and stops only
// at the bounds, so its C-malloc count is the core's.
TEST(MpcSegmentCoreApproach, CatchPathAllocatesNothingOutsideTheQpSolver) {
  ReachFixture f = MakeReach7();
  f.params.w_perp = 10.0;
  MpcSegmentCore mpc;
  ASSERT_EQ(mpc.Init(*f.arm.model, f.arm.frame, f.params, f.limits), MpcSegmentCoreReason::kNone);
  MpcSegmentCoreResult res;
  mpc.ResizeResult(res);
  MpcSegmentCoreInput in = f.input;
  in.p_c = in.p_b;
  in.d_hat = Eigen::Vector3d(0.3, -0.4, 0.2).normalized();
  ReachReference(mpc, f.arm.q_nominal, f.q_target, in);
  ASSERT_TRUE(mpc.Solve(in, res)) << MpcSegmentCoreReasonName(res.reason);
  UseAsReference(res, in);
  in.cold_start = false;
  in.w_delta_scale = 0.5;
  ASSERT_TRUE(mpc.Solve(in, res)) << MpcSegmentCoreReasonName(res.reason);  // warm-up
  UseAsReference(res, in);
  MpcSegmentCoreInput outside =
      in;  // the reference leaves the box by more than δ, AFTER the catch node
  for (int k = mpc.CatchNode() + 1; k <= mpc.NumNodes(); ++k) {
    outside.q_ref(2, k) = f.limits.q_max[2] + 3.0 * f.params.delta_tr;
  }

  bool ok = false;
  const AllocCounts full = GatedSolve(mpc, in, res, ok);
  EXPECT_TRUE(ok) << MpcSegmentCoreReasonName(res.reason);
  EXPECT_EQ(full.op_new, 0U) << "operator new inside Solve";
  RecordProperty("warm_solve_qp_solver_mallocs", static_cast<int>(full.c_malloc));
  std::printf("[alloc] warm Solve with catch terms: %zu C mallocs (ProxQP, known limitation)\n",
              full.c_malloc);

  const AllocCounts core = GatedSolve(mpc, outside, res, ok);
  EXPECT_FALSE(ok);
  ASSERT_EQ(res.reason, MpcSegmentCoreReason::kTrustRegionConflict);
  EXPECT_GT(res.linearize_us, 0.0) << "the rejection must come after linearisation";
  EXPECT_GT(res.condense_us, 0.0) << "the rejection must come after condensing";
  EXPECT_EQ(core.op_new, 0U);
  EXPECT_EQ(core.c_malloc, 0U) << "C-level allocation in the catch linearisation / condensing";

  // The weight helper is on the planner's path too.
  Eigen::Matrix3d w;
  bool built = false;
  {
    rtc::testing::ScopedAllocGate new_gate;
    rtc::testing::ScopedMallocGate malloc_gate;
    built = rtc::catching::CatchPositionWeight(SkewWeight(1e-4, 4e-4, 9e-4), 1.0, 0.01, 1e4, w);
    EXPECT_EQ(new_gate.count() + malloc_gate.count(), 0U) << "CatchPositionWeight";
  }
  EXPECT_TRUE(built);
}

// ── 6b. The closing-window path term w_path (#716) ───────────────────────────

void MarkPathNodes(MpcSegmentCoreParams& p, std::initializer_list<int> nodes) {
  p.path_nodes.fill(false);
  for (const int k : nodes) {
    p.path_nodes[static_cast<std::size_t>(k)] = true;
  }
}

// Node k's line: through the reference's catch frame at k moved by `offset`,
// along `dir`; switched on.
void SetPathLine(const ArmModel& arm, pinocchio::Data& data, int k, const Eigen::Vector3d& offset,
                 const Eigen::Vector3d& dir, MpcSegmentCoreInput& in) {
  const Eigen::VectorXd q = in.q_ref.col(k);
  const Eigen::VectorXd zero = Eigen::VectorXd::Zero(arm.model->nv);
  in.path_on[static_cast<std::size_t>(k)] = true;
  in.path_p.col(k) = CatchPoseAt(arm, data, q, zero).p + offset;
  in.path_d.col(k) = dir.normalized();
}

double LineDistance(const Eigen::Vector3d& p, const Eigen::Vector3d& p_k,
                    const Eigen::Vector3d& d) {
  const Eigen::Vector3d r = p - p_k;
  return (r - r.dot(d) * d).norm();
}

bool SameBits(const Eigen::MatrixXd& x, const Eigen::MatrixXd& y) {
  return x.rows() == y.rows() && x.cols() == y.cols() &&
         (x.size() == 0 || std::memcmp(x.data(), y.data(),
                                       sizeof(double) * static_cast<std::size_t>(x.size())) == 0);
}

void ExpectSameQp(const rtc::tsid::QPData& a, const rtc::tsid::QPData& b, const char* what) {
  EXPECT_TRUE(SameBits(a.H, b.H)) << what << ": H";
  EXPECT_TRUE(SameBits(a.g, b.g)) << what << ": g";
  EXPECT_TRUE(SameBits(a.A, b.A)) << what << ": A";
  EXPECT_TRUE(SameBits(a.b, b.b)) << what << ": b";
  EXPECT_TRUE(SameBits(a.C, b.C)) << what << ": C";
  EXPECT_TRUE(SameBits(a.l, b.l)) << what << ": l";
  EXPECT_TRUE(SameBits(a.u, b.u)) << what << ": u";
}

TEST(MpcSegmentCorePath, InitValidatesTheNodesAndTheWeight) {
  const ArmModel arm = Synthetic6R();
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model);
  const auto init = [&](const MpcSegmentCoreParams& p) {
    MpcSegmentCore mpc;
    return mpc.Init(*arm.model, arm.frame, p, lim);
  };
  MpcSegmentCoreParams p = GridParams(kSmallGrid);  // n_pre = 4
  p.w_path = 40.0;
  MarkPathNodes(p, {1, 2, 3});
  EXPECT_EQ(init(p), MpcSegmentCoreReason::kNone);
  for (const int k : {1, 2, 3}) {
    MarkPathNodes(p, {k});
    EXPECT_EQ(init(p), MpcSegmentCoreReason::kNone) << "node " << k;
  }
  // Node 0 is x_0, k_c and later are w_perp's, and the array has one slot per
  // node up to kMaxMpcNodes.
  for (const int k : {0, kSmallGrid.n_pre, kSmallGrid.n_pre + 1, rtc::catching::kMaxMpcNodes}) {
    MarkPathNodes(p, {1, k});
    EXPECT_EQ(init(p), MpcSegmentCoreReason::kParamsInvalid) << "node " << k;
  }
  p.w_path = 0.0;  // the nodes are checked whatever the weight
  MarkPathNodes(p, {0});
  EXPECT_EQ(init(p), MpcSegmentCoreReason::kParamsInvalid) << "node 0, w_path = 0";
  MarkPathNodes(p, {1, 2, 3});
  EXPECT_EQ(init(p), MpcSegmentCoreReason::kNone) << "w_path = 0 with a mask";
  for (const double bad : {-1.0, kNan, kInf}) {
    p.w_path = bad;
    EXPECT_EQ(init(p), MpcSegmentCoreReason::kParamsInvalid) << "w_path " << bad;
  }
  MpcSegmentCoreParams none;  // n_pre = 0: no node can carry the term
  MarkPathNodes(none, {1});
  EXPECT_EQ(init(none), MpcSegmentCoreReason::kParamsInvalid) << "n_pre = 0";
}

TEST(MpcSegmentCorePath, OffMeansTheQpIsTheOneWithoutTheTerm) {
  ReachFixture f = MakeReach7();
  MpcSegmentCoreParams masked = f.params;
  MarkPathNodes(masked, {1, 2, 3});  // w_path = 0
  MpcSegmentCoreParams weighted = masked;
  weighted.w_path = 40.0;
  MpcSegmentCore plain, zero_weight, all_off;
  ASSERT_EQ(plain.Init(*f.arm.model, f.arm.frame, f.params, f.limits), MpcSegmentCoreReason::kNone);
  ASSERT_EQ(zero_weight.Init(*f.arm.model, f.arm.frame, masked, f.limits),
            MpcSegmentCoreReason::kNone);
  ASSERT_EQ(all_off.Init(*f.arm.model, f.arm.frame, weighted, f.limits),
            MpcSegmentCoreReason::kNone);
  MpcSegmentCoreResult r_plain, r_zero, r_off;
  plain.ResizeResult(r_plain);
  zero_weight.ResizeResult(r_zero);
  all_off.ResizeResult(r_off);

  MpcSegmentCoreInput in = f.input;
  ReachReference(plain, f.arm.q_nominal, f.q_target, in);
  // With w_path = 0 nothing of the path input is read: poison it.
  MpcSegmentCoreInput poisoned = in;
  poisoned.path_on.fill(true);
  poisoned.path_p.setConstant(kNan);
  poisoned.path_d.setZero();
  // Every marked node switched off: not read either, wherever the values lie.
  MpcSegmentCoreInput off = in;
  off.path_on.fill(false);
  off.path_p.setConstant(kNan);
  off.path_d.setConstant(kNan);

  ASSERT_TRUE(plain.Solve(in, r_plain)) << MpcSegmentCoreReasonName(r_plain.reason);
  ASSERT_TRUE(zero_weight.Solve(poisoned, r_zero)) << MpcSegmentCoreReasonName(r_zero.reason);
  ASSERT_TRUE(all_off.Solve(off, r_off)) << MpcSegmentCoreReasonName(r_off.reason);
  ExpectSameQp(plain.MainQp(), zero_weight.MainQp(), "w_path = 0, main");
  ExpectSameQp(plain.PresolveQp(), zero_weight.PresolveQp(), "w_path = 0, presolve");
  ExpectSameQp(plain.MainQp(), all_off.MainQp(), "all nodes off, main");
  ExpectSameQp(plain.PresolveQp(), all_off.PresolveQp(), "all nodes off, presolve");
  for (int k = 0; k <= rtc::catching::kMaxMpcNodes; ++k) {
    EXPECT_FALSE(zero_weight.PathActive(k)) << "node " << k;
    EXPECT_FALSE(all_off.PathActive(k)) << "node " << k;
  }
}

TEST(MpcSegmentCorePath, ChecksOnlyTheNodesItReads) {
  ReachFixture f = MakeReach7();
  f.params.w_path = 40.0;
  MarkPathNodes(f.params, {1, 2, 3});
  MpcSegmentCore mpc;
  ASSERT_EQ(mpc.Init(*f.arm.model, f.arm.frame, f.params, f.limits), MpcSegmentCoreReason::kNone);
  MpcSegmentCoreResult res;
  mpc.ResizeResult(res);
  MpcSegmentCoreInput in = f.input;
  ReachReference(mpc, f.arm.q_nominal, f.q_target, in);
  pinocchio::Data data(*f.arm.model);
  for (const int k : {1, 2, 3}) {
    SetPathLine(f.arm, data, k, Eigen::Vector3d(0.01, -0.02, 0.015),
                Eigen::Vector3d(0.3, -0.5, 0.8), in);
  }
  ASSERT_TRUE(mpc.Solve(in, res)) << MpcSegmentCoreReasonName(res.reason);

  MpcSegmentCoreInput off = in;  // NaN on a node the input switches off
  off.path_on[2] = false;
  off.path_p.col(2).setConstant(kNan);
  off.path_d.col(2).setConstant(kNan);
  EXPECT_TRUE(mpc.Solve(off, res)) << MpcSegmentCoreReasonName(res.reason);
  EXPECT_FALSE(mpc.PathActive(2));

  MpcSegmentCoreInput unmarked = in;  // switched on, but the core does not carry the node
  unmarked.path_on[4] = true;
  unmarked.path_p.col(4).setConstant(kNan);
  EXPECT_TRUE(mpc.Solve(unmarked, res)) << MpcSegmentCoreReasonName(res.reason);
  EXPECT_FALSE(mpc.PathActive(4));

  MpcSegmentCoreInput bad = in;  // the same on an active node
  bad.path_p(1, 2) = kNan;
  EXPECT_FALSE(mpc.Solve(bad, res));
  EXPECT_EQ(res.reason, MpcSegmentCoreReason::kNonFinite);
  bad = in;
  bad.path_d(0, 1) = kInf;
  EXPECT_FALSE(mpc.Solve(bad, res));
  EXPECT_EQ(res.reason, MpcSegmentCoreReason::kNonFinite);
  bad = in;
  bad.path_d.col(3) *= 2.0;
  EXPECT_FALSE(mpc.Solve(bad, res));
  EXPECT_EQ(res.reason, MpcSegmentCoreReason::kDirectionNotUnit);
  bad = in;
  bad.path_d.col(3).setZero();
  EXPECT_FALSE(mpc.Solve(bad, res));
  EXPECT_EQ(res.reason, MpcSegmentCoreReason::kDirectionNotUnit);
  EXPECT_TRUE(mpc.Solve(in, res)) << "the core recovers on the next good input";
  EXPECT_TRUE(mpc.PathActive(1));
  bad = in;  // a failed solve reports no node, not the previous solve's
  bad.q0[0] = kNan;
  EXPECT_FALSE(mpc.Solve(bad, res));
  EXPECT_EQ(res.reason, MpcSegmentCoreReason::kNonFinite);
  for (int k = 0; k <= rtc::catching::kMaxMpcNodes; ++k) {
    EXPECT_FALSE(mpc.PathActive(k)) << "node " << k;
  }
}

TEST(MpcSegmentCorePath, StructuredAssemblyMatchesDense) {
  ReachFixture f = MakeReach7();
  f.params.w_perp = 10.0;
  f.params.w_path = 30.0;
  MarkPathNodes(f.params, {1, 2, 3});
  MpcSegmentCoreParams pd = f.params;
  pd.reference_assembly = true;
  MpcSegmentCore fast, dense;
  ASSERT_EQ(fast.Init(*f.arm.model, f.arm.frame, f.params, f.limits), MpcSegmentCoreReason::kNone);
  ASSERT_EQ(dense.Init(*f.arm.model, f.arm.frame, pd, f.limits), MpcSegmentCoreReason::kNone);
  MpcSegmentCoreResult rf, rd;
  fast.ResizeResult(rf);
  dense.ResizeResult(rd);
  MpcSegmentCoreInput in = f.input;
  in.p_c = in.p_b;
  in.d_hat = Eigen::Vector3d(1.0, 2.0, -0.5).normalized();
  ReachReference(fast, f.arm.q_nominal, f.q_target, in);
  pinocchio::Data data(*f.arm.model);
  for (int cycle = 0; cycle < 2; ++cycle) {
    if (cycle == 1) {
      UseAsReference(rf, in);
      in.w_delta_scale = 0.6;
      in.cold_start = false;
      in.path_on[3] = false;  // a marked node off on a later solve
    }
    for (const int k : {1, 2, 3}) {
      if (cycle == 1 && k == 3) {
        continue;
      }
      SetPathLine(f.arm, data, k, Eigen::Vector3d(0.012 * k, -0.02, 0.01 * k),
                  Eigen::Vector3d(0.3 + 0.2 * k, -0.5, 0.8 - 0.1 * k), in);
    }
    ASSERT_TRUE(fast.Solve(in, rf)) << MpcSegmentCoreReasonName(rf.reason);
    ASSERT_TRUE(dense.Solve(in, rd)) << MpcSegmentCoreReasonName(rd.reason);
    const rtc::tsid::QPData& a = fast.MainQp();
    const rtc::tsid::QPData& b = dense.MainQp();
    EXPECT_TRUE(MatricesClose(a.H, b.H)) << "H cycle " << cycle;
    EXPECT_TRUE(MatricesClose(a.g, b.g)) << "g cycle " << cycle;
    EXPECT_TRUE(MatricesClose(a.A, b.A)) << "A cycle " << cycle;
    EXPECT_TRUE(MatricesClose(a.b, b.b)) << "b cycle " << cycle;
    EXPECT_TRUE(MatricesClose(a.C, b.C)) << "C cycle " << cycle;
    EXPECT_TRUE(MatricesClose(a.l, b.l)) << "l cycle " << cycle;
    EXPECT_TRUE(MatricesClose(a.u, b.u)) << "u cycle " << cycle;
    EXPECT_EQ((a.H - a.H.transpose()).cwiseAbs().maxCoeff(), 0.0) << "H symmetric, cycle " << cycle;
    EXPECT_LE((rf.u - rd.u).cwiseAbs().maxCoeff(), 1e-6 * (1.0 + rd.u.cwiseAbs().maxCoeff()));
    for (int k = 0; k <= rtc::catching::kMaxMpcNodes; ++k) {
      EXPECT_EQ(fast.PathActive(k), dense.PathActive(k)) << "node " << k;
    }
  }
}

// The term pulls the node it sits on toward that node's line, and PathActive
// says exactly which nodes carried it.
TEST(MpcSegmentCorePath, PullsTheActiveNodesTowardTheirLines) {
  ReachFixture f = MakeReach7();
  MpcSegmentCoreParams off_params = f.params;
  MarkPathNodes(off_params, {1, 2, 3});
  MpcSegmentCoreParams on_params = off_params;
  on_params.w_path = 3000.0;
  MpcSegmentCore off_core, on_core;
  ASSERT_EQ(off_core.Init(*f.arm.model, f.arm.frame, off_params, f.limits),
            MpcSegmentCoreReason::kNone);
  ASSERT_EQ(on_core.Init(*f.arm.model, f.arm.frame, on_params, f.limits),
            MpcSegmentCoreReason::kNone);
  MpcSegmentCoreResult r_off, r_on;
  off_core.ResizeResult(r_off);
  on_core.ResizeResult(r_on);
  MpcSegmentCoreInput in = f.input;
  ReachReference(on_core, f.arm.q_nominal, f.q_target, in);
  pinocchio::Data data(*f.arm.model);
  const Eigen::Vector3d dir(0.3, -0.5, 0.8);
  const Eigen::Vector3d offset(0.02, -0.015, 0.01);
  for (const int k : {2, 3}) {  // node 1 stays switched off
    SetPathLine(f.arm, data, k, offset, dir, in);
  }
  const Eigen::VectorXd zero = Eigen::VectorXd::Zero(f.arm.model->nv);
  for (const int k : {2, 3}) {
    const Eigen::VectorXd q_ref = in.q_ref.col(k);
    ASSERT_GT(
        LineDistance(CatchPoseAt(f.arm, data, q_ref, zero).p, in.path_p.col(k), in.path_d.col(k)),
        5e-3)
        << "the line must be off the reference for the term to have work to do";
  }
  ASSERT_TRUE(off_core.Solve(in, r_off)) << MpcSegmentCoreReasonName(r_off.reason);
  ASSERT_TRUE(on_core.Solve(in, r_on)) << MpcSegmentCoreReasonName(r_on.reason);
  for (const int k : {2, 3}) {
    const Eigen::VectorXd q_off = r_off.q.col(k);
    const Eigen::VectorXd q_on = r_on.q.col(k);
    const double d_off =
        LineDistance(CatchPoseAt(f.arm, data, q_off, zero).p, in.path_p.col(k), in.path_d.col(k));
    const double d_on =
        LineDistance(CatchPoseAt(f.arm, data, q_on, zero).p, in.path_p.col(k), in.path_d.col(k));
    EXPECT_LT(d_on, 0.8 * d_off) << "node " << k << " off " << d_off << " on " << d_on;
  }
  for (int k = 0; k <= rtc::catching::kMaxMpcNodes; ++k) {
    EXPECT_EQ(on_core.PathActive(k), k == 2 || k == 3) << "node " << k;
    EXPECT_FALSE(off_core.PathActive(k)) << "node " << k;
  }
}

// Same construction as StopPathTermCoversTheStopSegmentOnly: the reference is
// the trajectory of z* itself, so every node's linear model is exact there and
// the term's QP contribution differs from the nonlinear cost by O(h²) only. A
// wrong line, projector, weight or node set leaves an O(h) error. Node 4 is
// marked and switched off, and carries nothing.
TEST(MpcSegmentCorePath, MatchesTheNonlinearCostToSecondOrder) {
  const ArmModel arm = Synthetic6R();
  const int n = arm.model->nv;
  MpcSegmentCoreParams off = GridParams(Grid{6, 0.1, 4, 0.05, 1, {1, 1, 2}});
  off.rho_tau = 0.0;
  off.w_delta = 0.0;
  off.delta_tr = kInf;
  MpcSegmentCoreParams on = off;
  on.w_path = 300.0;
  MarkPathNodes(on, {1, 2, 3, 4, 5});
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model);
  MpcSegmentCore with, without;
  ASSERT_EQ(with.Init(*arm.model, arm.frame, on, lim), MpcSegmentCoreReason::kNone);
  ASSERT_EQ(without.Init(*arm.model, arm.frame, off, lim), MpcSegmentCoreReason::kNone);
  const int N = with.NumNodes();
  const int nb = with.NumBlocks();
  const int nu = n * nb;

  MpcSegmentCoreInput in = RestInput(arm.q_nominal);
  in.qd0 << 0.20, -0.10, 0.15, -0.20, 0.10, 0.05;
  in.qdd0 << 0.5, -0.3, 0.4, 0.2, -0.5, 0.3;
  const auto node_q = [&](const Eigen::VectorXd& z, int k) {
    const double t = with.NodeTime(k);
    Eigen::VectorXd q = in.q0 + t * in.qd0 + 0.5 * t * t * in.qdd0;
    for (int b = 0; b < nb; ++b) {
      q += with.StageGain(0, k, b) * z.segment(b * n, n);
    }
    return q;
  };
  Eigen::VectorXd z_star(nu), z_dir(nu);
  for (int b = 0; b < nb; ++b) {
    for (int j = 0; j < n; ++j) {
      z_star[b * n + j] = 0.004 * std::sin(0.9 * b + 0.5 * j + 0.3);
      z_dir[b * n + j] = 4e-6 * std::cos(1.7 * b + 0.8 * j + 0.1);
    }
  }
  in.q_ref.resize(n, N + 1);
  for (int k = 0; k <= N; ++k) {
    in.q_ref.col(k) = node_q(z_star, k);
  }
  in.qd_ref.setZero(n, N + 1);
  in.qdd_ref.setZero(n, N + 1);
  in.reference_valid = true;

  pinocchio::Data data(*arm.model);
  const Eigen::VectorXd zero = Eigen::VectorXd::Zero(n);
  const std::vector<int> active = {1, 2, 3, 5};
  for (const int k : active) {
    SetPathLine(arm, data, k, Eigen::Vector3d(0.03, -0.02, 0.04) * (1.0 + 0.1 * k),
                Eigen::Vector3d(0.3 + 0.1 * k, -0.5, 0.8 - 0.05 * k), in);
  }
  in.path_p.col(4).setConstant(kNan);
  in.path_d.col(4).setConstant(kNan);

  MpcSegmentCoreResult r_on, r_off;
  with.ResizeResult(r_on);
  without.ResizeResult(r_off);
  // The QP itself is not the subject; both are assembled before it runs.
  (void)with.Solve(in, r_on);
  (void)without.Solve(in, r_off);
  const Eigen::MatrixXd h_c =
      with.MainQp().H.topLeftCorner(nu, nu) - without.MainQp().H.topLeftCorner(nu, nu);
  const Eigen::VectorXd g_c = with.MainQp().g.head(nu) - without.MainQp().g.head(nu);
  ASSERT_GT(h_c.norm(), 0.0) << "the path term added nothing";

  const auto f_nl = [&](const Eigen::VectorXd& z) {
    double f = 0.0;
    for (const int k : active) {
      const Eigen::Vector3d d = in.path_d.col(k);
      const Eigen::Matrix3d p_k = Eigen::Matrix3d::Identity() - d * d.transpose();
      const Eigen::Vector3d r =
          p_k * (CatchPoseAt(arm, data, node_q(z, k), zero).p - in.path_p.col(k));
      f += 0.5 * on.w_path * r.squaredNorm();
    }
    return f;
  };
  const auto f_lin = [&](const Eigen::VectorXd& z) { return 0.5 * z.dot(h_c * z) + g_c.dot(z); };
  double change = 0.0;
  const auto error_at = [&](double h) {
    const Eigen::VectorXd z = z_star + h * z_dir;
    change = f_nl(z) - f_nl(z_star);
    return std::abs((f_lin(z) - f_lin(z_star)) - change);
  };
  const double e1 = error_at(1.0);
  const double change1 = std::abs(change);
  const double e2 = error_at(0.5);
  ASSERT_GT(change1, 1e-6) << "the cost did not move — nothing is being compared";
  ASSERT_GT(e1, 1e-10) << "the error is below what can be measured";
  EXPECT_LT(e1, 0.1 * change1) << "first-order mismatch: e(h)=" << e1 << " change=" << change1;
  const double ratio = e1 / e2;
  EXPECT_GT(ratio, 3.0) << "e(h)=" << e1 << " e(h/2)=" << e2;
  EXPECT_LT(ratio, 5.5) << "e(h)=" << e1 << " e(h/2)=" << e2;
}

TEST(MpcSegmentCorePath, AllocatesNothingOutsideTheQpSolver) {
  ReachFixture f = MakeReach7();
  f.params.w_perp = 10.0;
  f.params.w_path = 20.0;
  MarkPathNodes(f.params, {1, 2, 3});
  MpcSegmentCore mpc;
  ASSERT_EQ(mpc.Init(*f.arm.model, f.arm.frame, f.params, f.limits), MpcSegmentCoreReason::kNone);
  MpcSegmentCoreResult res;
  mpc.ResizeResult(res);
  MpcSegmentCoreInput in = f.input;
  in.p_c = in.p_b;
  in.d_hat = Eigen::Vector3d(0.3, -0.4, 0.2).normalized();
  ReachReference(mpc, f.arm.q_nominal, f.q_target, in);
  pinocchio::Data data(*f.arm.model);
  for (const int k : {1, 2, 3}) {
    SetPathLine(f.arm, data, k, Eigen::Vector3d(0.01, -0.015, 0.02),
                Eigen::Vector3d(0.3, -0.5, 0.8), in);
  }
  ASSERT_TRUE(mpc.Solve(in, res)) << MpcSegmentCoreReasonName(res.reason);
  UseAsReference(res, in);
  in.cold_start = false;
  in.w_delta_scale = 0.5;
  ASSERT_TRUE(mpc.Solve(in, res)) << MpcSegmentCoreReasonName(res.reason);  // warm-up
  UseAsReference(res, in);
  MpcSegmentCoreInput outside = in;
  for (int k = mpc.CatchNode() + 1; k <= mpc.NumNodes(); ++k) {
    outside.q_ref(2, k) = f.limits.q_max[2] + 3.0 * f.params.delta_tr;
  }

  bool ok = false;
  const AllocCounts full = GatedSolve(mpc, in, res, ok);
  EXPECT_TRUE(ok) << MpcSegmentCoreReasonName(res.reason);
  EXPECT_TRUE(mpc.PathActive(1) && mpc.PathActive(2) && mpc.PathActive(3));
  EXPECT_EQ(full.op_new, 0U) << "operator new inside Solve";

  const AllocCounts core = GatedSolve(mpc, outside, res, ok);
  EXPECT_FALSE(ok);
  ASSERT_EQ(res.reason, MpcSegmentCoreReason::kTrustRegionConflict);
  EXPECT_GT(res.linearize_us, 0.0) << "the rejection must come after linearisation";
  EXPECT_EQ(core.op_new, 0U);
  EXPECT_EQ(core.c_malloc, 0U) << "C-level allocation in the path linearisation / condensing";
}

// ── 7. Fail-closed ───────────────────────────────────────────────────────────

struct Snapshot {
  Eigen::MatrixXd q, qd, qdd, u;
  Eigen::VectorXd slack;  // one per node (#857)
  Eigen::MatrixXd tau_ratio;
  Eigen::Vector3d pos, v_rel;
  double axis, gamma, slack_v;
  bool evaluated;

  explicit Snapshot(const MpcSegmentCoreResult& r)
      : q(r.q),
        qd(r.qd),
        qdd(r.qdd),
        u(r.u),
        slack(r.slack),
        tau_ratio(r.tau_ratio),
        pos(r.catch_pos_err),
        v_rel(r.catch_v_rel),
        axis(r.catch_axis_err),
        gamma(r.catch_gamma),
        slack_v(r.slack_v),
        evaluated(r.catch_evaluated) {}

  [[nodiscard]] bool Same(const MpcSegmentCoreResult& r) const {
    return q == r.q && qd == r.qd && qdd == r.qdd && u == r.u && slack == r.slack &&
           tau_ratio == r.tau_ratio && pos == r.catch_pos_err && v_rel == r.catch_v_rel &&
           axis == r.catch_axis_err && gamma == r.catch_gamma && slack_v == r.slack_v &&
           evaluated == r.catch_evaluated;
  }
};

class MpcSegmentCoreApproachFailClosed : public ::testing::Test {
 protected:
  void SetUp() override {
    f_ = MakeReach7();
    ASSERT_EQ(mpc_.Init(*f_.arm.model, f_.arm.frame, f_.params, f_.limits),
              MpcSegmentCoreReason::kNone);
    mpc_.ResizeResult(res_);
    good_ = f_.input;
    ReachReference(mpc_, f_.arm.q_nominal, f_.q_target, good_);
    ASSERT_TRUE(mpc_.Solve(good_, res_)) << MpcSegmentCoreReasonName(res_.reason);
    ASSERT_TRUE(res_.catch_evaluated);
  }

  void ExpectRejected(const MpcSegmentCoreInput& in, MpcSegmentCoreReason why, const char* what) {
    const Snapshot before(res_);
    EXPECT_FALSE(mpc_.Solve(in, res_)) << what;
    EXPECT_EQ(res_.reason, why) << what << ": got " << MpcSegmentCoreReasonName(res_.reason);
    EXPECT_FALSE(res_.valid) << what;
    EXPECT_TRUE(before.Same(res_)) << what << ": outputs changed on failure";
  }

  ReachFixture f_;
  MpcSegmentCore mpc_;
  MpcSegmentCoreResult res_;
  MpcSegmentCoreInput good_;
};

TEST_F(MpcSegmentCoreApproachFailClosed, RejectsNonFiniteCatchInputs) {
  MpcSegmentCoreInput in = good_;
  in.p_b[1] = kNan;
  ExpectRejected(in, MpcSegmentCoreReason::kNonFinite, "p_b NaN");
  in = good_;
  in.w_p(0, 2) = kInf;
  ExpectRejected(in, MpcSegmentCoreReason::kNonFinite, "w_p inf");
  in = good_;
  in.a_d[0] = kNan;
  ExpectRejected(in, MpcSegmentCoreReason::kNonFinite, "a_d NaN");
  in = good_;
  in.v_b[2] = kNan;
  ExpectRejected(in, MpcSegmentCoreReason::kNonFinite, "v_b NaN");
  in = good_;
  in.gamma_ref = kNan;
  ExpectRejected(in, MpcSegmentCoreReason::kNonFinite, "gamma_ref NaN");
  in = good_;
  in.w_delta_scale = kNan;
  ExpectRejected(in, MpcSegmentCoreReason::kNonFinite, "w_delta_scale NaN");
}

TEST_F(MpcSegmentCoreApproachFailClosed, RejectsOutOfRangeCatchInputs) {
  MpcSegmentCoreInput in = good_;
  in.a_d *= 1.5;
  ExpectRejected(in, MpcSegmentCoreReason::kDirectionNotUnit, "a_d not unit");
  for (const double g : {0.0, -0.2, 1.01}) {
    in = good_;
    in.gamma_ref = g;
    ExpectRejected(in, MpcSegmentCoreReason::kInputOutOfRange, "gamma_ref");
  }
  for (const double s : {-0.1, 1.5}) {
    in = good_;
    in.w_delta_scale = s;
    ExpectRejected(in, MpcSegmentCoreReason::kInputOutOfRange, "w_delta_scale");
  }
  in = good_;
  in.w_p(0, 1) += 5.0;  // not symmetric
  ExpectRejected(in, MpcSegmentCoreReason::kInputOutOfRange, "w_p asymmetric");
  in = good_;
  in.w_p = SkewWeight(2000.0, -50.0, 1000.0);  // symmetric, one negative eigenvalue
  ExpectRejected(in, MpcSegmentCoreReason::kInputOutOfRange, "w_p indefinite");
  // A rank-deficient PSD weight is a legitimate one (no pull along one axis).
  in = good_;
  in.w_p = SkewWeight(2000.0, 0.0, 1000.0);
  EXPECT_TRUE(mpc_.Solve(in, res_)) << MpcSegmentCoreReasonName(res_.reason);
}

TEST_F(MpcSegmentCoreApproachFailClosed, RejectsAMissingReferenceAndAFarAxis) {
  MpcSegmentCoreInput in = good_;
  in.reference_valid = false;
  ExpectRejected(in, MpcSegmentCoreReason::kReferenceRequired, "no reference");
  // The reference's catch-node axis is more than axis_theta_max (π/2) from a_d.
  pinocchio::Data data(*f_.arm.model);
  const Eigen::VectorXd zero = Eigen::VectorXd::Zero(f_.arm.model->nv);
  const Eigen::Vector3d z = CatchPoseAt(f_.arm, data, good_.q_ref.col(mpc_.CatchNode()), zero).z;
  in = good_;
  in.a_d = TiltedAxis(z, 2.0, Eigen::Vector3d(0.3, -0.5, 0.8));
  ExpectRejected(in, MpcSegmentCoreReason::kCatchAxisOutOfRange, "axis 2 rad off");
  in = good_;
  in.a_d = -z;
  ExpectRejected(in, MpcSegmentCoreReason::kCatchAxisOutOfRange, "axis antiparallel");
}

// A core WITHOUT catch terms never reads the catch inputs: the existing
// consumer (MpcSegmentPlanner) leaves them default-constructed, and garbage in them
// must not matter either.
TEST(MpcSegmentCoreApproach, CatchInputsAreIgnoredWhenCatchTermsAreOff) {
  const ArmModel arm = Synthetic6R();
  for (const MpcSegmentCoreParams& p : {MpcSegmentCoreParams{}, GridParams(kSmallGrid)}) {
    MpcSegmentCore mpc;
    ASSERT_EQ(mpc.Init(*arm.model, arm.frame, p, LimitsFromModel(*arm.model)),
              MpcSegmentCoreReason::kNone);
    MpcSegmentCoreResult clean, dirty;
    mpc.ResizeResult(clean);
    mpc.ResizeResult(dirty);
    MpcSegmentCoreInput in = RestInput(arm.q_nominal);
    in.qd0 << 0.3, -0.2, 0.25, 0.1, -0.2, 0.3;
    ASSERT_TRUE(mpc.Solve(in, clean)) << MpcSegmentCoreReasonName(clean.reason);
    EXPECT_FALSE(clean.catch_evaluated);
    MpcSegmentCoreInput junk = in;
    junk.p_b.setConstant(kNan);
    junk.w_p.setConstant(kNan);
    junk.a_d.setZero();
    junk.v_b.setConstant(kInf);
    junk.gamma_ref = -3.0;
    ASSERT_TRUE(mpc.Solve(junk, dirty)) << MpcSegmentCoreReasonName(dirty.reason);
    EXPECT_EQ((clean.q - dirty.q).cwiseAbs().maxCoeff(), 0.0);
    // No pre-catch reference needed either: the pre-solve path still serves.
    EXPECT_TRUE(dirty.presolved);
  }
}

// ── 8. The position weight from a covariance ─────────────────────────────────

TEST(CatchPositionWeightTest, MatchesTheClosedFormAndClampsBothEnds) {
  Eigen::Matrix3d w;
  // Diagonal: w_i = κ / (σ_i² + σ_floor²).
  const Eigen::Matrix3d diag = Eigen::Vector3d(1e-4, 4e-4, 2.5e-3).asDiagonal();
  ASSERT_TRUE(rtc::catching::CatchPositionWeight(diag, 2.0, 0.01, 1e9, w));
  EXPECT_NEAR(w(0, 0), 2.0 / (1e-4 + 1e-4), 1e-6);
  EXPECT_NEAR(w(1, 1), 2.0 / (4e-4 + 1e-4), 1e-6);
  EXPECT_NEAR(w(2, 2), 2.0 / (2.5e-3 + 1e-4), 1e-6);
  EXPECT_LE(std::abs(w(0, 1)) + std::abs(w(0, 2)) + std::abs(w(1, 2)), 1e-9);

  // Rotated: κ (Σ + σ² I)⁻¹, exactly symmetric, and accepted by the core's own check.
  const Eigen::Matrix3d sigma = SkewWeight(1e-4, 4e-4, 2.5e-3);
  ASSERT_TRUE(rtc::catching::CatchPositionWeight(sigma, 2.0, 0.01, 1e9, w));
  const Eigen::Matrix3d expected = 2.0 * (sigma + 1e-4 * Eigen::Matrix3d::Identity()).inverse();
  EXPECT_LE((w - expected).cwiseAbs().maxCoeff(), 1e-9 * expected.cwiseAbs().maxCoeff());
  EXPECT_EQ((w - w.transpose()).cwiseAbs().maxCoeff(), 0.0);

  // The cap: no eigenvalue above w_max.
  ASSERT_TRUE(rtc::catching::CatchPositionWeight(sigma, 2.0, 0.01, 3000.0, w));
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(w);
  EXPECT_LE(es.eigenvalues().maxCoeff(), 3000.0 * (1.0 + 1e-12));
  EXPECT_NEAR(es.eigenvalues().minCoeff(), 2.0 / (2.5e-3 + 1e-4), 1e-6);

  // A zero covariance: the floor alone bounds the weight.
  ASSERT_TRUE(rtc::catching::CatchPositionWeight(Eigen::Matrix3d::Zero(), 1.0, 0.01, 1e9, w));
  EXPECT_LE((w - 1e4 * Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff(), 1e-6);

  // A covariance that is NOT positive semidefinite (an estimator's rounding, or
  // worse): the negative eigenvalue counts as zero. Unclamped, λ = −σ_floor²
  // would be a division by zero and λ below it a NEGATIVE weight.
  for (const double lambda : {-1e-4, -5e-4}) {
    const Eigen::Matrix3d bad = SkewWeight(1e-4, lambda, 2.5e-3);
    ASSERT_TRUE(rtc::catching::CatchPositionWeight(bad, 1.0, 0.01, 1e9, w));
    ASSERT_TRUE(w.allFinite());
    es.compute(w);
    EXPECT_GT(es.eigenvalues().minCoeff(), 0.0);
    EXPECT_NEAR(es.eigenvalues().maxCoeff(), 1.0 / 1e-4, 1e-4) << "λ = " << lambda;
  }

  // An asymmetric input is symmetrised, deliberately (SelfAdjointEigenSolver
  // would silently read one triangle).
  Eigen::Matrix3d skewed = sigma;
  skewed(0, 1) += 2e-5;
  skewed(1, 0) -= 2e-5;
  Eigen::Matrix3d w_skewed;
  ASSERT_TRUE(rtc::catching::CatchPositionWeight(skewed, 2.0, 0.01, 1e9, w_skewed));
  ASSERT_TRUE(rtc::catching::CatchPositionWeight(sigma, 2.0, 0.01, 1e9, w));
  EXPECT_LE((w - w_skewed).cwiseAbs().maxCoeff(), 1e-9 * w.cwiseAbs().maxCoeff());
}

TEST(CatchPositionWeightTest, RejectsNonFiniteAndNonPositiveArguments) {
  const Eigen::Matrix3d sigma = SkewWeight(1e-4, 4e-4, 2.5e-3);
  const Eigen::Matrix3d sentinel = Eigen::Matrix3d::Constant(7.0);
  Eigen::Matrix3d w = sentinel;
  Eigen::Matrix3d nan_sigma = sigma;
  nan_sigma(1, 1) = kNan;
  EXPECT_FALSE(rtc::catching::CatchPositionWeight(nan_sigma, 1.0, 0.01, 1e4, w));
  for (const double bad : {0.0, -1.0, kNan, kInf}) {
    EXPECT_FALSE(rtc::catching::CatchPositionWeight(sigma, bad, 0.01, 1e4, w)) << "kappa " << bad;
    EXPECT_FALSE(rtc::catching::CatchPositionWeight(sigma, 1.0, bad, 1e4, w)) << "floor " << bad;
    EXPECT_FALSE(rtc::catching::CatchPositionWeight(sigma, 1.0, 0.01, bad, w)) << "w_max " << bad;
  }
  EXPECT_EQ(w, sentinel) << "the output is written only on success";
}

// ── 9. Timing: the measurement the grid decision reads ───────────────────────
// Informational: nothing here asserts a time. The grid is chosen from this
// table by this rule (warm p99 ≤ 10 ms, cold p99 ≤ 12 ms, no failed
// solve; Release, 7 dof, 200 samples) and confirmed by the user, because the
// choice has costs outside this core (payload, sampler).
//
// One sample is one throw: the arm at rest in its nominal posture, a random
// target posture the velocity box can reach in the pre-catch time, a ball
// arriving along the approach axis. Every catch term and the torque rows are
// on. Four solves per sample:
//   cold        the first solve of a plan — the caller's reach reference, no
//               pull toward it (w_delta_scale 0), solver started from zero;
//   warm_same   the next message at the SAME grid point: reference = the last
//               solution, the ball target moved 1 cm, the solver warm;
//   adv_cold    the grid advanced by one pre-catch node. The grid is anchored
//               at t_c, so this is a DIFFERENT core (one node fewer): the
//               reference is the old nodes 1..N, x_0 the old node 1, but the
//               solver's iterates cannot follow — started from zero;
//   adv_stale   the same, started from whatever that core solved last (the
//               previous sample — another throw). About a quarter of these
//               warm runs fail and the core retries them from zero
//               (cold_retried), so the series shows what leaving cold_start
//               off costs.
// No solve may fail — that is asserted; the times are not.
// The full table needs RTC_MPC_SEGMENT_CORE_TIMING_FULL=1 (200 samples per grid); the
// default run is a smoke of the same code.

struct TimingGrid {
  const char* name;
  Grid grid;
};

const TimingGrid kTimingGrids[] = {
    {"A1", {12, 0.05, 14, 0.025, 1, {1, 1, 2, 2, 4, 4}}},
    {"B1", {12, 0.05, 7, 0.05, 1, {1, 1, 2, 3}}},
    {"A2", {12, 0.05, 14, 0.025, 2, {1, 1, 2, 2, 4, 4}}},
    {"B2", {12, 0.05, 7, 0.05, 2, {1, 1, 2, 3}}},
    // The shipped grid: the pre-catch spacing doubled, so
    // B2's jerk hold (0.1 s) with half its pre-catch nodes.
    {"C1", {6, 0.1, 7, 0.05, 1, {1, 1, 2, 3}}},
};

// The caps solver_max_iter_warm is chosen among (#887): how many solves of a
// series needed more outer iterations than each.
constexpr std::array<int, 5> kWarmCaps{5, 10, 15, 20, 30};

// solver_max_iter_warm of the grid and infeasible fixtures: RTC_MPC_MAX_ITER_WARM
// when set, else the params' own (#887).
void ApplyMaxIterWarm(MpcSegmentCoreParams& p) {
  if (const char* e = std::getenv("RTC_MPC_MAX_ITER_WARM"); e != nullptr && e[0] != '\0') {
    p.solver_max_iter_warm = std::stoi(e);
  }
}

struct Series {
  std::vector<double> total_us, solve_us, iters;
  // Outer iterations of the solves that converged in their first run (a
  // retried solve's count is its cold run's).
  std::vector<double> outer;
  std::array<int, kWarmCaps.size()> outer_over{};
  int failures{0};
  int retried{0};
  std::string failure_log;

  void Add(const MpcSegmentCoreResult& r) {
    total_us.push_back(r.linearize_us + r.condense_us + r.solve_us);
    solve_us.push_back(r.solve_us);
    iters.push_back(r.iterations);
    retried += r.cold_retried ? 1 : 0;
    if (!r.cold_retried) {
      outer.push_back(r.outer_iterations);
      for (std::size_t w = 0; w < kWarmCaps.size(); ++w) {
        outer_over[w] += r.outer_iterations > kWarmCaps[w] ? 1 : 0;
      }
    }
  }

  void Fail(const MpcSegmentCoreResult& r) {
    ++failures;
    if (failures <= 4) {
      failure_log += std::string(" ") + MpcSegmentCoreReasonName(r.reason) + "/status" +
                     std::to_string(r.qp_status) + "/it" + std::to_string(r.iterations);
    }
  }
};

void ReportSeries(const std::string& key, const Series& s) {
  using rtc::testing::mpc_segment_core::Percentile;
  using rtc::testing::mpc_segment_core::RecordMicros;
  RecordMicros(key + ".total_us.p50", Percentile(s.total_us, 0.50));
  RecordMicros(key + ".total_us.p99", Percentile(s.total_us, 0.99));
  RecordMicros(key + ".total_us.max", Percentile(s.total_us, 1.0));
  ::testing::Test::RecordProperty(key + ".iterations.p50",
                                  static_cast<int>(Percentile(s.iters, 0.5)));
  ::testing::Test::RecordProperty(key + ".iterations.p99",
                                  static_cast<int>(Percentile(s.iters, 0.99)));
  ::testing::Test::RecordProperty(key + ".failures", s.failures);
  ::testing::Test::RecordProperty(key + ".cold_retried", s.retried);
  EXPECT_EQ(s.failures, 0) << key << ":" << s.failure_log;
  ::testing::Test::RecordProperty(key + ".samples", static_cast<int>(s.total_us.size()));
  RecordMicros(key + ".solve_us.p50", Percentile(s.solve_us, 0.50));
  ::testing::Test::RecordProperty(key + ".outer.p50", static_cast<int>(Percentile(s.outer, 0.5)));
  ::testing::Test::RecordProperty(key + ".outer.p99", static_cast<int>(Percentile(s.outer, 0.99)));
  ::testing::Test::RecordProperty(key + ".outer.max", static_cast<int>(Percentile(s.outer, 1.0)));
  std::string over;
  for (std::size_t w = 0; w < kWarmCaps.size(); ++w) {
    ::testing::Test::RecordProperty(key + ".outer_over_" + std::to_string(kWarmCaps[w]),
                                    s.outer_over[w]);
    over += " >" + std::to_string(kWarmCaps[w]) + ":" + std::to_string(s.outer_over[w]);
  }
  std::printf(
      "[timing] %-22s n=%3zu fail=%2d retried=%3d | total p50 %7.0f p99 %7.0f max %7.0f us (QP "
      "p50 %7.0f) | iter p50 %3.0f p99 %3.0f | outer p50 %2.0f p99 %2.0f max %2.0f%s%s%s\n",
      key.c_str(), s.total_us.size(), s.failures, s.retried, Percentile(s.total_us, 0.5),
      Percentile(s.total_us, 0.99), Percentile(s.total_us, 1.0), Percentile(s.solve_us, 0.5),
      Percentile(s.iters, 0.5), Percentile(s.iters, 0.99), Percentile(s.outer, 0.5),
      Percentile(s.outer, 0.99), Percentile(s.outer, 1.0), over.c_str(),
      s.failures > 0 ? " | failures:" : "", s.failure_log.c_str());
}

[[nodiscard]] bool OptimisedBuild() {
  const std::string bt = RTC_TEST_BUILD_TYPE;
  return bt == "Release" || bt == "RelWithDebInfo" || bt == "MinSizeRel";
}

[[nodiscard]] int TimingSamples() {
  const char* e = std::getenv("RTC_MPC_SEGMENT_CORE_TIMING_FULL");
  const bool full = e != nullptr && e[0] != '\0' && e[0] != '0';
  if (!OptimisedBuild()) {
    return 4;
  }
  return full ? 200 : 8;
}

// The shipped-like catch weights of the measurement. Values are placeholders
// pending tuning; what matters here is that every term is assembled.
void TimingCatchParams(MpcSegmentCoreParams& p, bool with_slack) {
  p.catch_terms = true;
  p.w_axis = 100.0;
  p.w_v_par = 1.0;
  p.w_v_perp = 20.0;
  if (with_slack) {
    p.rho_v = 1.0;
    p.v_rel_allow = 0.5;
  }
}

// The throws of the measurement, from a fixed seed: the first-solve input of
// each (the reach reference to a random reachable posture, the ball there).
struct ThrowSampler {
  std::mt19937 rng{42};
  std::uniform_real_distribution<double> uni{-1.0, 1.0};
  std::uniform_real_distribution<double> frac{0.3, 1.0};

  MpcSegmentCoreInput Next(const ArmModel& arm, const MpcSegmentCoreLimits& lim,
                           const MpcSegmentCoreParams& p, const MpcSegmentCore& mpc,
                           pinocchio::Data& data, const Eigen::Matrix3d& w_p) {
    const int n = arm.model->nv;
    const double t_catch = mpc.NodeTime(mpc.CatchNode());
    // A target the velocity box reaches: the minimum-jerk peak 1.875·d/T stays
    // under 0.9·η_v·q̇_max (a faster reference cannot be followed inside the
    // trust region and is not a plan a planner should hand over).
    Eigen::VectorXd q_t = arm.q_nominal;
    for (int j = 0; j < n; ++j) {
      const double cap = 0.9 * p.eta_v * lim.qd_max[j] * t_catch / 1.875;
      const double d = (uni(rng) < 0.0 ? -1.0 : 1.0) * frac(rng) * cap;
      q_t[j] = std::clamp(arm.q_nominal[j] + d, lim.q_min[j] + 0.15, lim.q_max[j] - 0.15);
    }
    const CatchPose target = CatchPoseAt(arm, data, q_t, Eigen::VectorXd::Zero(n));
    MpcSegmentCoreInput in;
    ReachReference(mpc, arm.q_nominal, q_t, in);
    in.p_b = target.p + 0.01 * Eigen::Vector3d(uni(rng), uni(rng), uni(rng));
    in.a_d = TiltedAxis(target.z, 0.05, Eigen::Vector3d(uni(rng), uni(rng), uni(rng) + 2.0));
    in.v_b = -(4.5 + 1.5 * uni(rng)) * in.a_d;  // a_d = −v̂_b/‖v̂_b‖
    in.w_p = w_p;
    in.w_delta_scale = 0.0;
    in.cold_start = true;
    return in;
  }
};

// A change to the measured problem: its parameters, its inputs, or both.
struct TimingVariant {
  std::function<void(MpcSegmentCoreParams&)> params;
  std::function<void(MpcSegmentCoreInput&)> input;
};

void RunGridTiming(const ArmModel& arm, const MpcSegmentCoreLimits& lim, const TimingGrid& tg,
                   const std::string& key, int n_samples, bool with_slack,
                   const TimingVariant& variant = {}) {
  const int n = arm.model->nv;
  MpcSegmentCoreParams p = GridParams(tg.grid);
  TimingCatchParams(p, with_slack);
  Grid next_grid = tg.grid;
  next_grid.n_pre -= 1;
  MpcSegmentCoreParams p_next = GridParams(next_grid);
  TimingCatchParams(p_next, with_slack);
  if (variant.params) {
    variant.params(p);
    variant.params(p_next);
  }
  ApplyMaxIterWarm(p);
  ApplyMaxIterWarm(p_next);
  ::testing::Test::RecordProperty(key + ".max_iter_warm", p.solver_max_iter_warm);
  MpcSegmentCore mpc, adv_cold, adv_stale, adv_far;
  ASSERT_EQ(mpc.Init(*arm.model, arm.frame, p, lim), MpcSegmentCoreReason::kNone) << key;
  ASSERT_EQ(adv_cold.Init(*arm.model, arm.frame, p_next, lim), MpcSegmentCoreReason::kNone) << key;
  ASSERT_EQ(adv_stale.Init(*arm.model, arm.frame, p_next, lim), MpcSegmentCoreReason::kNone) << key;
  // adv_stale's twin on a steady clock with a deadline that never comes
  // (#887): the same results, bit for bit.
  ASSERT_EQ(adv_far.Init(*arm.model, arm.frame, p_next, lim), MpcSegmentCoreReason::kNone) << key;
  adv_far.SetClock(&rtc::SteadyNowNs);
  int far_differs = 0;
  MpcSegmentCoreResult res, res_same, res_adv, res_far;
  mpc.ResizeResult(res);
  mpc.ResizeResult(res_same);
  adv_cold.ResizeResult(res_adv);
  adv_far.ResizeResult(res_far);
  const int N = mpc.NumNodes();
  ::testing::Test::RecordProperty(key + ".n_vars", static_cast<int>(mpc.MainQp().H.rows()));
  ::testing::Test::RecordProperty(key + ".n_ineq", static_cast<int>(mpc.MainQp().C.rows()));

  Eigen::Matrix3d w_p;
  ASSERT_TRUE(
      rtc::catching::CatchPositionWeight(SkewWeight(1e-4, 4e-4, 2.5e-5), 1.0, 0.01, 1e4, w_p));
  ThrowSampler sampler;
  std::mt19937& rng = sampler.rng;
  std::uniform_real_distribution<double>& uni = sampler.uni;
  pinocchio::Data data(*arm.model);
  Series cold, warm_same, s_adv_cold, s_adv_stale;
  std::vector<double> pos_err_mm, overshoot;
  int slack_active = 0;
  for (int i = 0; i < n_samples; ++i) {
    MpcSegmentCoreInput in = sampler.Next(arm, lim, p, mpc, data, w_p);
    if (variant.input) {
      variant.input(in);
    }
    if (!mpc.Solve(in, res)) {
      cold.Fail(res);
      continue;
    }
    cold.Add(res);
    pos_err_mm.push_back(1e3 * res.catch_pos_err.norm());
    slack_active += res.slack_max > 1e-6 ? 1 : 0;
    // Velocity between nodes (the box is enforced AT the nodes): the worst
    // |q̇|/(η_v q̇_max) on a 10-point sweep of every interval.
    double over = 0.0;
    for (int k = 0; k < N; ++k) {
      const double dt = mpc.NodeTime(k + 1) - mpc.NodeTime(k);
      for (int m = 1; m < 10; ++m) {
        const double tau = dt * m / 10.0;
        const Eigen::VectorXd qd =
            res.qd.col(k) + tau * res.qdd.col(k) + 0.5 * tau * tau * res.u.col(k);
        for (int j = 0; j < n; ++j) {
          over = std::max(over, std::abs(qd[j]) / (p.eta_v * lim.qd_max[j]));
        }
      }
    }
    overshoot.push_back(over);

    // The next message.
    const Eigen::Vector3d moved =
        in.p_b + 0.01 * Eigen::Vector3d(uni(rng), uni(rng), uni(rng)).normalized();
    MpcSegmentCoreInput same = in;
    UseAsReference(res, same);
    same.p_b = moved;
    same.w_delta_scale = 1.0;
    same.cold_start = false;
    if (mpc.Solve(same, res_same)) {
      warm_same.Add(res_same);
    } else {
      warm_same.Fail(res_same);
    }

    MpcSegmentCoreInput adv = in;
    adv.q_ref = res.q.rightCols(N);
    adv.qd_ref = res.qd.rightCols(N);
    adv.qdd_ref = res.qdd.rightCols(N);
    adv.q0 = res.q.col(1);
    adv.qd0 = res.qd.col(1);
    adv.qdd0 = res.qdd.col(1);
    adv.p_b = moved;
    adv.w_delta_scale = 1.0;
    adv.cold_start = true;
    if (adv_cold.Solve(adv, res_adv)) {
      s_adv_cold.Add(res_adv);
    } else {
      s_adv_cold.Fail(res_adv);
    }
    adv.cold_start = false;
    const bool stale_ok = adv_stale.Solve(adv, res_adv);
    if (stale_ok) {
      s_adv_stale.Add(res_adv);
    } else {
      s_adv_stale.Fail(res_adv);
    }
    MpcSegmentCoreInput far = adv;
    far.deadline_ns = std::numeric_limits<std::int64_t>::max();
    const bool far_ok = adv_far.Solve(far, res_far);
    far_differs += far_ok != stale_ok || res_far.reason != res_adv.reason ||
                           res_far.iterations != res_adv.iterations ||
                           res_far.outer_iterations != res_adv.outer_iterations ||
                           res_far.qp_status != res_adv.qp_status ||
                           res_far.cold_retried != res_adv.cold_retried ||
                           (far_ok && (res_far.q != res_adv.q || res_far.u != res_adv.u))
                       ? 1
                       : 0;
  }
  EXPECT_EQ(far_differs, 0) << key << ": a deadline that never comes changed a result";
  ::testing::Test::RecordProperty(key + ".far_deadline_differs", far_differs);
  ReportSeries(key + ".cold", cold);
  ReportSeries(key + ".warm_same", warm_same);
  ReportSeries(key + ".adv_cold", s_adv_cold);
  ReportSeries(key + ".adv_stale", s_adv_stale);
  using rtc::testing::mpc_segment_core::Percentile;
  ::testing::Test::RecordProperty(key + ".cold.pos_err_um.p50",
                                  static_cast<int>(std::lround(1e3 * Percentile(pos_err_mm, 0.5))));
  ::testing::Test::RecordProperty(
      key + ".cold.pos_err_um.p99",
      static_cast<int>(std::lround(1e3 * Percentile(pos_err_mm, 0.99))));
  ::testing::Test::RecordProperty(key + ".cold.torque_slack_active", slack_active);
  ::testing::Test::RecordProperty(key + ".cold.between_node_speed_permille",
                                  static_cast<int>(std::lround(1e3 * Percentile(overshoot, 1.0))));
  std::printf(
      "[timing] %-22s vars %ld rows %ld | first-solve pos err p50 %.1f p99 %.1f mm | "
      "torque slack active %d/%zu | max between-node |qd|/box %.3f\n",
      key.c_str(), static_cast<long>(mpc.MainQp().H.rows()),
      static_cast<long>(mpc.MainQp().C.rows()), Percentile(pos_err_mm, 0.5),
      Percentile(pos_err_mm, 0.99), slack_active, cold.total_us.size(), Percentile(overshoot, 1.0));
}

// A warm solve from ANOTHER problem's iterates. Under ProxQP's approximate
// infeasibility test about a quarter of these were called infeasible and
// retried; without it (#880) every one of them returns the cold solution —
// from the stale start itself or, when that run does not converge within
// max_iter, from the cold retry. HOW MANY take the retry is not asserted: a
// stale start inherits μ at its floor, where one outer step that improves
// neither residual makes ProxQP reset μ to 1/1.1 and stall, and whether that
// step occurs flips with a 1e-14 change of the start (about 6 % of such
// starts; which of the 24 depends on the host — Eigen's product blocking
// follows the L1 size). The count is recorded. A QP that really is infeasible
// fails both runs (below).
TEST(MpcSegmentCoreApproach, AStaleWarmStartSolvesAndAnInfeasibleOneIsRetriedCold) {
  const ArmModel arm = RealArm7();
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model, 0.2);
  MpcSegmentCoreParams p = GridParams(kTimingGrids[4].grid);
  TimingCatchParams(p, false);
  MpcSegmentCore stale, fresh;
  ASSERT_EQ(stale.Init(*arm.model, arm.frame, p, lim), MpcSegmentCoreReason::kNone);
  ASSERT_EQ(fresh.Init(*arm.model, arm.frame, p, lim), MpcSegmentCoreReason::kNone);
  MpcSegmentCoreResult r_stale, r_fresh;
  stale.ResizeResult(r_stale);
  fresh.ResizeResult(r_fresh);
  Eigen::Matrix3d w_p;
  ASSERT_TRUE(
      rtc::catching::CatchPositionWeight(SkewWeight(1e-4, 4e-4, 2.5e-5), 1.0, 0.01, 1e4, w_p));
  ThrowSampler sampler;
  pinocchio::Data data(*arm.model);
  int retried = 0;
  double worst = 0.0;
  for (int i = 0; i < 24; ++i) {
    MpcSegmentCoreInput in = sampler.Next(arm, lim, p, stale, data, w_p);
    ASSERT_TRUE(fresh.Solve(in, r_fresh)) << i << " " << MpcSegmentCoreReasonName(r_fresh.reason);
    EXPECT_FALSE(r_fresh.cold_retried) << i << ": a cold solve has nothing to retry";
    in.cold_start = false;  // the solver still holds the previous throw's iterates
    ASSERT_TRUE(stale.Solve(in, r_stale)) << i << " " << MpcSegmentCoreReasonName(r_stale.reason);
    if (i == 0) {
      EXPECT_FALSE(r_stale.cold_retried) << "no iterates to be misled by yet";
    }
    EXPECT_EQ(r_stale.qp_status, 0) << i << ": the returned run is a solved one";
    retried += r_stale.cold_retried ? 1 : 0;
    worst = std::max(worst, (r_stale.q - r_fresh.q).cwiseAbs().maxCoeff());
  }
  // Recorded, not asserted (above): the count is a rounding outcome.
  RecordProperty("cold_retried_of_24", retried);
  EXPECT_LE(worst, 1e-4) << "the same QP has one solution, however the solver was started [rad]";

  // Really infeasible: at the upper edge of the box, moving outward at the
  // velocity limit — node 1 cannot stay inside whatever the jerk. The solver
  // is warm (the loop's last solve), so both runs happen and both fail.
  const MpcSegmentCoreResult before = r_stale;
  MpcSegmentCoreInput edge = RestInput(arm.q_nominal);
  edge.q0[3] = lim.q_max[3] - p.m_q - 1e-9;
  edge.qd0[3] = p.eta_v * lim.qd_max[3];
  edge.q_ref = edge.q0.replicate(1, stale.NumNodes() + 1);
  edge.qd_ref.setZero(arm.model->nv, stale.NumNodes() + 1);
  edge.qdd_ref.setZero(arm.model->nv, stale.NumNodes() + 1);
  edge.reference_valid = true;
  const CatchPose here = CatchPoseAt(arm, data, edge.q0, Eigen::VectorXd::Zero(arm.model->nv));
  edge.p_b = here.p;
  edge.a_d = here.z;
  edge.v_b = -5.0 * here.z;
  edge.w_p = w_p;
  EXPECT_FALSE(stale.Solve(edge, r_stale));
  EXPECT_EQ(r_stale.reason, MpcSegmentCoreReason::kQpFailed)
      << MpcSegmentCoreReasonName(r_stale.reason);
  EXPECT_TRUE(r_stale.cold_retried);
  EXPECT_EQ(r_stale.q, before.q) << "fail-closed: the trajectory is the last good one";
  // The same input on a cold solver fails once, without a retry.
  EXPECT_FALSE(stale.Solve(edge, r_stale));
  EXPECT_EQ(r_stale.reason, MpcSegmentCoreReason::kQpFailed)
      << MpcSegmentCoreReasonName(r_stale.reason);
  EXPECT_FALSE(r_stale.cold_retried) << "the failed run already reset the solver";
}

// The cold retry recovers a FEASIBLE QP whose warm run fails: the grid
// advanced by one pre-catch node, the solver left on another throw's
// iterates (the timing fixture's adv_stale). From such a start ProxQP does not
// always converge within solver.max_iter (#880: 5 – 10 % of them at the
// shipped settings); the retry from zero then returns the cold solution.
TEST(MpcSegmentCoreApproach, AFailedWarmRunOfAFeasibleQpIsRecoveredCold) {
  const ArmModel arm = RealArm7();
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model, 0.2);
  const Grid grid = kTimingGrids[4].grid;
  MpcSegmentCoreParams p = GridParams(grid);
  TimingCatchParams(p, false);
  Grid next_grid = grid;
  next_grid.n_pre -= 1;
  MpcSegmentCoreParams p_next = GridParams(next_grid);
  TimingCatchParams(p_next, false);
  MpcSegmentCore mpc, adv_cold, adv_stale;
  ASSERT_EQ(mpc.Init(*arm.model, arm.frame, p, lim), MpcSegmentCoreReason::kNone);
  ASSERT_EQ(adv_cold.Init(*arm.model, arm.frame, p_next, lim), MpcSegmentCoreReason::kNone);
  ASSERT_EQ(adv_stale.Init(*arm.model, arm.frame, p_next, lim), MpcSegmentCoreReason::kNone);
  MpcSegmentCoreResult res, r_cold, r_stale;
  mpc.ResizeResult(res);
  adv_cold.ResizeResult(r_cold);
  adv_stale.ResizeResult(r_stale);
  const int N = mpc.NumNodes();
  Eigen::Matrix3d w_p;
  ASSERT_TRUE(
      rtc::catching::CatchPositionWeight(SkewWeight(1e-4, 4e-4, 2.5e-5), 1.0, 0.01, 1e4, w_p));
  ThrowSampler sampler;
  pinocchio::Data data(*arm.model);
  int recovered = 0;
  for (int i = 0; i < 200 && recovered < 3; ++i) {
    const MpcSegmentCoreInput in = sampler.Next(arm, lim, p, mpc, data, w_p);
    ASSERT_TRUE(mpc.Solve(in, res)) << i << " " << MpcSegmentCoreReasonName(res.reason);
    MpcSegmentCoreInput adv = in;
    adv.q_ref = res.q.rightCols(N);
    adv.qd_ref = res.qd.rightCols(N);
    adv.qdd_ref = res.qdd.rightCols(N);
    adv.q0 = res.q.col(1);
    adv.qd0 = res.qd.col(1);
    adv.qdd0 = res.qdd.col(1);
    adv.w_delta_scale = 1.0;
    adv.cold_start = true;
    ASSERT_TRUE(adv_cold.Solve(adv, r_cold)) << i << " " << MpcSegmentCoreReasonName(r_cold.reason);
    adv.cold_start = false;  // the solver still holds the previous throw's iterates
    ASSERT_TRUE(adv_stale.Solve(adv, r_stale))
        << i << " " << MpcSegmentCoreReasonName(r_stale.reason);
    if (r_stale.cold_retried) {
      ++recovered;
      EXPECT_EQ(r_stale.qp_status, 0) << i;
      EXPECT_LE((r_stale.q - r_cold.q).cwiseAbs().maxCoeff(), 1e-4)
          << i << ": the retry is the cold solve [rad]";
    }
  }
  EXPECT_GT(recovered, 0) << "no warm run failed: the fixture does not reach the retry";
  RecordProperty("recovered", recovered);
}

TEST(MpcSegmentCoreApproachTiming, GridTable7R) {
  const ArmModel arm = RealArm7();
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model, 0.2);
  const int n_samples = TimingSamples();
  RecordProperty("build_type", RTC_TEST_BUILD_TYPE);
  for (const TimingGrid& tg : kTimingGrids) {
    RunGridTiming(arm, lim, tg, std::string("real_7dof.") + tg.name, n_samples, false);
  }
}

TEST(MpcSegmentCoreApproachTiming, GridTable6R) {
  const ArmModel arm = RealArm6();
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model, 0.1);
  const int n_samples = TimingSamples();
  RecordProperty("build_type", RTC_TEST_BUILD_TYPE);
  for (const TimingGrid& tg : kTimingGrids) {
    RunGridTiming(arm, lim, tg, std::string("real_6dof.") + tg.name, n_samples, false);
  }
}

// The velocity slack is off by default; what turning it on costs,
// and whether its penalty row provokes ProxQP's false-infeasible verdict, is
// recorded for tuning.
TEST(MpcSegmentCoreApproachTiming, VelocitySlackOn7R) {
  const ArmModel arm = RealArm7();
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model, 0.2);
  RecordProperty("build_type", RTC_TEST_BUILD_TYPE);
  RunGridTiming(arm, lim, kTimingGrids[3], "real_7dof.B2.slack_v", TimingSamples(), true);
}

// What the solve time depends on. Each variant changes ONE thing (two where
// named) in the smallest decision grid; none is a recommendation — they locate
// the cost of the grid choice. Findings of the
// 2026-10-01 run, in short: the time is the QP's (linearisation and
// condensing are ~0.1 ms), it halves without the torque rows and again with
// half the pre-catch nodes, the solver tolerance and a pure variable rescaling
// change nothing (ProxQP's own equilibration already does that), and a
// heavier jerk weight halves the iterations by changing the problem.
TEST(MpcSegmentCoreApproachTiming, CostDrivers7R) {
  const ArmModel arm = RealArm7();
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model, 0.2);
  const int n_samples = TimingSamples();
  RecordProperty("build_type", RTC_TEST_BUILD_TYPE);
  const TimingGrid& grid = kTimingGrids[3];
  const auto run = [&](const char* name, const TimingVariant& v) {
    RunGridTiming(arm, lim, grid, std::string("real_7dof.B2.") + name, n_samples, false, v);
  };
  run("eps_1e-4", {[](MpcSegmentCoreParams& p) {
                     p.solver.eps_abs = 1e-4;
                     p.reference_rest_tol = 1e-3;
                   },
                   {}});
  run("velocity_term_off", {[](MpcSegmentCoreParams& p) {
                              p.w_v_par = 0.0;
                              p.w_v_perp = 0.0;
                            },
                            {}});
  run("gamma_ref_0.2", {{}, [](MpcSegmentCoreInput& in) { in.gamma_ref = 0.2; }});
  run("no_trust_region", {[](MpcSegmentCoreParams& p) { p.delta_tr = kInf; }, {}});
  run("torque_rows_off", {[](MpcSegmentCoreParams& p) { p.rho_tau = 0.0; }, {}});
  // u_scale alone is NOT a preconditioner (mpc_segment_core.hpp): 1e2 weighs jerk
  // a hundred times heavier against every other term.
  run("jerk_weight_x100", {[](MpcSegmentCoreParams& p) { p.u_scale = 1e2; }, {}});
  run("torque_off+jerk_x100", {[](MpcSegmentCoreParams& p) {
                                 p.rho_tau = 0.0;
                                 p.u_scale = 1e2;
                               },
                               {}});
  // The SAME problem in another variable scale: (u/u_scale)²·R is unchanged
  // when R goes with u_scale².
  run("rescaled_1e2", {[](MpcSegmentCoreParams& p) {
                         p.jerk_weight = Eigen::VectorXd::Constant(7, 1e-2);
                         p.u_scale = 1e2;
                       },
                       {}});
  // Fewer nodes: a typical throw (the median entry is 0.44 s before the
  // catch, not the 0.6 s the table sizes for), and the chosen grid without its
  // torque rows.
  const TimingGrid typical{"B2_pre9", {9, 0.05, 7, 0.05, 2, {1, 1, 2, 3}}};
  RunGridTiming(arm, lim, typical, "real_7dof.B2_pre9", n_samples, false);
  RunGridTiming(arm, lim, kTimingGrids[4], "real_7dof.C1.torque_rows_off", n_samples, false,
                {[](MpcSegmentCoreParams& p) { p.rho_tau = 0.0; }, {}});
}

// ── #880: ProxQP's infeasibility threshold (solver.eps_primal_inf) ────────────
// The full tables need RTC_MPC_SEGMENT_CORE_TIMING_FULL=1 in a Release build,
// run alone (ctest -j1); the default run is a smoke of the same code.

[[nodiscard]] bool TimingFull() {
  const char* e = std::getenv("RTC_MPC_SEGMENT_CORE_TIMING_FULL");
  return e != nullptr && e[0] != '\0' && e[0] != '0';
}

// The B side of a pair: RTC_MPC_EPS_PRIMAL_INF_B when set, else the core's own.
[[nodiscard]] double EpsSideB() {
  if (const char* e = std::getenv("RTC_MPC_EPS_PRIMAL_INF_B"); e != nullptr && e[0] != '\0') {
    return std::stod(e);
  }
  return MpcSegmentCoreParams{}.solver.eps_primal_inf;
}

// The B side's (and the infeasible family's) outer iteration cap:
// RTC_MPC_MAX_ITER_B when set, else the params' own (the cap is
// what bounds an infeasible solve's time once the threshold is 0).
void ApplyMaxIterB(MpcSegmentCoreParams& p) {
  if (const char* e = std::getenv("RTC_MPC_MAX_ITER_B"); e != nullptr && e[0] != '\0') {
    p.solver.max_iter = std::stoi(e);
  }
}

struct EpsSide {
  MpcSegmentCore mpc, adv_cold, adv_stale;
  MpcSegmentCoreResult res, res_same, res_adv;
  std::array<Series, 4> series;
};

// The four series of RunGridTiming on two cores that differ ONLY in
// solver.eps_primal_inf (A, B), the same sample on both, the order alternating.
// A threshold changes nothing on a solve the test does not end (the iterates
// do not depend on it), so the ratio of the two is noise unless the verdict
// moved — the null pair (A = B) measures that noise.
void RunGridEpsPair(const ArmModel& arm, const MpcSegmentCoreLimits& lim, const TimingGrid& tg,
                    const std::string& key, int n_samples, double eps_a, double eps_b) {
  using rtc::testing::mpc_segment_core::Percentile;
  std::array<EpsSide, 2> side;
  const std::array<double, 2> eps{eps_a, eps_b};
  int max_iter_b = 0;
  MpcSegmentCoreParams p0;
  for (std::size_t a = 0; a < 2; ++a) {
    MpcSegmentCoreParams p = GridParams(tg.grid);
    TimingCatchParams(p, false);
    p.solver.eps_primal_inf = eps[a];
    if (a == 1) {
      ApplyMaxIterB(p);
      max_iter_b = p.solver.max_iter;
    }
    Grid next_grid = tg.grid;
    next_grid.n_pre -= 1;
    MpcSegmentCoreParams p_next = GridParams(next_grid);
    TimingCatchParams(p_next, false);
    p_next.solver.eps_primal_inf = eps[a];
    if (a == 1) {
      ApplyMaxIterB(p_next);
    }
    EpsSide& s = side[a];
    ASSERT_EQ(s.mpc.Init(*arm.model, arm.frame, p, lim), MpcSegmentCoreReason::kNone) << key;
    ASSERT_EQ(s.adv_cold.Init(*arm.model, arm.frame, p_next, lim), MpcSegmentCoreReason::kNone);
    ASSERT_EQ(s.adv_stale.Init(*arm.model, arm.frame, p_next, lim), MpcSegmentCoreReason::kNone);
    s.mpc.ResizeResult(s.res);
    s.mpc.ResizeResult(s.res_same);
    s.adv_cold.ResizeResult(s.res_adv);
    p0 = p;
  }
  const int N = side[0].mpc.NumNodes();
  Eigen::Matrix3d w_p;
  ASSERT_TRUE(
      rtc::catching::CatchPositionWeight(SkewWeight(1e-4, 4e-4, 2.5e-5), 1.0, 0.01, 1e4, w_p));
  ThrowSampler sampler;
  std::mt19937& rng = sampler.rng;
  std::uniform_real_distribution<double>& uni = sampler.uni;
  pinocchio::Data data(*arm.model);
  std::vector<double> dq;
  const auto note = [](EpsSide& s, int series, bool ok, const MpcSegmentCoreResult& r) {
    if (ok) {
      s.series[static_cast<std::size_t>(series)].Add(r);
    } else {
      s.series[static_cast<std::size_t>(series)].Fail(r);
    }
  };
  for (int i = 0; i < n_samples; ++i) {
    // Every random number of this sample, before any solve.
    const MpcSegmentCoreInput in = sampler.Next(arm, lim, p0, side[0].mpc, data, w_p);
    const Eigen::Vector3d moved =
        in.p_b + 0.01 * Eigen::Vector3d(uni(rng), uni(rng), uni(rng)).normalized();
    std::array<bool, 2> cold_ok{false, false};
    for (int turn = 0; turn < 2; ++turn) {
      const std::size_t a = static_cast<std::size_t>(i % 2 == 0 ? turn : 1 - turn);
      EpsSide& s = side[a];
      cold_ok[a] = s.mpc.Solve(in, s.res);
      note(s, 0, cold_ok[a], s.res);
      if (!cold_ok[a]) {
        continue;
      }
      MpcSegmentCoreInput same = in;
      UseAsReference(s.res, same);
      same.p_b = moved;
      same.w_delta_scale = 1.0;
      same.cold_start = false;
      note(s, 1, s.mpc.Solve(same, s.res_same), s.res_same);
      MpcSegmentCoreInput adv = in;
      adv.q_ref = s.res.q.rightCols(N);
      adv.qd_ref = s.res.qd.rightCols(N);
      adv.qdd_ref = s.res.qdd.rightCols(N);
      adv.q0 = s.res.q.col(1);
      adv.qd0 = s.res.qd.col(1);
      adv.qdd0 = s.res.qdd.col(1);
      adv.p_b = moved;
      adv.w_delta_scale = 1.0;
      adv.cold_start = true;
      note(s, 2, s.adv_cold.Solve(adv, s.res_adv), s.res_adv);
      adv.cold_start = false;
      note(s, 3, s.adv_stale.Solve(adv, s.res_adv), s.res_adv);
    }
    if (cold_ok[0] && cold_ok[1]) {
      dq.push_back((side[0].res.q - side[1].res.q).cwiseAbs().maxCoeff());
    }
  }
  const std::array<const char*, 4> series_name{"cold", "warm_same", "adv_cold", "adv_stale"};
  const std::array<std::string, 2> side_name{"a", "b"};
  ::testing::Test::RecordProperty(key + ".eps_a", std::to_string(eps_a));
  ::testing::Test::RecordProperty(key + ".eps_b", std::to_string(eps_b));
  ::testing::Test::RecordProperty(key + ".max_iter_b", max_iter_b);
  for (std::size_t a = 0; a < 2; ++a) {
    for (std::size_t m = 0; m < 4; ++m) {
      ReportSeries(key + "." + side_name[a] + "." + series_name[m], side[a].series[m]);
    }
  }
  for (std::size_t m = 0; m < 4; ++m) {
    const Series& a = side[0].series[m];
    const Series& b = side[1].series[m];
    const double p99_a = Percentile(a.total_us, 0.99);
    const double p99_b = Percentile(b.total_us, 0.99);
    const double p50_a = Percentile(a.total_us, 0.5);
    const double p50_b = Percentile(b.total_us, 0.5);
    const std::string k = key + "." + series_name[m];
    ::testing::Test::RecordProperty(k + ".total_p99_ratio_permille",
                                    static_cast<int>(std::lround(1e3 * p99_b / p99_a)));
    ::testing::Test::RecordProperty(k + ".total_p50_ratio_permille",
                                    static_cast<int>(std::lround(1e3 * p50_b / p50_a)));
    std::printf(
        "[eps] %-26s b/a (%.0e@%d / %.0e): total p50 %.3f p99 %.3f | iter p50 %.0f/%.0f | fail "
        "%d/%d "
        "| retried %d/%d\n",
        k.c_str(), eps_b, max_iter_b, eps_a, p50_b / p50_a, p99_b / p99_a, Percentile(a.iters, 0.5),
        Percentile(b.iters, 0.5), a.failures, b.failures, a.retried, b.retried);
  }
  ::testing::Test::RecordProperty(key + ".cold.dq_max_urad",
                                  static_cast<int>(std::lround(1e6 * Percentile(dq, 1.0))));
  std::printf("[eps] %-26s cold |dq|inf max %.3g rad (n=%zu)\n", key.c_str(), Percentile(dq, 1.0),
              dq.size());
}

TEST(MpcSegmentCoreApproachTiming, EpsPrimalInfNullPair7R) {
  const ArmModel arm = RealArm7();
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model, 0.2);
  RecordProperty("build_type", RTC_TEST_BUILD_TYPE);
  if (TimingFull()) {
    ASSERT_TRUE(OptimisedBuild()) << "a timing table from a " << RTC_TEST_BUILD_TYPE << " build";
  }
  RunGridEpsPair(arm, lim, kTimingGrids[4], "null_7dof.C1", TimingSamples(), 1e-4, 1e-4);
}

TEST(MpcSegmentCoreApproachTiming, EpsPrimalInfNullPair6R) {
  const ArmModel arm = RealArm6();
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model, 0.1);
  RecordProperty("build_type", RTC_TEST_BUILD_TYPE);
  if (TimingFull()) {
    ASSERT_TRUE(OptimisedBuild()) << "a timing table from a " << RTC_TEST_BUILD_TYPE << " build";
  }
  RunGridEpsPair(arm, lim, kTimingGrids[4], "null_6dof.C1", TimingSamples(), 1e-4, 1e-4);
}

TEST(MpcSegmentCoreApproachTiming, EpsPrimalInfPair7R) {
  const ArmModel arm = RealArm7();
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model, 0.2);
  RecordProperty("build_type", RTC_TEST_BUILD_TYPE);
  if (TimingFull()) {
    ASSERT_TRUE(OptimisedBuild()) << "a timing table from a " << RTC_TEST_BUILD_TYPE << " build";
  }
  for (const TimingGrid& tg : kTimingGrids) {
    RunGridEpsPair(arm, lim, tg, std::string("eps_7dof.") + tg.name, TimingSamples(), 1e-4,
                   EpsSideB());
  }
}

TEST(MpcSegmentCoreApproachTiming, EpsPrimalInfPair6R) {
  const ArmModel arm = RealArm6();
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model, 0.1);
  RecordProperty("build_type", RTC_TEST_BUILD_TYPE);
  if (TimingFull()) {
    ASSERT_TRUE(OptimisedBuild()) << "a timing table from a " << RTC_TEST_BUILD_TYPE << " build";
  }
  for (const TimingGrid& tg : kTimingGrids) {
    RunGridEpsPair(arm, lim, tg, std::string("eps_6dof.") + tg.name, TimingSamples(), 1e-4,
                   EpsSideB());
  }
}

// #880: QPs that really are infeasible, timed per threshold. Without
// a certificate inside eps_primal_inf ProxQP runs to max_iter outer steps of up
// to max_iter_in + 1 inner ones (status 1); with one it stops early (status 2).
// The family: a random posture inside the box, one random joint at the box's
// upper edge moving outward at α of the velocity box, from rest otherwise. One
// jerk per interval sets both q₁ and q̇₁ (q₁ − q₀ − Δq̇₀ = Δ³u/6,
// q̇₁ − q̇₀ = Δ²u/2), so staying inside the position box at node 1 takes
// q̇₁ ≤ −2q̇₀: outside the velocity box for every α > 1/2, by more as α grows.
//   main_cold  the catch core, the state's own rest as the reference, cold: one run
//   main_warm  the same core warm from a feasible solve of the posture at rest:
//              the warm run fails and the core retries cold — two runs
//   main_warm_dl  main_warm on a core with the replan budget as its deadline
//              (#887): the cold run starts only if the warm run ended inside it.
//              The same sample as main_warm, the two in alternating order
//   presolve   the stop core without a reference: its kinematic pre-solve fails
// Every sample must fail, fail-closed (asserted); the times are recorded, and
// in a full timing run the deadline's pair bound is asserted (below).
struct InfeasibleTally {
  std::vector<double> wall_us, iters, us_per_iter;
  std::array<int, 4> status{};  // 0 · 1 · 2 · other
  int retried{0};
  int solved{0};

  void Add(bool ok, const MpcSegmentCoreResult& r, double us, bool presolve) {
    solved += ok ? 1 : 0;
    wall_us.push_back(us);
    const int it = presolve ? r.presolve_iterations : r.iterations;
    iters.push_back(it);
    if (it > 0 && !r.cold_retried) {  // a retried solve's time covers two runs
      us_per_iter.push_back((presolve ? r.presolve_us : r.solve_us) / it);
    }
    const int st = r.qp_status;
    status[static_cast<std::size_t>(st >= 0 && st <= 2 ? st : 3)] += 1;
    retried += r.cold_retried ? 1 : 0;
  }
};

void RunInfeasibleFamily(const ArmModel& arm, const MpcSegmentCoreLimits& lim,
                         const std::string& key, int n_samples, double eps) {
  using rtc::testing::mpc_segment_core::Percentile;
  using rtc::testing::mpc_segment_core::RecordMicros;
  const int n = arm.model->nv;
  MpcSegmentCoreParams pc = GridParams(kTimingGrids[4].grid);  // C1, the shipped grid
  TimingCatchParams(pc, false);
  pc.solver.eps_primal_inf = eps;
  ApplyMaxIterB(pc);
  MpcSegmentCoreParams ps = GridParams({0, 0.1, 7, 0.05, 1, {1, 1, 2, 3}});  // a stop core
  ps.solver.eps_primal_inf = eps;
  ApplyMaxIterB(ps);
  ApplyMaxIterWarm(pc);
  ::testing::Test::RecordProperty(key + ".max_iter", pc.solver.max_iter);
  ::testing::Test::RecordProperty(key + ".max_iter_warm", pc.solver_max_iter_warm);
  MpcSegmentCore cold, warm, warm_dl, stop;
  ASSERT_EQ(cold.Init(*arm.model, arm.frame, pc, lim), MpcSegmentCoreReason::kNone) << key;
  ASSERT_EQ(warm.Init(*arm.model, arm.frame, pc, lim), MpcSegmentCoreReason::kNone) << key;
  ASSERT_EQ(warm_dl.Init(*arm.model, arm.frame, pc, lim), MpcSegmentCoreReason::kNone) << key;
  ASSERT_EQ(stop.Init(*arm.model, arm.frame, ps, lim), MpcSegmentCoreReason::kNone) << key;
  warm_dl.SetClock(&rtc::SteadyNowNs);
  MpcSegmentCoreResult r_cold, r_warm, r_dl, r_stop;
  cold.ResizeResult(r_cold);
  warm.ResizeResult(r_warm);
  warm_dl.ResizeResult(r_dl);
  stop.ResizeResult(r_stop);
  constexpr std::int64_t kDeadlineNs = 30'000'000;  // the replan budget (budget.replan_s)
  constexpr double kDeadlineUs = 1e-3 * static_cast<double>(kDeadlineNs);
  std::vector<double> pair_off, pair_on, warm_run_us;
  int cut = 0;
  int cut_main = 0;
  int cut_cold_retry = 0;
  int pair_over = 0;
  double pair_excess_us = 0.0;
  Eigen::Matrix3d w_p;
  ASSERT_TRUE(
      rtc::catching::CatchPositionWeight(SkewWeight(1e-4, 4e-4, 2.5e-5), 1.0, 0.01, 1e4, w_p));
  std::mt19937 rng(880);
  std::uniform_real_distribution<double> uni(-1.0, 1.0);
  std::uniform_int_distribution<int> joint(0, n - 1);
  constexpr std::array<double, 4> kAlpha{0.6, 0.75, 0.9, 1.0};
  pinocchio::Data data(*arm.model);
  const auto timed = [](MpcSegmentCore& core, const MpcSegmentCoreInput& in,
                        MpcSegmentCoreResult& r, double& us) {
    const auto t0 = std::chrono::steady_clock::now();
    const bool ok = core.Solve(in, r);
    us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    return ok;
  };
  std::array<InfeasibleTally, 4> tally;
  for (int i = 0; i < n_samples; ++i) {
    // Every random number of this sample, before any solve.
    Eigen::VectorXd q = arm.q_nominal;
    for (int m = 0; m < n; ++m) {
      q[m] = std::clamp(q[m] + 0.3 * uni(rng), lim.q_min[m] + pc.m_q + 0.05,
                        lim.q_max[m] - pc.m_q - 0.05);
    }
    const int j = joint(rng);
    const double alpha = kAlpha[static_cast<std::size_t>(i) % kAlpha.size()];
    // At rest: the feasible solve that warms the second core.
    MpcSegmentCoreInput rest = RestInput(q);
    rest.q_ref = q.replicate(1, cold.NumNodes() + 1);
    rest.qd_ref.setZero(n, cold.NumNodes() + 1);
    rest.qdd_ref.setZero(n, cold.NumNodes() + 1);
    rest.reference_valid = true;
    const CatchPose here = CatchPoseAt(arm, data, q, Eigen::VectorXd::Zero(n));
    rest.p_b = here.p;
    rest.a_d = here.z;
    rest.v_b = -5.0 * here.z;
    rest.w_p = w_p;
    rest.cold_start = true;
    MpcSegmentCoreInput edge = rest;
    edge.q0[j] = lim.q_max[j] - pc.m_q - 1e-9;
    edge.qd0[j] = alpha * pc.eta_v * lim.qd_max[j];
    edge.q_ref = edge.q0.replicate(1, cold.NumNodes() + 1);
    // The ball at the edge posture's catch frame: the catch terms' inputs are
    // valid, so what fails is the QP.
    const CatchPose at_edge = CatchPoseAt(arm, data, edge.q0, Eigen::VectorXd::Zero(n));
    edge.p_b = at_edge.p;
    edge.a_d = at_edge.z;
    edge.v_b = -5.0 * at_edge.z;
    double us = 0.0;
    bool ok = timed(cold, edge, r_cold, us);
    tally[0].Add(ok, r_cold, us, false);
    EXPECT_FALSE(ok) << key << " main_cold " << i << " joint " << j << " alpha " << alpha;
    EXPECT_EQ(r_cold.reason, MpcSegmentCoreReason::kQpFailed)
        << key << " main_cold " << i << ": " << MpcSegmentCoreReasonName(r_cold.reason);
    const double us_cold = us;
    edge.cold_start = false;
    double us_off = 0.0;
    double us_on = 0.0;
    // The two warm cores in alternating order, each warmed by the rest solve
    // (no deadline) right before its edge solve.
    for (int arm_k = 0; arm_k < 2; ++arm_k) {
      const bool with_deadline = (arm_k == 0) == (i % 2 == 1);
      MpcSegmentCore& core = with_deadline ? warm_dl : warm;
      MpcSegmentCoreResult& r = with_deadline ? r_dl : r_warm;
      double us_rest = 0.0;
      ASSERT_TRUE(timed(core, rest, r, us_rest))
          << key << " " << i << ": " << MpcSegmentCoreReasonName(r.reason);
      MpcSegmentCoreInput e = edge;
      const auto t0 = std::chrono::steady_clock::now();
      e.deadline_ns =
          with_deadline
              ? std::chrono::duration_cast<std::chrono::nanoseconds>(t0.time_since_epoch())
                        .count() +
                    kDeadlineNs
              : 0;
      ok = core.Solve(e, r);
      const double w =
          std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
      EXPECT_FALSE(ok) << key << " main_warm " << i << (with_deadline ? " (deadline)" : "");
      if (!with_deadline) {
        us_off = w;
        tally[1].Add(ok, r, w, false);
        EXPECT_EQ(r.reason, MpcSegmentCoreReason::kQpFailed)
            << key << " main_warm " << i << ": " << MpcSegmentCoreReasonName(r.reason);
        EXPECT_TRUE(r.cold_retried) << key << " main_warm " << i;
        continue;
      }
      us_on = w;
      tally[2].Add(ok, r, w, false);
      if (r.reason == MpcSegmentCoreReason::kDeadline) {
        ++cut;
        // The deadline contract. Where the cut lands depends on how long the
        // work before the QP took against the real deadline: past it already
        // (kMain, the warm run never ran) or inside it with the warm run
        // failing past it (kColdRetry). Under parallel ctest load either
        // happens; the deterministic cut-site law is pinned on a step clock
        // by test_catching_mpc_segment_core.cpp (the cut-site tests).
        using Site = rtc::catching::MpcSegmentCutSite;
        EXPECT_TRUE(r.cut_site == Site::kMain || r.cut_site == Site::kColdRetry)
            << key << " " << i << ": cut_site " << static_cast<int>(r.cut_site);
        if (r.cut_site == Site::kMain) {
          ++cut_main;
          EXPECT_EQ(r.iterations, 0) << key << " " << i << ": cut at kMain, yet the warm run ran";
        } else {
          ++cut_cold_retry;
          EXPECT_GT(r.iterations, 0) << key << " " << i << ": cut at kColdRetry, no warm run";
        }
        EXPECT_FALSE(r.cold_retried) << key << " " << i;
        // Cut only past the deadline, which started with the clock of `w`.
        EXPECT_GE(w, kDeadlineUs) << key << " " << i << ": cut before its deadline";
        warm_run_us.push_back(r.linearize_us + r.condense_us + r.solve_us);
      } else {
        EXPECT_EQ(r.reason, MpcSegmentCoreReason::kQpFailed)
            << key << " main_warm_dl " << i << ": " << MpcSegmentCoreReasonName(r.reason);
        EXPECT_TRUE(r.cold_retried) << key << " main_warm_dl " << i;
      }
    }
    // The pair bound: a cut pair ends with its warm run (+ what precedes the
    // QP); an uncut one started its cold run inside the deadline, and that
    // run is the cold core's of the same sample. Tolerance max(5 %, 1 ms).
    const double w_cut = r_dl.reason == MpcSegmentCoreReason::kDeadline ? warm_run_us.back() : 0.0;
    const double bound = std::max(w_cut, kDeadlineUs + us_cold);
    const double excess = us_on - (bound + std::max(0.05 * bound, 1e3));
    pair_over += excess > 0.0 ? 1 : 0;
    pair_excess_us = std::max(pair_excess_us, excess);
    pair_off.push_back(us_off);
    pair_on.push_back(us_on);
    MpcSegmentCoreInput stop_in = RestInput(edge.q0);
    stop_in.qd0 = edge.qd0;
    stop_in.cold_start = true;
    ok = timed(stop, stop_in, r_stop, us);
    tally[3].Add(ok, r_stop, us, true);
    EXPECT_FALSE(ok) << key << " presolve " << i;
    EXPECT_EQ(r_stop.reason, MpcSegmentCoreReason::kPresolveFailed)
        << key << " " << i << ": " << MpcSegmentCoreReasonName(r_stop.reason);
  }
  const std::string dl = key + ".eps_" + rtc::testing::mpc_warm_up::EpsKey(eps) + ".deadline";
  ::testing::Test::RecordProperty(dl + ".cut", cut);
  ::testing::Test::RecordProperty(dl + ".cut_at_main", cut_main);
  ::testing::Test::RecordProperty(dl + ".cut_at_cold_retry", cut_cold_retry);
  ::testing::Test::RecordProperty(dl + ".pair_over_bound", pair_over);
  RecordMicros(dl + ".pair_excess_us.max", pair_excess_us);
  RecordMicros(dl + ".pair_off_us.p99", Percentile(pair_off, 0.99));
  RecordMicros(dl + ".pair_off_us.max", Percentile(pair_off, 1.0));
  RecordMicros(dl + ".pair_on_us.p99", Percentile(pair_on, 0.99));
  RecordMicros(dl + ".pair_on_us.max", Percentile(pair_on, 1.0));
  RecordMicros(dl + ".warm_run_us.max", Percentile(warm_run_us, 1.0));
  std::printf(
      "[deadline]   %-14s eps %-7.0e it_max %3d warm %2d | cut %d/%zu | pair off p99 %8.0f max "
      "%8.0f | on p99 %8.0f max %8.0f us | over bound %d (worst %+.0f us) | cut warm run max "
      "%8.0f us\n",
      key.c_str(), eps, pc.solver.max_iter, pc.solver_max_iter_warm, cut, pair_on.size(),
      Percentile(pair_off, 0.99), Percentile(pair_off, 1.0), Percentile(pair_on, 0.99),
      Percentile(pair_on, 1.0), pair_over, pair_excess_us, Percentile(warm_run_us, 1.0));
  if (TimingFull()) {
    // #887's pre-registered gates (the timing side): every pair within its
    // bound, and the deadline never lengthens the tail.
    EXPECT_EQ(pair_over, 0) << key << ": worst excess " << pair_excess_us << " us";
    EXPECT_LE(Percentile(pair_on, 0.99), 1.05 * Percentile(pair_off, 0.99)) << key;
    EXPECT_LE(Percentile(pair_on, 1.0), 1.05 * Percentile(pair_off, 1.0)) << key;
  }
  const std::array<const char*, 4> kind{"main_cold", "main_warm", "main_warm_dl", "presolve"};
  for (std::size_t k = 0; k < 4; ++k) {
    const InfeasibleTally& t = tally[k];
    const std::string base = key + ".eps_" + rtc::testing::mpc_warm_up::EpsKey(eps) + "." + kind[k];
    RecordMicros(base + ".wall_us.p50", Percentile(t.wall_us, 0.5));
    RecordMicros(base + ".wall_us.p99", Percentile(t.wall_us, 0.99));
    RecordMicros(base + ".wall_us.max", Percentile(t.wall_us, 1.0));
    for (std::size_t st = 0; st < 4; ++st) {
      ::testing::Test::RecordProperty(base + ".status" + (st < 3 ? std::to_string(st) : "x"),
                                      t.status[st]);
    }
    ::testing::Test::RecordProperty(base + ".retried", t.retried);
    ::testing::Test::RecordProperty(base + ".samples", static_cast<int>(t.wall_us.size()));
    std::printf(
        "[infeasible] %-14s eps %-7.0e it_max %3d %-9s n=%3zu solved %d | status 0/1/2/x "
        "%d/%d/%d/%d | wall "
        "p50 %8.0f p99 %8.0f max %8.0f us | iter p50 %4.0f max %5.0f | us/iter p50 %.2f | "
        "retried %d\n",
        key.c_str(), eps, pc.solver.max_iter, kind[k], t.wall_us.size(), t.solved, t.status[0],
        t.status[1], t.status[2], t.status[3], Percentile(t.wall_us, 0.5),
        Percentile(t.wall_us, 0.99), Percentile(t.wall_us, 1.0), Percentile(t.iters, 0.5),
        Percentile(t.iters, 1.0), Percentile(t.us_per_iter, 0.5), t.retried);
  }
}

TEST(MpcSegmentCoreApproachTiming, InfeasibleSolves7R) {
  const ArmModel arm = RealArm7();
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model, 0.2);
  RecordProperty("build_type", RTC_TEST_BUILD_TYPE);
  if (TimingFull()) {
    ASSERT_TRUE(OptimisedBuild()) << "a timing table from a " << RTC_TEST_BUILD_TYPE << " build";
  }
  for (const double eps : rtc::testing::mpc_warm_up::EpsGrid()) {
    RunInfeasibleFamily(arm, lim, "infeasible_7dof", TimingSamples(), eps);
  }
}

TEST(MpcSegmentCoreApproachTiming, InfeasibleSolves6R) {
  const ArmModel arm = RealArm6();
  const MpcSegmentCoreLimits lim = LimitsFromModel(*arm.model, 0.1);
  RecordProperty("build_type", RTC_TEST_BUILD_TYPE);
  if (TimingFull()) {
    ASSERT_TRUE(OptimisedBuild()) << "a timing table from a " << RTC_TEST_BUILD_TYPE << " build";
  }
  for (const double eps : rtc::testing::mpc_warm_up::EpsGrid()) {
    RunInfeasibleFamily(arm, lim, "infeasible_6dof", TimingSamples(), eps);
  }
}

}  // namespace
