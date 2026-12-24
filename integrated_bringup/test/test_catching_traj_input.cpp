// Vision ingress: PointCloud2 decode and refusal.
//
// The layout under test is ball_perception's, deliberately duplicated from its
// `trajectory_layout` constants (384 B per point): this suite is what fails when
// the publisher's layout moves. The parser finds fields BY NAME, so an
// offset-only change is ACCEPTED (a case below).
//
// Every refusal has its own case: on the RT side a refused lane looks like a
// silent one, so the counter saying WHICH refusal is the only diagnostic.

#include "catching_cloud_fixture.hpp"
#include "integrated_bringup/controllers/catching/traj_input.hpp"

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace {

using integrated_bringup::CatchingTrajInput;
using integrated_bringup::CloudReject;
using integrated_bringup::TrajInputConfig;
using rtc::catching::CovarianceSnapshot;
using rtc::catching::TrajectorySnapshot;

using integrated_bringup::testing::CloudSpec;
using integrated_bringup::testing::kActivation;
using integrated_bringup::testing::kMs;
using integrated_bringup::testing::kPointStep;
using integrated_bringup::testing::kRecvSteady;
using integrated_bringup::testing::kRecvWall;
using integrated_bringup::testing::MakeCloud;
using PointField = sensor_msgs::msg::PointField;

TrajInputConfig MakeConfig() {
  TrajInputConfig cfg;
  cfg.n_min = 4;
  cfg.n_max = 20;
  cfg.dt_min_ns = 1 * kMs;
  cfg.future_tol_ns = 1 * kMs;
  cfg.horizon_min_ns = 300 * kMs;
  cfg.track_eval_offset_ns = 50 * kMs;
  cfg.expected_frame = "world";
  return cfg;
}

/// Feed one message and return the verdict; `snap`/`cov` are the caller's.
CloudReject Feed(CatchingTrajInput& in, const sensor_msgs::msg::PointCloud2& msg,
                 TrajectorySnapshot& snap, CovarianceSnapshot& cov,
                 std::int64_t recv_steady = kRecvSteady) {
  return in.OnCloud(msg, recv_steady, kRecvWall, kActivation, snap, cov);
}

/// A default CloudSpec with `edit` applied.
template <class Edit>
CloudSpec Spec(Edit edit) {
  CloudSpec s;
  edit(s);
  return s;
}

/// One refused message and the verdict it must get.
struct RefusalCase {
  const char* what;
  CloudSpec spec;
  CloudReject expect;
};

class TrajInputTest : public ::testing::Test {
 protected:
  void SetUp() override { input_.Configure(MakeConfig()); }

  CatchingTrajInput input_;
  TrajectorySnapshot snap_{};
  CovarianceSnapshot cov_{};
};

TEST_F(TrajInputTest, DecodesAWellFormedMessage) {
  const auto msg = MakeCloud({});
  ASSERT_EQ(Feed(input_, msg, snap_, cov_), CloudReject::kNone);

  EXPECT_EQ(snap_.n, 8);
  EXPECT_TRUE(snap_.valid);
  EXPECT_EQ(snap_.token.generation, 42U);
  EXPECT_EQ(snap_.token.snapshot_sequence, 7U);
  EXPECT_EQ(snap_.token.activation_generation, kActivation);
  EXPECT_EQ(snap_.token.traj_recv_ns, kRecvSteady);

  // The ball instant is (recv_steady − origin_delay) + the point's horizon
  // offset, exactly: every downstream deadline is derived from it.
  const std::int64_t t_ref = kRecvSteady - 30 * kMs;
  EXPECT_EQ(snap_.s[0].t_ns, t_ref + 50 * kMs);
  EXPECT_EQ(snap_.s[7].t_ns, t_ref + 400 * kMs);

  EXPECT_DOUBLE_EQ(snap_.s[0].p[0], 0.05);
  EXPECT_DOUBLE_EQ(snap_.s[0].p[1], 0.10);
  EXPECT_DOUBLE_EQ(snap_.s[0].v[2], 3.0);
  EXPECT_DOUBLE_EQ(snap_.s[0].a[2], -9.81);

  // The covariance has the SAME token; an unknown element stays unknown (NaN),
  // not a zero that reads as certainty.
  EXPECT_EQ(cov_.token.snapshot_sequence, snap_.token.snapshot_sequence);
  EXPECT_DOUBLE_EQ(cov_.c[0][0], 2.5e-5);
  EXPECT_TRUE(std::isnan(cov_.c[0][CovarianceSnapshot::kElems - 1]));

  EXPECT_EQ(input_.LastDiagnostics().origin_delay_ns, 30 * kMs);
  EXPECT_EQ(input_.LastDiagnostics().horizon_ns, 350 * kMs);
  EXPECT_FALSE(input_.LastDiagnostics().horizon_short);
  EXPECT_EQ(input_.AcceptCount(), 1U);
}

TEST_F(TrajInputTest, TheVisionFrameIsTakenIntoTheModelWorld) {
  // 90° about z plus a translation: a swapped axis, a wrong sign and a missing
  // offset each show. The oracle is the same message decoded with the identity,
  // rotated here by hand.
  CloudSpec spec;
  spec.cov_diag = {1e-4, 4e-4, 9e-4, 1.6e-3, 2.5e-3, 3.6e-3};
  const auto msg = MakeCloud(spec);
  TrajectorySnapshot raw{};
  CovarianceSnapshot raw_cov{};
  ASSERT_EQ(Feed(input_, msg, raw, raw_cov), CloudReject::kNone);

  TrajInputConfig cfg = MakeConfig();
  cfg.to_model = true;
  cfg.r_model_world = {0, -1, 0, 1, 0, 0, 0, 0, 1};  // x' = −y, y' = x
  cfg.t_model_world = {1.0, 2.0, 3.0};
  CatchingTrajInput in;
  in.Configure(cfg);
  ASSERT_EQ(Feed(in, msg, snap_, cov_), CloudReject::kNone);

  for (int i = 0; i < raw.n; ++i) {
    const auto& r = raw.s[static_cast<std::size_t>(i)];
    const auto& m = snap_.s[static_cast<std::size_t>(i)];
    EXPECT_DOUBLE_EQ(m.p[0], -r.p[1] + 1.0) << i;
    EXPECT_DOUBLE_EQ(m.p[1], r.p[0] + 2.0) << i;
    EXPECT_DOUBLE_EQ(m.p[2], r.p[2] + 3.0) << i;
    EXPECT_DOUBLE_EQ(m.v[0], -r.v[1]) << i;  // directions: no translation
    EXPECT_DOUBLE_EQ(m.v[1], r.v[0]) << i;
    EXPECT_DOUBLE_EQ(m.a[2], r.a[2]) << i;
    EXPECT_EQ(m.t_ns, r.t_ns) << i;
  }
  // Covariance of point 1 (fully known): x and y variances swap in both blocks.
  const auto& c = cov_.c[1];
  EXPECT_DOUBLE_EQ(c[0 * 6 + 0], 4e-4);
  EXPECT_DOUBLE_EQ(c[1 * 6 + 1], 1e-4);
  EXPECT_DOUBLE_EQ(c[2 * 6 + 2], 9e-4);
  EXPECT_DOUBLE_EQ(c[3 * 6 + 3], 2.5e-3);
  EXPECT_DOUBLE_EQ(c[4 * 6 + 4], 1.6e-3);
  EXPECT_DOUBLE_EQ(c[0 * 6 + 1], 0.0);
  // Point 0's unknown vz variance stays unknown and does not leak into the vx / vy
  // entries a z-rotation never mixes it with.
  EXPECT_TRUE(std::isnan(cov_.c[0][5 * 6 + 5]));
  EXPECT_DOUBLE_EQ(cov_.c[0][3 * 6 + 3], 2.5e-3);
  EXPECT_DOUBLE_EQ(cov_.c[0][4 * 6 + 4], 1.6e-3);
}

TEST_F(TrajInputTest, AnOffsetOnlyLayoutChangeIsFollowed) {
  // The publisher is a debug topic with no stable ABI; a parser assuming offsets
  // would keep decoding plausible numbers.
  const auto original = MakeCloud({});
  ASSERT_EQ(Feed(input_, original, snap_, cov_), CloudReject::kNone);
  const double x_before = snap_.s[0].p[0];

  CloudSpec moved;
  moved.sequence = 8;
  moved.shift_layout = true;
  const auto shifted = MakeCloud(moved);
  ASSERT_EQ(Feed(input_, shifted, snap_, cov_), CloudReject::kNone);
  EXPECT_DOUBLE_EQ(snap_.s[0].p[0], x_before);
  EXPECT_GE(input_.LastDiagnostics().layout_rebuilds, 2U);
}

TEST_F(TrajInputTest, AShortHorizonIsDiagnosedNotRefused) {
  // Well-formed, just not reaching far enough to commit on: refusing it would hide
  // a vision-configuration problem behind a rejection counter.
  CloudSpec spec;
  spec.n = 4;  // 4 x 50 ms spans 150 ms, below the 300 ms requirement
  const auto msg = MakeCloud(spec);
  EXPECT_EQ(Feed(input_, msg, snap_, cov_), CloudReject::kNone);
  EXPECT_TRUE(input_.LastDiagnostics().horizon_short);
}

TEST_F(TrajInputTest, RefusesShapeAndSizeDefects) {
  const std::vector<RefusalCase> cases = {
      {"big endian", Spec([](CloudSpec& s) { s.big_endian = true; }), CloudReject::kBigEndian},
      {"height != 1", Spec([](CloudSpec& s) { s.height = 2; }), CloudReject::kShape},
      // below n_min = 4
      {"too few points", Spec([](CloudSpec& s) { s.n = 2; }), CloudReject::kShape},
      // above n_max = 20
      {"above n_max", Spec([](CloudSpec& s) { s.n = 21; }), CloudReject::kShape},
      // Above the snapshot capacity too: refused BEFORE any point is indexed
      // (indexing first read past the end, found by ASan).
      {"above kCap", Spec([](CloudSpec& s) { s.n = 100; }), CloudReject::kShape},
      {"truncated data", Spec([](CloudSpec& s) { s.size_delta = -8; }), CloudReject::kSize},
      {"wrong frame", Spec([](CloudSpec& s) { s.frame_id = "camera_optical"; }),
       CloudReject::kFrameId},
  };

  for (const auto& c : cases) {
    CatchingTrajInput in;
    in.Configure(MakeConfig());
    TrajectorySnapshot snap{};
    CovarianceSnapshot cov{};
    const auto msg = MakeCloud(c.spec);
    EXPECT_EQ(Feed(in, msg, snap, cov), c.expect) << c.what;
    EXPECT_EQ(in.RejectCount(c.expect), 1U) << c.what << ": not counted";
    EXPECT_EQ(in.AcceptCount(), 0U) << c.what;
  }
}

TEST_F(TrajInputTest, AnEmptyCloudIsNoTrackNotAShapeDefect) {
  // The publisher's "no ball": one row, zero points, real layout and frame, at
  // full rate between throws. Counting it as `shape` would make the
  // profile-vs-n_min counter climb on every healthy run.
  CloudSpec spec;
  spec.n = 0;
  const auto msg = MakeCloud(spec);
  ASSERT_EQ(msg.width, 0U);
  ASSERT_TRUE(msg.data.empty());

  EXPECT_EQ(Feed(input_, msg, snap_, cov_), CloudReject::kNoTrack);
  EXPECT_EQ(input_.RejectCount(CloudReject::kNoTrack), 1U);
  EXPECT_EQ(input_.RejectCount(CloudReject::kShape), 0U);
  EXPECT_EQ(input_.AcceptCount(), 0U);
  EXPECT_FALSE(snap_.valid);
  EXPECT_FALSE(cov_.valid);
}

TEST_F(TrajInputTest, AShortCloudIsStillAShapeDefect) {
  // The boundary: ONE point is a publisher that tried and produced too little.
  CloudSpec spec;
  spec.n = 1;
  EXPECT_EQ(Feed(input_, MakeCloud(spec), snap_, cov_), CloudReject::kShape);
  EXPECT_EQ(input_.RejectCount(CloudReject::kNoTrack), 0U);
}

TEST_F(TrajInputTest, AnEmptyCloudDoesNotExcuseADefectInItsEnvelope) {
  // "No track" is a statement by a publisher we recognise: an empty message with a
  // wrong frame, byte order or rows is still that defect.
  const std::vector<RefusalCase> cases = {
      {"wrong frame", Spec([](CloudSpec& s) {
         s.n = 0;
         s.frame_id = "camera_optical";
       }),
       CloudReject::kFrameId},
      {"big endian", Spec([](CloudSpec& s) {
         s.n = 0;
         s.big_endian = true;
       }),
       CloudReject::kBigEndian},
      {"height != 1", Spec([](CloudSpec& s) {
         s.n = 0;
         s.height = 2;
       }),
       CloudReject::kShape},
      {"height 0", Spec([](CloudSpec& s) {
         s.n = 0;
         s.height = 0;
       }),
       CloudReject::kShape},
  };
  for (const auto& c : cases) {
    CatchingTrajInput in;
    in.Configure(MakeConfig());
    TrajectorySnapshot snap{};
    CovarianceSnapshot cov{};
    EXPECT_EQ(Feed(in, MakeCloud(c.spec), snap, cov), c.expect) << c.what;
    EXPECT_EQ(in.RejectCount(CloudReject::kNoTrack), 0U) << c.what;
  }
}

TEST_F(TrajInputTest, AZeroWidthCloudThatCarriesBytesIsASizeDefectNotNoTrack) {
  // #611: "no track" is no bytes, row_step 0. A width of 0 over a payload is
  // malformed, and no_track would hide it (that bucket neither warns nor shows).
  struct Case {
    const char* what;
    std::function<void(sensor_msgs::msg::PointCloud2&)> spoil;
  };

  const std::vector<Case> cases = {
      {"data left behind", [](auto& m) { m.data.assign(m.point_step, 0U); }},
      {"row_step left behind", [](auto& m) { m.row_step = m.point_step; }},
  };
  for (const auto& c : cases) {
    CatchingTrajInput in;
    in.Configure(MakeConfig());
    CloudSpec spec;
    spec.n = 0;
    auto msg = MakeCloud(spec);
    c.spoil(msg);
    ASSERT_EQ(msg.width, 0U);
    TrajectorySnapshot snap{};
    CovarianceSnapshot cov{};
    EXPECT_EQ(Feed(in, msg, snap, cov), CloudReject::kSize) << c.what;
    EXPECT_EQ(in.RejectCount(CloudReject::kNoTrack), 0U) << c.what;
    EXPECT_TRUE(integrated_bringup::IsCloudDefect(CloudReject::kSize));
  }
}

TEST_F(TrajInputTest, NoTrackLeavesTheAcceptedPredictionAndItsMemoryAlone) {
  // Stale / expiry is judged on the age of the last ACCEPTED prediction: an empty
  // cloud must not refresh or replace it, or reopen the sequence memory.
  const auto first = MakeCloud({});
  ASSERT_EQ(Feed(input_, first, snap_, cov_), CloudReject::kNone);
  const auto before = input_.Snapshot();
  const TrajectorySnapshot held = snap_;

  CloudSpec empty;
  empty.n = 0;
  ASSERT_EQ(Feed(input_, MakeCloud(empty), snap_, cov_, kRecvSteady + 40 * kMs),
            CloudReject::kNoTrack);

  const auto after = input_.Snapshot();
  EXPECT_EQ(after.accept_count, before.accept_count);
  EXPECT_EQ(after.diag.accepted_sequence, before.diag.accepted_sequence);
  EXPECT_EQ(after.diag.accepted_generation, before.diag.accepted_generation);
  EXPECT_EQ(after.diag.n, before.diag.n);
  EXPECT_EQ(after.diag.origin_delay_ns, before.diag.origin_delay_ns);
  EXPECT_EQ(after.diag.horizon_ns, before.diag.horizon_ns);
  EXPECT_EQ(after.diag.layout_rebuilds, before.diag.layout_rebuilds);
  EXPECT_EQ(snap_.token.traj_recv_ns, held.token.traj_recv_ns);
  EXPECT_EQ(snap_.token.snapshot_sequence, held.token.snapshot_sequence);
  EXPECT_EQ(snap_.n, held.n);
  EXPECT_TRUE(snap_.valid);

  // The memory: the accepted sequence is still a duplicate afterwards.
  EXPECT_EQ(Feed(input_, first, snap_, cov_), CloudReject::kStaleSequence);
}

TEST(CloudRejectTest, NoTrackIsCountedAndNamedButIsNotADefect) {
  using integrated_bringup::CloudRejectName;
  using integrated_bringup::IsCloudDefect;
  using integrated_bringup::kCloudRejectCount;

  EXPECT_STREQ(CloudRejectName(CloudReject::kNoTrack), "no_track");
  // Appended: the indices stored bags carry for the older values stand.
  EXPECT_EQ(static_cast<std::size_t>(CloudReject::kMalformed), 13U);
  EXPECT_EQ(static_cast<std::size_t>(CloudReject::kNoTrack), 14U);
  EXPECT_EQ(kCloudRejectCount, 15U);

  EXPECT_FALSE(IsCloudDefect(CloudReject::kNone));
  EXPECT_FALSE(IsCloudDefect(CloudReject::kNoTrack));
  for (std::size_t i = 1; i < kCloudRejectCount - 1; ++i) {
    EXPECT_TRUE(IsCloudDefect(static_cast<CloudReject>(i)))
        << CloudRejectName(static_cast<CloudReject>(i));
  }
}

TEST_F(TrajInputTest, RefusesFieldDefects) {
  {
    CloudSpec s;
    s.drop_validity = true;
    const auto msg = MakeCloud(s);
    EXPECT_EQ(Feed(input_, msg, snap_, cov_), CloudReject::kMissingField);
  }
  {
    // Right name, wrong datatype: the bytes would decode to something, which
    // is exactly why the type is checked rather than trusted.
    CloudSpec s;
    s.validity_type = PointField::FLOAT64;
    const auto msg = MakeCloud(s);
    EXPECT_EQ(Feed(input_, msg, snap_, cov_), CloudReject::kFieldType);
  }
  {
    // Right name and type, wrong element count — a 6x6 covariance that is not
    // 36 elements is a different quantity.
    CloudSpec s;
    s.covariance_count = 9;
    const auto msg = MakeCloud(s);
    EXPECT_EQ(Feed(input_, msg, snap_, cov_), CloudReject::kFieldType);
  }
  {
    // A field that would read past the end of its own point. Caught while
    // building the map, so the per-point loop never has to ask.
    auto msg = MakeCloud({});
    for (auto& f : msg.fields) {
      if (f.name == "validity") {
        f.offset = kPointStep;  // one byte past the last valid offset
      }
    }
    EXPECT_EQ(Feed(input_, msg, snap_, cov_), CloudReject::kFieldBounds);
  }
}

TEST_F(TrajInputTest, RefusesAMessageWithAnyPointNotEvaluated) {
  // C-1: the points are one prediction; half of one is not a shorter prediction.
  CloudSpec spec;
  spec.invalid_point = 5;
  const auto msg = MakeCloud(spec);
  EXPECT_EQ(Feed(input_, msg, snap_, cov_), CloudReject::kNotEvaluated);
  EXPECT_EQ(input_.RejectCount(CloudReject::kNotEvaluated), 1U);
}

TEST_F(TrajInputTest, RefusesAMessageWhosePointsDisagreeAboutIdentity) {
  // Identity fields are per-point on the wire but describe the MESSAGE; accepting
  // disagreement would file one track's points under another's.
  CloudSpec spec;
  spec.differing_id_point = 3;
  const auto msg = MakeCloud(spec);
  EXPECT_EQ(Feed(input_, msg, snap_, cov_), CloudReject::kInconsistentId);
}

TEST_F(TrajInputTest, RefusesADuplicateOrOvertakenSnapshot) {
  const auto first = MakeCloud({});
  ASSERT_EQ(Feed(input_, first, snap_, cov_), CloudReject::kNone);

  EXPECT_EQ(Feed(input_, first, snap_, cov_), CloudReject::kStaleSequence);

  CloudSpec older;
  older.sequence = 6;
  const auto overtaken = MakeCloud(older);
  EXPECT_EQ(Feed(input_, overtaken, snap_, cov_), CloudReject::kStaleSequence);
  EXPECT_EQ(input_.RejectCount(CloudReject::kStaleSequence), 2U);

  // The accepted snapshot is untouched by the refusals.
  EXPECT_EQ(snap_.token.snapshot_sequence, 7U);
}

TEST_F(TrajInputTest, ANewTrackMayRestartItsNumbering) {
  // Without it a vision restart goes blind: the new track is below the old one's
  // high-water mark.
  const auto first = MakeCloud({});
  ASSERT_EQ(Feed(input_, first, snap_, cov_), CloudReject::kNone);

  CloudSpec restarted;
  restarted.generation = 43;
  restarted.sequence = 1;
  const auto msg = MakeCloud(restarted);
  EXPECT_EQ(Feed(input_, msg, snap_, cov_), CloudReject::kNone);
  EXPECT_EQ(snap_.token.generation, 43U);
}

TEST_F(TrajInputTest, RefusesAStampFromTheFuture) {
  // A stamp ahead of receipt beyond the tolerance means the clocks disagree, and
  // every derived deadline would inherit it.
  CloudSpec spec;
  spec.origin_delay_ns = -5 * kMs;  // tolerance is 1 ms
  const auto msg = MakeCloud(spec);
  EXPECT_EQ(Feed(input_, msg, snap_, cov_), CloudReject::kFutureStamp);
  // Recorded on refusal too: its distribution shows a drifting clock early.
  EXPECT_EQ(input_.LastDiagnostics().origin_delay_ns, -5 * kMs);
}

TEST_F(TrajInputTest, RefusesNonFiniteAndNonMonotonicContent) {
  // Distinct sequences: the order check runs BEFORE the content check and records
  // what it accepted, so a shared sequence would refuse the second as a duplicate.
  {
    CloudSpec s;
    s.sequence = 10;
    s.nan_point = 4;
    const auto msg = MakeCloud(s);
    EXPECT_EQ(Feed(input_, msg, snap_, cov_), CloudReject::kMalformed);
  }
  {
    CloudSpec s;
    s.sequence = 11;
    s.non_monotonic = true;
    const auto msg = MakeCloud(s);
    EXPECT_EQ(Feed(input_, msg, snap_, cov_), CloudReject::kMalformed);
  }
}

TEST_F(TrajInputTest, ResetForgetsTheSequenceMemory) {
  // Called on re-activation: holding the previous activation's sequence would
  // refuse the new one's first message.
  const auto msg = MakeCloud({});
  ASSERT_EQ(Feed(input_, msg, snap_, cov_), CloudReject::kNone);
  ASSERT_EQ(Feed(input_, msg, snap_, cov_), CloudReject::kStaleSequence);

  input_.Reset();
  EXPECT_EQ(Feed(input_, msg, snap_, cov_), CloudReject::kNone);
}

}  // namespace
