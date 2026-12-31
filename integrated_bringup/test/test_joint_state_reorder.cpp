// Tests for the fixed-capacity JointStateReorder helper (issue #156).
//
// Pins: named (shuffled) / un-named / unknown-joint / empty-ref / over-capacity
// content with num_channels clamped to kMaxDeviceChannels (the RT loop copy_n's
// that many elements); allocation-freedom (both run in the rt_callback lane),
// by a TU-global operator new counter; per-slot freshness, so the F5 gate
// refuses a device with holes inside the model width (#284, case 5); and the
// same per LANE (#446), where a short velocity lane must leave the POSITIONS
// verdict untouched while failing the velocity one.

#include "integrated_bringup/backends/joint_state_reorder.hpp"
#include "rtc_base/testing/aligned_new_overrides.hpp"
#include "rtc_controller_interface/device_readability.hpp"
#include "rtc_controller_manager/device_state_cache.hpp"

#include <sensor_msgs/msg/joint_state.hpp>

#include <gtest/gtest.h>

#include <atomic>
#include <cstdlib>
#include <new>
#include <string>
#include <vector>

// The DeviceState fields the F5 gate reads, lifted off a freshly written cache,
// so a producer test asserts the VERDICT the consumer reaches (#284). Not a
// stand-in for RtControllerNode's cache→state copy, which has its own test
// (PerSlotFreshnessReachesTheControllerUnclipped in rtc_controller_manager).
namespace {
rtc::DeviceState GateViewOf(const rtc::DeviceStateCache& ds) {
  rtc::DeviceState dev;
  dev.valid = ds.valid;
  dev.num_channels = ds.num_channels;
  dev.hole_mask = ds.hole_mask;
  dev.velocity_hole_mask = ds.velocity_hole_mask;
  dev.effort_hole_mask = ds.effort_hole_mask;
  return dev;
}
}  // namespace

// TU-global allocation counter: the plain (non-aligned) new/delete pair,
// all on std::malloc/std::free. GCC reports the pair as -Wmismatched-new-delete
// (false positive), so CMakeLists.txt passes -Wno-mismatched-new-delete.
namespace {
std::atomic<std::size_t> g_alloc_count{0};
}  // namespace

void* operator new(std::size_t size) {
  g_alloc_count.fetch_add(1, std::memory_order_relaxed);
  if (void* p = std::malloc(size))
    return p;
  throw std::bad_alloc();
}

void* operator new[](std::size_t size) {
  g_alloc_count.fetch_add(1, std::memory_order_relaxed);
  if (void* p = std::malloc(size))
    return p;
  throw std::bad_alloc();
}

void operator delete(void* p) noexcept {
  std::free(p);
}

void operator delete[](void* p) noexcept {
  std::free(p);
}

void operator delete(void* p, std::size_t) noexcept {
  std::free(p);
}

void operator delete[](void* p, std::size_t) noexcept {
  std::free(p);
}

RTC_TESTING_DEFINE_ALIGNED_NEW(g_alloc_count.fetch_add(1, std::memory_order_relaxed),
                               static_cast<void>(0));

namespace {

constexpr auto kCap = static_cast<std::size_t>(rtc::kMaxDeviceChannels);

sensor_msgs::msg::JointState MakeMsg(const std::vector<std::string>& names,
                                     const std::vector<double>& pos,
                                     const std::vector<double>& vel = {},
                                     const std::vector<double>& eff = {}) {
  sensor_msgs::msg::JointState msg;
  msg.name = names;
  msg.position = pos;
  msg.velocity = vel;
  msg.effort = eff;
  return msg;
}

// 1. Named, shuffled: map[msg_idx] == device slot of that joint name.
TEST(BuildJointStateReorder, NamedShuffled_MapsToDeviceOrder) {
  rtc::JointStateReorder r;
  BuildJointStateReorder({"j2", "j0", "j1"}, {"j0", "j1", "j2"}, r);
  ASSERT_EQ(r.size, 3);
  EXPECT_EQ(r.map[0], 2);
  EXPECT_EQ(r.map[1], 0);
  EXPECT_EQ(r.map[2], 1);
}

// 2. Unknown joint name → -1 (slot skipped at write time).
TEST(BuildJointStateReorder, UnknownName_MarksMinusOne) {
  rtc::JointStateReorder r;
  BuildJointStateReorder({"j0", "ghost", "j2"}, {"j0", "j1", "j2"}, r);
  ASSERT_EQ(r.size, 3);
  EXPECT_EQ(r.map[0], 0);
  EXPECT_EQ(r.map[1], -1);
  EXPECT_EQ(r.map[2], 2);
}

// 3. Empty reference (joint_command_names unset) → size stays 0 (identity).
TEST(BuildJointStateReorder, EmptyRef_LeavesIdentity) {
  rtc::JointStateReorder r;
  BuildJointStateReorder({"j0", "j1"}, {}, r);
  EXPECT_EQ(r.size, 0);
}

// 4. More message names than capacity → clamped, no out-of-bounds.
TEST(BuildJointStateReorder, OverCapacity_ClampsToMaxDeviceChannels) {
  std::vector<std::string> names;
  std::vector<std::string> ref;
  for (std::size_t i = 0; i < kCap + 6; ++i)
    names.push_back("j" + std::to_string(i));
  for (std::size_t i = 0; i < kCap; ++i)
    ref.push_back("j" + std::to_string(i));

  rtc::JointStateReorder r;
  BuildJointStateReorder(names, ref, r);
  ASSERT_EQ(r.size, rtc::kMaxDeviceChannels);
  EXPECT_EQ(r.map[0], 0);
  EXPECT_EQ(r.map[kCap - 1], static_cast<int>(kCap - 1));
}

// 5. Reordered write: values land in device-slot order; an unknown slot keeps
//    its previous cache value.
TEST(WriteJointStateToCache, WithReorder_PlacesByDeviceSlot) {
  rtc::JointStateReorder r;
  BuildJointStateReorder({"j2", "ghost", "j1"}, {"j0", "j1", "j2"}, r);

  const auto msg =
      MakeMsg({"j2", "ghost", "j1"}, {12.0, 99.0, 11.0}, {22.0, 99.0, 21.0}, {32.0, 99.0, 31.0});
  rtc::DeviceStateCache ds{};
  ds.positions[0] = -5.0;  // untouched slot sentinel (j0 absent from msg)

  WriteJointStateToCache(msg, r, ds);

  EXPECT_TRUE(ds.valid);
  EXPECT_EQ(ds.num_channels, 3);
  EXPECT_DOUBLE_EQ(ds.positions[0], -5.0);  // no source → keeps sentinel
  EXPECT_DOUBLE_EQ(ds.positions[1], 11.0);
  EXPECT_DOUBLE_EQ(ds.positions[2], 12.0);
  EXPECT_DOUBLE_EQ(ds.velocities[1], 21.0);
  EXPECT_DOUBLE_EQ(ds.velocities[2], 22.0);
  EXPECT_DOUBLE_EQ(ds.efforts[1], 31.0);
  EXPECT_DOUBLE_EQ(ds.efforts[2], 32.0);

  // #284: hole_mask records that slot 0 is untouched, without which
  // `num_channels == 3 >= nv` would pass the F5 gate on a sentinel.
  EXPECT_EQ(ds.hole_mask & 0b111U, 0b001U);
  // The device is judged unusable at 3 channels; fails if the producer is
  // deleted.
  EXPECT_FALSE(rtc::IsDeviceReadable(GateViewOf(ds), 3));
  EXPECT_TRUE(rtc::IsGateClosedByHoles(GateViewOf(ds), 3));
  EXPECT_EQ(0, rtc::FirstHoleSlot(GateViewOf(ds), 3));
  // Any width reaching slot 0 is holed; a width of 0 (degrade) stays open.
  EXPECT_TRUE(rtc::IsDeviceReadable(GateViewOf(ds), 0));
}

// 5b. Freshness is about THIS message: the mask is ASSIGNED per call, so a
//     narrower follow-up retires slots the wider one filled. The IsDeviceReadable
//     (…, 3) line is not the sensor (num_channels narrows in lockstep and closes
//     that gate anyway); only the mask says WHICH slot is stale and that the
//     narrower model is still served. Case 5 is where the mask alone closes it.
TEST(WriteJointStateToCache, NarrowingMessageRetiresPreviouslyWrittenSlots) {
  rtc::JointStateReorder r;
  BuildJointStateReorder({"j0", "j1", "j2"}, {"j0", "j1", "j2"}, r);

  rtc::DeviceStateCache ds{};
  WriteJointStateToCache(MakeMsg({"j0", "j1", "j2"}, {1.0, 2.0, 3.0}), r, ds);
  ASSERT_EQ(ds.hole_mask & 0b111U, 0U);
  ASSERT_TRUE(rtc::IsDeviceReadable(GateViewOf(ds), 3));

  // Same map, only the first two names: slot 2 keeps a stale 3.0.
  WriteJointStateToCache(MakeMsg({"j0", "j1"}, {1.5, 2.5}), r, ds);

  EXPECT_DOUBLE_EQ(ds.positions[2], 3.0);
  EXPECT_EQ(ds.hole_mask & 0b111U, 0b100U);
  EXPECT_FALSE(rtc::IsDeviceReadable(GateViewOf(ds), 3));
  EXPECT_EQ(2, rtc::FirstHoleSlot(GateViewOf(ds), 3));
  // The narrower model is still served — slots 0..1 did arrive this message.
  EXPECT_TRUE(rtc::IsDeviceReadable(GateViewOf(ds), 2));
}

// 6. Identity write (size == 0): direct copy, shorter lanes fill what arrived.
TEST(WriteJointStateToCache, IdentityWhenNoReorder_PartialLanes) {
  const rtc::JointStateReorder r{};                       // size == 0
  const auto msg = MakeMsg({}, {1.0, 2.0, 3.0}, {10.0});  // no effort lane

  rtc::DeviceStateCache ds{};
  WriteJointStateToCache(msg, r, ds);

  EXPECT_TRUE(ds.valid);
  EXPECT_EQ(ds.num_channels, 3);
  EXPECT_DOUBLE_EQ(ds.positions[0], 1.0);
  EXPECT_DOUBLE_EQ(ds.positions[2], 3.0);
  EXPECT_DOUBLE_EQ(ds.velocities[0], 10.0);
  EXPECT_DOUBLE_EQ(ds.velocities[1], 0.0);
  EXPECT_DOUBLE_EQ(ds.efforts[0], 0.0);

  // #446: the three lanes are three prefixes, and each says so. Slot 1's 0.0
  // velocity above is indistinguishable from a stopped joint unless asked.
  EXPECT_EQ(ds.hole_mask & 0b111U, 0b000U);           // q: all three arrived
  EXPECT_EQ(ds.velocity_hole_mask & 0b111U, 0b110U);  // q_dot: only slot 0
  EXPECT_EQ(ds.effort_hole_mask & 0b111U, 0b111U);    // tau: none

  const rtc::DeviceState dev = GateViewOf(ds);
  // The position gate is unaffected …
  EXPECT_TRUE(rtc::IsDeviceReadable(dev, 3));
  EXPECT_TRUE(rtc::IsLaneReadable(dev, rtc::StateLane::kPosition, 3));
  // … and a lane consumer gets the answer it cannot give.
  EXPECT_FALSE(rtc::IsLaneReadable(dev, rtc::StateLane::kVelocity, 3));
  EXPECT_FALSE(rtc::IsLaneReadable(dev, rtc::StateLane::kEffort, 3));
  // Per-slot, not per-device: a one-channel velocity consumer is served.
  EXPECT_TRUE(rtc::IsLaneReadable(dev, rtc::StateLane::kVelocity, 1));
  EXPECT_FALSE(rtc::IsLaneReadable(dev, rtc::StateLane::kVelocity, 2));
}

// 6b. #446, reorder path: the lanes are not prefixes here — a short velocity
//     lane holes the slot the MAP chooses, not the tail.
TEST(WriteJointStateToCache, WithReorder_ShortVelocityLaneHolesTheMappedSlot) {
  rtc::JointStateReorder r;
  BuildJointStateReorder({"j2", "j1", "j0"}, {"j0", "j1", "j2"}, r);

  // Wire j2, j1, j0 → device slots 2, 1, 0. Two velocity entries reach slots 2
  // and 1; the hole is slot 0, the FIRST device slot.
  const auto msg = MakeMsg({"j2", "j1", "j0"}, {12.0, 11.0, 10.0}, {22.0, 21.0});
  rtc::DeviceStateCache ds{};
  ds.velocities[0] = -7.0;  // sentinel: nothing may write this slot

  WriteJointStateToCache(msg, r, ds);

  EXPECT_DOUBLE_EQ(ds.velocities[0], -7.0);
  EXPECT_DOUBLE_EQ(ds.velocities[1], 21.0);
  EXPECT_DOUBLE_EQ(ds.velocities[2], 22.0);
  EXPECT_EQ(ds.hole_mask & 0b111U, 0b000U);
  EXPECT_EQ(ds.velocity_hole_mask & 0b111U, 0b001U);

  const rtc::DeviceState dev = GateViewOf(ds);
  EXPECT_TRUE(rtc::IsDeviceReadable(dev, 3));
  EXPECT_FALSE(rtc::IsLaneReadable(dev, rtc::StateLane::kVelocity, 3));
  // A head hole is seen by every non-degenerate width, unlike case 6's tail
  // hole: only the per-slot mask tells them apart.
  EXPECT_FALSE(rtc::IsLaneReadable(dev, rtc::StateLane::kVelocity, 1));
  EXPECT_TRUE(rtc::IsLaneReadable(dev, rtc::StateLane::kVelocity, 0));
}

// 6c. #446: lane masks are ASSIGNED per message too, so dropping a lane retires
//     it (a driver sending effort once must not stay certified fresh).
TEST(WriteJointStateToCache, DroppingALaneRetiresIt) {
  const rtc::JointStateReorder r{};  // identity path
  rtc::DeviceStateCache ds{};

  WriteJointStateToCache(MakeMsg({}, {1.0, 2.0}, {3.0, 4.0}, {5.0, 6.0}), r, ds);
  ASSERT_EQ(ds.effort_hole_mask & 0b11U, 0b00U);
  ASSERT_TRUE(rtc::IsLaneReadable(GateViewOf(ds), rtc::StateLane::kEffort, 2));

  // Same width in q, effort now absent. The values stay — that is the point.
  WriteJointStateToCache(MakeMsg({}, {1.5, 2.5}, {3.5, 4.5}), r, ds);

  EXPECT_DOUBLE_EQ(ds.efforts[0], 5.0);
  EXPECT_DOUBLE_EQ(ds.efforts[1], 6.0);
  EXPECT_EQ(ds.effort_hole_mask & 0b11U, 0b11U);
  EXPECT_TRUE(rtc::IsDeviceReadable(GateViewOf(ds), 2));
  EXPECT_TRUE(rtc::IsLaneReadable(GateViewOf(ds), rtc::StateLane::kVelocity, 2));
  EXPECT_FALSE(rtc::IsLaneReadable(GateViewOf(ds), rtc::StateLane::kEffort, 2));
}

// 7. Oversized message: num_channels clamps to kMaxDeviceChannels so the RT
//    loop's copy_n stays in bounds.
TEST(WriteJointStateToCache, OverCapacity_ClampsNumChannels) {
  const rtc::JointStateReorder r{};
  std::vector<double> pos(kCap + 6, 0.0);
  pos[kCap - 1] = 7.0;
  const auto msg = MakeMsg({}, pos);

  rtc::DeviceStateCache ds{};
  WriteJointStateToCache(msg, r, ds);

  EXPECT_EQ(ds.num_channels, rtc::kMaxDeviceChannels);
  EXPECT_DOUBLE_EQ(ds.positions[kCap - 1], 7.0);
}

// 8. Allocation guard: build + write must not touch the heap (RT callback
//    rule). Sampled around the calls only.
TEST(JointStateReorderRtGuard, BuildAndWrite_AllocationFree) {
  const std::vector<std::string> ref = {"j0", "j1", "j2", "j3", "j4", "j5"};
  const auto msg = MakeMsg({"j5", "j4", "j3", "j2", "j1", "j0"}, {5.0, 4.0, 3.0, 2.0, 1.0, 0.0},
                           {50.0, 40.0, 30.0, 20.0, 10.0, 0.0});
  rtc::JointStateReorder r;
  rtc::DeviceStateCache ds{};

  const std::size_t before = g_alloc_count.load(std::memory_order_relaxed);
  BuildJointStateReorder(msg.name, ref, r);
  WriteJointStateToCache(msg, r, ds);
  const std::size_t after = g_alloc_count.load(std::memory_order_relaxed);

  EXPECT_EQ(after - before, 0U) << "reorder helpers allocated on the RT lane";
  ASSERT_EQ(r.size, 6);
  // Reversed names: an identity copy would give positions[0] == 5.0.
  EXPECT_DOUBLE_EQ(ds.positions[0], 0.0);
  EXPECT_DOUBLE_EQ(ds.positions[5], 5.0);
}

}  // namespace
