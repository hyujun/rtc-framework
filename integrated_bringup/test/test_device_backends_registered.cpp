// The 3 backend TUs (mujoco_native / ur_driver_native / udp_hand_native) reach
// DeviceBackendRegistry at static init. Failure means the linker stripped the registration
// TUs (--whole-archive missing) or the registry wiring is broken.
#include <rtc_controller_manager/device_backend_registry.hpp>

#include <gtest/gtest.h>

namespace {

void ExpectFactoryBuilds(const char* name) {
  const auto* entry = rtc::DeviceBackendRegistry::Instance().Find(name);
  ASSERT_NE(entry, nullptr) << name;
  ASSERT_TRUE(static_cast<bool>(entry->factory)) << name;
  EXPECT_NE(entry->factory(), nullptr) << name;
}

}  // namespace

TEST(DeviceBackendsRegisteredTest, MujocoNative) {
  ASSERT_NO_FATAL_FAILURE(ExpectFactoryBuilds("mujoco_native"));
}

TEST(DeviceBackendsRegisteredTest, UrDriverNative) {
  ASSERT_NO_FATAL_FAILURE(ExpectFactoryBuilds("ur_driver_native"));
}

TEST(DeviceBackendsRegisteredTest, UdpHandNative) {
  ASSERT_NO_FATAL_FAILURE(ExpectFactoryBuilds("udp_hand_native"));
}

TEST(DeviceBackendsRegisteredTest, AllReportCorrectCapabilities) {
  auto mujoco = rtc::DeviceBackendRegistry::Instance().Create("mujoco_native");
  ASSERT_NE(mujoco, nullptr);
  EXPECT_FALSE(mujoco->HasMotorState());
  // Sensor lane: fingertip geometry_msgs/WrenchStamped subscriptions.
  EXPECT_TRUE(mujoco->HasSensorState());

  auto ur = rtc::DeviceBackendRegistry::Instance().Create("ur_driver_native");
  ASSERT_NE(ur, nullptr);
  EXPECT_FALSE(ur->HasMotorState());
  EXPECT_FALSE(ur->HasSensorState());

  auto hand = rtc::DeviceBackendRegistry::Instance().Create("udp_hand_native");
  ASSERT_NE(hand, nullptr);
  EXPECT_TRUE(hand->HasMotorState());
  EXPECT_TRUE(hand->HasSensorState());
}
