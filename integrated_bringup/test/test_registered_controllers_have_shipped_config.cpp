// The registry ⟷ shipped-config contract.
//
// Every registered controller is instantiated on every profile, so a profile
// shipping no YAML for one must mean either built-in defaults (#196 D2) or
// ControllerEntry::config_required (the CM skips it). A controller that refuses
// an absent config yet is registered plain takes the whole bring-up down.
// Profiles come from the config tree and controllers from the live registry, so
// new ones are covered. Config adequacy is test_demo_wbc_config_lint.cpp's job.
//
// No "LoadConfig({}) throws" probe: without a URDF it throws from arm-model
// construction and misclassifies. Also, in yaml-cpp an absent file gives a
// truthy Null node while a missing key is falsy, so `if (!cfg)` guards fire on
// the typo case, not the absent-file case.

#include "rtc_controller_interface/controller_registry.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <set>
#include <string>

#ifndef RTC_DEMO_SHARED_CONFIG_DIR
#error "RTC_DEMO_SHARED_CONFIG_DIR must be defined by CMake"
#endif

namespace {

// Profiles are discovered, never listed.
std::set<std::string> DiscoverProfiles() {
  std::set<std::string> profiles;
  for (const auto& dir : std::filesystem::directory_iterator(RTC_DEMO_SHARED_CONFIG_DIR)) {
    if (dir.is_directory() && std::filesystem::exists(dir.path() / "controllers")) {
      profiles.insert(dir.path().filename().string());
    }
  }
  return profiles;
}

bool ProfileShips(const std::string& profile, const rtc::ControllerEntry& entry) {
  const std::filesystem::path path = std::filesystem::path(RTC_DEMO_SHARED_CONFIG_DIR) / profile /
                                     "controllers" /
                                     (entry.config_subdir + entry.config_key + ".yaml");
  return std::filesystem::exists(path);
}

// Canaries: an empty registry (a --whole-archive regression) or profile set
// satisfies every assertion below vacuously.

TEST(RegisteredControllerConfig, TheRegistryIsActuallyPopulated) {
  const auto& entries = rtc::ControllerRegistry::Instance().GetEntries();
  ASSERT_FALSE(entries.empty())
      << "controller registry is empty — the --whole-archive link flag on this test target "
         "regressed, and every assertion in this file would pass vacuously";

  bool found_inference = false;
  for (const auto& entry : entries) {
    if (entry.config_key == "demo_inference_controller") {
      found_inference = true;
    }
  }
  EXPECT_TRUE(found_inference) << "demo_inference_controller is not registered; either it was "
                                  "removed (update this canary) or its TU was stripped";
}

TEST(RegisteredControllerConfig, ProfilesAreDiscoverable) {
  const auto profiles = DiscoverProfiles();
  ASSERT_FALSE(profiles.empty()) << "no profile directories under " << RTC_DEMO_SHARED_CONFIG_DIR;
  for (const auto& profile : profiles) {
    EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(RTC_DEMO_SHARED_CONFIG_DIR) /
                                        profile / "controllers" / "demo_shared.yaml"))
        << profile << " has a controllers/ directory but no demo_shared.yaml — discovery is "
        << "picking up something that is not a robot profile";
  }
}

TEST(RegisteredControllerConfig, ThePathCheckTellsShippedFromUnshipped) {
  // ProfileShips matching nothing or everything would leave the contract
  // vacuous. Planted keys, independent of which YAMLs ship.
  const auto& entries = rtc::ControllerRegistry::Instance().GetEntries();
  ASSERT_FALSE(entries.empty());
  rtc::ControllerEntry probe = entries.front();
  probe.config_subdir.clear();
  for (const auto& profile : DiscoverProfiles()) {
    probe.config_key = "demo_shared";  // every profile has it (ProfilesAreDiscoverable)
    EXPECT_TRUE(ProfileShips(profile, probe)) << profile;
    probe.config_key = "no_such_controller";
    EXPECT_FALSE(ProfileShips(profile, probe)) << profile;
  }
}

// The contract.

TEST(RegisteredControllerConfig, AnUnshippedControllerMustBeRegisteredAsRequiringConfig) {
  const auto profiles = DiscoverProfiles();
  for (const auto& entry : rtc::ControllerRegistry::Instance().GetEntries()) {
    if (entry.config_required) {
      continue;  // skipped where unshipped — that is the sanctioned meaning
    }
    for (const auto& profile : profiles) {
      EXPECT_TRUE(ProfileShips(profile, entry))
          << "profile '" << profile << "' ships no controllers/" << entry.config_subdir
          << entry.config_key << ".yaml, and '" << entry.config_key
          << "' is registered with RTC_REGISTER_CONTROLLER.\n"
             "That is only safe if the controller runs on built-in defaults (issue #196 D2). "
             "If it refuses an absent config — as a policy controller must — the CM fails its "
             "PreConfigure and the D1 checkpoint refuses EVERY controller on this robot.\n"
             "Fix by shipping the YAML, or by registering it with "
             "RTC_REGISTER_CONTROLLER_REQUIRING_CONFIG so the CM skips it here.";
    }
  }
}

TEST(RegisteredControllerConfig, EveryRequiredConfigControllerIsShippedSomewhere) {
  // The other direction: a config_required controller no profile configures is
  // silently skipped on every robot.
  const auto profiles = DiscoverProfiles();
  for (const auto& entry : rtc::ControllerRegistry::Instance().GetEntries()) {
    if (!entry.config_required) {
      continue;
    }
    bool shipped_anywhere = false;
    for (const auto& profile : profiles) {
      if (ProfileShips(profile, entry)) {
        shipped_anywhere = true;
      }
    }
    EXPECT_TRUE(shipped_anywhere)
        << "'" << entry.config_key
        << "' requires a config file and NO profile ships one, so it is skipped everywhere and "
           "cannot run on any robot";
  }
}

}  // namespace
