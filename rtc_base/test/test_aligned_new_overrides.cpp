// RT-1 gate completeness: an allocation of an over-aligned type is counted.
// C++17 sends it to operator new(size_t, align_val_t), which a gate that
// replaces only operator new(size_t) never sees.

#include "rtc_base/testing/aligned_new_overrides.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace {

int g_news = 0;
int g_deletes = 0;

}  // namespace

RTC_TESTING_DEFINE_ALIGNED_NEW(++g_news, ++g_deletes);

namespace {

struct alignas(64) Wide {
  double v[3];
};

static_assert(alignof(Wide) > __STDCPP_DEFAULT_NEW_ALIGNMENT__);

bool Aligned(const void* p) {
  return reinterpret_cast<std::uintptr_t>(p) % alignof(Wide) == 0;
}

TEST(AlignedNewOverrides, CountsObjectsArraysAndContainersOfAnOverAlignedType) {
  g_news = 0;
  g_deletes = 0;
  {
    const auto one = std::make_unique<Wide>();
    const auto many = std::make_unique<Wide[]>(5);
    const std::vector<Wide> held(3);
    EXPECT_TRUE(Aligned(one.get()));
    EXPECT_TRUE(Aligned(many.get()));
    EXPECT_TRUE(Aligned(held.data()));
    EXPECT_EQ(g_news, 3);
    EXPECT_EQ(g_deletes, 0);
  }
  EXPECT_EQ(g_deletes, 3);
}

}  // namespace
