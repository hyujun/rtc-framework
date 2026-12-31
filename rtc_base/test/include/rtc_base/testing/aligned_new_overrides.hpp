// ── Aligned `operator new` for the allocation gates (test-only) ──────────────
// A gate that replaces only `operator new(size_t)` does not see an over-aligned
// type: since C++17 `new T` with alignof(T) > __STDCPP_DEFAULT_NEW_ALIGNMENT__
// (16 on x86-64) calls `operator new(size_t, align_val_t)`, and the library's
// own version of it goes straight to aligned_alloc. Which types are over-aligned
// is a build matter — Eigen's fixed-size types are 16-aligned in an SSE2 build
// and 32-aligned in an AVX one — so a gate without these overloads reads zero on
// one build for an allocation it counts on the other.
//
// RTC_TESTING_DEFINE_ALIGNED_NEW(on_new, on_delete) defines the aligned
// new / delete overloads next to the gate's own unaligned ones. `on_new` and
// `on_delete` are the statements the gate runs per call (its counter); pass
// `static_cast<void>(0)` for nothing.
//
// CONTRACT
//  1. Use it at global scope in the one translation unit that defines the
//     binary's `operator new(size_t)`; it defines non-inline functions, so a
//     second use in the binary is a link error.
//  2. The memory comes from aligned_alloc and goes back through free, so it
//     pairs with a malloc-backed gate and is counted by malloc_gate.hpp too.
#pragma once

#include <cstddef>
#include <cstdlib>
#include <new>

namespace rtc::testing::detail {

[[nodiscard]] inline void* AlignedAllocOrThrow(std::size_t size, std::align_val_t alignment) {
  const auto a = static_cast<std::size_t>(alignment);
  // aligned_alloc wants a multiple of the alignment; size 0 must give a unique pointer.
  const std::size_t rounded = size == 0 ? a : (size + a - 1) / a * a;
  void* p = rounded < size ? nullptr : std::aligned_alloc(a, rounded);
  if (p == nullptr) {
    throw std::bad_alloc{};
  }
  return p;
}

}  // namespace rtc::testing::detail

#define RTC_TESTING_DEFINE_ALIGNED_NEW(on_new, on_delete)                   \
  void* operator new(std::size_t size, std::align_val_t alignment) {        \
    on_new;                                                                 \
    return ::rtc::testing::detail::AlignedAllocOrThrow(size, alignment);    \
  }                                                                         \
  void* operator new[](std::size_t size, std::align_val_t alignment) {      \
    on_new;                                                                 \
    return ::rtc::testing::detail::AlignedAllocOrThrow(size, alignment);    \
  }                                                                         \
  void operator delete(void* p, std::align_val_t) noexcept {                \
    on_delete;                                                              \
    std::free(p);                                                           \
  }                                                                         \
  void operator delete[](void* p, std::align_val_t) noexcept {              \
    on_delete;                                                              \
    std::free(p);                                                           \
  }                                                                         \
  void operator delete(void* p, std::size_t, std::align_val_t) noexcept {   \
    on_delete;                                                              \
    std::free(p);                                                           \
  }                                                                         \
  void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { \
    on_delete;                                                              \
    std::free(p);                                                           \
  }                                                                         \
  static_assert(true, "a semicolon follows the macro")
