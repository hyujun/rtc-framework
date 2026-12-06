// Shared test-only helper: make thread creation fail on purpose, for the cases
// that check what a Start() leaves behind when its std::jthread cannot be
// created (pthread_create → EAGAIN → std::system_error).
//
// Lowering this process's soft RLIMIT_NPROC to 1 does it: the kernel compares
// the limit with the number of tasks the real user already runs, so every
// clone() is refused while the limit is down. Lowering a soft limit is always
// permitted and the hard limit is untouched, so the restore always succeeds.
//
// The limit is process-wide: keep exactly one call under it, and nothing that
// could spawn a thread on another thread meanwhile. A death test must lower it
// inside the child — lowered in the parent, it refuses the death test's own
// fork.
//
// A process with CAP_SYS_RESOURCE or CAP_SYS_ADMIN (root has both) is exempt,
// and then nothing fails. NprocLimitBites() asks the kernel instead of guessing
// from the uid; a case that gets false must record NOT_EVALUATED and skip,
// never pass, because the failure path was not exercised.
//
// Never installed: like wait_until.hpp, it lives under test/include and
// sibling packages reach it through rtc_base_add_test_includes(<target>).
#ifndef RTC_BASE_TESTING_RLIMIT_NPROC_GUARD_HPP_
#define RTC_BASE_TESTING_RLIMIT_NPROC_GUARD_HPP_

#include <sys/resource.h>

#include <system_error>
#include <thread>

namespace rtc::testing {

/// Lowers the soft RLIMIT_NPROC for its lifetime and restores the saved limit
/// on every exit path (including a fatal ASSERT). Restore() ends the window
/// early; it is idempotent.
class ScopedNprocLimit {
 public:
  explicit ScopedNprocLimit(rlim_t soft = 1) noexcept
      : lowered_(::getrlimit(RLIMIT_NPROC, &saved_) == 0) {
    if (lowered_) {
      rlimit lowered = saved_;
      lowered.rlim_cur = soft;
      lowered_ = ::setrlimit(RLIMIT_NPROC, &lowered) == 0;
    }
  }

  ~ScopedNprocLimit() { Restore(); }

  ScopedNprocLimit(const ScopedNprocLimit&) = delete;
  ScopedNprocLimit& operator=(const ScopedNprocLimit&) = delete;
  ScopedNprocLimit(ScopedNprocLimit&&) = delete;
  ScopedNprocLimit& operator=(ScopedNprocLimit&&) = delete;

  /// True while the lowered limit is in force.
  [[nodiscard]] bool Lowered() const noexcept { return lowered_; }

  void Restore() noexcept {
    if (lowered_) {
      static_cast<void>(::setrlimit(RLIMIT_NPROC, &saved_));
      lowered_ = false;
    }
  }

 private:
  rlimit saved_{};
  bool lowered_{false};
};

/// Whether a lowered RLIMIT_NPROC actually refuses thread creation in this
/// process: tries one std::thread under the limit. False on a privileged host
/// (or if the limit cannot be lowered) — the caller records NOT_EVALUATED.
/// Spawns at most one short thread; call it before the case's own window.
[[nodiscard]] inline bool NprocLimitBites() {
  ScopedNprocLimit limit;
  if (!limit.Lowered()) {
    return false;
  }
  try {
    std::thread probe([] {});
    limit.Restore();
    probe.join();
    return false;
  } catch (const std::system_error&) {
    return true;
  }
}

}  // namespace rtc::testing

#endif  // RTC_BASE_TESTING_RLIMIT_NPROC_GUARD_HPP_
