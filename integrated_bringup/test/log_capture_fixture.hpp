#pragma once

// Capturing what the code under test logs, for suites whose only observable is
// a log line. One capture at a time: the rcutils output handler and the line
// store are process-global.

#include <rcutils/logging.h>

#include <algorithm>
#include <atomic>
#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace integrated_bringup::testfx {

/// Keeps the lines of `min_severity`..`max_severity` logged while it lives and
/// restores the previous handler on destruction.
class LogCapture {
 public:
  /// A line is cut at this many characters unless the caller asks otherwise.
  static constexpr std::size_t kDefaultLine = 2047;
  static constexpr std::size_t kWholeLine = std::numeric_limits<std::size_t>::max();

  /// `forward`: also hand every line to the previous handler.
  explicit LogCapture(int min_severity = RCUTILS_LOG_SEVERITY_WARN,
                      int max_severity = RCUTILS_LOG_SEVERITY_FATAL, bool forward = false,
                      std::size_t max_line = kDefaultLine)
      : previous_(rcutils_logging_get_output_handler()) {
    Clear();
    MinSeverity() = min_severity;
    MaxSeverity() = max_severity;
    MaxLine() = max_line;
    Forward() = forward ? previous_ : nullptr;
    rcutils_logging_set_output_handler(&LogCapture::Handler);
  }

  ~LogCapture() { rcutils_logging_set_output_handler(previous_); }

  LogCapture(const LogCapture&) = delete;
  LogCapture& operator=(const LogCapture&) = delete;

  static void Clear() {
    const std::lock_guard<std::mutex> lock(Mutex());
    Lines().clear();
  }

  /// Captured lines of `severity` containing every needle.
  [[nodiscard]] static std::vector<std::string> Matching(int severity,
                                                         const std::vector<std::string>& needles) {
    const std::lock_guard<std::mutex> lock(Mutex());
    std::vector<std::string> hits;
    for (const auto& [sev, text] : Lines()) {
      if (sev != severity) {
        continue;
      }
      const bool all = std::all_of(needles.begin(), needles.end(), [&text](const auto& needle) {
        return text.find(needle) != std::string::npos;
      });
      if (all) {
        hits.push_back(text);
      }
    }
    return hits;
  }

  /// Whether a captured line of any severity contains `needle`.
  [[nodiscard]] static bool Said(const std::string& needle) { return !Containing(needle).empty(); }

  [[nodiscard]] static std::vector<std::string> Containing(const std::string& needle) {
    const std::lock_guard<std::mutex> lock(Mutex());
    std::vector<std::string> hits;
    for (const auto& [sev, text] : Lines()) {
      if (text.find(needle) != std::string::npos) {
        hits.push_back(text);
      }
    }
    return hits;
  }

  [[nodiscard]] static std::string All() {
    const std::lock_guard<std::mutex> lock(Mutex());
    std::string out;
    for (const auto& [sev, text] : Lines()) {
      out += text + "\n";
    }
    return out;
  }

 private:
  static void Handler(const rcutils_log_location_t* location, int severity, const char* name,
                      rcutils_time_point_value_t timestamp, const char* format, va_list* args) {
    if (severity >= MinSeverity() && severity <= MaxSeverity()) {
      va_list sizing;
      va_copy(sizing, *args);
      const int n = std::vsnprintf(nullptr, 0, format, sizing);
      va_end(sizing);
      if (n > 0) {
        const std::size_t length = std::min(static_cast<std::size_t>(n), MaxLine().load());
        std::string text(length + 1, '\0');
        va_list copy;
        va_copy(copy, *args);
        std::vsnprintf(text.data(), text.size(), format, copy);
        va_end(copy);
        text.resize(length);
        const std::lock_guard<std::mutex> lock(Mutex());
        Lines().emplace_back(severity, std::move(text));
      }
    }
    if (Forward() != nullptr) {
      va_list forwarded;
      va_copy(forwarded, *args);
      Forward().load()(location, severity, name, timestamp, format, &forwarded);
      va_end(forwarded);
    }
  }

  static std::vector<std::pair<int, std::string>>& Lines() {
    static std::vector<std::pair<int, std::string>> lines;
    return lines;
  }

  static std::mutex& Mutex() {
    static std::mutex m;
    return m;
  }

  static std::atomic<int>& MinSeverity() {
    static std::atomic<int> severity{RCUTILS_LOG_SEVERITY_WARN};
    return severity;
  }

  static std::atomic<int>& MaxSeverity() {
    static std::atomic<int> severity{RCUTILS_LOG_SEVERITY_FATAL};
    return severity;
  }

  static std::atomic<std::size_t>& MaxLine() {
    static std::atomic<std::size_t> length{kDefaultLine};
    return length;
  }

  static std::atomic<rcutils_logging_output_handler_t>& Forward() {
    static std::atomic<rcutils_logging_output_handler_t> handler{nullptr};
    return handler;
  }

  rcutils_logging_output_handler_t previous_;
};

}  // namespace integrated_bringup::testfx
