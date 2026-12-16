/*
 * PostprocessingRateLimiter.hpp
 *
 * Caps how often the raw map is postprocessed. The mapper publishes after every point
 * cloud (and on its update timer), so without a cap an expensive pipeline would run at
 * the sum of the sensor rates.
 */

#pragma once

#include <cstdint>
#include <mutex>

namespace elevation_mapping {

class PostprocessingRateLimiter {
 public:
  /**
   * @param maxRate Maximum postprocessing rate [Hz]. 0 or less disables the cap.
   */
  explicit PostprocessingRateLimiter(double maxRate)
      : minPeriodNs_(maxRate > 0.0 ? static_cast<int64_t>(1e9 / maxRate) : 0) {}

  /**
   * Takes the slot if at least one period has passed since the last accepted run.
   * A clock that jumps back (sim time restarted, bag looped) is accepted and restarts the count.
   * @param nowNs Current time [ns].
   * @return true if the caller may postprocess now.
   */
  bool tryAcquire(int64_t nowNs) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (minPeriodNs_ > 0 && hasRun_ && nowNs >= lastRunNs_ && nowNs - lastRunNs_ < minPeriodNs_) {
      return false;
    }
    previousRunNs_ = lastRunNs_;
    previousHasRun_ = hasRun_;
    lastRunNs_ = nowNs;
    hasRun_ = true;
    return true;
  }

  /**
   * Gives back the slot of the last tryAcquire(), when the run it allowed did not happen
   * (e.g. the postprocessing worker was busy), so the next update can retry right away.
   */
  void release() {
    std::lock_guard<std::mutex> lock(mutex_);
    lastRunNs_ = previousRunNs_;
    hasRun_ = previousHasRun_;
  }

 private:
  const int64_t minPeriodNs_;
  std::mutex mutex_;
  int64_t lastRunNs_{0};
  int64_t previousRunNs_{0};
  bool hasRun_{false};
  bool previousHasRun_{false};
};

}  // namespace elevation_mapping
