/*
 * PostprocessingRateLimiter.hpp
 *
 * Caps how often the raw map is postprocessed. The mapper publishes after every point
 * cloud (and on its update timer), so without a cap an expensive pipeline would run at
 * the sum of the sensor rates.
 *
 * Runs follow a fixed schedule (one slot per period) instead of "one period since the last
 * run": runs can only start when a cloud arrives, so the second rule loses part of a cloud
 * period on every run (10 Hz clouds and a 5 Hz cap gave ~3.5-4 Hz). A cloud up to a quarter
 * of a period early takes the slot, so the average rate reaches the cap without exceeding it.
 */

#pragma once

#include <cstdint>
#include <mutex>

namespace elevation_mapping {

class PostprocessingRateLimiter {
 public:
  /**
   * @param maxRate Maximum average postprocessing rate [Hz]. 0 or less disables the cap.
   */
  explicit PostprocessingRateLimiter(double maxRate)
      : periodNs_(maxRate > 0.0 ? static_cast<int64_t>(1e9 / maxRate) : 0), slackNs_(periodNs_ / 4) {}

  /**
   * Takes the slot if the next scheduled run is due (within a quarter period) and the last run
   * is at least three quarters of a period ago. A run more than a period late restarts the
   * schedule from now, so missed slots are not made up in a burst. A clock that jumps back
   * (sim time restarted, bag looped) is accepted and restarts the schedule.
   * @param nowNs Current time [ns].
   * @return true if the caller may postprocess now.
   */
  bool tryAcquire(int64_t nowNs) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (periodNs_ <= 0) {
      return true;
    }
    const bool restart = !state_.hasRun || nowNs < state_.lastRunNs;
    if (!restart && (nowNs < state_.nextDueNs - slackNs_ || nowNs - state_.lastRunNs < periodNs_ - slackNs_)) {
      return false;
    }
    previous_ = state_;
    const bool behind = !restart && nowNs > state_.nextDueNs + periodNs_;
    state_.nextDueNs = (restart || behind) ? nowNs + periodNs_ : state_.nextDueNs + periodNs_;
    state_.lastRunNs = nowNs;
    state_.hasRun = true;
    return true;
  }

  /**
   * Gives back the slot of the last tryAcquire(), when the run it allowed did not happen
   * (e.g. the postprocessing worker was busy), so the next update can retry right away.
   */
  void release() {
    std::lock_guard<std::mutex> lock(mutex_);
    state_ = previous_;
  }

 private:
  struct State {
    int64_t nextDueNs{0};
    int64_t lastRunNs{0};
    bool hasRun{false};
  };

  const int64_t periodNs_;
  const int64_t slackNs_;
  std::mutex mutex_;
  State state_;
  State previous_;
};

}  // namespace elevation_mapping
