/*
 * PostprocessingRateLimiterTest.cpp
 *
 * Rate cap and output layer selection of the raw map postprocessing.
 */

#include <gtest/gtest.h>

#include <cstdint>
#include <grid_map_core/GridMap.hpp>

#include "elevation_mapping/postprocessing/PostprocessingPipelineFunctor.hpp"
#include "elevation_mapping/postprocessing/PostprocessingRateLimiter.hpp"

using elevation_mapping::PostprocessingRateLimiter;

namespace {
constexpr int64_t kMs = 1000000;
}  // namespace

TEST(PostprocessingRateLimiter, ZeroRateNeverLimits) {
  PostprocessingRateLimiter limiter(0.0);
  for (int i = 0; i < 5; ++i) {
    EXPECT_TRUE(limiter.tryAcquire(1000 * kMs + i));
  }
}

TEST(PostprocessingRateLimiter, AllowsOneRunPerSlot) {
  PostprocessingRateLimiter limiter(5.0);  // 200 ms slots, 50 ms early is accepted
  EXPECT_TRUE(limiter.tryAcquire(1000 * kMs));
  EXPECT_FALSE(limiter.tryAcquire(1060 * kMs));  // next 16 Hz cloud
  EXPECT_FALSE(limiter.tryAcquire(1140 * kMs));  // more than a quarter period early
  EXPECT_TRUE(limiter.tryAcquire(1199 * kMs));   // a cloud just before the slot takes it
  EXPECT_FALSE(limiter.tryAcquire(1300 * kMs));
  EXPECT_TRUE(limiter.tryAcquire(1390 * kMs));  // slot 1400 is kept, not 1199 + 200
}

TEST(PostprocessingRateLimiter, FirstRunAtTimeZeroIsAllowed) {
  PostprocessingRateLimiter limiter(5.0);
  EXPECT_TRUE(limiter.tryAcquire(0));
  EXPECT_FALSE(limiter.tryAcquire(100 * kMs));
}

// Accepted runs among clouds arriving every periodMs for 10 s, with +-jitterMs alternating jitter.
int runsInTenSeconds(double maxRate, int periodMs, int jitterMs, int64_t* minGapNs) {
  PostprocessingRateLimiter limiter(maxRate);
  int runs = 0;
  int64_t last = -1;
  *minGapNs = INT64_MAX;
  for (int k = 0; k * periodMs < 10000; ++k) {
    const int64_t t = (1000 + k * periodMs + (k % 2 ? jitterMs : -jitterMs)) * kMs;
    if (limiter.tryAcquire(t)) {
      if (last >= 0 && t - last < *minGapNs) *minGapNs = t - last;
      last = t;
      ++runs;
    }
  }
  return runs;
}

TEST(PostprocessingRateLimiter, ReachesTheCapWithTenHzClouds) {
  int64_t minGap = 0;
  const int runs = runsInTenSeconds(5.0, 100, 3, &minGap);  // Livox: 10 Hz, a few ms of jitter
  EXPECT_GE(runs, 49);
  EXPECT_LE(runs, 51);
  EXPECT_GE(minGap, 150 * kMs);
}

TEST(PostprocessingRateLimiter, ReachesTheCapWithFifteenHzClouds) {
  int64_t minGap = 0;
  const int runs = runsInTenSeconds(5.0, 67, 5, &minGap);  // stereo: ~15 Hz
  EXPECT_GE(runs, 47);
  EXPECT_LE(runs, 51);
  EXPECT_GE(minGap, 150 * kMs);
}

TEST(PostprocessingRateLimiter, NeverAboveTheCapWithFastInput) {
  int64_t minGap = 0;
  const int runs = runsInTenSeconds(5.0, 10, 0, &minGap);  // 100 Hz updates
  EXPECT_LE(runs, 51);
  EXPECT_GE(minGap, 150 * kMs);
}

TEST(PostprocessingRateLimiter, SlowInputRunsOnEveryUpdate) {
  int64_t minGap = 0;
  EXPECT_EQ(runsInTenSeconds(5.0, 300, 0, &minGap), 34);  // 3.3 Hz input, below the cap
}

TEST(PostprocessingRateLimiter, NoBurstAfterAPause) {
  PostprocessingRateLimiter limiter(5.0);
  EXPECT_TRUE(limiter.tryAcquire(1000 * kMs));
  EXPECT_TRUE(limiter.tryAcquire(2000 * kMs));   // 1 s without clouds: schedule restarts here
  EXPECT_FALSE(limiter.tryAcquire(2100 * kMs));  // missed slots are not made up
  EXPECT_TRUE(limiter.tryAcquire(2200 * kMs));
}

TEST(PostprocessingRateLimiter, ReleaseLetsTheNextUpdateRetry) {
  PostprocessingRateLimiter limiter(5.0);
  EXPECT_TRUE(limiter.tryAcquire(1000 * kMs));
  EXPECT_TRUE(limiter.tryAcquire(1200 * kMs));
  limiter.release();  // the 1200 ms run did not happen
  EXPECT_TRUE(limiter.tryAcquire(1260 * kMs));
  EXPECT_FALSE(limiter.tryAcquire(1300 * kMs));
}

TEST(PostprocessingRateLimiter, ReleaseBeforeAnyRunRestoresTheInitialState) {
  PostprocessingRateLimiter limiter(5.0);
  EXPECT_TRUE(limiter.tryAcquire(1000 * kMs));
  limiter.release();
  EXPECT_TRUE(limiter.tryAcquire(1010 * kMs));
}

TEST(PostprocessingRateLimiter, ClockJumpingBackIsAccepted) {
  PostprocessingRateLimiter limiter(5.0);
  EXPECT_TRUE(limiter.tryAcquire(5000 * kMs));
  EXPECT_TRUE(limiter.tryAcquire(10 * kMs));  // bag restarted
  EXPECT_FALSE(limiter.tryAcquire(100 * kMs));
}

TEST(SelectExistingLayers, KeepsRequestedOrderAndDropsMissing) {
  grid_map::GridMap map({"elevation", "variance", "traversability_slope"});
  const auto layers =
      elevation_mapping::selectExistingLayers(map, {"traversability_slope", "surface_normal_z", "elevation"});
  ASSERT_EQ(layers.size(), 2u);
  EXPECT_EQ(layers[0], "traversability_slope");
  EXPECT_EQ(layers[1], "elevation");
}

TEST(SelectExistingLayers, NoneExist) {
  grid_map::GridMap map({"elevation"});
  EXPECT_TRUE(elevation_mapping::selectExistingLayers(map, {"traversability_slope"}).empty());
}
