/*
 * PostprocessingRateLimiterTest.cpp
 *
 * Rate cap and output layer selection of the raw map postprocessing.
 */

#include <gtest/gtest.h>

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

TEST(PostprocessingRateLimiter, AllowsOneRunPerPeriod) {
  PostprocessingRateLimiter limiter(5.0);  // 200 ms
  EXPECT_TRUE(limiter.tryAcquire(1000 * kMs));
  EXPECT_FALSE(limiter.tryAcquire(1060 * kMs));  // next 16 Hz cloud
  EXPECT_FALSE(limiter.tryAcquire(1199 * kMs));
  EXPECT_TRUE(limiter.tryAcquire(1200 * kMs));
  EXPECT_FALSE(limiter.tryAcquire(1300 * kMs));
}

TEST(PostprocessingRateLimiter, FirstRunAtTimeZeroIsAllowed) {
  PostprocessingRateLimiter limiter(5.0);
  EXPECT_TRUE(limiter.tryAcquire(0));
  EXPECT_FALSE(limiter.tryAcquire(100 * kMs));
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
