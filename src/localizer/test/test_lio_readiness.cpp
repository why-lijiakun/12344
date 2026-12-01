#include <gtest/gtest.h>

#include <string>

#include "localizer/lio_readiness.hpp"

TEST(LioReadinessTracker, RequiresConfiguredFreshConsecutiveInputs)
{
  localizer::LioReadinessConfig config;
  config.minimum_consecutive_inputs = 3U;
  config.stale_timeout_sec = 1.0;
  localizer::LioReadinessTracker tracker(config);

  tracker.observe(1U, 100.0, 10.0, true);
  tracker.observe(2U, 100.1, 10.1, true);
  EXPECT_FALSE(tracker.ready(10.1));
  auto waiting = tracker.status(10.1);
  EXPECT_FALSE(waiting.ready);
  EXPECT_EQ(waiting.consecutive_valid_inputs, 2U);
  EXPECT_EQ(waiting.minimum_consecutive_inputs, 3U);
  EXPECT_NE(
    waiting.reason.find("current=2 required=3"),
    std::string::npos);

  tracker.observe(3U, 100.2, 10.2, true);
  EXPECT_TRUE(tracker.ready(10.2));
  EXPECT_TRUE(tracker.status(10.2).ready);
  EXPECT_TRUE(tracker.ready(11.2));
  auto stale = tracker.status(11.2001);
  EXPECT_FALSE(stale.ready);
  EXPECT_NE(stale.reason.find("stale"), std::string::npos);
}

TEST(LioReadinessTracker, InvalidOrRollbackInputBreaksContinuity)
{
  localizer::LioReadinessConfig config;
  config.minimum_consecutive_inputs = 2U;
  config.stale_timeout_sec = 1.0;
  localizer::LioReadinessTracker tracker(config);

  tracker.observe(5U, 100.0, 10.0, true);
  tracker.observe(6U, 100.1, 10.1, false, "cloud frame is 'odom', expected 'body'");
  EXPECT_FALSE(tracker.ready(10.1));
  EXPECT_NE(
    tracker.status(10.1).reason.find("cloud frame is 'odom'"),
    std::string::npos);

  tracker.observe(5U, 100.2, 10.2, true);
  EXPECT_FALSE(tracker.ready(10.2));
  EXPECT_NE(
    tracker.status(10.2).reason.find("monotonically"),
    std::string::npos);

  tracker.observe(7U, 100.3, 10.3, true);
  tracker.observe(8U, 100.4, 10.4, true);
  EXPECT_TRUE(tracker.ready(10.4));
}
