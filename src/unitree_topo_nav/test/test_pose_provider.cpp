#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer_interface.h"
#include "unitree_topo_nav/pose_provider.hpp"

namespace unitree_topo_nav
{
namespace
{

geometry_msgs::msg::TransformStamped makeTransform(
  const std::string & target,
  const std::string & source,
  double stamp_sec,
  double x,
  double y,
  double yaw,
  double z = 0.0)
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = target;
  transform.child_frame_id = source;
  transform.header.stamp = tf2_ros::toMsg(tf2::timeFromSec(stamp_sec));
  transform.transform.translation.x = x;
  transform.transform.translation.y = y;
  transform.transform.translation.z = z;
  transform.transform.rotation.z = std::sin(yaw * 0.5);
  transform.transform.rotation.w = std::cos(yaw * 0.5);
  return transform;
}

PoseProviderFrames testFrames()
{
  return {"map", "odom", "body"};
}

PoseProviderConfig testConfig()
{
  PoseProviderConfig config;
  config.lookup_timeout_sec = 0.20;
  config.source_stale_timeout_sec = 0.50;
  return config;
}

TEST(PoseProvider, FreezesLatestMapStampForExactOdomLookup)
{
  bool exact_odom_lookup_seen = false;
  auto provider = PoseProvider::createForTest(
    testFrames(), testConfig(),
    [&exact_odom_lookup_seen](
      const std::string & target,
      const std::string & source,
      const tf2::TimePoint & time,
      const tf2::Duration & timeout)
    {
      EXPECT_NEAR(tf2::durationToSec(timeout), 0.20, 1e-12);
      if (target == "map") {
        EXPECT_EQ(source, "body");
        EXPECT_EQ(time, tf2::TimePointZero);
        return makeTransform("map", "body", 10.0, 2.0, 3.0, 0.2, 4.1);
      }
      EXPECT_EQ(target, "odom");
      EXPECT_EQ(source, "body");
      EXPECT_NEAR(tf2::timeToSec(time), 10.0, 1e-12);
      exact_odom_lookup_seen = true;
      return makeTransform("odom", "body", 10.0, 0.5, -0.2, -0.1, 0.4);
    });

  const auto result = provider->sample(10.1, 20.0);

  ASSERT_EQ(result.state, PoseProviderState::kReady);
  EXPECT_TRUE(result.ready());
  EXPECT_TRUE(exact_odom_lookup_seen);
  EXPECT_TRUE(result.sample.unique_source_sample);
  EXPECT_NEAR(result.sample.source_stamp_sec, 10.0, 1e-12);
  EXPECT_NEAR(result.sample.steady_stamp_sec, 20.0, 1e-12);
  EXPECT_NEAR(result.sample.map_body.x, 2.0, 1e-12);
  EXPECT_NEAR(result.sample.map_body.y, 3.0, 1e-12);
  EXPECT_NEAR(result.sample.map_body_z, 4.1, 1e-12);
  EXPECT_NEAR(result.sample.map_body.yaw, 0.2, 1e-12);
  EXPECT_NEAR(result.sample.odom_body.x, 0.5, 1e-12);
  EXPECT_NEAR(result.sample.odom_body.y, -0.2, 1e-12);
  EXPECT_NEAR(result.sample.odom_body.yaw, -0.1, 1e-12);
}

TEST(PoseProvider, LookupFailureFailsClosed)
{
  auto provider = PoseProvider::createForTest(
    testFrames(), testConfig(),
    [](const auto &, const auto &, const auto &, const auto &)
    -> geometry_msgs::msg::TransformStamped
    {
      throw tf2::LookupException("missing transform");
    });

  const auto result = provider->sample(10.0, 20.0);

  EXPECT_EQ(result.state, PoseProviderState::kLookupFailure);
  EXPECT_FALSE(result.ready());
  EXPECT_FALSE(result.message.empty());
}

TEST(PoseProvider, SamplesSourceClockAfterBothCoherentLookups)
{
  bool map_lookup_complete = false;
  bool odom_lookup_complete = false;
  auto provider = PoseProvider::createForTest(
    testFrames(), testConfig(),
    [&map_lookup_complete, &odom_lookup_complete](
      const std::string & target, const std::string &, const auto &, const auto &)
    {
      if (target == "map") {
        map_lookup_complete = true;
      } else {
        odom_lookup_complete = true;
      }
      return makeTransform(target, "body", 10.0, 0.0, 0.0, 0.0);
    },
    [&map_lookup_complete, &odom_lookup_complete]()
    {
      EXPECT_TRUE(map_lookup_complete);
      EXPECT_TRUE(odom_lookup_complete);
      return 10.1;
    });

  const auto result = provider->sample(20.0);

  EXPECT_TRUE(result.ready());
}

TEST(PoseProvider, NonFiniteOrIncoherentTransformFailsClosed)
{
  auto nonfinite_provider = PoseProvider::createForTest(
    testFrames(), testConfig(),
    [](const std::string & target, const std::string &, const auto &, const auto &)
    {
      auto transform = makeTransform(target, "body", 10.0, 0.0, 0.0, 0.0);
      transform.transform.translation.x = std::numeric_limits<double>::quiet_NaN();
      return transform;
    });
  EXPECT_EQ(
    nonfinite_provider->sample(10.1, 20.0).state,
    PoseProviderState::kInvalidTransform);

  auto incoherent_provider = PoseProvider::createForTest(
    testFrames(), testConfig(),
    [](const std::string & target, const std::string &, const auto &, const auto &)
    {
      return makeTransform(target, "body", target == "map" ? 10.0 : 10.1, 0.0, 0.0, 0.0);
    });
  EXPECT_EQ(
    incoherent_provider->sample(10.2, 20.0).state,
    PoseProviderState::kIncoherentTransform);
}

TEST(PoseProvider, StaleSourceStampFailsClosed)
{
  auto provider = PoseProvider::createForTest(
    testFrames(), testConfig(),
    [](const std::string & target, const std::string &, const auto &, const auto &)
    {
      return makeTransform(target, "body", 9.0, 0.0, 0.0, 0.0);
    });

  EXPECT_EQ(provider->sample(10.0, 20.0).state, PoseProviderState::kSourceStale);
}

TEST(PoseProvider, SmallFutureWithinToleranceIsAccepted)
{
  auto config = testConfig();
  config.source_future_tolerance_sec = 0.05;
  auto provider = PoseProvider::createForTest(
    testFrames(), config,
    [](const std::string & target, const std::string &, const auto &, const auto &)
    {
      return makeTransform(target, "body", 10.04, 0.0, 0.0, 0.0);
    });

  const auto result = provider->sample(10.0, 20.0);

  EXPECT_EQ(result.state, PoseProviderState::kReady);
}

TEST(PoseProvider, FutureBeyondToleranceFailsClosed)
{
  auto config = testConfig();
  config.source_future_tolerance_sec = 0.05;
  auto provider = PoseProvider::createForTest(
    testFrames(), config,
    [](const std::string & target, const std::string &, const auto &, const auto &)
    {
      return makeTransform(target, "body", 10.06, 0.0, 0.0, 0.0);
    });

  const auto result = provider->sample(10.0, 20.0);

  EXPECT_EQ(result.state, PoseProviderState::kInvalidTime);
  EXPECT_NE(result.message.find("future"), std::string::npos);
}

TEST(PoseProvider, DuplicateDoesNotRefreshSteadyFreshness)
{
  auto provider = PoseProvider::createForTest(
    testFrames(), testConfig(),
    [](const std::string & target, const std::string &, const auto &, const auto &)
    {
      return makeTransform(target, "body", 10.0, 0.0, 0.0, 0.0);
    });

  auto result = provider->sample(10.1, 20.0);
  ASSERT_TRUE(result.ready());
  EXPECT_TRUE(result.sample.unique_source_sample);

  result = provider->sample(10.1, 20.4);
  ASSERT_TRUE(result.ready());
  EXPECT_FALSE(result.sample.unique_source_sample);

  result = provider->sample(10.1, 20.5001);
  EXPECT_EQ(result.state, PoseProviderState::kSourceStale);
}

TEST(PoseProvider, SourceRollbackFailsClosed)
{
  double source_stamp = 10.0;
  auto provider = PoseProvider::createForTest(
    testFrames(), testConfig(),
    [&source_stamp](const std::string & target, const std::string &, const auto &, const auto &)
    {
      return makeTransform(target, "body", source_stamp, 0.0, 0.0, 0.0);
    });
  ASSERT_TRUE(provider->sample(10.1, 20.0).ready());

  source_stamp = 9.9;
  EXPECT_EQ(provider->sample(10.1, 20.1).state, PoseProviderState::kSourceRollback);
}

TEST(PoseProvider, SteadyRollbackAndInvalidConfigurationFailClosed)
{
  auto lookup = [](const std::string & target, const std::string &, const auto &, const auto &)
    {
      return makeTransform(target, "body", 10.0, 0.0, 0.0, 0.0);
    };
  auto provider = PoseProvider::createForTest(testFrames(), testConfig(), lookup);
  ASSERT_TRUE(provider->sample(10.1, 20.0).ready());
  EXPECT_EQ(provider->sample(10.1, 19.9).state, PoseProviderState::kSteadyRollback);

  auto invalid_config = testConfig();
  invalid_config.lookup_timeout_sec = 0.0;
  auto invalid_provider = PoseProvider::createForTest(testFrames(), invalid_config, lookup);
  EXPECT_EQ(
    invalid_provider->sample(10.1, 20.0).state,
    PoseProviderState::kInvalidConfiguration);

  auto invalid_frames = testFrames();
  invalid_frames.body_frame.clear();
  auto invalid_frame_provider = PoseProvider::createForTest(
    invalid_frames, testConfig(), lookup);
  EXPECT_EQ(
    invalid_frame_provider->sample(10.1, 20.0).state,
    PoseProviderState::kInvalidConfiguration);
}

}  // namespace
}  // namespace unitree_topo_nav
