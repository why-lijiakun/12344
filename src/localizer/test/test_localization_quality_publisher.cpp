#include <gtest/gtest.h>

#include "rmw/types.h"

#include "localizer/localization_quality_publisher.hpp"

namespace
{

localizer::AlignmentQualitySnapshot makeQuality()
{
  localizer::AlignmentQualitySnapshot quality;
  quality.sequence = 9U;
  quality.mode = localizer::AlignmentMode::kRelocalize;
  quality.health.state = localizer::TrackingState::kLost;
  quality.health.consecutive_failures = 2U;
  quality.health.consecutive_successes = 0U;
  quality.observation.accepted = false;
  quality.observation.rough_converged = true;
  quality.observation.refine_converged = false;
  quality.observation.rough_score = 0.7;
  quality.observation.refine_score = 1.2;
  quality.observation.input_points = 456U;
  quality.observation.correction_xy = 0.3;
  quality.observation.correction_yaw = 0.2;
  quality.observation.reason = "ALIGNMENT_REJECTED: refine score above threshold";
  return quality;
}

}  // namespace

TEST(LocalizationQualityPublisher, UsesReliableKeepLastTenQos)
{
  const auto profile = localizer::localizationQualityQos().get_rmw_qos_profile();

  EXPECT_EQ(profile.history, RMW_QOS_POLICY_HISTORY_KEEP_LAST);
  EXPECT_EQ(profile.depth, 10U);
  EXPECT_EQ(profile.reliability, RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  EXPECT_EQ(profile.durability, RMW_QOS_POLICY_DURABILITY_VOLATILE);
}

TEST(LocalizationQualityPublisher, MapsEveryRelocalizeLostField)
{
  const auto quality = makeQuality();
  builtin_interfaces::msg::Time input_stamp;
  input_stamp.sec = 10;
  input_stamp.nanosec = 20U;
  builtin_interfaces::msg::Time report_stamp;
  report_stamp.sec = 11;
  report_stamp.nanosec = 30U;

  const auto message = localizer::buildLocalizationQualityMessage(
    quality, input_stamp, report_stamp, "map");

  EXPECT_EQ(message.header.stamp, input_stamp);
  EXPECT_EQ(message.header.frame_id, "map");
  EXPECT_EQ(message.report_stamp, report_stamp);
  EXPECT_EQ(message.sequence, 9U);
  EXPECT_EQ(message.mode, message.MODE_RELOCALIZE);
  EXPECT_EQ(message.state, message.STATE_LOST);
  EXPECT_FALSE(message.accepted);
  EXPECT_TRUE(message.rough_converged);
  EXPECT_FALSE(message.refine_converged);
  EXPECT_DOUBLE_EQ(message.rough_score, 0.7);
  EXPECT_DOUBLE_EQ(message.refine_score, 1.2);
  EXPECT_EQ(message.input_points, 456U);
  EXPECT_DOUBLE_EQ(message.correction_xy, 0.3);
  EXPECT_DOUBLE_EQ(message.correction_yaw, 0.2);
  EXPECT_EQ(message.consecutive_failures, 2U);
  EXPECT_EQ(message.consecutive_successes, 0U);
  EXPECT_EQ(message.reason, "ALIGNMENT_REJECTED: refine score above threshold");
}

TEST(LocalizationQualityPublisher, MapsTrackingHealthyState)
{
  auto quality = makeQuality();
  quality.mode = localizer::AlignmentMode::kTracking;
  quality.health.state = localizer::TrackingState::kHealthy;
  quality.observation.accepted = true;

  const auto message = localizer::buildLocalizationQualityMessage(
    quality, builtin_interfaces::msg::Time{}, builtin_interfaces::msg::Time{}, "map");

  EXPECT_EQ(message.mode, message.MODE_TRACKING);
  EXPECT_EQ(message.state, message.STATE_HEALTHY);
  EXPECT_TRUE(message.accepted);
}
