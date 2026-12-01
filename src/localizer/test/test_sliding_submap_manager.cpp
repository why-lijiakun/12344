#include <gtest/gtest.h>

#include <memory>

#include "sliding_submap_manager.h"

namespace
{

CloudType::Ptr makeLineCloud()
{
  CloudType::Ptr cloud(new CloudType);
  for (int x = -100; x <= 100; ++x) {
    PointType point;
    point.x = static_cast<float>(x);
    point.y = 0.0F;
    point.z = 0.0F;
    cloud->push_back(point);
  }
  return cloud;
}

CloudType::Ptr makeCompactCloud()
{
  CloudType::Ptr cloud(new CloudType);
  for (int index = -10; index <= 10; ++index) {
    PointType point;
    point.x = static_cast<float>(index) * 0.1F;
    point.y = 0.0F;
    point.z = 0.0F;
    cloud->push_back(point);
  }
  return cloud;
}

}  // namespace

TEST(SlidingSubmapManager, BuildsLocalRadiusAndReusesNearbyCenter)
{
  localizer::SlidingSubmapConfig config;
  config.radius_m = 10.0;
  config.refresh_distance_m = 4.0;
  config.hard_validity_distance_m = 8.0;
  config.refresh_check_period_sec = 5.0;
  localizer::SlidingSubmapManager manager(config);
  auto full = makeLineCloud();
  ASSERT_TRUE(manager.setFullMaps(full, full));

  const auto first = manager.ensureSubmap({0.0, 0.0, 0.0}, 1.0, true);
  ASSERT_TRUE(first);
  EXPECT_GT(first->rough_cloud->size(), 0U);
  EXPECT_LT(first->rough_cloud->size(), full->size());
  EXPECT_EQ(first->rough_cloud->size(), first->refine_cloud->size());

  const auto reused = manager.ensureSubmap({2.0, 0.0, 0.0}, 2.0, false);
  ASSERT_TRUE(reused);
  EXPECT_EQ(reused->submap_id, first->submap_id);
  EXPECT_TRUE(manager.activeValidFor({7.0, 0.0, 0.0}));
  EXPECT_FALSE(manager.activeValidFor({9.0, 0.0, 0.0}));
}

TEST(SlidingSubmapManager, RefreshesAfterDistanceThresholdWithImmutableSnapshot)
{
  localizer::SlidingSubmapConfig config;
  config.radius_m = 10.0;
  config.refresh_distance_m = 4.0;
  config.hard_validity_distance_m = 8.0;
  config.refresh_check_period_sec = 0.5;
  localizer::SlidingSubmapManager manager(config);
  auto full = makeLineCloud();
  ASSERT_TRUE(manager.setFullMaps(full, full));

  const auto first = manager.ensureSubmap({0.0, 0.0, 0.0}, 1.0, true);
  const auto second = manager.ensureSubmap({6.0, 0.0, 0.0}, 2.0, false);

  ASSERT_TRUE(first);
  ASSERT_TRUE(second);
  EXPECT_GT(second->submap_id, first->submap_id);
  EXPECT_DOUBLE_EQ(first->center.x, 0.0);
  EXPECT_DOUBLE_EQ(second->center.x, 6.0);
  EXPECT_EQ(first->map_generation, second->map_generation);
}

TEST(SlidingSubmapManager, DoesNotRefreshForStationaryPoseNoise)
{
  localizer::SlidingSubmapConfig config;
  config.radius_m = 10.0;
  config.refresh_distance_m = 8.0;
  config.hard_validity_distance_m = 16.0;
  config.refresh_check_period_sec = 5.0;
  localizer::SlidingSubmapManager manager(config);
  auto full = makeLineCloud();
  ASSERT_TRUE(manager.setFullMaps(full, full));

  const auto first = manager.ensureSubmap({0.0, 0.0, 0.0}, 1.0, true);
  ASSERT_TRUE(first);
  for (int index = 1; index <= 20; ++index) {
    const double jitter = index % 2 == 0 ? 0.03 : -0.03;
    const auto reused = manager.ensureSubmap(
      {jitter, -jitter, 0.0}, 1.0 + static_cast<double>(index) * 5.0, false);
    ASSERT_TRUE(reused);
    EXPECT_EQ(reused->submap_id, first->submap_id);
  }
}

TEST(SlidingSubmapManager, ChecksDistanceOnlyAfterConfiguredPeriod)
{
  localizer::SlidingSubmapConfig config;
  config.radius_m = 12.0;
  config.refresh_distance_m = 8.0;
  config.hard_validity_distance_m = 16.0;
  config.refresh_check_period_sec = 5.0;
  localizer::SlidingSubmapManager manager(config);
  auto full = makeLineCloud();
  ASSERT_TRUE(manager.setFullMaps(full, full));

  const auto first = manager.ensureSubmap({0.0, 0.0, 0.0}, 1.0, true);
  localizer::SubmapUpdateInfo before_info;
  localizer::SubmapUpdateInfo after_info;
  const auto before_check = manager.ensureSubmap(
    {9.0, 0.0, 0.0}, 4.0, false, &before_info);
  const auto after_check = manager.ensureSubmap(
    {9.0, 0.0, 0.0}, 6.0, false, &after_info);

  ASSERT_TRUE(first);
  ASSERT_TRUE(before_check);
  ASSERT_TRUE(after_check);
  EXPECT_EQ(before_check->submap_id, first->submap_id);
  EXPECT_EQ(before_info.action, localizer::SubmapUpdateAction::kReused);
  EXPECT_EQ(
    before_info.reason, localizer::SubmapUpdateReason::kCheckPeriodNotElapsed);
  EXPECT_GT(after_check->submap_id, first->submap_id);
  EXPECT_EQ(after_info.action, localizer::SubmapUpdateAction::kRebuilt);
  EXPECT_EQ(after_info.reason, localizer::SubmapUpdateReason::kDistanceThreshold);
}

TEST(SlidingSubmapManager, AccumulatesDistanceFromLastBuiltCenter)
{
  localizer::SlidingSubmapConfig config;
  config.radius_m = 12.0;
  config.refresh_distance_m = 8.0;
  config.hard_validity_distance_m = 16.0;
  config.refresh_check_period_sec = 5.0;
  localizer::SlidingSubmapManager manager(config);
  auto full = makeLineCloud();
  ASSERT_TRUE(manager.setFullMaps(full, full));

  const auto first = manager.ensureSubmap({0.0, 0.0, 0.0}, 1.0, true);
  const auto at_three = manager.ensureSubmap({3.0, 0.0, 0.0}, 6.0, false);
  const auto at_six = manager.ensureSubmap({6.0, 0.0, 0.0}, 11.0, false);
  localizer::SubmapUpdateInfo refresh_info;
  const auto at_eight = manager.ensureSubmap(
    {8.0, 0.0, 0.0}, 16.0, false, &refresh_info);

  ASSERT_TRUE(first);
  ASSERT_TRUE(at_three);
  ASSERT_TRUE(at_six);
  ASSERT_TRUE(at_eight);
  EXPECT_EQ(at_three->submap_id, first->submap_id);
  EXPECT_EQ(at_six->submap_id, first->submap_id);
  EXPECT_GT(at_eight->submap_id, first->submap_id);
  EXPECT_DOUBLE_EQ(at_eight->center.x, 8.0);
  EXPECT_EQ(refresh_info.reason, localizer::SubmapUpdateReason::kDistanceThreshold);
}

TEST(SlidingSubmapManager, HardValidityForcesImmediateRefresh)
{
  localizer::SlidingSubmapConfig config;
  config.radius_m = 20.0;
  config.refresh_distance_m = 8.0;
  config.hard_validity_distance_m = 16.0;
  config.refresh_check_period_sec = 5.0;
  localizer::SlidingSubmapManager manager(config);
  auto full = makeLineCloud();
  ASSERT_TRUE(manager.setFullMaps(full, full));

  const auto first = manager.ensureSubmap({0.0, 0.0, 0.0}, 1.0, true);
  localizer::SubmapUpdateInfo update_info;
  const auto refreshed = manager.ensureSubmap(
    {16.0, 0.0, 0.0}, 2.0, false, &update_info);

  ASSERT_TRUE(first);
  ASSERT_TRUE(refreshed);
  EXPECT_GT(refreshed->submap_id, first->submap_id);
  EXPECT_DOUBLE_EQ(refreshed->center.x, 16.0);
  EXPECT_EQ(update_info.reason, localizer::SubmapUpdateReason::kHardValidity);
}

TEST(SlidingSubmapManager, ExplicitRelocalizationForcesImmediateRefresh)
{
  localizer::SlidingSubmapConfig config;
  config.radius_m = 10.0;
  config.refresh_distance_m = 8.0;
  config.hard_validity_distance_m = 16.0;
  config.refresh_check_period_sec = 5.0;
  localizer::SlidingSubmapManager manager(config);
  auto full = makeLineCloud();
  ASSERT_TRUE(manager.setFullMaps(full, full));

  const auto first = manager.ensureSubmap({0.0, 0.0, 0.0}, 1.0, true);
  localizer::SubmapUpdateInfo update_info;
  const auto forced = manager.ensureSubmap(
    {0.1, 0.0, 0.0}, 2.0, true, &update_info);

  ASSERT_TRUE(first);
  ASSERT_TRUE(forced);
  EXPECT_GT(forced->submap_id, first->submap_id);
  EXPECT_DOUBLE_EQ(forced->center.x, 0.1);
  EXPECT_EQ(update_info.reason, localizer::SubmapUpdateReason::kForced);
}

TEST(SlidingSubmapManager, KeepsValidPreviousSubmapWhenNormalRefreshFails)
{
  localizer::SlidingSubmapConfig config;
  config.radius_m = 1.0;
  config.refresh_distance_m = 4.0;
  config.hard_validity_distance_m = 8.0;
  config.refresh_check_period_sec = 5.0;
  localizer::SlidingSubmapManager manager(config);
  auto full = makeCompactCloud();
  ASSERT_TRUE(manager.setFullMaps(full, full));

  const auto first = manager.ensureSubmap({0.0, 0.0, 0.0}, 1.0, true);
  localizer::SubmapUpdateInfo fallback_info;
  localizer::SubmapUpdateInfo hard_failure_info;
  const auto fallback = manager.ensureSubmap(
    {6.0, 0.0, 0.0}, 6.0, false, &fallback_info);
  const auto hard_failure = manager.ensureSubmap(
    {8.0, 0.0, 0.0}, 7.0, false, &hard_failure_info);

  ASSERT_TRUE(first);
  ASSERT_TRUE(fallback);
  EXPECT_EQ(fallback->submap_id, first->submap_id);
  EXPECT_EQ(
    fallback_info.action, localizer::SubmapUpdateAction::kFallbackToPrevious);
  EXPECT_EQ(fallback_info.reason, localizer::SubmapUpdateReason::kQueryFailed);
  EXPECT_FALSE(hard_failure);
  EXPECT_EQ(hard_failure_info.action, localizer::SubmapUpdateAction::kUnavailable);
  EXPECT_EQ(hard_failure_info.reason, localizer::SubmapUpdateReason::kQueryFailed);
}
