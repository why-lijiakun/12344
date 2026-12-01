#include <cmath>
#include <vector>

#include <gtest/gtest.h>
#include <pcl/common/transforms.h>

#include "pgos/scan_context.h"

namespace
{
constexpr float kPi = 3.14159265358979323846F;

CloudType::Ptr makeAsymmetricCloud()
{
  CloudType::Ptr cloud(new CloudType);
  const std::vector<int> sectors{1, 4, 11, 19, 32, 47};
  for (int ring = 1; ring <= 16; ++ring)
  {
    for (size_t i = 0; i < sectors.size(); ++i)
    {
      const float radius = 1.6F * static_cast<float>(ring);
      const float angle = 2.0F * kPi * (static_cast<float>(sectors[i]) + 0.25F) / 60.0F;
      PointType point;
      point.x = radius * std::cos(angle);
      point.y = radius * std::sin(angle);
      point.z = -1.0F + 0.08F * static_cast<float>(ring) + 0.12F * static_cast<float>(i);
      point.intensity = static_cast<float>(ring);
      cloud->push_back(point);
    }
  }
  return cloud;
}

CloudType::Ptr makeDistractorCloud()
{
  CloudType::Ptr cloud(new CloudType);
  for (int ring = 1; ring <= 8; ++ring)
  {
    const float radius = 3.0F * static_cast<float>(ring);
    for (int sector : {6, 20, 39})
    {
      const float angle = 2.0F * kPi * (static_cast<float>(sector) + 0.25F) / 60.0F;
      PointType point;
      point.x = radius * std::cos(angle);
      point.y = radius * std::sin(angle);
      point.z = 0.1F * static_cast<float>(ring);
      cloud->push_back(point);
    }
  }
  return cloud;
}

CloudType::Ptr rotateCloud(const CloudType::Ptr &cloud, float yaw_rad)
{
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  transform.rotate(Eigen::AngleAxisf(yaw_rad, Eigen::Vector3f::UnitZ()));
  CloudType::Ptr rotated(new CloudType);
  pcl::transformPointCloud(*cloud, *rotated, transform);
  return rotated;
}

ScanContext::Descriptor makePatternDescriptor(int multiplier, float scale = 1.0F)
{
  ScanContext::Descriptor descriptor = ScanContext::Descriptor::Zero(20, 60);
  for (int sector = 0; sector < 60; ++sector)
    descriptor((multiplier * sector) % 20, sector) = scale;
  return descriptor;
}
}  // namespace

TEST(ScanContext, RotatedScanRecallsHistoricalKeyframeAndYawHint)
{
  ScanContext database(40.0F);
  const auto historical_cloud = makeAsymmetricCloud();
  database.addDescriptor(4, database.makeDescriptor(historical_cloud));
  database.addDescriptor(9, database.makeDescriptor(makeDistractorCloud()));

  constexpr float source_yaw_in_target = kPi / 2.0F;
  const auto current_cloud = rotateCloud(historical_cloud, -source_yaw_in_target);
  const auto matches = database.detectCandidates(
      database.makeDescriptor(current_cloud), std::vector<size_t>{4, 9}, 0.05F, 2);

  ASSERT_FALSE(matches.empty());
  EXPECT_EQ(matches.front().id, 4U);
  EXPECT_LT(matches.front().distance, 1e-4F);
  EXPECT_NEAR(matches.front().yaw_hint_rad, source_yaw_in_target, 2.0F * kPi / 60.0F);
}

TEST(ScanContext, DistanceThresholdRejectsDifferentPlace)
{
  ScanContext database(40.0F);
  database.addDescriptor(2, database.makeDescriptor(makeDistractorCloud()));

  const auto matches = database.detectCandidates(
      database.makeDescriptor(makeAsymmetricCloud()), std::vector<size_t>{2}, 0.05F, 1);

  EXPECT_TRUE(matches.empty());
}

TEST(ScanContext, CompareKeyframeBypassesCandidatePrefilter)
{
  ScanContext database(40.0F);
  const auto historical_cloud = makeAsymmetricCloud();
  database.addDescriptor(42, database.makeDescriptor(historical_cloud));

  ScanContextMatch match;
  ASSERT_TRUE(database.compareKeyframe(
      42, database.makeDescriptor(rotateCloud(historical_cloud, -kPi / 2.0F)), &match));
  EXPECT_EQ(match.id, 42U);
  EXPECT_LT(match.distance, 1e-4F);
  EXPECT_NEAR(match.yaw_hint_rad, kPi / 2.0F, 2.0F * kPi / 60.0F);

  EXPECT_FALSE(database.compareKeyframe(
      99, database.makeDescriptor(historical_cloud), &match));
}

TEST(ScanContext, PartialSectorObservationStillRecallsHistoricalPlace)
{
  ScanContext database(40.0F);
  const auto historical_cloud = makeAsymmetricCloud();
  database.addDescriptor(7, database.makeDescriptor(historical_cloud));

  CloudType::Ptr partial_cloud(new CloudType);
  for (const PointType &point : historical_cloud->points)
  {
    const float angle = std::atan2(point.y, point.x);
    if (angle >= 0.0F && angle <= kPi)
      partial_cloud->push_back(point);
  }

  const auto matches = database.detectCandidates(
      database.makeDescriptor(partial_cloud), std::vector<size_t>{7}, 0.05F, 1);

  ASSERT_EQ(matches.size(), 1U);
  EXPECT_EQ(matches.front().id, 7U);
  EXPECT_LT(matches.front().distance, 1e-4F);
}

TEST(ScanContext, ClustersConsecutiveHistoricalCandidates)
{
  ScanContext database(40.0F);
  const auto descriptor = database.makeDescriptor(makeAsymmetricCloud());
  database.addDescriptor(10, descriptor);
  database.addDescriptor(11, descriptor);
  database.addDescriptor(12, descriptor);
  database.addDescriptor(100, descriptor);

  ScanContextSearchDiagnostics diagnostics;
  const auto matches = database.detectCandidates(
      descriptor,
      std::vector<size_t>{10, 11, 12, 100},
      0.05F,
      5,
      nullptr,
      nullptr,
      false,
      &diagnostics);

  ASSERT_EQ(matches.size(), 2U);
  EXPECT_EQ(matches[0].id, 10U);
  EXPECT_EQ(matches[1].id, 100U);
  EXPECT_EQ(diagnostics.eligible_entries, 4U);
  EXPECT_EQ(diagnostics.compared_entries, 4U);
  EXPECT_EQ(diagnostics.threshold_matches, 4U);
  EXPECT_EQ(diagnostics.clustered_matches, 2U);
  EXPECT_FALSE(diagnostics.exhaustive);
}

TEST(ScanContext, ExhaustiveSearchRecoversMatchOutsideRingKeyTopTwoHundred)
{
  ScanContext database(40.0F);
  const ScanContext::Descriptor query = makePatternDescriptor(1);
  const ScanContext::Descriptor distractor = makePatternDescriptor(7);
  std::vector<size_t> eligible_ids;
  for (size_t id = 0; id < 200; ++id)
  {
    database.addDescriptor(id, distractor);
    eligible_ids.push_back(id);
  }
  constexpr size_t kTrueMatchId = 1000;
  database.addDescriptor(kTrueMatchId, makePatternDescriptor(1, 2.0F));
  eligible_ids.push_back(kTrueMatchId);

  ScanContextSearchDiagnostics prefiltered_diagnostics;
  const auto prefiltered_matches = database.detectCandidates(
      query,
      eligible_ids,
      0.05F,
      5,
      nullptr,
      nullptr,
      false,
      &prefiltered_diagnostics);
  EXPECT_TRUE(prefiltered_matches.empty());
  EXPECT_EQ(prefiltered_diagnostics.eligible_entries, 201U);
  EXPECT_EQ(prefiltered_diagnostics.compared_entries, 200U);
  EXPECT_FALSE(prefiltered_diagnostics.exhaustive);

  ScanContextSearchDiagnostics exhaustive_diagnostics;
  const auto exhaustive_matches = database.detectCandidates(
      query,
      eligible_ids,
      0.05F,
      5,
      nullptr,
      nullptr,
      true,
      &exhaustive_diagnostics);
  ASSERT_EQ(exhaustive_matches.size(), 1U);
  EXPECT_EQ(exhaustive_matches.front().id, kTrueMatchId);
  EXPECT_LT(exhaustive_matches.front().distance, 1e-4F);
  EXPECT_EQ(exhaustive_diagnostics.eligible_entries, 201U);
  EXPECT_EQ(exhaustive_diagnostics.compared_entries, 201U);
  EXPECT_EQ(exhaustive_diagnostics.threshold_matches, 1U);
  EXPECT_EQ(exhaustive_diagnostics.clustered_matches, 1U);
  EXPECT_TRUE(exhaustive_diagnostics.exhaustive);
}
