#include <gtest/gtest.h>

#include "localizer/candidate_search_policy.h"

TEST(LocalizerCandidateSearchPolicy, GeneratesBoundedSymmetricOffsets)
{
  localizer::CandidateSearchConfig config;
  config.enabled = true;
  config.xy_radius = 0.2;
  config.xy_step = 0.2;
  config.yaw_radius = 0.1;
  config.yaw_step = 0.1;

  const auto offsets = localizer::generateCandidateOffsets(config);

  EXPECT_EQ(offsets.size(), 27u);
  EXPECT_DOUBLE_EQ(offsets.front().dx, 0.0);
  EXPECT_DOUBLE_EQ(offsets.front().dy, 0.0);
  EXPECT_DOUBLE_EQ(offsets.front().dyaw, 0.0);

  bool saw_negative_xy = false;
  bool saw_positive_xy = false;
  bool saw_negative_yaw = false;
  bool saw_positive_yaw = false;
  for (const auto & offset : offsets) {
    EXPECT_LE(std::abs(offset.dx), 0.2 + 1e-9);
    EXPECT_LE(std::abs(offset.dy), 0.2 + 1e-9);
    EXPECT_LE(std::abs(offset.dyaw), 0.1 + 1e-9);
    saw_negative_xy = saw_negative_xy || offset.dx < 0.0 || offset.dy < 0.0;
    saw_positive_xy = saw_positive_xy || offset.dx > 0.0 || offset.dy > 0.0;
    saw_negative_yaw = saw_negative_yaw || offset.dyaw < 0.0;
    saw_positive_yaw = saw_positive_yaw || offset.dyaw > 0.0;
  }
  EXPECT_TRUE(saw_negative_xy);
  EXPECT_TRUE(saw_positive_xy);
  EXPECT_TRUE(saw_negative_yaw);
  EXPECT_TRUE(saw_positive_yaw);
}

TEST(LocalizerCandidateSearchPolicy, RejectsCorrectionsOutsideConfiguredLimits)
{
  localizer::CandidateSearchConfig config;
  config.max_final_correction_xy = 0.8;
  config.max_final_correction_yaw = 0.5;

  EXPECT_TRUE(localizer::isFinalCorrectionAccepted(0.3, 0.4, 0.2, config));
  EXPECT_FALSE(localizer::isFinalCorrectionAccepted(0.9, 0.0, 0.2, config));
  EXPECT_FALSE(localizer::isFinalCorrectionAccepted(0.2, 0.2, 0.6, config));
}

TEST(LocalizerCandidateSearchPolicy, SelectsLowestPassingRoughScores)
{
  std::vector<localizer::RoughCandidateScore> candidates = {
    {0, true, 0.42},
    {1, true, 0.18},
    {2, false, 0.01},
    {3, true, 0.55},
    {4, true, 0.25},
  };

  const auto selected = localizer::selectTopRoughCandidates(candidates, 2, 0.5);

  ASSERT_EQ(selected.size(), 2u);
  EXPECT_EQ(selected[0].candidate_index, 1);
  EXPECT_EQ(selected[1].candidate_index, 4);
}

TEST(LocalizerCandidateSearchPolicy, UsesStricterTrackingCorrectionLimits)
{
  localizer::CandidateSearchConfig config;
  config.max_final_correction_xy = 1.2;
  config.max_final_correction_yaw = 0.5;
  config.tracking_max_final_correction_xy = 0.3;
  config.tracking_max_final_correction_yaw = 0.2;

  EXPECT_TRUE(
    localizer::isFinalCorrectionAccepted(
      0.6, 0.0, 0.1, config, localizer::FinalCorrectionMode::kRelocalize));
  EXPECT_FALSE(
    localizer::isFinalCorrectionAccepted(
      0.6, 0.0, 0.1, config, localizer::FinalCorrectionMode::kTracking));
  EXPECT_FALSE(
    localizer::isFinalCorrectionAccepted(
      0.1, 0.0, 0.3, config, localizer::FinalCorrectionMode::kTracking));
}

TEST(LocalizerCandidateSearchPolicy, OrdersCandidatesFromCenterBySearchLevel)
{
  localizer::CandidateSearchConfig config;
  config.enabled = true;
  config.xy_radius = 0.4;
  config.xy_step = 0.2;
  config.yaw_radius = 10.0 * M_PI / 180.0;
  config.yaw_step = 5.0 * M_PI / 180.0;

  const auto candidates = localizer::orderedCandidateOffsets(config);

  ASSERT_EQ(candidates.size(), 125U);
  EXPECT_DOUBLE_EQ(candidates.front().dx, 0.0);
  EXPECT_DOUBLE_EQ(candidates.front().dy, 0.0);
  EXPECT_DOUBLE_EQ(candidates.front().dyaw, 0.0);

  bool saw_level_two = false;
  bool saw_level_one_after_level_two = false;
  for (const auto & candidate : candidates) {
    const int level = localizer::candidateSearchLevel(candidate, config);
    if (level >= 2) {
      saw_level_two = true;
    } else if (saw_level_two && level == 1) {
      saw_level_one_after_level_two = true;
    }
  }

  EXPECT_TRUE(saw_level_two);
  EXPECT_FALSE(saw_level_one_after_level_two);
}
