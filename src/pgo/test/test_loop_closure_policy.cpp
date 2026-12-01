#include <gtest/gtest.h>
#include <Eigen/Geometry>

#include "pgos/loop_closure_policy.h"

TEST(LoopClosurePolicy, ModeZeroDisablesAllCandidateSources)
{
  EXPECT_TRUE(isLoopDetectionModeValid(0));
  EXPECT_FALSE(usesPositionLoopCandidates(0));
  EXPECT_FALSE(usesScanContextLoopCandidates(0));
  EXPECT_FALSE(usesNdtMapCodeLoopCandidates(0));
  EXPECT_FALSE(shouldRunLoopDetection(0, 100));
}

TEST(LoopClosurePolicy, ModeOneKeepsPositionOnlyBehavior)
{
  EXPECT_TRUE(isLoopDetectionModeValid(1));
  EXPECT_TRUE(usesPositionLoopCandidates(1));
  EXPECT_FALSE(usesScanContextLoopCandidates(1));
  EXPECT_FALSE(usesNdtMapCodeLoopCandidates(1));
  EXPECT_FALSE(shouldRunLoopDetection(1, 9));
  EXPECT_TRUE(shouldRunLoopDetection(1, 10));
}

TEST(LoopClosurePolicy, ModeTwoUsesDedicatedRobustPipeline)
{
  EXPECT_TRUE(isLoopDetectionModeValid(2));
  EXPECT_FALSE(usesPositionLoopCandidates(2));
  EXPECT_FALSE(usesScanContextLoopCandidates(2));
  EXPECT_TRUE(usesNdtMapCodeLoopCandidates(2));
  EXPECT_FALSE(usesHybridLoopCandidates(2));
  EXPECT_TRUE(usesModeTwoRobustLoopPipeline(2));
  EXPECT_TRUE(shouldRunLoopDetection(2, 10));
}

TEST(LoopClosurePolicy, ModeThreeUsesBothCandidateSources)
{
  EXPECT_TRUE(isLoopDetectionModeValid(3));
  EXPECT_TRUE(usesPositionLoopCandidates(3));
  EXPECT_TRUE(usesScanContextLoopCandidates(3));
  EXPECT_FALSE(usesNdtMapCodeLoopCandidates(3));
  EXPECT_TRUE(usesHybridLoopCandidates(3));
  EXPECT_FALSE(usesModeTwoRobustLoopPipeline(3));
  EXPECT_TRUE(shouldRunLoopDetection(3, 10));
}

TEST(LoopClosurePolicy, InvalidModeIsRejected)
{
  EXPECT_FALSE(isLoopDetectionModeValid(-1));
  EXPECT_FALSE(isLoopDetectionModeValid(4));
  EXPECT_FALSE(shouldRunLoopDetection(4, 100));
}

TEST(LoopClosurePolicy, KeyframeSeparationRejectsAdjacentSubmapFrames)
{
  EXPECT_FALSE(isKeyframeSeparated(100, 99, 8));
  EXPECT_FALSE(isKeyframeSeparated(100, 92, 8));
  EXPECT_TRUE(isKeyframeSeparated(100, 91, 8));
}

TEST(LoopClosurePolicy, TargetsCanAgreeByIdGapOrPoseDistance)
{
  EXPECT_TRUE(areLoopTargetsNear(100, 106, 8, 20.0, 2.0));
  EXPECT_TRUE(areLoopTargetsNear(100, 120, 1, 1.5, 2.0));
  EXPECT_FALSE(areLoopTargetsNear(100, 120, 8, 2.5, 2.0));
}

TEST(LoopClosurePolicy, TemporalSeparationUsesExistingThreshold)
{
  EXPECT_FALSE(isTemporallySeparated(100.0, 40.0, 60.0));
  EXPECT_TRUE(isTemporallySeparated(100.001, 40.0, 60.0));
}

TEST(LoopClosurePolicy, CandidateMergeDeduplicatesAndRetainsBothSources)
{
  std::vector<size_t> position_candidates{7};
  std::vector<ScanContextMatch> scan_context_candidates{
      ScanContextMatch{7, 0.08F, 1.2F},
      ScanContextMatch{3, 0.10F, -0.4F},
  };

  const auto candidates = mergeLoopCandidates(position_candidates, scan_context_candidates);

  ASSERT_EQ(candidates.size(), 2U);
  EXPECT_EQ(candidates[0].id, 7U);
  EXPECT_TRUE(candidates[0].from_position);
  EXPECT_TRUE(candidates[0].from_scan_context);
  EXPECT_FLOAT_EQ(candidates[0].scan_context_distance, 0.08F);
  EXPECT_FLOAT_EQ(candidates[0].yaw_hint_rad, 1.2F);
  EXPECT_EQ(candidates[1].id, 3U);
  EXPECT_FALSE(candidates[1].from_position);
  EXPECT_TRUE(candidates[1].from_scan_context);
}

TEST(LoopClosurePolicy, OverlappingCandidatePreservesBothIcpAttemptPaths)
{
  LoopCandidate candidate;
  candidate.id = 7;
  candidate.from_position = true;
  candidate.from_scan_context = true;

  const auto attempts = loopCandidateAttemptSources(candidate);

  ASSERT_EQ(attempts.size(), 2U);
  EXPECT_EQ(attempts[0], LoopCandidateSource::kPosition);
  EXPECT_EQ(attempts[1], LoopCandidateSource::kScanContext);
}

TEST(LoopClosurePolicy, ScanContextInitialGuessMapsCurrentBodyIntoHistoricalBody)
{
  const Eigen::Matrix3d source_rotation =
      Eigen::AngleAxisd(0.35, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d source_translation(12.0, -4.0, 0.8);
  const Eigen::Matrix3d target_rotation =
      Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d target_translation(-3.0, 7.0, 0.2);
  constexpr float yaw_hint = 0.6F;
  const Eigen::Vector3d point_in_current_body(4.0, 1.5, -0.3);

  const Eigen::Matrix4f guess = makeScanContextInitialGuess(
      source_rotation, source_translation, target_rotation, target_translation, yaw_hint);
  const Eigen::Vector3d source_global =
      source_rotation * point_in_current_body + source_translation;
  const Eigen::Vector3d actual =
      guess.block<3, 3>(0, 0).cast<double>() * source_global +
      guess.block<3, 1>(0, 3).cast<double>();
  const Eigen::Vector3d expected =
      target_rotation *
          Eigen::AngleAxisd(yaw_hint, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
          point_in_current_body +
      target_translation;

  EXPECT_NEAR((actual - expected).norm(), 0.0, 1e-5);
}
