#include <gtest/gtest.h>

#include <cmath>

#include "localizer/alignment_quality_policy.hpp"

namespace
{

localizer::AlignmentObservation makeObservation(bool accepted, const std::string & reason)
{
  localizer::AlignmentObservation observation;
  observation.accepted = accepted;
  observation.rough_converged = true;
  observation.refine_converged = accepted;
  observation.rough_score = 0.42;
  observation.refine_score = accepted ? 0.18 : 0.81;
  observation.input_points = 1234U;
  observation.correction_xy = 0.12;
  observation.correction_yaw = 0.03;
  observation.reason = reason;
  return observation;
}

}  // namespace

TEST(AlignmentQualityPolicy, EachFreshInputCanProduceExactlyOneQuality)
{
  localizer::AlignmentQualityPolicy policy;
  const auto accepted = makeObservation(true, "ALIGNMENT_ACCEPTED");

  EXPECT_TRUE(policy.shouldAlign(1U));
  const auto first = policy.recordAlignment(
    localizer::AlignmentMode::kTracking, 1U, 10.0, accepted);
  ASSERT_TRUE(first.has_value());
  EXPECT_EQ(first->sequence, 1U);
  EXPECT_FALSE(policy.shouldAlign(1U));
  EXPECT_FALSE(
    policy.recordAlignment(
      localizer::AlignmentMode::kTracking, 1U, 99.0, accepted).has_value());

  EXPECT_TRUE(policy.shouldAlign(2U));
  const auto second = policy.recordAlignment(
    localizer::AlignmentMode::kTracking, 2U, 11.0, accepted);
  ASSERT_TRUE(second.has_value());
  EXPECT_EQ(second->sequence, 2U);
}

TEST(AlignmentQualityPolicy, QualitySequenceCountsAlignmentsNotSkippedInputNumbers)
{
  localizer::AlignmentQualityPolicy policy;
  const auto accepted = makeObservation(true, "ALIGNMENT_ACCEPTED");

  const auto first = policy.recordAlignment(
    localizer::AlignmentMode::kTracking, 7U, 10.0, accepted);
  const auto second = policy.recordAlignment(
    localizer::AlignmentMode::kTracking, 42U, 11.0, accepted);

  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(second.has_value());
  EXPECT_EQ(first->sequence, 1U);
  EXPECT_EQ(second->sequence, 2U);
  EXPECT_EQ(second->health.last_aligned_sequence, 42U);
}

TEST(AlignmentQualityPolicy, PreservesAcceptedAndRejectedReportFields)
{
  localizer::AlignmentQualityPolicy policy;
  const auto accepted = makeObservation(true, "ALIGNMENT_ACCEPTED");
  const auto rejected = makeObservation(false, "REFINE_SCORE_ABOVE_THRESHOLD");

  const auto first = policy.recordAlignment(
    localizer::AlignmentMode::kTracking, 1U, 10.0, accepted);
  const auto second = policy.recordAlignment(
    localizer::AlignmentMode::kTracking, 2U, 11.0, rejected);

  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(second.has_value());
  EXPECT_TRUE(first->observation.accepted);
  EXPECT_TRUE(first->observation.rough_converged);
  EXPECT_TRUE(first->observation.refine_converged);
  EXPECT_DOUBLE_EQ(first->observation.rough_score, 0.42);
  EXPECT_DOUBLE_EQ(first->observation.refine_score, 0.18);
  EXPECT_EQ(first->observation.input_points, 1234U);
  EXPECT_DOUBLE_EQ(first->observation.correction_xy, 0.12);
  EXPECT_DOUBLE_EQ(first->observation.correction_yaw, 0.03);
  EXPECT_EQ(first->observation.reason, "ALIGNMENT_ACCEPTED");

  EXPECT_FALSE(second->observation.accepted);
  EXPECT_TRUE(second->observation.rough_converged);
  EXPECT_FALSE(second->observation.refine_converged);
  EXPECT_EQ(second->observation.reason, "REFINE_SCORE_ABOVE_THRESHOLD");
  EXPECT_EQ(second->health.state, localizer::TrackingState::kSuspect);
}

TEST(AlignmentQualityPolicy, RelocalizeAndTrackingCountersStayIndependent)
{
  localizer::AlignmentQualityPolicy policy;
  const auto rejected = makeObservation(false, "ALIGNMENT_REJECTED");

  const auto relocalize = policy.recordAlignment(
    localizer::AlignmentMode::kRelocalize, 1U, 10.0, rejected);
  const auto tracking = policy.recordAlignment(
    localizer::AlignmentMode::kTracking, 2U, 11.0, rejected);

  ASSERT_TRUE(relocalize.has_value());
  ASSERT_TRUE(tracking.has_value());
  EXPECT_EQ(relocalize->health.consecutive_failures, 1U);
  EXPECT_EQ(tracking->health.consecutive_failures, 1U);
  EXPECT_EQ(tracking->health.state, localizer::TrackingState::kSuspect);
}

TEST(AlignmentQualityPolicy, RelocalizationResetDoesNotPermitOldCloudReuse)
{
  localizer::AlignmentQualityPolicy policy;
  const auto rejected = makeObservation(false, "ALIGNMENT_REJECTED");
  const auto accepted = makeObservation(true, "ALIGNMENT_ACCEPTED");

  ASSERT_TRUE(
    policy.recordAlignment(
      localizer::AlignmentMode::kTracking, 5U, 10.0, rejected).has_value());
  policy.resetForRelocalization();

  EXPECT_FALSE(policy.shouldAlign(5U));
  EXPECT_FALSE(
    policy.recordAlignment(
      localizer::AlignmentMode::kRelocalize, 5U, 11.0, accepted).has_value());

  const auto relocalize = policy.recordAlignment(
    localizer::AlignmentMode::kRelocalize, 6U, 12.0, accepted);
  ASSERT_TRUE(relocalize.has_value());
  EXPECT_EQ(relocalize->sequence, 2U);
  EXPECT_EQ(relocalize->health.consecutive_failures, 0U);
  EXPECT_EQ(relocalize->health.consecutive_successes, 1U);
  EXPECT_EQ(relocalize->health.state, localizer::TrackingState::kHealthy);
}

TEST(AlignmentQualityPolicy, ResetClearsTrackingRecoveryEvidence)
{
  localizer::AlignmentQualityPolicy policy;
  const auto rejected = makeObservation(false, "ALIGNMENT_REJECTED");
  const auto accepted = makeObservation(true, "ALIGNMENT_ACCEPTED");

  ASSERT_TRUE(
    policy.recordAlignment(
      localizer::AlignmentMode::kTracking, 1U, 10.0, rejected).has_value());
  policy.resetForRelocalization();
  ASSERT_TRUE(
    policy.recordAlignment(
      localizer::AlignmentMode::kRelocalize, 2U, 11.0, accepted).has_value());
  const auto tracking = policy.recordAlignment(
    localizer::AlignmentMode::kTracking, 3U, 12.0, accepted);

  ASSERT_TRUE(tracking.has_value());
  EXPECT_EQ(tracking->health.consecutive_failures, 0U);
  EXPECT_EQ(tracking->health.consecutive_successes, 1U);
  EXPECT_EQ(tracking->health.state, localizer::TrackingState::kHealthy);
}

TEST(AlignmentQualityPolicy, RelocalizationResetKeepsRelocalizeCountersSeparate)
{
  localizer::AlignmentQualityPolicy policy;
  const auto rejected = makeObservation(false, "ALIGNMENT_REJECTED");

  const auto first = policy.recordAlignment(
    localizer::AlignmentMode::kRelocalize, 1U, 10.0, rejected);
  policy.resetForRelocalization();
  const auto second = policy.recordAlignment(
    localizer::AlignmentMode::kRelocalize, 2U, 11.0, rejected);

  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(second.has_value());
  EXPECT_EQ(first->health.consecutive_failures, 1U);
  EXPECT_EQ(second->health.consecutive_failures, 2U);
  EXPECT_EQ(second->health.state, localizer::TrackingState::kLost);
}

TEST(AlignmentQualityPolicy, AppliesConfiguredTrackingThresholds)
{
  localizer::TrackingHealthConfig config;
  config.lost_after_failures = 4U;
  config.recover_after_successes = 1U;
  localizer::AlignmentQualityPolicy policy(config);
  const auto accepted = makeObservation(true, "ALIGNMENT_ACCEPTED");
  const auto rejected = makeObservation(false, "ALIGNMENT_REJECTED");

  ASSERT_TRUE(policy.recordAlignment(
      localizer::AlignmentMode::kTracking, 1U, 1.0, accepted).has_value());
  for (std::uint64_t sequence = 2U; sequence < 5U; ++sequence) {
    const auto quality = policy.recordAlignment(
      localizer::AlignmentMode::kTracking, sequence,
      static_cast<double>(sequence), rejected);
    ASSERT_TRUE(quality.has_value());
    EXPECT_EQ(quality->health.state, localizer::TrackingState::kSuspect);
  }

  const auto lost = policy.recordAlignment(
    localizer::AlignmentMode::kTracking, 5U, 5.0, rejected);
  ASSERT_TRUE(lost.has_value());
  EXPECT_EQ(lost->health.state, localizer::TrackingState::kLost);
}

TEST(AlignmentReportSummary, AcceptedReportUsesBestPassingRefineCandidate)
{
  localizer::AlignmentCandidateObservation worse;
  worse.rough_converged = true;
  worse.refine_converged = true;
  worse.refine_passed = true;
  worse.rough_score = 0.30;
  worse.refine_score = 0.20;
  worse.correction_x = 0.3;
  worse.correction_y = 0.4;
  worse.correction_yaw = -0.25;

  auto best = worse;
  best.refine_score = 0.10;
  best.correction_x = 0.06;
  best.correction_y = 0.08;
  best.correction_yaw = -0.05;

  const auto summary = localizer::summarizeAlignmentReport(
    true, true, "", 321U, {worse, best});

  EXPECT_TRUE(summary.accepted);
  EXPECT_TRUE(summary.rough_converged);
  EXPECT_TRUE(summary.refine_converged);
  EXPECT_DOUBLE_EQ(summary.refine_score, 0.10);
  EXPECT_NEAR(summary.correction_xy, 0.10, 1e-12);
  EXPECT_NEAR(summary.correction_yaw, 0.05, 1e-12);
  EXPECT_EQ(summary.input_points, 321U);
  EXPECT_EQ(summary.reason, "ALIGNMENT_ACCEPTED");
}

TEST(AlignmentReportSummary, RejectedReportUsesDeepestBestCandidate)
{
  localizer::AlignmentCandidateObservation rough_only;
  rough_only.rough_converged = true;
  rough_only.rough_score = 0.05;
  rough_only.correction_x = 0.3;
  rough_only.correction_y = 0.4;
  rough_only.correction_yaw = -0.2;

  localizer::AlignmentCandidateObservation refine_candidate;
  refine_candidate.rough_converged = true;
  refine_candidate.refine_converged = true;
  refine_candidate.rough_score = 0.40;
  refine_candidate.refine_score = 0.80;

  const auto summary = localizer::summarizeAlignmentReport(
    false, false, "refine score above threshold", 123U,
    {rough_only, refine_candidate});

  EXPECT_FALSE(summary.accepted);
  EXPECT_TRUE(summary.refine_converged);
  EXPECT_DOUBLE_EQ(summary.refine_score, 0.80);
  EXPECT_EQ(summary.reason, "ALIGNMENT_REJECTED: refine score above threshold");
}

TEST(AlignmentReportSummary, RoughOnlyRejectionKeepsRoughCorrectionEvidence)
{
  localizer::AlignmentCandidateObservation rough_only;
  rough_only.rough_converged = true;
  rough_only.rough_score = 0.5;
  rough_only.correction_x = 0.3;
  rough_only.correction_y = 0.4;
  rough_only.correction_yaw = -0.2;

  const auto summary = localizer::summarizeAlignmentReport(
    false, false, "rough score above threshold", 100U, {rough_only});

  EXPECT_FALSE(summary.accepted);
  EXPECT_NEAR(summary.correction_xy, 0.5, 1e-12);
  EXPECT_NEAR(summary.correction_yaw, 0.2, 1e-12);
}

TEST(AlignmentReportSummary, RejectionReasonMatchesSelectedCandidate)
{
  localizer::AlignmentCandidateObservation selected;
  selected.rough_converged = true;
  selected.refine_converged = true;
  selected.rough_score = 0.2;
  selected.refine_score = 0.4;
  selected.reject_reason = "selected refine score above threshold";

  auto other = selected;
  other.refine_score = 0.8;
  other.reject_reason = "other correction outside limits";

  const auto summary = localizer::summarizeAlignmentReport(
    false, false, "other correction outside limits", 100U, {selected, other});

  EXPECT_EQ(summary.reason, "ALIGNMENT_REJECTED: selected refine score above threshold");
}

TEST(AlignmentReportSummary, ResultReportMismatchFailsClosed)
{
  const auto summary = localizer::summarizeAlignmentReport(
    true, false, "", 0U, {});

  EXPECT_FALSE(summary.accepted);
  EXPECT_FALSE(summary.rough_converged);
  EXPECT_FALSE(summary.refine_converged);
  EXPECT_TRUE(std::isinf(summary.rough_score));
  EXPECT_TRUE(std::isinf(summary.refine_score));
  EXPECT_EQ(summary.reason, "ALIGNMENT_REPORT_MISMATCH");
}

TEST(AlignmentReportSummary, AcceptedReportWithoutPassingCandidateFailsClosed)
{
  localizer::AlignmentCandidateObservation rejected_candidate;
  rejected_candidate.rough_converged = true;
  rejected_candidate.refine_converged = true;
  rejected_candidate.refine_passed = false;
  rejected_candidate.rough_score = 0.2;
  rejected_candidate.refine_score = 0.3;

  const auto summary = localizer::summarizeAlignmentReport(
    true, true, "", 10U, {rejected_candidate});

  EXPECT_FALSE(summary.accepted);
  EXPECT_EQ(summary.reason, "ALIGNMENT_REPORT_INCOMPLETE");
}
