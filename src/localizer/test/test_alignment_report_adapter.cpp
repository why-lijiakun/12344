#include <gtest/gtest.h>

#include "localizer/alignment_report_adapter.hpp"

TEST(AlignmentReportAdapter, RoughOnlyRejectionUsesRoughEvidenceAndCandidateReason)
{
  AlignmentReport report;
  report.accepted = false;
  report.reject_reason = "report-level fallback";

  AlignmentCandidateReport candidate;
  candidate.rough_converged = true;
  candidate.rough_score = 0.7;
  candidate.rough_final_dx = 0.3;
  candidate.rough_final_dy = 0.4;
  candidate.rough_final_dyaw = -0.2;
  candidate.reject_reason = "rough score above threshold";
  report.candidates.push_back(candidate);

  const auto observation = localizer::adaptAlignmentReport(report, false, 500U);

  EXPECT_FALSE(observation.accepted);
  EXPECT_TRUE(observation.rough_converged);
  EXPECT_FALSE(observation.refine_converged);
  EXPECT_DOUBLE_EQ(observation.rough_score, 0.7);
  EXPECT_NEAR(observation.correction_xy, 0.5, 1e-12);
  EXPECT_NEAR(observation.correction_yaw, 0.2, 1e-12);
  EXPECT_EQ(observation.input_points, 500U);
  EXPECT_EQ(observation.reason, "ALIGNMENT_REJECTED: rough score above threshold");
}

TEST(AlignmentReportAdapter, AcceptedReportUsesBestPassingRefineCandidate)
{
  AlignmentReport report;
  report.accepted = true;

  AlignmentCandidateReport worse;
  worse.rough_converged = true;
  worse.refine_converged = true;
  worse.refine_passed = true;
  worse.rough_score = 0.3;
  worse.refine_score = 0.2;
  worse.final_dx = 0.3;
  worse.final_dy = 0.4;

  auto best = worse;
  best.refine_score = 0.1;
  best.final_dx = 0.06;
  best.final_dy = 0.08;
  best.final_dyaw = -0.05;
  report.candidates = {worse, best};

  const auto observation = localizer::adaptAlignmentReport(report, true, 1000U);

  EXPECT_TRUE(observation.accepted);
  EXPECT_DOUBLE_EQ(observation.refine_score, 0.1);
  EXPECT_NEAR(observation.correction_xy, 0.1, 1e-12);
  EXPECT_NEAR(observation.correction_yaw, 0.05, 1e-12);
  EXPECT_EQ(observation.reason, "ALIGNMENT_ACCEPTED");
}
