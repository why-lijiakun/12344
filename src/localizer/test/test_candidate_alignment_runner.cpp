#include <gtest/gtest.h>

#include <vector>

#include "localizer/candidate_alignment_runner.hpp"

TEST(CandidateAlignmentRunner, StopsAtFirstFullyAcceptedCandidate)
{
  std::vector<localizer::CandidateOffset> candidates(4U);
  for (std::size_t index = 0; index < candidates.size(); ++index) {
    candidates[index].index = static_cast<int>(index);
  }
  int rough_calls = 0;
  int refine_calls = 0;

  const auto result = localizer::runCandidatesFirstSuccess(
    candidates,
    []() {return false;},
    [&rough_calls](const localizer::CandidateOffset & candidate) {
      ++rough_calls;
      localizer::CandidateStageResult result;
      result.converged = true;
      result.score = candidate.index == 0 ? 1.0 : 0.1;
      result.passed = candidate.index != 0;
      return result;
    },
    [&refine_calls](const localizer::CandidateOffset & candidate) {
      ++refine_calls;
      localizer::CandidateStageResult result;
      result.converged = true;
      result.score = candidate.index == 1 ? 0.9 : 0.05;
      result.passed = candidate.index >= 2;
      return result;
    });

  EXPECT_EQ(result.state, localizer::CandidateRunState::kAccepted);
  EXPECT_EQ(result.accepted_candidate_index, 2);
  EXPECT_EQ(result.attempted_candidates, 3U);
  EXPECT_EQ(rough_calls, 3);
  EXPECT_EQ(refine_calls, 2);
}

TEST(CandidateAlignmentRunner, ObsoleteRequestStopsWithoutOrdinaryFailure)
{
  std::vector<localizer::CandidateOffset> candidates(3U);
  int cancellation_checks = 0;
  int rough_calls = 0;

  const auto result = localizer::runCandidatesFirstSuccess(
    candidates,
    [&cancellation_checks]() {
      ++cancellation_checks;
      return cancellation_checks >= 2;
    },
    [&rough_calls](const localizer::CandidateOffset &) {
      ++rough_calls;
      return localizer::CandidateStageResult{};
    },
    [](const localizer::CandidateOffset &) {
      return localizer::CandidateStageResult{};
    });

  EXPECT_EQ(result.state, localizer::CandidateRunState::kObsolete);
  EXPECT_EQ(rough_calls, 1);
}
