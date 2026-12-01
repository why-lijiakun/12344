#pragma once

#include <cstddef>
#include <functional>
#include <vector>

#include "localizer/candidate_search_policy.h"

namespace localizer
{

struct CandidateStageResult
{
  bool converged{false};
  bool passed{false};
  double score{0.0};
};

enum class CandidateRunState
{
  kRejected,
  kAccepted,
  kObsolete,
};

struct CandidateRunResult
{
  CandidateRunState state{CandidateRunState::kRejected};
  int accepted_candidate_index{-1};
  std::size_t attempted_candidates{0U};
};

inline CandidateRunResult runCandidatesFirstSuccess(
  const std::vector<CandidateOffset> & candidates,
  const std::function<bool()> & canceled,
  const std::function<CandidateStageResult(const CandidateOffset &)> & rough,
  const std::function<CandidateStageResult(const CandidateOffset &)> & refine)
{
  CandidateRunResult result;
  for (const auto & candidate : candidates) {
    if (canceled && canceled()) {
      result.state = CandidateRunState::kObsolete;
      return result;
    }
    ++result.attempted_candidates;
    const auto rough_result = rough(candidate);
    if (!rough_result.converged || !rough_result.passed) {
      continue;
    }
    if (canceled && canceled()) {
      result.state = CandidateRunState::kObsolete;
      return result;
    }
    const auto refine_result = refine(candidate);
    if (!refine_result.converged || !refine_result.passed) {
      continue;
    }
    if (canceled && canceled()) {
      result.state = CandidateRunState::kObsolete;
      return result;
    }
    result.state = CandidateRunState::kAccepted;
    result.accepted_candidate_index = candidate.index;
    return result;
  }
  return result;
}

}  // namespace localizer
