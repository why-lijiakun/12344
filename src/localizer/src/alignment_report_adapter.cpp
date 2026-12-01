#include "localizer/alignment_report_adapter.hpp"

#include <vector>

namespace localizer
{

AlignmentObservation adaptAlignmentReport(
  const AlignmentReport & report,
  bool alignment_result,
  std::size_t raw_input_points)
{
  std::vector<AlignmentCandidateObservation> candidates;
  candidates.reserve(report.candidates.size());
  for (const auto & candidate : report.candidates) {
    candidates.push_back(
      {
        candidate.rough_converged,
        candidate.refine_converged,
        candidate.refine_passed,
        candidate.rough_score,
        candidate.refine_score,
        candidate.refine_converged ? candidate.final_dx : candidate.rough_final_dx,
        candidate.refine_converged ? candidate.final_dy : candidate.rough_final_dy,
        candidate.refine_converged ? candidate.final_dyaw : candidate.rough_final_dyaw,
        candidate.reject_reason});
  }

  return summarizeAlignmentReport(
    alignment_result,
    report.accepted,
    report.reject_reason,
    raw_input_points,
    candidates);
}

}  // namespace localizer
