#include "localizer/alignment_execution_policy.hpp"

namespace localizer
{

AlignmentExecution executeAlignmentWithReport(
  const std::function<bool(AlignmentReport *)> & align)
{
  AlignmentExecution execution;
  if (!align) {
    execution.report.reject_reason = "alignment callback missing";
    return execution;
  }

  execution.result = align(&execution.report);
  return execution;
}

LocalizationLockDecision applyAlignmentResultToLocalizationLock(
  const LocalizationLockState & current,
  AlignmentMode mode,
  bool alignment_accepted)
{
  LocalizationLockDecision decision;
  decision.state = current;
  if (mode == AlignmentMode::kTracking) {
    return decision;
  }

  if (alignment_accepted && current.relocalize_requested) {
    decision.should_wake_navigation = !current.localize_success;
    decision.state.localize_success = true;
    decision.state.relocalize_requested = false;
  } else if (!alignment_accepted) {
    decision.state.relocalize_requested = false;
  }
  return decision;
}

}  // namespace localizer
