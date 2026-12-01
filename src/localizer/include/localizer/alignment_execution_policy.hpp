#pragma once

#include <functional>

#include "localizer/alignment_quality_policy.hpp"
#include "localizer/alignment_report.hpp"

namespace localizer
{

struct AlignmentExecution
{
  bool result{false};
  AlignmentReport report;
};

AlignmentExecution executeAlignmentWithReport(
  const std::function<bool(AlignmentReport *)> & align);

struct LocalizationLockState
{
  bool localize_success{false};
  bool relocalize_requested{false};
};

struct LocalizationLockDecision
{
  LocalizationLockState state;
  bool should_wake_navigation{false};
};

LocalizationLockDecision applyAlignmentResultToLocalizationLock(
  const LocalizationLockState & current,
  AlignmentMode mode,
  bool alignment_accepted);

}  // namespace localizer
