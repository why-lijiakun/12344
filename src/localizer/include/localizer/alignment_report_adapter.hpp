#pragma once

#include <cstddef>

#include "localizer/alignment_quality_policy.hpp"
#include "localizer/alignment_report.hpp"

namespace localizer
{

AlignmentObservation adaptAlignmentReport(
  const AlignmentReport & report,
  bool alignment_result,
  std::size_t raw_input_points);

}  // namespace localizer
