#include "localizer/alignment_quality_policy.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace localizer
{

AlignmentQualityPolicy::AlignmentQualityPolicy(TrackingHealthConfig tracking_config)
: tracking_tracker_(tracking_config)
{
}

void AlignmentQualityPolicy::configureTracking(TrackingHealthConfig tracking_config)
{
  tracking_tracker_ = TrackingHealthTracker(tracking_config);
}

AlignmentObservation summarizeAlignmentReport(
  bool alignment_result,
  bool report_accepted,
  const std::string & reject_reason,
  std::size_t raw_input_points,
  const std::vector<AlignmentCandidateObservation> & candidates)
{
  AlignmentObservation observation;
  observation.accepted = alignment_result && report_accepted;
  observation.rough_score = std::numeric_limits<double>::infinity();
  observation.refine_score = std::numeric_limits<double>::infinity();
  observation.input_points = static_cast<std::uint32_t>(std::min<std::size_t>(
      raw_input_points, std::numeric_limits<std::uint32_t>::max()));

  const AlignmentCandidateObservation * selected = nullptr;
  int selected_stage = -1;
  double selected_score = std::numeric_limits<double>::infinity();
  for (const auto & candidate : candidates) {
    if (report_accepted && !candidate.refine_passed) {
      continue;
    }

    int stage = 0;
    double score = std::numeric_limits<double>::infinity();
    if (candidate.refine_converged && std::isfinite(candidate.refine_score)) {
      stage = 2;
      score = candidate.refine_score;
    } else if (candidate.rough_converged && std::isfinite(candidate.rough_score)) {
      stage = 1;
      score = candidate.rough_score;
    }

    if (
      selected == nullptr || stage > selected_stage ||
      (stage == selected_stage && score < selected_score))
    {
      selected = &candidate;
      selected_stage = stage;
      selected_score = score;
    }
  }

  if (selected != nullptr) {
    observation.rough_converged = selected->rough_converged;
    observation.refine_converged = selected->refine_converged;
    observation.rough_score = selected->rough_score;
    observation.refine_score = selected->refine_score;
    observation.correction_xy = std::hypot(selected->correction_x, selected->correction_y);
    observation.correction_yaw = std::fabs(selected->correction_yaw);
  }

  const bool accepted_report_complete =
    !report_accepted ||
    (selected != nullptr && selected->refine_passed && selected->rough_converged &&
    selected->refine_converged && std::isfinite(selected->rough_score) &&
    std::isfinite(selected->refine_score));
  observation.accepted = alignment_result && report_accepted && accepted_report_complete;

  const std::string & selected_reject_reason =
    selected != nullptr && !selected->reject_reason.empty() ?
    selected->reject_reason : reject_reason;

  if (alignment_result != report_accepted) {
    observation.accepted = false;
    observation.reason = "ALIGNMENT_REPORT_MISMATCH";
  } else if (report_accepted && !accepted_report_complete) {
    observation.accepted = false;
    observation.reason = "ALIGNMENT_REPORT_INCOMPLETE";
  } else if (observation.accepted) {
    observation.reason = "ALIGNMENT_ACCEPTED";
  } else if (selected_reject_reason.empty()) {
    observation.reason = "ALIGNMENT_REJECTED";
  } else {
    observation.reason = "ALIGNMENT_REJECTED: " + selected_reject_reason;
  }

  return observation;
}

bool AlignmentQualityPolicy::shouldAlign(std::uint64_t input_sequence) const
{
  return !has_aligned_input_ || input_sequence > last_aligned_input_sequence_;
}

std::optional<AlignmentQualitySnapshot> AlignmentQualityPolicy::recordAlignment(
  AlignmentMode mode,
  std::uint64_t input_sequence,
  double alignment_stamp_sec,
  const AlignmentObservation & observation)
{
  if (!shouldAlign(input_sequence) ||
    quality_sequence_ == std::numeric_limits<std::uint64_t>::max())
  {
    return std::nullopt;
  }

  has_aligned_input_ = true;
  last_aligned_input_sequence_ = input_sequence;
  ++quality_sequence_;

  TrackingHealthTracker & tracker =
    mode == AlignmentMode::kTracking ? tracking_tracker_ : relocalize_tracker_;

  AlignmentQualitySnapshot snapshot;
  snapshot.sequence = quality_sequence_;
  snapshot.mode = mode;
  snapshot.health = tracker.observe(
    observation.accepted, input_sequence, alignment_stamp_sec);
  snapshot.observation = observation;
  return snapshot;
}

void AlignmentQualityPolicy::resetForRelocalization()
{
  tracking_tracker_.resetForRelocalization();
}

}  // namespace localizer
