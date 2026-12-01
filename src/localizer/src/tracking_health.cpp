#include "localizer/tracking_health.hpp"

namespace localizer
{

TrackingHealthTracker::TrackingHealthTracker(TrackingHealthConfig config)
: config_(config)
{
  if (config_.lost_after_failures == 0U) {
    config_.lost_after_failures = 1U;
  }
  if (config_.recover_after_successes == 0U) {
    config_.recover_after_successes = 1U;
  }
}

TrackingHealthSnapshot TrackingHealthTracker::observe(
  bool accepted,
  std::uint64_t input_sequence,
  double alignment_stamp_sec)
{
  if (has_observation_) {
    if (input_sequence == snapshot_.last_aligned_sequence) {
      return snapshot_;
    }

    if (input_sequence < snapshot_.last_aligned_sequence) {
      snapshot_.state = TrackingState::kLost;
      snapshot_.last_alignment_accepted = false;
      snapshot_.consecutive_successes = 0;
      return snapshot_;
    }
  }

  const auto previous_state = snapshot_.state;
  has_observation_ = true;
  snapshot_.last_alignment_accepted = accepted;
  snapshot_.input_sequence = input_sequence;
  snapshot_.last_aligned_sequence = input_sequence;
  snapshot_.last_alignment_stamp_sec = alignment_stamp_sec;

  if (accepted) {
    snapshot_.consecutive_failures = 0;
    ++snapshot_.consecutive_successes;
    snapshot_.last_accepted_stamp_sec = alignment_stamp_sec;

    if (
      previous_state == TrackingState::kUnknown ||
      previous_state == TrackingState::kHealthy ||
      snapshot_.consecutive_successes >= config_.recover_after_successes)
    {
      snapshot_.state = TrackingState::kHealthy;
    } else {
      snapshot_.state = TrackingState::kSuspect;
    }
  } else {
    snapshot_.consecutive_successes = 0;
    ++snapshot_.consecutive_failures;
    snapshot_.state =
      previous_state == TrackingState::kLost ||
      snapshot_.consecutive_failures >= config_.lost_after_failures ?
      TrackingState::kLost : TrackingState::kSuspect;
  }

  return snapshot_;
}

TrackingHealthSnapshot TrackingHealthTracker::snapshot() const
{
  return snapshot_;
}

void TrackingHealthTracker::resetForRelocalization()
{
  snapshot_ = TrackingHealthSnapshot{};
  has_observation_ = false;
}

}  // namespace localizer
