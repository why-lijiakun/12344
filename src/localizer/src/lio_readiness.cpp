#include "localizer/lio_readiness.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

namespace localizer
{

LioReadinessTracker::LioReadinessTracker(LioReadinessConfig config)
: config_(config)
{
  config_.minimum_consecutive_inputs = std::max(1U, config_.minimum_consecutive_inputs);
  if (!std::isfinite(config_.stale_timeout_sec) || config_.stale_timeout_sec <= 0.0) {
    config_.stale_timeout_sec = 1.0;
  }
}

void LioReadinessTracker::observe(
  std::uint64_t sequence,
  double source_stamp_sec,
  double steady_stamp_sec,
  bool valid,
  const std::string & invalid_reason)
{
  const bool finite_time = std::isfinite(source_stamp_sec) && source_stamp_sec > 0.0 &&
    std::isfinite(steady_stamp_sec) && steady_stamp_sec >= 0.0;
  const bool advances = !initialized_ ||
    (sequence > last_sequence_ && source_stamp_sec > last_source_stamp_sec_ &&
    steady_stamp_sec > last_steady_stamp_sec_);
  if (!valid || !finite_time || !advances) {
    consecutive_valid_inputs_ = 0U;
    if (!valid) {
      last_reject_reason_ = invalid_reason.empty() ?
        "latest synchronized cloud/odom input is invalid" : invalid_reason;
    } else if (!finite_time) {
      last_reject_reason_ = "latest synchronized cloud/odom input has invalid timestamps";
    } else {
      last_reject_reason_ =
        "latest synchronized cloud/odom input did not advance monotonically";
    }
    return;
  }

  initialized_ = true;
  last_sequence_ = sequence;
  last_source_stamp_sec_ = source_stamp_sec;
  last_steady_stamp_sec_ = steady_stamp_sec;
  last_reject_reason_.clear();
  if (consecutive_valid_inputs_ < std::numeric_limits<std::uint32_t>::max()) {
    ++consecutive_valid_inputs_;
  }
}

bool LioReadinessTracker::ready(double steady_now_sec) const
{
  return status(steady_now_sec).ready;
}

LioReadinessStatus LioReadinessTracker::status(double steady_now_sec) const
{
  LioReadinessStatus result;
  result.initialized = initialized_;
  result.consecutive_valid_inputs = consecutive_valid_inputs_;
  result.minimum_consecutive_inputs = config_.minimum_consecutive_inputs;
  result.stale_timeout_sec = config_.stale_timeout_sec;

  auto format_seconds = [](double value) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(3) << value;
    return stream.str();
  };

  if (!initialized_) {
    result.reason = last_reject_reason_.empty() ?
      "no valid synchronized cloud/odom input has been received yet" :
      last_reject_reason_;
    return result;
  }
  if (!std::isfinite(steady_now_sec)) {
    result.reason = "steady clock timestamp is invalid";
    return result;
  }
  if (steady_now_sec < last_steady_stamp_sec_) {
    result.reason = "steady clock moved backwards relative to latest input";
    return result;
  }

  result.input_age_sec = steady_now_sec - last_steady_stamp_sec_;
  if (result.input_age_sec > config_.stale_timeout_sec) {
    result.reason = "latest synchronized cloud/odom input is stale: age=" +
      format_seconds(result.input_age_sec) + "s timeout=" +
      format_seconds(config_.stale_timeout_sec) + "s";
    return result;
  }
  if (consecutive_valid_inputs_ == 0U && !last_reject_reason_.empty()) {
    result.reason = last_reject_reason_;
    return result;
  }
  if (consecutive_valid_inputs_ < config_.minimum_consecutive_inputs) {
    result.reason = "waiting for consecutive valid synchronized cloud/odom inputs: current=" +
      std::to_string(consecutive_valid_inputs_) + " required=" +
      std::to_string(config_.minimum_consecutive_inputs);
    return result;
  }

  result.ready = true;
  result.reason = "ready: consecutive valid synchronized cloud/odom inputs=" +
    std::to_string(consecutive_valid_inputs_) + " input_age=" +
    format_seconds(result.input_age_sec) + "s";
  return result;
}

void LioReadinessTracker::reset()
{
  initialized_ = false;
  last_sequence_ = 0U;
  last_source_stamp_sec_ = 0.0;
  last_steady_stamp_sec_ = 0.0;
  consecutive_valid_inputs_ = 0U;
  last_reject_reason_ = "no synchronized cloud/odom input has been observed yet";
}

}  // namespace localizer
