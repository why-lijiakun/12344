#include "unitree_topo_nav/localization_quality_adapter.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <utility>

namespace unitree_topo_nav
{
namespace
{

using Quality = unitree_navigation_msgs::msg::LocalizationQuality;

bool isValidConfig(const LocalizationQualityGateConfig & config)
{
  return std::isfinite(config.stale_suspect_timeout_sec) &&
         std::isfinite(config.stale_hard_timeout_sec) &&
         config.stale_suspect_timeout_sec > 0.0 &&
         config.stale_hard_timeout_sec > config.stale_suspect_timeout_sec &&
         config.suspect_consecutive_failures > 0 &&
         config.hard_consecutive_failures > 0 &&
         config.recovery_consecutive_successes > 0 &&
         config.producer_lost_after_failures > 0 &&
         config.producer_recover_after_successes > 0;
}

bool isValidStamp(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec >= 0 && stamp.nanosec < 1000000000U;
}

double stampSeconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

bool isValidTrackingEvidence(const Quality & quality)
{
  if (quality.sequence == 0U || quality.mode != Quality::MODE_TRACKING ||
    quality.state == Quality::STATE_UNKNOWN || quality.state > Quality::STATE_LOST ||
    quality.header.frame_id.empty() || !isValidStamp(quality.header.stamp) ||
    !isValidStamp(quality.report_stamp) || !std::isfinite(quality.correction_xy) ||
    !std::isfinite(quality.correction_yaw) || quality.correction_xy < 0.0 ||
    quality.correction_yaw < 0.0 || quality.reason.empty())
  {
    return false;
  }

  if (quality.accepted) {
    return quality.state != Quality::STATE_LOST && quality.consecutive_failures == 0U &&
           quality.consecutive_successes > 0U && quality.rough_converged &&
           quality.refine_converged && quality.input_points > 0U &&
           std::isfinite(quality.rough_score) && std::isfinite(quality.refine_score);
  }

  return quality.state != Quality::STATE_HEALTHY &&
         quality.consecutive_failures > 0U && quality.consecutive_successes == 0U;
}

std::uint32_t saturatingIncrement(std::uint32_t value)
{
  return value < std::numeric_limits<std::uint32_t>::max() ? value + 1U : value;
}

bool isProducerStateConsistent(
  const Quality & quality,
  const LocalizationQualitySnapshot & previous,
  bool producer_continuity_known,
  const LocalizationQualityGateConfig & config)
{
  if (!producer_continuity_known) {
    if (quality.accepted) {
      return quality.state == Quality::STATE_HEALTHY ||
             (quality.state == Quality::STATE_SUSPECT &&
             quality.consecutive_successes == 1U);
    }
    const bool expected_lost = quality.consecutive_failures >=
      static_cast<std::uint32_t>(config.producer_lost_after_failures);
    return quality.state ==
           (expected_lost ? Quality::STATE_LOST : Quality::STATE_SUSPECT);
  }

  if (quality.accepted == previous.accepted) {
    const bool active_counter_increased = quality.accepted ?
      quality.consecutive_successes > previous.consecutive_successes :
      quality.consecutive_failures > previous.consecutive_failures;
    if (!active_counter_increased) {
      return false;
    }
  }

  if (quality.accepted) {
    const bool expected_healthy =
      (previous.accepted && previous.reported_state == Quality::STATE_HEALTHY) ||
      quality.consecutive_successes >=
      static_cast<std::uint32_t>(config.producer_recover_after_successes);
    return quality.state ==
           (expected_healthy ? Quality::STATE_HEALTHY : Quality::STATE_SUSPECT);
  }

  const bool expected_lost = previous.reported_state == Quality::STATE_LOST ||
    quality.consecutive_failures >=
    static_cast<std::uint32_t>(config.producer_lost_after_failures);
  return quality.state ==
         (expected_lost ? Quality::STATE_LOST : Quality::STATE_SUSPECT);
}

}  // namespace

const char * localizationQualityReasonCode(LocalizationQualityReason reason)
{
  switch (reason) {
    case LocalizationQualityReason::kNone:
      return "QUALITY_HEALTHY";
    case LocalizationQualityReason::kConfigurationInvalid:
      return "CONFIGURATION_INVALID";
    case LocalizationQualityReason::kNoTrackingEvidence:
      return "NO_TRACKING_EVIDENCE";
    case LocalizationQualityReason::kInvalidEvidence:
      return "INVALID_TRACKING_EVIDENCE";
    case LocalizationQualityReason::kRejected:
      return "TRACKING_REJECTED";
    case LocalizationQualityReason::kSuspectState:
      return "TRACKING_SUSPECT";
    case LocalizationQualityReason::kLostState:
      return "TRACKING_LOST";
    case LocalizationQualityReason::kFailureThreshold:
      return "CONSECUTIVE_FAILURE_THRESHOLD";
    case LocalizationQualityReason::kRelocalizationBoundary:
      return "RELOCALIZATION_EPOCH_BOUNDARY";
    case LocalizationQualityReason::kSequenceGap:
      return "QUALITY_SEQUENCE_GAP";
    case LocalizationQualityReason::kSequenceRollback:
      return "SEQUENCE_ROLLBACK";
    case LocalizationQualityReason::kStaleSuspect:
      return "QUALITY_STALE_SUSPECT";
    case LocalizationQualityReason::kStaleHard:
      return "QUALITY_STALE_HARD";
    case LocalizationQualityReason::kSteadyTimeRollback:
      return "STEADY_TIME_ROLLBACK";
    case LocalizationQualityReason::kRecoveryPending:
      return "RECOVERY_ACCEPTED_EVIDENCE_PENDING";
    case LocalizationQualityReason::kRecoveryCheckRequired:
      return "RECOVERY_CHECK_REQUIRED";
  }
  return "UNKNOWN_QUALITY_REASON";
}

LocalizationQualityRuntimeDecision classifyLocalizationQualityDecision(
  const LocalizationQualityDecision & decision)
{
  LocalizationQualityRuntimeDecision runtime;
  runtime.gate_decision = decision;
  if (decision.command_allowed &&
    decision.safety_state == unitree_nav_safety::SafetyState::kNormal)
  {
    runtime.action = LocalizationQualityGateAction::kAllowCommand;
    return runtime;
  }
  if (decision.recovery_check_required ||
    decision.safety_state == unitree_nav_safety::SafetyState::kRecovering)
  {
    runtime.action = LocalizationQualityGateAction::kFailRecoveryCheckRequired;
    runtime.failure_code = "SAFETY_LOCALIZATION_QUALITY_RECOVERY_REQUIRED";
    runtime.feedback_state = "localization_quality_recovery_required";
    return runtime;
  }
  if (decision.safety_state == unitree_nav_safety::SafetyState::kProtectiveStop) {
    runtime.action = LocalizationQualityGateAction::kFailSuspect;
    runtime.failure_code = "SAFETY_LOCALIZATION_QUALITY_SUSPECT";
    runtime.feedback_state = "localization_quality_suspect";
    return runtime;
  }

  runtime.action = LocalizationQualityGateAction::kFailHard;
  runtime.failure_code = "SAFETY_LOCALIZATION_QUALITY_LOST";
  runtime.feedback_state = "localization_quality_lost";
  return runtime;
}

rclcpp::QoS localizationQualitySubscriptionQos()
{
  rclcpp::QoS qos(rclcpp::KeepLast(10));
  qos.reliable();
  return qos;
}

LocalizationQualityAdapter::LocalizationQualityAdapter(LocalizationQualityGateConfig config)
: LocalizationQualityAdapter(
    std::move(config),
    []() {
      return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    })
{
}

LocalizationQualityAdapter::LocalizationQualityAdapter(
  LocalizationQualityGateConfig config,
  std::function<double()> steady_now)
: config_(std::move(config)), steady_now_(std::move(steady_now))
{
  snapshot_.configuration_valid = isValidConfig(config_);
  if (!snapshot_.configuration_valid) {
    snapshot_.stop_latched = true;
    snapshot_.hard_fault_latched = true;
    current_reason_ = LocalizationQualityReason::kConfigurationInvalid;
  }
}

std::unique_ptr<LocalizationQualityAdapter>
LocalizationQualityAdapter::createWithSteadyClockForTest(
  LocalizationQualityGateConfig config,
  std::function<double()> steady_now)
{
  return std::unique_ptr<LocalizationQualityAdapter>(
    new LocalizationQualityAdapter(std::move(config), std::move(steady_now)));
}

void LocalizationQualityAdapter::latchHardFault(LocalizationQualityReason reason)
{
  snapshot_.stop_latched = true;
  snapshot_.hard_fault_latched = true;
  snapshot_.recovery_accepted_count = 0U;
  current_reason_ = reason;
}

void LocalizationQualityAdapter::resetLocalRunContinuity()
{
  producer_continuity_known_ = false;
  local_outcome_initialized_ = false;
  local_consecutive_failures_ = 0U;
  local_consecutive_successes_ = 0U;
  snapshot_.recovery_accepted_count = 0U;
}

void LocalizationQualityAdapter::update(const Quality & quality)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  updateLocked(quality, steady_now_());
}

void LocalizationQualityAdapter::updateWithInjectedSteadyTimeForTest(
  const Quality & quality,
  double callback_steady_stamp_sec)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  updateLocked(quality, callback_steady_stamp_sec);
}

void LocalizationQualityAdapter::updateLocked(
  const Quality & quality,
  double callback_steady_stamp_sec)
{
  if (last_seen_sequence_initialized_ && quality.sequence == last_seen_sequence_) {
    return;
  }
  if (last_seen_sequence_initialized_ && quality.sequence < last_seen_sequence_) {
    snapshot_.sequence_rollback_latched = true;
    latchHardFault(LocalizationQualityReason::kSequenceRollback);
    return;
  }

  const bool sequence_gap = last_seen_sequence_initialized_ &&
    quality.sequence != last_seen_sequence_ + 1U;
  last_seen_sequence_initialized_ = true;
  last_seen_sequence_ = quality.sequence;

  if (quality.mode == Quality::MODE_RELOCALIZE) {
    resetLocalRunContinuity();
    snapshot_.stop_latched = true;
    current_reason_ = LocalizationQualityReason::kRelocalizationBoundary;
    return;
  }
  if (quality.mode != Quality::MODE_TRACKING) {
    resetLocalRunContinuity();
    snapshot_.tracking_received = true;
    if (!snapshot_.sequence_initialized) {
      snapshot_.evidence_valid = false;
    }
    latchHardFault(LocalizationQualityReason::kInvalidEvidence);
    return;
  }
  if (sequence_gap) {
    resetLocalRunContinuity();
    snapshot_.stop_latched = true;
    current_reason_ = LocalizationQualityReason::kSequenceGap;
  }
  if (!std::isfinite(callback_steady_stamp_sec) ||
    (snapshot_.sequence_initialized &&
    callback_steady_stamp_sec <= snapshot_.callback_steady_stamp_sec))
  {
    snapshot_.tracking_received = true;
    if (!snapshot_.sequence_initialized) {
      snapshot_.evidence_valid = false;
    }
    latchHardFault(LocalizationQualityReason::kSteadyTimeRollback);
    return;
  }

  snapshot_.tracking_received = true;
  const bool evidence_valid = isValidTrackingEvidence(quality);
  if (!evidence_valid) {
    // A newer malformed tracking report advances the anti-replay boundary above, but it cannot
    // bridge producer/local run continuity or refresh the last valid tracking snapshot.
    resetLocalRunContinuity();
    if (!snapshot_.sequence_initialized) {
      snapshot_.evidence_valid = false;
    }
    latchHardFault(LocalizationQualityReason::kInvalidEvidence);
    return;
  }

  if (!local_outcome_initialized_ || quality.accepted != local_last_accepted_) {
    local_consecutive_failures_ = quality.accepted ? 0U : 1U;
    local_consecutive_successes_ = quality.accepted ? 1U : 0U;
  } else if (quality.accepted) {
    local_consecutive_successes_ = saturatingIncrement(local_consecutive_successes_);
    local_consecutive_failures_ = 0U;
  } else {
    local_consecutive_failures_ = saturatingIncrement(local_consecutive_failures_);
    local_consecutive_successes_ = 0U;
  }
  local_outcome_initialized_ = true;
  local_last_accepted_ = quality.accepted;

  if (!isProducerStateConsistent(
      quality, snapshot_, producer_continuity_known_, config_))
  {
    resetLocalRunContinuity();
    latchHardFault(LocalizationQualityReason::kInvalidEvidence);
    return;
  }

  snapshot_.sequence_initialized = true;
  snapshot_.evidence_valid = true;
  snapshot_.sequence = quality.sequence;
  snapshot_.accepted = quality.accepted;
  snapshot_.reported_state = quality.state;
  snapshot_.consecutive_failures = quality.consecutive_failures;
  snapshot_.consecutive_successes = quality.consecutive_successes;
  snapshot_.input_stamp_sec = isValidStamp(quality.header.stamp) ?
    stampSeconds(quality.header.stamp) : std::numeric_limits<double>::quiet_NaN();
  snapshot_.report_stamp_sec = isValidStamp(quality.report_stamp) ?
    stampSeconds(quality.report_stamp) : std::numeric_limits<double>::quiet_NaN();
  snapshot_.callback_steady_stamp_sec = callback_steady_stamp_sec;
  producer_continuity_known_ = true;

  if (!snapshot_.configuration_valid) {
    latchHardFault(LocalizationQualityReason::kConfigurationInvalid);
    return;
  }

  if (!quality.accepted) {
    snapshot_.recovery_accepted_count = 0U;
    const auto consecutive_failures =
      std::max(local_consecutive_failures_, quality.consecutive_failures);
    if (quality.state == Quality::STATE_LOST) {
      snapshot_.stop_latched = true;
      snapshot_.hard_fault_latched = true;
      current_reason_ = LocalizationQualityReason::kLostState;
    } else if (
      consecutive_failures >= static_cast<std::uint32_t>(config_.hard_consecutive_failures))
    {
      snapshot_.stop_latched = true;
      snapshot_.hard_fault_latched = true;
      current_reason_ = LocalizationQualityReason::kFailureThreshold;
    } else if (
      consecutive_failures >= static_cast<std::uint32_t>(config_.suspect_consecutive_failures))
    {
      snapshot_.stop_latched = true;
      current_reason_ = LocalizationQualityReason::kRejected;
    } else if (!snapshot_.stop_latched) {
      current_reason_ = LocalizationQualityReason::kNone;
    }
    return;
  }

  if (snapshot_.stop_latched) {
    snapshot_.recovery_accepted_count =
      saturatingIncrement(snapshot_.recovery_accepted_count);
    current_reason_ = LocalizationQualityReason::kRecoveryPending;
  } else {
    current_reason_ = LocalizationQualityReason::kNone;
  }
}

LocalizationQualitySnapshot LocalizationQualityAdapter::snapshot() const
{
  const std::lock_guard<std::mutex> lock(mutex_);
  return snapshot_;
}

LocalizationQualityDecision LocalizationQualityAdapter::evaluate()
{
  const std::lock_guard<std::mutex> lock(mutex_);
  return evaluateLocked(steady_now_());
}

LocalizationQualityDecision LocalizationQualityAdapter::evaluateWithInjectedSteadyTimeForTest(
  double now_steady_stamp_sec)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  return evaluateLocked(now_steady_stamp_sec);
}

bool LocalizationQualityAdapter::completeProtectiveRecovery(
  std::uint64_t expected_sequence)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!snapshot_.sequence_initialized || snapshot_.sequence != expected_sequence ||
    snapshot_.hard_fault_latched)
  {
    return false;
  }

  const auto decision = evaluateLocked(steady_now_());
  if (decision.sequence != expected_sequence || !decision.recovery_check_required ||
    !decision.level1_recovery_eligible)
  {
    return false;
  }

  snapshot_.stop_latched = false;
  snapshot_.recovery_accepted_count = 0U;
  return true;
}

LocalizationQualityDecision LocalizationQualityAdapter::evaluateLocked(
  double now_steady_stamp_sec)
{
  LocalizationQualityDecision decision;
  decision.sequence = snapshot_.sequence;
  const auto finish_decision = [this, &decision]() {
      decision.hard_fault_latched = snapshot_.hard_fault_latched;
      decision.level1_recovery_eligible =
        decision.recovery_check_required && !snapshot_.hard_fault_latched;
      return decision;
    };

  if (!snapshot_.configuration_valid) {
    decision.reason = LocalizationQualityReason::kConfigurationInvalid;
    return finish_decision();
  }
  if (!snapshot_.tracking_received) {
    latchHardFault(LocalizationQualityReason::kNoTrackingEvidence);
    decision.reason = LocalizationQualityReason::kNoTrackingEvidence;
    return finish_decision();
  }
  if (!snapshot_.evidence_valid) {
    decision.evidence_state = unitree_nav_safety::EvidenceState::kHardFault;
    decision.reason = LocalizationQualityReason::kInvalidEvidence;
    return finish_decision();
  }
  if (!std::isfinite(now_steady_stamp_sec) ||
    now_steady_stamp_sec < snapshot_.callback_steady_stamp_sec ||
    (evaluate_time_initialized_ && now_steady_stamp_sec < last_evaluate_steady_stamp_sec_))
  {
    latchHardFault(LocalizationQualityReason::kSteadyTimeRollback);
    decision.evidence_state = unitree_nav_safety::EvidenceState::kHardFault;
    decision.reason = LocalizationQualityReason::kSteadyTimeRollback;
    return finish_decision();
  }
  evaluate_time_initialized_ = true;
  last_evaluate_steady_stamp_sec_ = now_steady_stamp_sec;
  decision.steady_age_sec = now_steady_stamp_sec - snapshot_.callback_steady_stamp_sec;

  if (decision.steady_age_sec > config_.stale_hard_timeout_sec) {
    latchHardFault(LocalizationQualityReason::kStaleHard);
    decision.evidence_state = unitree_nav_safety::EvidenceState::kStale;
    decision.reason = LocalizationQualityReason::kStaleHard;
    return finish_decision();
  }
  if (decision.steady_age_sec > config_.stale_suspect_timeout_sec) {
    snapshot_.stop_latched = true;
    snapshot_.recovery_accepted_count = 0U;
    current_reason_ = LocalizationQualityReason::kStaleSuspect;
    decision.evidence_state = unitree_nav_safety::EvidenceState::kStale;
    decision.safety_state = unitree_nav_safety::SafetyState::kProtectiveStop;
    decision.reason = LocalizationQualityReason::kStaleSuspect;
    return finish_decision();
  }

  if (!snapshot_.stop_latched) {
    decision.evidence_state = unitree_nav_safety::EvidenceState::kHealthy;
    decision.safety_state = unitree_nav_safety::SafetyState::kNormal;
    decision.reason = LocalizationQualityReason::kNone;
    decision.command_allowed = true;
    return finish_decision();
  }

  if (
    snapshot_.recovery_accepted_count >=
    static_cast<std::uint32_t>(config_.recovery_consecutive_successes) &&
    snapshot_.consecutive_successes >=
    static_cast<std::uint32_t>(config_.recovery_consecutive_successes) &&
    snapshot_.reported_state == Quality::STATE_HEALTHY)
  {
    decision.evidence_state = unitree_nav_safety::EvidenceState::kHealthy;
    decision.safety_state = unitree_nav_safety::SafetyState::kRecovering;
    decision.reason = LocalizationQualityReason::kRecoveryCheckRequired;
    decision.recovery_check_required = true;
    return finish_decision();
  }

  decision.evidence_state = snapshot_.hard_fault_latched ?
    unitree_nav_safety::EvidenceState::kHardFault :
    unitree_nav_safety::EvidenceState::kSuspect;
  decision.safety_state = snapshot_.hard_fault_latched ?
    unitree_nav_safety::SafetyState::kFaultLocked :
    unitree_nav_safety::SafetyState::kProtectiveStop;
  decision.reason = snapshot_.recovery_accepted_count > 0U ?
    LocalizationQualityReason::kRecoveryPending : current_reason_;
  return finish_decision();
}

LocalizationQualityCommandGate::LocalizationQualityCommandGate(
  LocalizationQualityGateConfig config)
: adapter_(std::move(config))
{
}

void LocalizationQualityCommandGate::updateEvidence(const Quality & quality)
{
  adapter_.update(quality);
}

void LocalizationQualityCommandGate::updateEvidenceWithInjectedSteadyTimeForTest(
  const Quality & quality,
  double callback_steady_stamp_sec)
{
  adapter_.updateWithInjectedSteadyTimeForTest(quality, callback_steady_stamp_sec);
}

LocalizationQualitySnapshot LocalizationQualityCommandGate::snapshot() const
{
  return adapter_.snapshot();
}

LocalizationQualityRuntimeDecision LocalizationQualityCommandGate::evaluate(
  LocalizationQualityCommandCheckpoint checkpoint)
{
  auto runtime = classifyLocalizationQualityDecision(adapter_.evaluate());
  runtime.checkpoint = checkpoint;
  return runtime;
}

LocalizationQualityRuntimeDecision
LocalizationQualityCommandGate::evaluateWithInjectedSteadyTimeForTest(
  LocalizationQualityCommandCheckpoint checkpoint,
  double now_steady_stamp_sec)
{
  auto runtime = classifyLocalizationQualityDecision(
    adapter_.evaluateWithInjectedSteadyTimeForTest(now_steady_stamp_sec));
  runtime.checkpoint = checkpoint;
  return runtime;
}

bool LocalizationQualityCommandGate::completeProtectiveRecovery(
  std::uint64_t expected_sequence)
{
  return adapter_.completeProtectiveRecovery(expected_sequence);
}

}  // namespace unitree_topo_nav
