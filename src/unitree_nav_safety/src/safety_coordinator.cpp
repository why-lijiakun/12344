#include "unitree_nav_safety/safety_coordinator.hpp"

#include <algorithm>
#include <array>

namespace unitree_nav_safety
{
namespace
{

constexpr std::array<EvidenceCategory, 6> kCategories{
  EvidenceCategory::kQ,
  EvidenceCategory::kC,
  EvidenceCategory::kG,
  EvidenceCategory::kP,
  EvidenceCategory::kO,
  EvidenceCategory::kH,
};

struct CategoryAggregate
{
  EvidenceCategory category{EvidenceCategory::kH};
  EvidenceState state{EvidenceState::kUnknown};
  SafetyEvidence trigger;
  bool seen{false};
  bool has_trigger{false};
};

int severity(EvidenceState state)
{
  switch (state) {
    case EvidenceState::kHealthy:
      return 0;
    case EvidenceState::kWarning:
      return 1;
    case EvidenceState::kUnknown:
      return 2;
    case EvidenceState::kSuspect:
    case EvidenceState::kStale:
      return 3;
    case EvidenceState::kHardFault:
      return 4;
  }
  return 4;
}

bool isVote(EvidenceState state)
{
  return state == EvidenceState::kUnknown || state == EvidenceState::kSuspect ||
         state == EvidenceState::kStale;
}

bool isHard(EvidenceState state)
{
  return state == EvidenceState::kHardFault;
}

bool allRequiredHealthy(const SafetyStatusSnapshot & status)
{
  return status.q_state == EvidenceState::kHealthy &&
         status.c_state == EvidenceState::kHealthy &&
         status.g_state == EvidenceState::kHealthy &&
         status.o_state == EvidenceState::kHealthy &&
         status.h_state == EvidenceState::kHealthy;
}

EvidenceState stateFor(
  const std::array<CategoryAggregate, 6> & aggregates,
  EvidenceCategory category)
{
  const auto match = std::find_if(
    aggregates.begin(), aggregates.end(),
    [category](const CategoryAggregate & aggregate) {return aggregate.category == category;});
  return match == aggregates.end() ? EvidenceState::kUnknown : match->state;
}

std::array<CategoryAggregate, 6> aggregateEvidence(
  const std::vector<SafetyEvidence> & evidence,
  bool & progress_frozen)
{
  std::array<CategoryAggregate, 6> aggregates;
  for (std::size_t i = 0U; i < kCategories.size(); ++i) {
    aggregates[i].category = kCategories[i];
    aggregates[i].trigger.category = kCategories[i];
  }

  for (const auto & sample : evidence) {
    if (sample.category == EvidenceCategory::kO && sample.freezes_progress && isVote(sample.state)) {
      progress_frozen = true;
    }
  }

  for (const auto & sample : evidence) {
    if (progress_frozen && sample.category == EvidenceCategory::kP) {
      continue;
    }
    auto match = std::find_if(
      aggregates.begin(), aggregates.end(),
      [&sample](const CategoryAggregate & aggregate) {
        return aggregate.category == sample.category;
      });
    if (match == aggregates.end()) {
      continue;
    }
    if (!match->seen || severity(sample.state) > severity(match->state)) {
      match->seen = true;
      match->state = sample.state;
      match->trigger = sample;
      match->has_trigger = sample.state != EvidenceState::kHealthy;
    } else if (!match->has_trigger && sample.state != EvidenceState::kHealthy) {
      match->seen = true;
      match->trigger = sample;
      match->has_trigger = true;
    }
  }

  if (progress_frozen) {
    auto match = std::find_if(
      aggregates.begin(), aggregates.end(),
      [](const CategoryAggregate & aggregate) {
        return aggregate.category == EvidenceCategory::kP;
      });
    if (match != aggregates.end()) {
      match->state = EvidenceState::kHealthy;
      match->has_trigger = false;
      match->trigger = SafetyEvidence{};
      match->trigger.category = EvidenceCategory::kP;
    }
  }

  return aggregates;
}

std::string fallbackCode(const SafetyEvidence & evidence)
{
  if (!evidence.code.empty()) {
    return evidence.code;
  }
  return std::string(evidenceCategoryCode(evidence.category)) + "_" +
         evidenceStateCode(evidence.state);
}

std::string fallbackReason(const SafetyEvidence & evidence)
{
  return evidence.reason.empty() ? fallbackCode(evidence) : evidence.reason;
}

}  // namespace

const char * evidenceCategoryCode(EvidenceCategory category)
{
  switch (category) {
    case EvidenceCategory::kQ:
      return "Q";
    case EvidenceCategory::kC:
      return "C";
    case EvidenceCategory::kG:
      return "G";
    case EvidenceCategory::kP:
      return "P";
    case EvidenceCategory::kO:
      return "O";
    case EvidenceCategory::kH:
      return "H";
  }
  return "UNKNOWN";
}

const char * evidenceStateCode(EvidenceState state)
{
  switch (state) {
    case EvidenceState::kUnknown:
      return "UNKNOWN";
    case EvidenceState::kHealthy:
      return "HEALTHY";
    case EvidenceState::kWarning:
      return "WARNING";
    case EvidenceState::kSuspect:
      return "SUSPECT";
    case EvidenceState::kHardFault:
      return "HARD_FAULT";
    case EvidenceState::kStale:
      return "STALE";
  }
  return "UNKNOWN";
}

const char * safetyStateCode(SafetyState state)
{
  switch (state) {
    case SafetyState::kNormal:
      return "NORMAL";
    case SafetyState::kProtectiveStop:
      return "PROTECTIVE_STOP";
    case SafetyState::kFaultLocked:
      return "FAULT_LOCKED";
    case SafetyState::kRecovering:
      return "RECOVERING";
  }
  return "UNKNOWN";
}

const char * stopObservationPhaseCode(StopObservationPhase phase)
{
  switch (phase) {
    case StopObservationPhase::kInactive:
      return "INACTIVE";
    case StopObservationPhase::kObserve:
      return "STOP_OBSERVE";
    case StopObservationPhase::kRecoveryCheck:
      return "RECOVERY_CHECK";
  }
  return "UNKNOWN";
}

SafetyCoordinatorDecision SafetyCoordinator::evaluate(const SafetyCoordinatorInput & input)
{
  SafetyCoordinatorDecision decision;
  decision.status.route_id = input.route_id;
  decision.status.segment_index = input.segment_index;

  if (fault_latched_) {
    decision.status.event_id = last_event_id_;
    decision.status.global_state = SafetyState::kFaultLocked;
    decision.status.internal_phase = StopObservationPhase::kInactive;
    decision.status.speed_scale = 0.0;
    decision.status.fault_code = fallbackCode(fault_trigger_);
    decision.status.reason = fallbackReason(fault_trigger_);
    decision.fault_latched = true;
    return decision;
  }

  bool progress_frozen = false;
  const auto aggregates = aggregateEvidence(input.evidence, progress_frozen);
  decision.progress_frozen = progress_frozen;
  decision.status.q_state = stateFor(aggregates, EvidenceCategory::kQ);
  decision.status.c_state = stateFor(aggregates, EvidenceCategory::kC);
  decision.status.g_state = stateFor(aggregates, EvidenceCategory::kG);
  decision.status.p_state = stateFor(aggregates, EvidenceCategory::kP);
  decision.status.o_state = stateFor(aggregates, EvidenceCategory::kO);
  decision.status.h_state = stateFor(aggregates, EvidenceCategory::kH);

  const CategoryAggregate * first_hard = nullptr;
  std::vector<const CategoryAggregate *> votes;
  for (const auto & aggregate : aggregates) {
    if (isHard(aggregate.state)) {
      first_hard = &aggregate;
      break;
    }
    if (isVote(aggregate.state)) {
      votes.push_back(&aggregate);
    }
  }

  if (first_hard != nullptr) {
    decision.status.global_state = SafetyState::kFaultLocked;
    decision.status.internal_phase = StopObservationPhase::kInactive;
    decision.status.speed_scale = 0.0;
    decision.status.fault_code = fallbackCode(first_hard->trigger);
    decision.status.reason = fallbackReason(first_hard->trigger);
    decision.fault_latched = true;
    fault_latched_ = true;
    fault_trigger_ = first_hard->trigger;
    decision.event = makeEvent(input, decision.status, first_hard->trigger);
    decision.status.event_id = decision.event->event_id;
    decision.event->status = decision.status;
    return decision;
  }

  if (votes.size() >= 2U) {
    const auto & trigger = votes.front()->trigger;
    decision.status.global_state = SafetyState::kFaultLocked;
    decision.status.internal_phase = StopObservationPhase::kInactive;
    decision.status.speed_scale = 0.0;
    decision.status.fault_code = fallbackCode(trigger);
    decision.status.reason = fallbackReason(trigger);
    decision.fault_latched = true;
    fault_latched_ = true;
    fault_trigger_ = trigger;
    decision.event = makeEvent(input, decision.status, trigger);
    decision.status.event_id = decision.event->event_id;
    decision.event->status = decision.status;
    return decision;
  }

  if (votes.size() == 1U) {
    const auto & trigger = votes.front()->trigger;
    decision.status.global_state = SafetyState::kProtectiveStop;
    decision.status.internal_phase = StopObservationPhase::kObserve;
    decision.status.speed_scale = 0.0;
    decision.status.fault_code = protective_stop_active_ && !allRequiredHealthy(decision.status) ?
      "SAFETY_RECOVERY_WAITING_EVIDENCE" : fallbackCode(trigger);
    decision.status.reason = fallbackReason(trigger);
    if (!protective_stop_active_) {
      decision.event = makeEvent(input, decision.status, trigger);
      decision.status.event_id = decision.event->event_id;
      decision.event->status = decision.status;
    } else {
      decision.status.event_id = last_event_id_;
    }
    protective_stop_active_ = true;
    return decision;
  }

  if (protective_stop_active_ && allRequiredHealthy(decision.status)) {
    if (input.requested_state == SafetyState::kRecovering ||
      input.requested_phase == StopObservationPhase::kRecoveryCheck)
    {
      decision.status.global_state = SafetyState::kRecovering;
      decision.status.internal_phase = StopObservationPhase::kRecoveryCheck;
      decision.status.speed_scale = 0.0;
      decision.status.fault_code = "SAFETY_RECOVERY_CHECK";
      decision.status.reason = "waiting for level 1 recovery transition";
      decision.status.event_id = last_event_id_;
      return decision;
    }

    decision.status.global_state = SafetyState::kNormal;
    decision.status.internal_phase = StopObservationPhase::kInactive;
    decision.status.speed_scale = 1.0;
    decision.command_allowed = true;
    SafetyEvidence trigger;
    trigger.category = EvidenceCategory::kH;
    trigger.state = EvidenceState::kHealthy;
    trigger.code = "SAFETY_RECOVERY_LEVEL_1_READY";
    trigger.reason = "RECOVERY_LEVEL_1_READY";
    decision.event = makeEvent(input, decision.status, trigger, "RECOVERY_LEVEL_1_READY");
    decision.status.event_id = decision.event->event_id;
    decision.event->status = decision.status;
    protective_stop_active_ = false;
    return decision;
  }

  if (!allRequiredHealthy(decision.status)) {
    decision.status.global_state = SafetyState::kProtectiveStop;
    decision.status.internal_phase = StopObservationPhase::kObserve;
    decision.status.speed_scale = 0.0;
    decision.status.fault_code = "SAFETY_RECOVERY_WAITING_EVIDENCE";
    decision.status.reason = "required Q/C/G/O/H evidence is not fully healthy";
    decision.status.event_id = last_event_id_;
    protective_stop_active_ = true;
    return decision;
  }

  decision.status.global_state = SafetyState::kNormal;
  decision.status.internal_phase = StopObservationPhase::kInactive;
  decision.status.speed_scale = 1.0;
  decision.status.event_id = last_event_id_;
  decision.command_allowed = true;
  protective_stop_active_ = false;
  return decision;
}

void SafetyCoordinator::resetFaultLatch()
{
  fault_latched_ = false;
  fault_trigger_ = SafetyEvidence{};
  protective_stop_active_ = false;
}

SafetyEventRecord SafetyCoordinator::makeEvent(
  const SafetyCoordinatorInput & input,
  const SafetyStatusSnapshot & status,
  const SafetyEvidence & trigger,
  const std::string & recovery_result)
{
  SafetyEventRecord event;
  event.event_id = next_event_id_++;
  last_event_id_ = event.event_id;
  event.status = status;
  event.trigger_category = trigger.category;
  event.trigger_level = trigger.state;
  event.observed_translation = trigger.observed_translation;
  event.observed_yaw = trigger.observed_yaw;
  event.threshold_translation = trigger.threshold_translation;
  event.threshold_yaw = trigger.threshold_yaw;
  event.innovation_along = trigger.innovation_along;
  event.innovation_cross = trigger.innovation_cross;
  event.innovation_yaw = trigger.innovation_yaw;
  event.odom_net_translation = trigger.odom_net_translation;
  event.odom_cumulative_path = trigger.odom_cumulative_path;
  event.odom_net_yaw = trigger.odom_net_yaw;
  event.odom_cumulative_yaw = trigger.odom_cumulative_yaw;
  event.quality_sequence = input.quality_sequence;
  event.recovery_level = recovery_result.empty() ? 0U : 1U;
  event.recovery_result = recovery_result;
  return event;
}

}  // namespace unitree_nav_safety
