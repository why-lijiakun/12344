#include "unitree_nav_safety/supervisor_gate.hpp"

namespace unitree_nav_safety
{
namespace
{

VelocityCommand zeroCommand()
{
  return VelocityCommand{};
}

SafetyStatusSnapshot makeFaultStatus(
  const SupervisorGateInput & input,
  const std::string & code,
  const std::string & reason,
  EvidenceCategory category)
{
  SafetyStatusSnapshot status;
  status.route_id = input.safety.route_id;
  status.segment_index = input.safety.segment_index;
  status.event_id = input.safety.event_id;
  status.global_state = SafetyState::kFaultLocked;
  status.internal_phase = StopObservationPhase::kInactive;
  status.q_state = input.safety.q_state;
  status.c_state = input.safety.c_state;
  status.g_state = input.safety.g_state;
  status.p_state = input.safety.p_state;
  status.o_state = input.safety.o_state;
  status.h_state = input.safety.h_state;
  status.speed_scale = 0.0;
  status.fault_code = code;
  status.reason = reason;
  switch (category) {
    case EvidenceCategory::kQ:
      status.q_state = EvidenceState::kHardFault;
      break;
    case EvidenceCategory::kC:
      status.c_state = EvidenceState::kHardFault;
      break;
    case EvidenceCategory::kG:
      status.g_state = EvidenceState::kHardFault;
      break;
    case EvidenceCategory::kP:
      status.p_state = EvidenceState::kHardFault;
      break;
    case EvidenceCategory::kO:
      status.o_state = EvidenceState::kHardFault;
      break;
    case EvidenceCategory::kH:
      status.h_state = EvidenceState::kHardFault;
      break;
  }
  return status;
}

SupervisorGateDecision fault(
  const SupervisorGateInput & input,
  const std::string & code,
  const std::string & reason,
  EvidenceCategory category)
{
  SupervisorGateDecision decision;
  decision.command = zeroCommand();
  decision.status = makeFaultStatus(input, code, reason, category);
  decision.fault_code = code;
  decision.reason = reason;
  return decision;
}

SafetyStatusSnapshot fromSafetySnapshot(const SupervisorSafetySnapshot & snapshot)
{
  SafetyStatusSnapshot status;
  status.event_id = snapshot.event_id;
  status.route_id = snapshot.route_id;
  status.segment_index = snapshot.segment_index;
  status.global_state = snapshot.global_state;
  status.internal_phase = snapshot.internal_phase;
  status.q_state = snapshot.q_state;
  status.c_state = snapshot.c_state;
  status.g_state = snapshot.g_state;
  status.p_state = snapshot.p_state;
  status.o_state = snapshot.o_state;
  status.h_state = snapshot.h_state;
  status.speed_scale = snapshot.global_state == SafetyState::kNormal ? 1.0 : 0.0;
  status.fault_code = snapshot.fault_code;
  status.reason = snapshot.reason;
  return status;
}

bool requiredEvidenceHealthy(const SupervisorSafetySnapshot & snapshot)
{
  return snapshot.q_state == EvidenceState::kHealthy &&
         snapshot.c_state == EvidenceState::kHealthy &&
         snapshot.g_state == EvidenceState::kHealthy &&
         snapshot.o_state == EvidenceState::kHealthy &&
         snapshot.h_state == EvidenceState::kHealthy;
}

}  // namespace

SupervisorGate::SupervisorGate(SupervisorGateConfig config)
: config_(config)
{
}

SupervisorGateDecision SupervisorGate::evaluate(const SupervisorGateInput & input) const
{
  if (!input.command.received) {
    return fault(
      input, "SAFETY_COMMAND_TIMEOUT", "no /cmd_vel_nav command received", EvidenceCategory::kP);
  }
  if (stale(input.now_sec, input.command.steady_stamp_sec, config_.command_stale_timeout_sec)) {
    return fault(
      input, "SAFETY_COMMAND_TIMEOUT", "latest /cmd_vel_nav command is stale", EvidenceCategory::kP);
  }
  if (!input.safety.received) {
    return fault(
      input, "SAFETY_REQUIRED_INPUT_UNAVAILABLE", "no navigation safety status received",
      EvidenceCategory::kH);
  }
  if (stale(input.now_sec, input.safety.steady_stamp_sec, config_.safety_status_stale_timeout_sec)) {
    return fault(
      input, "SAFETY_REQUIRED_INPUT_UNAVAILABLE", "navigation safety status is stale",
      EvidenceCategory::kH);
  }
  if (!input.route.received) {
    return fault(
      input, "SAFETY_ROUTE_CONTEXT_STALE", "no route context received", EvidenceCategory::kG);
  }
  if (stale(input.now_sec, input.route.steady_stamp_sec, config_.route_context_stale_timeout_sec)) {
    return fault(
      input, "SAFETY_ROUTE_CONTEXT_STALE", "route context is stale", EvidenceCategory::kG);
  }
  if (!input.quality.received) {
    return fault(
      input, "SAFETY_LOCALIZATION_QUALITY_STALE", "no localization quality received",
      EvidenceCategory::kQ);
  }
  if (stale(input.now_sec, input.quality.steady_stamp_sec, config_.quality_stale_timeout_sec)) {
    return fault(
      input, "SAFETY_LOCALIZATION_QUALITY_STALE", "localization quality is stale",
      EvidenceCategory::kQ);
  }
  if (input.quality.state != EvidenceState::kHealthy) {
    return fault(
      input, "SAFETY_LOCALIZATION_QUALITY_LOST", "localization quality is not healthy",
      EvidenceCategory::kQ);
  }
  if (input.safety.route_id != input.route.route_id ||
    input.safety.segment_index != input.route.segment_index)
  {
    return fault(
      input, "SAFETY_ROUTE_CONTEXT_MISMATCH",
      "safety status route/segment does not match route context", EvidenceCategory::kG);
  }
  if (input.safety.global_state != SafetyState::kNormal) {
    SupervisorGateDecision decision;
    decision.command = zeroCommand();
    decision.status = fromSafetySnapshot(input.safety);
    decision.fault_code = input.safety.fault_code.empty() ?
      "SAFETY_PROTECTIVE_STOP" : input.safety.fault_code;
    decision.reason = input.safety.reason;
    decision.status.speed_scale = 0.0;
    return decision;
  }
  if (!requiredEvidenceHealthy(input.safety)) {
    return fault(
      input, "SAFETY_STATUS_INCONSISTENT",
      "normal safety status includes unhealthy required evidence", EvidenceCategory::kH);
  }

  SupervisorGateDecision decision;
  decision.command = input.command.command;
  decision.command_allowed = true;
  decision.status = fromSafetySnapshot(input.safety);
  decision.status.speed_scale = 1.0;
  return decision;
}

bool SupervisorGate::stale(double now_sec, double stamp_sec, double timeout_sec) const
{
  if (timeout_sec < 0.0) {
    return true;
  }
  return stamp_sec > now_sec || now_sec - stamp_sec > timeout_sec;
}

}  // namespace unitree_nav_safety
