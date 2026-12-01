#include "unitree_topo_nav/safety_runtime_adapter.hpp"

#include <algorithm>

namespace unitree_topo_nav
{

using unitree_navigation_msgs::msg::NavigationSafetyStatus;

namespace
{

bool localizationQualityReasonIsStale(unitree_topo_nav::LocalizationQualityReason reason)
{
  return reason == unitree_topo_nav::LocalizationQualityReason::kStaleSuspect ||
         reason == unitree_topo_nav::LocalizationQualityReason::kStaleHard;
}

unitree_nav_safety::SafetyEvidence healthyEvidence(
  unitree_nav_safety::EvidenceCategory category)
{
  unitree_nav_safety::SafetyEvidence evidence;
  evidence.category = category;
  evidence.state = unitree_nav_safety::EvidenceState::kHealthy;
  return evidence;
}

unitree_nav_safety::SafetyEvidence qualityEvidence(
  const unitree_topo_nav::LocalizationQualityRuntimeDecision & quality)
{
  unitree_nav_safety::SafetyEvidence evidence;
  evidence.category = localizationQualityReasonIsStale(quality.gate_decision.reason) ?
    unitree_nav_safety::EvidenceCategory::kH : unitree_nav_safety::EvidenceCategory::kQ;
  evidence.state = quality.gate_decision.evidence_state;
  if (quality.gate_decision.hard_fault_latched ||
    quality.gate_decision.safety_state == unitree_nav_safety::SafetyState::kFaultLocked)
  {
    evidence.state = unitree_nav_safety::EvidenceState::kHardFault;
  }
  evidence.code = quality.failure_code.empty() ?
    std::string("SAFETY_LOCALIZATION_QUALITY") : quality.failure_code;
  evidence.reason = unitree_topo_nav::localizationQualityReasonCode(
    quality.gate_decision.reason);
  return evidence;
}

unitree_nav_safety::SafetyEvidence continuityEvidence(
  const unitree_topo_nav::SafetyRuntimeContext & context,
  const unitree_topo_nav::LocalizationQualityRuntimeDecision & quality,
  const unitree_topo_nav::NavigationSessionTickOutput & session)
{
  auto evidence = healthyEvidence(unitree_nav_safety::EvidenceCategory::kC);
  const bool quality_soft =
    quality.gate_decision.safety_state == unitree_nav_safety::SafetyState::kProtectiveStop ||
    quality.gate_decision.safety_state == unitree_nav_safety::SafetyState::kRecovering;
  if (!context.pose_ready || session.reason == unitree_topo_nav::NavigationSessionReason::kPoseUnavailable) {
    evidence.state = unitree_nav_safety::EvidenceState::kHardFault;
    evidence.code = "SAFETY_TF_STALE";
    evidence.reason = context.pose_message.empty() ? "pose evidence unavailable" :
      context.pose_message;
  } else if (session.reason == unitree_topo_nav::NavigationSessionReason::kNormalTfHardFault ||
    session.reason == unitree_topo_nav::NavigationSessionReason::kStoppedTfFault)
  {
    evidence.state = unitree_nav_safety::EvidenceState::kHardFault;
    evidence.code = "SAFETY_LOCALIZATION_DISCONTINUITY";
    evidence.reason = unitree_topo_nav::navigationSessionReasonCode(session.reason);
  } else if (session.reason == unitree_topo_nav::NavigationSessionReason::kIndependentSafetyVotes) {
    evidence.state = unitree_nav_safety::EvidenceState::kSuspect;
    evidence.code = "SAFETY_POSE_INCONSISTENT";
    evidence.reason = unitree_topo_nav::navigationSessionReasonCode(session.reason);
  } else if (session.reason == unitree_topo_nav::NavigationSessionReason::kProtectiveStop && !quality_soft) {
    evidence.state = unitree_nav_safety::EvidenceState::kSuspect;
    evidence.code = "SAFETY_LOCALIZATION_DISCONTINUITY";
    evidence.reason = unitree_topo_nav::navigationSessionReasonCode(session.reason);
  }

  const auto & metrics = session.stopped_tf.metrics;
  evidence.innovation_along = metrics.innovation_along_m;
  evidence.innovation_cross = metrics.innovation_cross_m;
  evidence.innovation_yaw = metrics.innovation_yaw_rad;
  evidence.odom_net_translation = metrics.odom_net_translation_m;
  evidence.odom_cumulative_path = metrics.odom_cumulative_path_m;
  evidence.odom_net_yaw = metrics.odom_net_yaw_rad;
  evidence.odom_cumulative_yaw = metrics.odom_cumulative_yaw_rad;
  evidence.observed_translation = std::max(
    {metrics.odom_single_translation_m, metrics.map_single_translation_m,
      metrics.odom_window_translation_m, metrics.map_window_translation_m});
  evidence.observed_yaw = std::max(
    {metrics.odom_single_yaw_rad, metrics.map_single_yaw_rad,
      metrics.odom_window_yaw_rad, metrics.map_window_yaw_rad});
  return evidence;
}

unitree_nav_safety::SafetyEvidence geometryEvidence(
  const unitree_topo_nav::NavigationSessionTickOutput & session)
{
  auto evidence = healthyEvidence(unitree_nav_safety::EvidenceCategory::kG);
  if (session.reason == unitree_topo_nav::NavigationSessionReason::kSegmentChanged) {
    evidence.state = unitree_nav_safety::EvidenceState::kHardFault;
    evidence.code = "SAFETY_ROUTE_DEVIATION";
    evidence.reason = unitree_topo_nav::navigationSessionReasonCode(session.reason);
  } else if (session.reason == unitree_topo_nav::NavigationSessionReason::kWaitingForGeometry) {
    evidence.state = unitree_nav_safety::EvidenceState::kSuspect;
    evidence.code = "SAFETY_ROUTE_DEVIATION";
    evidence.reason = unitree_topo_nav::navigationSessionReasonCode(session.reason);
  }
  return evidence;
}

unitree_nav_safety::SafetyEvidence obstacleEvidence(
  const unitree_topo_nav::ObstacleRuntimeDecision & obstacle)
{
  auto evidence = healthyEvidence(unitree_nav_safety::EvidenceCategory::kO);
  if (obstacle.action == unitree_topo_nav::ObstacleGateAction::kWaitForObstacle) {
    evidence.state = unitree_nav_safety::EvidenceState::kSuspect;
    evidence.code = "SAFETY_OBSTACLE_BLOCKED";
    evidence.reason = unitree_nav_safety::directionalGateReasonCode(
      obstacle.gate_decision.reason);
    evidence.freezes_progress = true;
  } else if (obstacle.action == unitree_topo_nav::ObstacleGateAction::kFailSensor) {
    evidence.state = unitree_nav_safety::EvidenceState::kHardFault;
    evidence.code = "SAFETY_OBSTACLE_SENSOR_INVALID";
    evidence.reason = unitree_nav_safety::directionalGateReasonCode(
      obstacle.gate_decision.reason);
  }
  return evidence;
}

unitree_nav_safety::SafetyEvidence progressEvidence(
  const unitree_topo_nav::ObstacleRuntimeDecision & obstacle)
{
  auto evidence = healthyEvidence(unitree_nav_safety::EvidenceCategory::kP);
  if (obstacle.action == unitree_topo_nav::ObstacleGateAction::kFailCommand) {
    evidence.state = unitree_nav_safety::EvidenceState::kHardFault;
    evidence.code = "SAFETY_COMMAND_INVALID";
    evidence.reason = unitree_nav_safety::directionalGateReasonCode(
      obstacle.gate_decision.reason);
  }
  return evidence;
}

unitree_nav_safety::SafetyEvidence systemHealthEvidence(
  const unitree_topo_nav::NavigationSessionTickOutput & session)
{
  auto evidence = healthyEvidence(unitree_nav_safety::EvidenceCategory::kH);
  if (session.reason == unitree_topo_nav::NavigationSessionReason::kRequiredInputUnavailable) {
    evidence.state = unitree_nav_safety::EvidenceState::kHardFault;
    evidence.code = "SAFETY_REQUIRED_INPUT_UNAVAILABLE";
    evidence.reason = unitree_topo_nav::navigationSessionReasonCode(session.reason);
  }
  return evidence;
}

}  // namespace

std::uint8_t toNavigationSafetyEvidenceState(unitree_nav_safety::EvidenceState state)
{
  switch (state) {
    case unitree_nav_safety::EvidenceState::kUnknown:
      return NavigationSafetyStatus::EVIDENCE_UNKNOWN;
    case unitree_nav_safety::EvidenceState::kHealthy:
      return NavigationSafetyStatus::EVIDENCE_HEALTHY;
    case unitree_nav_safety::EvidenceState::kWarning:
      return NavigationSafetyStatus::EVIDENCE_WARNING;
    case unitree_nav_safety::EvidenceState::kSuspect:
      return NavigationSafetyStatus::EVIDENCE_SUSPECT;
    case unitree_nav_safety::EvidenceState::kHardFault:
      return NavigationSafetyStatus::EVIDENCE_HARD_FAULT;
    case unitree_nav_safety::EvidenceState::kStale:
      return NavigationSafetyStatus::EVIDENCE_STALE;
  }
  return NavigationSafetyStatus::EVIDENCE_UNKNOWN;
}

std::uint8_t toNavigationSafetyGlobalState(unitree_nav_safety::SafetyState state)
{
  switch (state) {
    case unitree_nav_safety::SafetyState::kNormal:
      return NavigationSafetyStatus::GLOBAL_STATE_NORMAL;
    case unitree_nav_safety::SafetyState::kProtectiveStop:
      return NavigationSafetyStatus::GLOBAL_STATE_PROTECTIVE_STOP;
    case unitree_nav_safety::SafetyState::kFaultLocked:
      return NavigationSafetyStatus::GLOBAL_STATE_FAULT_LOCKED;
    case unitree_nav_safety::SafetyState::kRecovering:
      return NavigationSafetyStatus::GLOBAL_STATE_RECOVERING;
  }
  return NavigationSafetyStatus::GLOBAL_STATE_FAULT_LOCKED;
}

std::uint8_t toNavigationSafetyPhase(unitree_nav_safety::StopObservationPhase phase)
{
  switch (phase) {
    case unitree_nav_safety::StopObservationPhase::kInactive:
      return NavigationSafetyStatus::PHASE_INACTIVE;
    case unitree_nav_safety::StopObservationPhase::kObserve:
      return NavigationSafetyStatus::PHASE_STOP_OBSERVE;
    case unitree_nav_safety::StopObservationPhase::kRecoveryCheck:
      return NavigationSafetyStatus::PHASE_RECOVERY_CHECK;
  }
  return NavigationSafetyStatus::PHASE_INACTIVE;
}

unitree_nav_safety::SafetyCoordinatorInput makeSafetyCoordinatorInput(
  const SafetyRuntimeContext & context,
  const LocalizationQualityRuntimeDecision & quality,
  const ObstacleRuntimeDecision & obstacle,
  const NavigationSessionTickOutput & session)
{
  unitree_nav_safety::SafetyCoordinatorInput input;
  input.route_id = context.route_id;
  input.segment_index = context.segment_index;
  input.quality_sequence = quality.gate_decision.sequence;
  input.requested_state = session.safety_state;
  input.requested_phase = session.phase;
  input.evidence = {
    healthyEvidence(unitree_nav_safety::EvidenceCategory::kQ),
    healthyEvidence(unitree_nav_safety::EvidenceCategory::kC),
    healthyEvidence(unitree_nav_safety::EvidenceCategory::kG),
    healthyEvidence(unitree_nav_safety::EvidenceCategory::kP),
    healthyEvidence(unitree_nav_safety::EvidenceCategory::kO),
    healthyEvidence(unitree_nav_safety::EvidenceCategory::kH),
    qualityEvidence(quality),
    continuityEvidence(context, quality, session),
    geometryEvidence(session),
    obstacleEvidence(obstacle),
    progressEvidence(obstacle),
    systemHealthEvidence(session),
  };
  return input;
}

NavigationSafetyStatus toNavigationSafetyStatusMsg(
  const unitree_nav_safety::SafetyStatusSnapshot & status,
  const rclcpp::Time & stamp,
  const std::string & frame_id)
{
  NavigationSafetyStatus msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id;
  msg.event_id = status.event_id;
  msg.route_id = status.route_id;
  msg.segment_index = status.segment_index;
  msg.global_state = toNavigationSafetyGlobalState(status.global_state);
  msg.internal_phase = toNavigationSafetyPhase(status.internal_phase);
  msg.q_state = toNavigationSafetyEvidenceState(status.q_state);
  msg.c_state = toNavigationSafetyEvidenceState(status.c_state);
  msg.g_state = toNavigationSafetyEvidenceState(status.g_state);
  msg.p_state = toNavigationSafetyEvidenceState(status.p_state);
  msg.o_state = toNavigationSafetyEvidenceState(status.o_state);
  msg.h_state = toNavigationSafetyEvidenceState(status.h_state);
  msg.speed_scale = status.speed_scale;
  msg.fault_code = status.fault_code;
  msg.reason = status.reason;
  return msg;
}

unitree_navigation_msgs::msg::SafetyEvent toSafetyEventMsg(
  const unitree_nav_safety::SafetyEventRecord & event,
  const rclcpp::Time & stamp,
  const std::string & frame_id)
{
  unitree_navigation_msgs::msg::SafetyEvent msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id;
  msg.event_id = event.event_id;
  msg.status = toNavigationSafetyStatusMsg(event.status, stamp, frame_id);
  msg.trigger_category = static_cast<std::uint8_t>(event.trigger_category);
  msg.trigger_level = toNavigationSafetyEvidenceState(event.trigger_level);
  msg.observed_translation = event.observed_translation;
  msg.observed_yaw = event.observed_yaw;
  msg.threshold_translation = event.threshold_translation;
  msg.threshold_yaw = event.threshold_yaw;
  msg.innovation_along = event.innovation_along;
  msg.innovation_cross = event.innovation_cross;
  msg.innovation_yaw = event.innovation_yaw;
  msg.odom_net_translation = event.odom_net_translation;
  msg.odom_cumulative_path = event.odom_cumulative_path;
  msg.odom_net_yaw = event.odom_net_yaw;
  msg.odom_cumulative_yaw = event.odom_cumulative_yaw;
  msg.quality_sequence = event.quality_sequence;
  msg.recovery_level = event.recovery_level;
  msg.recovery_result = event.recovery_result;
  return msg;
}

}  // namespace unitree_topo_nav
