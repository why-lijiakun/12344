#include "unitree_topo_nav/navigation_session.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace unitree_topo_nav
{
namespace
{

constexpr double kMinimumSegmentLengthM = 1e-9;

bool finitePose(const unitree_nav_safety::PlanarPose & pose)
{
  return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
}

bool finiteCommand(const unitree_nav_safety::VelocityCommand & command)
{
  return std::isfinite(command.vx) && std::isfinite(command.vy) &&
         std::isfinite(command.wz);
}

bool validNormalTfConfig(const TfJumpGuardConfig & config)
{
  const double values[] = {
    config.odom_translation_jump_m,
    config.odom_yaw_jump_rad,
    config.map_translation_jump_m,
    config.map_yaw_jump_rad,
    config.window_sec,
    config.odom_window_translation_m,
    config.odom_window_yaw_rad,
    config.map_window_translation_m,
    config.map_window_yaw_rad,
    config.map_odom_window_translation_mismatch,
    config.map_odom_window_yaw_mismatch_rad,
  };
  return std::all_of(
    std::begin(values), std::end(values),
    [](double value) {return std::isfinite(value) && value > 0.0;});
}

bool validContext(const NavigationSessionContext & context)
{
  return context.session_id != 0U && finitePose(context.segment_start) &&
         finitePose(context.segment_target) && std::isfinite(context.target_tolerance_m) &&
         context.target_tolerance_m > 0.0 &&
         std::isfinite(context.route_recovery_tolerance_m) &&
         context.route_recovery_tolerance_m >= 0.0;
}

bool validPoseSample(const SessionPoseSample & sample)
{
  return finitePose(sample.map_body) && finitePose(sample.odom_body) &&
         std::isfinite(sample.source_stamp_sec) && sample.source_stamp_sec > 0.0 &&
         std::isfinite(sample.steady_stamp_sec) && sample.steady_stamp_sec >= 0.0;
}

bool qualityIsNormal(const QualitySafetyView & quality)
{
  return quality.sequence != 0U && !quality.hard_fault_latched && quality.command_allowed &&
         !quality.recovery_check_required && !quality.level1_recovery_eligible &&
         quality.evidence_state == unitree_nav_safety::EvidenceState::kHealthy &&
         quality.safety_state == unitree_nav_safety::SafetyState::kNormal;
}

bool qualityIsSoft(const QualitySafetyView & quality)
{
  if (quality.sequence == 0U || quality.hard_fault_latched || quality.command_allowed ||
    quality.evidence_state == unitree_nav_safety::EvidenceState::kUnknown ||
    quality.evidence_state == unitree_nav_safety::EvidenceState::kHardFault)
  {
    return false;
  }
  const bool protective_stop =
    quality.safety_state == unitree_nav_safety::SafetyState::kProtectiveStop &&
    (quality.evidence_state == unitree_nav_safety::EvidenceState::kSuspect ||
    quality.evidence_state == unitree_nav_safety::EvidenceState::kStale) &&
    !quality.recovery_check_required && !quality.level1_recovery_eligible;
  const bool recovery_check =
    quality.safety_state == unitree_nav_safety::SafetyState::kRecovering &&
    quality.evidence_state == unitree_nav_safety::EvidenceState::kHealthy &&
    quality.recovery_check_required && quality.level1_recovery_eligible;
  return protective_stop || recovery_check;
}

bool qualityIsHard(const QualitySafetyView & quality)
{
  return !qualityIsNormal(quality) && !qualityIsSoft(quality);
}

bool atOrAbove(double value, double limit)
{
  return value >= limit;
}

bool normalTfAssessmentIsHard(
  const TfSafetyAssessment & assessment,
  const unitree_nav_safety::StoppedTfDriftConfig & hard)
{
  if (assessment.decision == TfSafetyDecision::kOdomFault) {
    return true;
  }
  return
    atOrAbove(assessment.odom_single_translation_m, hard.hard_odom_single_translation_m) ||
    atOrAbove(assessment.odom_single_yaw_rad, hard.hard_odom_single_yaw_rad) ||
    atOrAbove(assessment.map_single_translation_m, hard.hard_map_single_translation_m) ||
    atOrAbove(assessment.map_single_yaw_rad, hard.hard_map_single_yaw_rad) ||
    atOrAbove(assessment.odom_window_translation_m, hard.hard_odom_window_translation_m) ||
    atOrAbove(assessment.odom_window_yaw_rad, hard.hard_odom_window_yaw_rad) ||
    atOrAbove(assessment.map_window_translation_m, hard.hard_map_window_translation_m) ||
    atOrAbove(assessment.map_window_yaw_rad, hard.hard_map_window_yaw_rad);
}

bool normalTfAssessmentIsSoft(const TfSafetyAssessment & assessment)
{
  return assessment.decision == TfSafetyDecision::kLocalizationJump ||
         assessment.decision == TfSafetyDecision::kPoseInconsistent ||
         assessment.decision == TfSafetyDecision::kSampleGap;
}

bool stoppedTfSampleIsSoft(
  const unitree_nav_safety::StoppedTfDecision & decision,
  const unitree_nav_safety::StoppedTfDriftConfig & config)
{
  const auto & metrics = decision.metrics;
  return
    metrics.odom_window_translation_m > config.max_stopped_window_odom_translation_m ||
    metrics.odom_window_yaw_rad > config.max_stopped_window_odom_yaw_rad ||
    (config.use_map_body_evidence &&
     (metrics.map_window_translation_m > config.max_stopped_window_map_translation_m ||
      metrics.map_window_yaw_rad > config.max_stopped_window_map_yaw_rad ||
      metrics.innovation_along_m > config.max_recovery_along_innovation_m ||
      metrics.innovation_cross_m > config.max_recovery_cross_innovation_m ||
      metrics.innovation_yaw_rad > config.max_recovery_yaw_innovation_rad));
}

TfPlanarPose toTfPose(const unitree_nav_safety::PlanarPose & pose)
{
  return {pose.x, pose.y, pose.yaw};
}

unitree_nav_safety::PlanarPose guardSegmentTarget(
  const NavigationSessionContext & context)
{
  const double dx = context.segment_target.x - context.segment_start.x;
  const double dy = context.segment_target.y - context.segment_start.y;
  if (std::hypot(dx, dy) > kMinimumSegmentLengthM) {
    return context.segment_target;
  }
  auto target = context.segment_start;
  target.x += std::cos(context.segment_target.yaw);
  target.y += std::sin(context.segment_target.yaw);
  return target;
}

}  // namespace

const char * navigationSessionReasonCode(NavigationSessionReason reason)
{
  switch (reason) {
    case NavigationSessionReason::kNone:
      return "NAVIGATION_SESSION_NORMAL";
    case NavigationSessionReason::kCanceled:
      return "NAVIGATION_SESSION_CANCELED";
    case NavigationSessionReason::kInvalidConfiguration:
      return "SAFETY_SESSION_CONFIGURATION_INVALID";
    case NavigationSessionReason::kInvalidCommand:
      return "SAFETY_CANDIDATE_COMMAND_INVALID";
    case NavigationSessionReason::kPoseUnavailable:
      return "SAFETY_TF_EVIDENCE_UNAVAILABLE";
    case NavigationSessionReason::kRequiredInputUnavailable:
      return "SAFETY_REQUIRED_INPUT_UNAVAILABLE";
    case NavigationSessionReason::kObstacleEvidenceInvalid:
      return "SAFETY_OBSTACLE_EVIDENCE_INVALID";
    case NavigationSessionReason::kQualityHardFault:
      return "SAFETY_LOCALIZATION_QUALITY_HARD";
    case NavigationSessionReason::kNormalTfHardFault:
      return "SAFETY_TF_HARD";
    case NavigationSessionReason::kIndependentSafetyVotes:
      return "SAFETY_INDEPENDENT_Q_C_VOTES";
    case NavigationSessionReason::kProtectiveStop:
      return "SAFETY_PROTECTIVE_STOP";
    case NavigationSessionReason::kStoppedTfFault:
      return "SAFETY_STOPPED_TF_FAULT";
    case NavigationSessionReason::kWaitingForQuality:
      return "SAFETY_RECOVERY_WAITING_Q";
    case NavigationSessionReason::kWaitingForGeometry:
      return "SAFETY_RECOVERY_WAITING_G";
    case NavigationSessionReason::kWaitingForObstacle:
      return "SAFETY_RECOVERY_WAITING_O";
    case NavigationSessionReason::kQualityRecoveryCommitRequired:
      return "SAFETY_RECOVERY_COMMIT_Q";
    case NavigationSessionReason::kRecoveryTransition:
      return "SAFETY_RECOVERY_TRANSITION";
    case NavigationSessionReason::kSegmentChanged:
      return "SAFETY_SEGMENT_CHANGED";
  }
  return "SAFETY_SESSION_UNKNOWN";
}

NavigationSession::NavigationSession(
  NavigationSessionContext context,
  NavigationSessionConfig config)
: context_(std::move(context)), config_(std::move(config)),
  normal_tf_guard_(config_.normal_tf), stopped_tf_guard_(config_.stopped_tf)
{
  configuration_valid_ = validContext(context_) && validNormalTfConfig(config_.normal_tf) &&
    unitree_nav_safety::stoppedTfDriftConfigValid(config_.stopped_tf);
}

NavigationSessionTickOutput NavigationSession::abort(
  NavigationSessionReason reason,
  const unitree_nav_safety::StoppedTfDecision & stopped_tf)
{
  terminal_fault_ = true;
  terminal_reason_ = reason;
  NavigationSessionTickOutput output;
  output.safety_state = unitree_nav_safety::SafetyState::kFaultLocked;
  output.phase = stopped_ ? unitree_nav_safety::StopObservationPhase::kObserve :
    unitree_nav_safety::StopObservationPhase::kInactive;
  output.directive = SessionActionDirective::kAborted;
  output.reason = reason;
  output.stopped_tf = stopped_tf;
  output.reset_motion_state = true;
  return output;
}

NavigationSessionTickOutput NavigationSession::stopOutput(
  NavigationSessionReason reason,
  unitree_nav_safety::StopObservationPhase phase,
  const unitree_nav_safety::StoppedTfDecision & stopped_tf) const
{
  NavigationSessionTickOutput output;
  output.safety_state = phase == unitree_nav_safety::StopObservationPhase::kRecoveryCheck ?
    unitree_nav_safety::SafetyState::kRecovering :
    unitree_nav_safety::SafetyState::kProtectiveStop;
  output.phase = phase;
  output.directive = SessionActionDirective::kKeepActive;
  output.reason = reason;
  output.stopped_tf = stopped_tf;
  return output;
}

void NavigationSession::beginProtectiveStop(
  const NavigationSessionTickInput & input,
  bool quality_trigger,
  bool tf_trigger)
{
  const SessionPoseSample & baseline = trusted_pose_initialized_ ?
    last_trusted_pose_ : input.pose;
  const auto projection_target = guardSegmentTarget(context_);
  stopped_tf_guard_.begin(
    context_.segment_start,
    projection_target,
    baseline.map_body,
    baseline.odom_body,
    baseline.source_stamp_sec,
    baseline.steady_stamp_sec,
    input.steady_now_sec);
  if (input.pose.unique_source_sample &&
    input.pose.source_stamp_sec > baseline.source_stamp_sec)
  {
    stopped_tf_guard_.observeSample(
      input.pose.odom_body,
      input.pose.map_body,
      input.pose.source_stamp_sec,
      input.pose.steady_stamp_sec);
  }
  stopped_ = true;
  quality_stop_source_ = quality_trigger;
  tf_stop_source_ = tf_trigger;
  normal_tf_guard_.reset();
  normal_tf_initialized_ = false;
}

bool NavigationSession::geometryAllowsRecovery(
  const unitree_nav_safety::PlanarPose & map_body) const
{
  const double dx = context_.segment_target.x - context_.segment_start.x;
  const double dy = context_.segment_target.y - context_.segment_start.y;
  const double length_squared = dx * dx + dy * dy;
  const double target_distance = std::hypot(
    map_body.x - context_.segment_target.x,
    map_body.y - context_.segment_target.y);
  if (length_squared <= kMinimumSegmentLengthM * kMinimumSegmentLengthM) {
    return target_distance <= context_.target_tolerance_m;
  }

  const double projection = std::clamp(
    ((map_body.x - context_.segment_start.x) * dx +
    (map_body.y - context_.segment_start.y) * dy) / length_squared,
    0.0, 1.0);
  const double nearest_x = context_.segment_start.x + projection * dx;
  const double nearest_y = context_.segment_start.y + projection * dy;
  const double segment_distance = std::hypot(map_body.x - nearest_x, map_body.y - nearest_y);
  return segment_distance <= context_.route_recovery_tolerance_m ||
         target_distance <= context_.target_tolerance_m;
}

NavigationSessionTickOutput NavigationSession::tick(
  const NavigationSessionTickInput & input)
{
  if (input.cancel_requested) {
    NavigationSessionTickOutput output;
    output.safety_state = stopped_ ? unitree_nav_safety::SafetyState::kProtectiveStop :
      unitree_nav_safety::SafetyState::kNormal;
    output.phase = stopped_ ? unitree_nav_safety::StopObservationPhase::kObserve :
      unitree_nav_safety::StopObservationPhase::kInactive;
    output.directive = SessionActionDirective::kCanceled;
    output.reason = NavigationSessionReason::kCanceled;
    output.reset_motion_state = true;
    return output;
  }
  if (terminal_fault_) {
    return abort(terminal_reason_);
  }
  if (!configuration_valid_) {
    return abort(NavigationSessionReason::kInvalidConfiguration);
  }
  if (input.active_segment_index != context_.segment_index) {
    return abort(NavigationSessionReason::kSegmentChanged);
  }
  if (!std::isfinite(input.steady_now_sec) || input.steady_now_sec < 0.0 ||
    !input.pose_ready || !validPoseSample(input.pose) ||
    input.pose.steady_stamp_sec > input.steady_now_sec)
  {
    return abort(NavigationSessionReason::kPoseUnavailable);
  }
  if (!input.required_inputs_fresh) {
    return abort(NavigationSessionReason::kRequiredInputUnavailable);
  }
  if (!input.obstacle_evidence_valid) {
    return abort(NavigationSessionReason::kObstacleEvidenceInvalid);
  }
  if (!finiteCommand(input.candidate_command)) {
    return abort(NavigationSessionReason::kInvalidCommand);
  }
  if (qualityIsHard(input.quality)) {
    return abort(NavigationSessionReason::kQualityHardFault);
  }

  const bool quality_soft = qualityIsSoft(input.quality);

  if (!stopped_) {
    TfSafetyAssessment tf_assessment;
    if (!normal_tf_initialized_ || input.pose.unique_source_sample) {
      tf_assessment = normal_tf_guard_.observe(
        toTfPose(input.pose.odom_body),
        toTfPose(input.pose.map_body),
        input.pose.steady_stamp_sec);
      normal_tf_initialized_ = true;
    }
    const bool tf_hard = normalTfAssessmentIsHard(tf_assessment, config_.stopped_tf);
    const bool tf_soft = !tf_hard && normalTfAssessmentIsSoft(tf_assessment);
    if (tf_hard) {
      return abort(NavigationSessionReason::kNormalTfHardFault);
    }
    if (quality_soft && tf_soft) {
      return abort(NavigationSessionReason::kIndependentSafetyVotes);
    }
    if (quality_soft || tf_soft) {
      if (tf_soft && !trusted_pose_initialized_) {
        return abort(NavigationSessionReason::kNormalTfHardFault);
      }
      beginProtectiveStop(input, quality_soft, tf_soft);
      const auto stopped_tf = stopped_tf_guard_.evaluate(input.steady_now_sec);
      if (stopped_tf.state == unitree_nav_safety::StoppedTfState::kFaultLocked) {
        return abort(NavigationSessionReason::kStoppedTfFault, stopped_tf);
      }
      auto output = stopOutput(
        NavigationSessionReason::kProtectiveStop,
        unitree_nav_safety::StopObservationPhase::kObserve,
        stopped_tf);
      output.reset_motion_state = true;
      output.reset_normal_tf_guard = true;
      return output;
    }

    if (!trusted_pose_initialized_ || input.pose.unique_source_sample) {
      trusted_pose_initialized_ = true;
      last_trusted_pose_ = input.pose;
    }

    NavigationSessionTickOutput output;
    output.safety_state = unitree_nav_safety::SafetyState::kNormal;
    output.phase = unitree_nav_safety::StopObservationPhase::kInactive;
    output.directive = SessionActionDirective::kKeepActive;
    if (input.obstacle_clear) {
      output.command = input.candidate_command;
      output.reason = NavigationSessionReason::kNone;
    } else {
      output.reason = NavigationSessionReason::kWaitingForObstacle;
    }
    return output;
  }

  if (input.pose.unique_source_sample) {
    stopped_tf_guard_.observeSample(
      input.pose.odom_body,
      input.pose.map_body,
      input.pose.source_stamp_sec,
      input.pose.steady_stamp_sec);
  }
  const auto stopped_tf = stopped_tf_guard_.evaluate(input.steady_now_sec);
  if (stopped_tf.state == unitree_nav_safety::StoppedTfState::kFaultLocked) {
    return abort(NavigationSessionReason::kStoppedTfFault, stopped_tf);
  }

  const bool stopped_tf_soft = stoppedTfSampleIsSoft(stopped_tf, config_.stopped_tf);
  if ((quality_stop_source_ && stopped_tf_soft) ||
    (tf_stop_source_ && quality_soft))
  {
    return abort(NavigationSessionReason::kIndependentSafetyVotes, stopped_tf);
  }

  const bool quality_normal = qualityIsNormal(input.quality);
  const bool quality_recovery_ready = input.quality.recovery_check_required &&
    input.quality.level1_recovery_eligible && !input.quality.hard_fault_latched;
  if (stopped_tf.state != unitree_nav_safety::StoppedTfState::kRecoveryReady ||
    (!quality_normal && !quality_recovery_ready))
  {
    return stopOutput(
      NavigationSessionReason::kWaitingForQuality,
      unitree_nav_safety::StopObservationPhase::kObserve,
      stopped_tf);
  }

  if (!geometryAllowsRecovery(input.pose.map_body)) {
    return stopOutput(
      NavigationSessionReason::kWaitingForGeometry,
      unitree_nav_safety::StopObservationPhase::kRecoveryCheck,
      stopped_tf);
  }
  if (!input.obstacle_clear) {
    return stopOutput(
      NavigationSessionReason::kWaitingForObstacle,
      unitree_nav_safety::StopObservationPhase::kRecoveryCheck,
      stopped_tf);
  }

  if (quality_recovery_ready) {
    auto output = stopOutput(
      NavigationSessionReason::kQualityRecoveryCommitRequired,
      unitree_nav_safety::StopObservationPhase::kRecoveryCheck,
      stopped_tf);
    output.commit_quality_recovery = true;
    output.quality_recovery_sequence = input.quality.sequence;
    return output;
  }

  stopped_ = false;
  quality_stop_source_ = false;
  tf_stop_source_ = false;
  stopped_tf_guard_.reset();
  normal_tf_guard_.reset();
  normal_tf_initialized_ = false;
  trusted_pose_initialized_ = true;
  last_trusted_pose_ = input.pose;
  auto output = stopOutput(
    NavigationSessionReason::kRecoveryTransition,
    unitree_nav_safety::StopObservationPhase::kRecoveryCheck,
    stopped_tf);
  output.reset_motion_state = true;
  output.reset_normal_tf_guard = true;
  return output;
}

}  // namespace unitree_topo_nav
