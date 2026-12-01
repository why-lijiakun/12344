#include "unitree_nav_safety/directional_command_gate.hpp"

#include <cmath>
#include <utility>

namespace unitree_nav_safety
{

namespace
{

bool commandIsFinite(const VelocityCommand & command)
{
  return std::isfinite(command.vx) && std::isfinite(command.vy) &&
         std::isfinite(command.wz);
}

DirectionMask requiredDirections(const VelocityCommand & command)
{
  DirectionMask required = kDirectionNone;
  if (command.vx > 0.0) {
    required |= kDirectionFront;
  } else if (command.vx < 0.0) {
    required |= kDirectionRear;
  }
  if (command.vy > 0.0) {
    required |= kDirectionLeft;
  } else if (command.vy < 0.0) {
    required |= kDirectionRight;
  }
  return required;
}

DirectionMask verifiedDirections(const DirectionalObstacleRoiConfig & config)
{
  DirectionMask verified = kDirectionNone;
  if (config.front.verified) {
    verified |= kDirectionFront;
  }
  if (config.rear.verified) {
    verified |= kDirectionRear;
  }
  if (config.left.verified) {
    verified |= kDirectionLeft;
  }
  if (config.right.verified) {
    verified |= kDirectionRight;
  }
  return verified;
}

DirectionMask obstacleDirections(
  DirectionMask required,
  const ObstacleCloudHealth & health,
  std::uint32_t threshold)
{
  DirectionMask obstacles = kDirectionNone;
  if (hasDirection(required, kDirectionFront) && health.front_count >= threshold) {
    obstacles |= kDirectionFront;
  }
  if (hasDirection(required, kDirectionRear) && health.rear_count >= threshold) {
    obstacles |= kDirectionRear;
  }
  if (hasDirection(required, kDirectionLeft) && health.left_count >= threshold) {
    obstacles |= kDirectionLeft;
  }
  if (hasDirection(required, kDirectionRight) && health.right_count >= threshold) {
    obstacles |= kDirectionRight;
  }
  return obstacles;
}

DirectionalGateDecision rejected(
  DirectionalGateReason reason,
  DirectionMask required,
  DirectionMask obstacles = kDirectionNone,
  DirectionMask unverified = kDirectionNone,
  bool cloud_valid = false,
  bool rotation_unchecked = false,
  bool rotation_required = false,
  bool rotation_unverified = false,
  bool rotation_obstacle = false)
{
  DirectionalGateDecision decision;
  decision.reason = reason;
  decision.required_directions = required;
  decision.obstacle_directions = obstacles;
  decision.unverified_directions = unverified;
  decision.cloud_valid = cloud_valid;
  decision.rotation_unchecked = rotation_unchecked;
  decision.rotation_required = rotation_required;
  decision.rotation_unverified = rotation_unverified;
  decision.rotation_obstacle = rotation_obstacle;
  return decision;
}

}  // namespace

DirectionalCommandGate::DirectionalCommandGate(
  DirectionalObstacleRoiConfig roi_config,
  DirectionalCommandGateConfig gate_config)
: roi_config_(std::move(roi_config)), gate_config_(gate_config)
{
}

DirectionalCommandGate::DirectionalCommandGate(
  DirectionalObstacleRoiConfig roi_config,
  RotationSweptRoiConfig rotation_roi_config,
  DirectionalCommandGateConfig gate_config)
: roi_config_(std::move(roi_config)),
  rotation_roi_config_(std::move(rotation_roi_config)),
  gate_config_(gate_config)
{
}

DirectionalGateDecision DirectionalCommandGate::evaluate(
  const VelocityCommand & command,
  const ObstacleCloudHealth & health,
  double now_source_stamp_sec,
  double now_steady_stamp_sec) const
{
  bool now_clock_valid = true;
  {
    const std::lock_guard<std::mutex> lock(now_mutex_);
    if (!std::isfinite(now_source_stamp_sec) || !std::isfinite(now_steady_stamp_sec)) {
      now_clock_invalid_latched_ = true;
    } else if (now_initialized_ &&
      (now_source_stamp_sec < last_now_source_stamp_sec_ ||
      now_steady_stamp_sec < last_now_steady_stamp_sec_))
    {
      now_clock_invalid_latched_ = true;
    } else {
      now_initialized_ = true;
      last_now_source_stamp_sec_ = now_source_stamp_sec;
      last_now_steady_stamp_sec_ = now_steady_stamp_sec;
    }
    now_clock_valid = !now_clock_invalid_latched_;
  }

  if (!commandIsFinite(command)) {
    return rejected(DirectionalGateReason::kInvalidCommand, kDirectionNone);
  }

  const DirectionMask required = requiredDirections(command);
  const bool rotation_required = command.wz != 0.0;
  const bool rotation_unchecked = rotation_required && !rotation_roi_config_.has_value();
  const bool cloud_required = required != kDirectionNone ||
    (rotation_required && rotation_roi_config_.has_value());
  if (!cloud_required) {
    DirectionalGateDecision decision;
    decision.allowed = true;
    decision.reason = DirectionalGateReason::kAllowed;
    decision.rotation_unchecked = rotation_unchecked;
    decision.rotation_required = rotation_required;
    decision.safe_command = command;
    return decision;
  }

  if (!now_clock_valid) {
    return rejected(
      DirectionalGateReason::kCloudTimeInvalid, required, kDirectionNone, kDirectionNone, false,
      rotation_unchecked, rotation_required);
  }

  const bool rotation_config_valid = !rotation_required || !rotation_roi_config_.has_value() ||
    isValid(*rotation_roi_config_);
  if (!gate_config_.configuration_valid || !isValid(roi_config_) || !rotation_config_valid ||
    gate_config_.obstacle_min_points == 0U ||
    !std::isfinite(gate_config_.cloud_stale_timeout_sec) ||
    gate_config_.cloud_stale_timeout_sec <= 0.0)
  {
    return rejected(
      DirectionalGateReason::kInvalidConfig, required, kDirectionNone, kDirectionNone, false,
      rotation_unchecked, rotation_required);
  }
  if (!health.received) {
    return rejected(
      DirectionalGateReason::kCloudMissing, required, kDirectionNone, kDirectionNone, false,
      rotation_unchecked, rotation_required);
  }
  if (!health.frame_valid) {
    return rejected(
      DirectionalGateReason::kFrameInvalid, required, kDirectionNone, kDirectionNone, false,
      rotation_unchecked, rotation_required);
  }
  if (!health.parse_valid) {
    return rejected(
      DirectionalGateReason::kParseInvalid, required, kDirectionNone, kDirectionNone, false,
      rotation_unchecked, rotation_required);
  }
  if (!health.time_valid) {
    return rejected(
      DirectionalGateReason::kCloudTimeInvalid, required, kDirectionNone, kDirectionNone, false,
      rotation_unchecked, rotation_required);
  }

  if (!std::isfinite(health.source_stamp_sec) || !std::isfinite(health.steady_stamp_sec)) {
    return rejected(
      DirectionalGateReason::kCloudStale, required, kDirectionNone, kDirectionNone, false,
      rotation_unchecked, rotation_required);
  }
  const double source_age = now_source_stamp_sec - health.source_stamp_sec;
  const double steady_age = now_steady_stamp_sec - health.steady_stamp_sec;
  if (source_age < 0.0 || steady_age < 0.0 ||
    source_age > gate_config_.cloud_stale_timeout_sec ||
    steady_age > gate_config_.cloud_stale_timeout_sec)
  {
    return rejected(
      DirectionalGateReason::kCloudStale, required, kDirectionNone, kDirectionNone, false,
      rotation_unchecked, rotation_required);
  }

  const DirectionMask unverified = required &
    static_cast<DirectionMask>(~verifiedDirections(roi_config_));
  const bool rotation_unverified = rotation_required && rotation_roi_config_.has_value() &&
    !rotation_roi_config_->verified;
  if (gate_config_.require_verified_coverage &&
    (unverified != kDirectionNone || rotation_unverified))
  {
    return rejected(
      DirectionalGateReason::kCoverageUnverified, required, kDirectionNone, unverified,
      true, rotation_unchecked, rotation_required, rotation_unverified);
  }

  const DirectionMask obstacles = obstacleDirections(
    required, health, gate_config_.obstacle_min_points);
  const bool rotation_obstacle = rotation_required && rotation_roi_config_.has_value() &&
    health.rotation_count >= gate_config_.obstacle_min_points;
  if (obstacles != kDirectionNone || rotation_obstacle) {
    return rejected(
      DirectionalGateReason::kObstacleDetected, required, obstacles, unverified,
      true, rotation_unchecked, rotation_required, rotation_unverified, rotation_obstacle);
  }

  DirectionalGateDecision decision;
  decision.allowed = true;
  decision.cloud_valid = true;
  decision.rotation_unchecked = rotation_unchecked;
  decision.required_directions = required;
  decision.unverified_directions = unverified;
  decision.reason = DirectionalGateReason::kAllowed;
  decision.rotation_unchecked = rotation_unchecked;
  decision.rotation_required = rotation_required;
  decision.rotation_unverified = rotation_unverified;
  decision.safe_command = command;
  return decision;
}

const char * directionalGateReasonCode(DirectionalGateReason reason)
{
  switch (reason) {
    case DirectionalGateReason::kAllowed:
      return "ALLOWED";
    case DirectionalGateReason::kInvalidCommand:
      return "INVALID_COMMAND";
    case DirectionalGateReason::kInvalidConfig:
      return "INVALID_CONFIG";
    case DirectionalGateReason::kCloudMissing:
      return "CLOUD_MISSING";
    case DirectionalGateReason::kFrameInvalid:
      return "FRAME_INVALID";
    case DirectionalGateReason::kParseInvalid:
      return "PARSE_INVALID";
    case DirectionalGateReason::kCloudTimeInvalid:
      return "CLOUD_TIME_INVALID";
    case DirectionalGateReason::kCloudStale:
      return "CLOUD_STALE";
    case DirectionalGateReason::kCoverageUnverified:
      return "COVERAGE_UNVERIFIED";
    case DirectionalGateReason::kObstacleDetected:
      return "OBSTACLE_DETECTED";
  }
  return "UNKNOWN";
}

}  // namespace unitree_nav_safety
