#include "unitree_topo_nav/segment_controller.hpp"

#include <algorithm>
#include <cmath>

namespace unitree_topo_nav
{

namespace
{

constexpr double kEpsilon = 1e-9;

double clampSymmetric(double value, double limit)
{
  const auto abs_limit = std::fabs(limit);
  return std::clamp(value, -abs_limit, abs_limit);
}

double applyMinimumMagnitude(double value, double min_magnitude, double max_magnitude)
{
  const double abs_max = std::fabs(max_magnitude);
  if (abs_max <= kEpsilon || std::fabs(value) <= kEpsilon) {
    return 0.0;
  }

  const double bounded = clampSymmetric(value, abs_max);
  const double abs_min = std::min(std::fabs(min_magnitude), abs_max);
  if (std::fabs(bounded) < abs_min) {
    return std::copysign(abs_min, bounded);
  }
  return bounded;
}

double applyMinimumPositive(double value, double min_value, double max_value)
{
  const double abs_max = std::fabs(max_value);
  if (abs_max <= kEpsilon || value <= kEpsilon) {
    return 0.0;
  }

  const double bounded = std::clamp(value, 0.0, abs_max);
  const double abs_min = std::min(std::fabs(min_value), abs_max);
  if (bounded < abs_min) {
    return abs_min;
  }
  return bounded;
}

}  // namespace

double normalizeAngle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

SegmentController::SegmentController(SegmentControllerConfig config)
: config_(config)
{
}

VelocityCommand SegmentController::computeCommand(
  const Pose2D & current,
  const Pose2D & target) const
{
  return computeFinalPositionCommand(current, target);
}

VelocityCommand SegmentController::computeLineCommand(
  const Pose2D & current,
  const Pose2D & segment_start,
  const Pose2D & target) const
{
  const double line_dx = target.x - segment_start.x;
  const double line_dy = target.y - segment_start.y;
  const double line_length = std::hypot(line_dx, line_dy);
  if (line_length <= kEpsilon) {
    return computePositionCommand(current, target, 0.0);
  }

  const double from_start_x = current.x - segment_start.x;
  const double from_start_y = current.y - segment_start.y;
  const double along_distance =
    (from_start_x * line_dx + from_start_y * line_dy) / line_length;
  const double remaining_along_distance = line_length - along_distance;
  if (remaining_along_distance <= kEpsilon) {
    return computePositionCommand(current, target, 0.0);
  }

  const double line_yaw = std::atan2(line_dy, line_dx);
  const double signed_cross_track =
    (from_start_x * line_dy - from_start_y * line_dx) / line_length;
  const double heading_correction =
    clampSymmetric(signed_cross_track * config_.kp_y, config_.max_line_heading_correction);
  const double desired_heading = normalizeAngle(line_yaw + heading_correction);
  return computeForwardHeadingCommand(current, desired_heading, remaining_along_distance);
}

VelocityCommand SegmentController::computeFinalPositionCommand(
  const Pose2D & current,
  const Pose2D & target) const
{
  return computePositionCommand(current, target, config_.min_wz);
}

VelocityCommand SegmentController::computePositionCommand(
  const Pose2D & current,
  const Pose2D & target,
  double min_wz) const
{
  const double dx_map = target.x - current.x;
  const double dy_map = target.y - current.y;
  const double distance = std::hypot(dx_map, dy_map);
  if (distance <= kEpsilon) {
    return {};
  }

  if (config_.allow_reverse || config_.allow_strafe) {
    const double cos_yaw = std::cos(current.yaw);
    const double sin_yaw = std::sin(current.yaw);
    const double dx_body = cos_yaw * dx_map + sin_yaw * dy_map;
    const double dy_body = -sin_yaw * dx_map + cos_yaw * dy_map;

    VelocityCommand command;
    const double requested_vx = dx_body * config_.kp_x;
    if (config_.allow_reverse) {
      command.vx = applyMinimumMagnitude(requested_vx, config_.min_vx, config_.max_vx);
    } else {
      command.vx = applyMinimumPositive(requested_vx, config_.min_vx, config_.max_vx);
    }

    if (config_.allow_strafe) {
      command.vy = applyMinimumMagnitude(dy_body * config_.kp_y, config_.min_vy, config_.max_vy);
    }

    command.wz = applyMinimumMagnitude(
      normalizeAngle(target.yaw - current.yaw) * config_.kp_yaw,
      min_wz,
      config_.max_wz);
    return command;
  }

  const double desired_heading = std::atan2(dy_map, dx_map);
  auto command = computeForwardHeadingCommand(current, desired_heading, distance);
  command.wz = applyMinimumMagnitude(command.wz, min_wz, config_.max_wz);
  return command;
}

VelocityCommand SegmentController::computeYawCommand(
  const Pose2D & current,
  const Pose2D & target) const
{
  VelocityCommand command;
  command.wz = applyMinimumMagnitude(
    normalizeAngle(target.yaw - current.yaw) * config_.kp_yaw,
    config_.min_wz,
    config_.max_wz);
  return command;
}

VelocityCommand SegmentController::computeForwardHeadingCommand(
  const Pose2D & current,
  double desired_heading,
  double distance_for_vx) const
{
  VelocityCommand command;
  const double heading_error = normalizeAngle(desired_heading - current.yaw);
  // 沿边航向纠偏直接使用比例值，只保留现有角速度上限。
  command.wz = clampSymmetric(heading_error * config_.kp_yaw, config_.max_wz);

  if (std::fabs(heading_error) > std::fabs(config_.heading_align_tolerance)) {
    command.vx = 0.0;
    command.vy = 0.0;
    return command;
  }

  const double requested_vx = distance_for_vx * config_.kp_x;
  command.vx = applyMinimumPositive(requested_vx, config_.min_vx, config_.max_vx);
  command.vy = 0.0;
  return command;
}

}  // namespace unitree_topo_nav
