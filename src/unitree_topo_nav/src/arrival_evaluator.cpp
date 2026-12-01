#include "unitree_topo_nav/arrival_evaluator.hpp"

#include <algorithm>

namespace unitree_topo_nav
{

namespace
{

bool within(double value, double tolerance)
{
  return value <= std::max(0.0, tolerance);
}

bool finalTimeoutReached(const ArrivalConfig & config, bool active, double elapsed)
{
  return active && elapsed >= std::max(0.0, config.final_adjust_timeout_sec);
}

bool fineTimeoutReached(const ArrivalConfig & config, bool active, double elapsed)
{
  return active && elapsed >= std::max(0.0, config.fine_adjust_timeout_sec);
}

bool finalRelaxedToleranceEnabled(const ArrivalConfig & config)
{
  return config.final_relaxed_xy_tolerance >= 0.0 && config.final_relaxed_yaw_tolerance >= 0.0;
}

bool withinFinalRelaxedTolerance(
  const ArrivalConfig & config,
  double xy_error,
  double yaw_error)
{
  return finalRelaxedToleranceEnabled(config) &&
         within(xy_error, config.final_relaxed_xy_tolerance) &&
         within(yaw_error, config.final_relaxed_yaw_tolerance);
}

ArrivalStatus adjustPositionStatus(const ArrivalConfig & config, bool active, double elapsed)
{
  const char * label =
    fineTimeoutReached(config, active, elapsed) ? "coarse_adjusting_position" : "fine_adjusting_position";
  return {ArrivalDecision::kAdjustPosition, label};
}

ArrivalStatus adjustYawStatus(const ArrivalConfig & config, bool active, double elapsed)
{
  const char * label =
    fineTimeoutReached(config, active, elapsed) ? "coarse_adjusting_yaw" : "fine_adjusting_yaw";
  return {ArrivalDecision::kAdjustYaw, label};
}

}  // namespace

ArrivalStatus evaluateArrival(
  const ArrivalConfig & config,
  ArrivalMode mode,
  double xy_error,
  double yaw_error,
  bool final_adjustment_active,
  double final_adjust_elapsed_sec)
{
  if (mode == ArrivalMode::kProjectionJoin) {
    if (within(xy_error, config.line_follow_position_tolerance)) {
      return {ArrivalDecision::kSucceeded, "start_edge_joined"};
    }
    return {ArrivalDecision::kFollowLine, "joining_nearest_edge"};
  }

  if (mode == ArrivalMode::kCoarse) {
    if (within(xy_error, config.coarse_xy_tolerance) &&
      within(yaw_error, config.coarse_yaw_tolerance))
    {
      return {ArrivalDecision::kSucceeded, "node_reached_coarse"};
    }
    if (finalTimeoutReached(config, final_adjustment_active, final_adjust_elapsed_sec)) {
      return {ArrivalDecision::kFailed, "node_failed_coarse"};
    }
    if (!final_adjustment_active && xy_error > config.line_follow_position_tolerance) {
      return {ArrivalDecision::kFollowLine, "moving"};
    }
    if (!within(xy_error, config.coarse_xy_tolerance)) {
      return adjustPositionStatus(config, final_adjustment_active, final_adjust_elapsed_sec);
    }
    return adjustYawStatus(config, final_adjustment_active, final_adjust_elapsed_sec);
  }

  // kPreciseWithFallback — 两阶段独立计时
  // 第一阶段：只检查 precise 精度，超时 fine_adjust_timeout_sec
  // 第二阶段：重新计时，检查 relaxed 精度，超时 final_adjust_timeout_sec
  // coarse 精度仅供中间节点（kCoarse）使用

  if (within(xy_error, config.precise_xy_tolerance) &&
    within(yaw_error, config.precise_yaw_tolerance))
  {
    return {ArrivalDecision::kSucceeded, "node_reached_precise"};
  }

  if (final_adjustment_active) {
    if (final_adjust_elapsed_sec < std::max(0.0, config.fine_adjust_timeout_sec)) {
      // 第一阶段中，继续尝试 precise，不检查 coarse 或 relaxed
    } else {
      // 进入第二阶段，计时从 0 重新起算
      const double stage2_elapsed =
        final_adjust_elapsed_sec - std::max(0.0, config.fine_adjust_timeout_sec);
      if (stage2_elapsed >= std::max(0.0, config.final_adjust_timeout_sec)) {
        return {ArrivalDecision::kFailed, "node_failed_final"};
      }
      if (withinFinalRelaxedTolerance(config, xy_error, yaw_error)) {
        return {ArrivalDecision::kSucceeded, "node_reached_final_relaxed"};
      }
    }
  }

  if (!final_adjustment_active && xy_error > config.line_follow_position_tolerance) {
    return {ArrivalDecision::kFollowLine, "moving"};
  }
  if (!within(xy_error, config.precise_xy_tolerance)) {
    return adjustPositionStatus(config, final_adjustment_active, final_adjust_elapsed_sec);
  }
  return adjustYawStatus(config, final_adjustment_active, final_adjust_elapsed_sec);
}

}  // namespace unitree_topo_nav
