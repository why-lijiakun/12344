#pragma once

#include <string>

namespace unitree_topo_nav
{

struct ArrivalConfig
{
  double line_follow_position_tolerance{0.10};
  double precise_xy_tolerance{0.02};
  double precise_yaw_tolerance{0.05};
  double coarse_xy_tolerance{0.05};
  double coarse_yaw_tolerance{0.10};
  double final_relaxed_xy_tolerance{-1.0};
  double final_relaxed_yaw_tolerance{-1.0};
  double fine_adjust_timeout_sec{10.0};
  double coarse_adjust_timeout_sec{15.0};
  double final_adjust_timeout_sec{20.0};
};

enum class ArrivalMode
{
  kProjectionJoin,
  kCoarse,
  kPreciseWithFallback,
};

enum class ArrivalDecision
{
  kFollowLine,
  kAdjustPosition,
  kAdjustYaw,
  kSucceeded,
  kFailed,
};

struct ArrivalStatus
{
  ArrivalDecision decision{ArrivalDecision::kFollowLine};
  std::string state{"moving"};
};

ArrivalStatus evaluateArrival(
  const ArrivalConfig & config,
  ArrivalMode mode,
  double xy_error,
  double yaw_error,
  bool final_adjustment_active,
  double final_adjust_elapsed_sec);

}  // namespace unitree_topo_nav
