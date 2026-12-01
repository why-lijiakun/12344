#ifndef UNITREE_NAV_SAFETY__DIRECTIONAL_COMMAND_GATE_HPP_
#define UNITREE_NAV_SAFETY__DIRECTIONAL_COMMAND_GATE_HPP_

#include <cstdint>
#include <mutex>
#include <optional>

#include "unitree_nav_safety/obstacle_cloud_health.hpp"
#include "unitree_nav_safety/rotation_swept_roi.hpp"
#include "unitree_nav_safety/types.hpp"

namespace unitree_nav_safety
{

enum class DirectionalGateReason
{
  kAllowed,
  kInvalidCommand,
  kInvalidConfig,
  kCloudMissing,
  kFrameInvalid,
  kParseInvalid,
  kCloudTimeInvalid,
  kCloudStale,
  kCoverageUnverified,
  kObstacleDetected,
};

struct DirectionalCommandGateConfig
{
  double cloud_stale_timeout_sec{0.5};
  std::uint32_t obstacle_min_points{5U};
  bool require_verified_coverage{false};
  bool configuration_valid{true};
};

struct DirectionalGateDecision
{
  bool allowed{false};
  bool cloud_valid{false};
  bool rotation_unchecked{false};
  bool rotation_required{false};
  bool rotation_unverified{false};
  bool rotation_obstacle{false};
  DirectionMask required_directions{kDirectionNone};
  DirectionMask obstacle_directions{kDirectionNone};
  DirectionMask unverified_directions{kDirectionNone};
  DirectionalGateReason reason{DirectionalGateReason::kInvalidConfig};
  VelocityCommand safe_command;
};

class DirectionalCommandGate
{
public:
  DirectionalCommandGate(
    DirectionalObstacleRoiConfig roi_config,
    DirectionalCommandGateConfig gate_config);

  DirectionalCommandGate(
    DirectionalObstacleRoiConfig roi_config,
    RotationSweptRoiConfig rotation_roi_config,
    DirectionalCommandGateConfig gate_config);

  DirectionalGateDecision evaluate(
    const VelocityCommand & command,
    const ObstacleCloudHealth & health,
    double now_source_stamp_sec,
    double now_steady_stamp_sec) const;

private:
  DirectionalObstacleRoiConfig roi_config_;
  std::optional<RotationSweptRoiConfig> rotation_roi_config_;
  DirectionalCommandGateConfig gate_config_;
  mutable bool now_initialized_{false};
  mutable bool now_clock_invalid_latched_{false};
  mutable double last_now_source_stamp_sec_{0.0};
  mutable double last_now_steady_stamp_sec_{0.0};
  mutable std::mutex now_mutex_;
};

const char * directionalGateReasonCode(DirectionalGateReason reason);

}  // namespace unitree_nav_safety

#endif  // UNITREE_NAV_SAFETY__DIRECTIONAL_COMMAND_GATE_HPP_
