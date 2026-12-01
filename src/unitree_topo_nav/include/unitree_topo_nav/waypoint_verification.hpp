#pragma once

#include <string>

#include "unitree_nav_safety/types.hpp"

namespace unitree_topo_nav
{

struct WaypointVerificationConfig
{
  bool require_healthy_quality{true};
  double quality_stale_timeout_sec{2.0};
  double max_map_odom_translation_mismatch_m{1.0};
  double max_map_odom_yaw_mismatch_rad{0.3};
};

struct WaypointEvidence
{
  bool quality_healthy{false};
  bool quality_fresh{false};
  bool pose_ready{false};
  unitree_nav_safety::PlanarPose map_body;
  unitree_nav_safety::PlanarPose odom_body;
  double source_stamp_sec{0.0};
  double steady_stamp_sec{0.0};
};

enum class WaypointVerificationReason
{
  kNone,
  kLocalizationQualityUnhealthy,
  kLocalizationQualityStale,
  kPoseUnavailable,
  kPoseInconsistent,
};

struct WaypointVerificationDecision
{
  bool allowed{false};
  WaypointVerificationReason reason{WaypointVerificationReason::kPoseUnavailable};
  std::string message;
};

const char * waypointVerificationReasonCode(WaypointVerificationReason reason);

class WaypointVerification
{
public:
  explicit WaypointVerification(WaypointVerificationConfig config = {});

  WaypointVerificationDecision evaluate(
    const WaypointEvidence & evidence,
    double steady_now_sec = 0.0) const;

private:
  WaypointVerificationConfig config_;
};

}  // namespace unitree_topo_nav
