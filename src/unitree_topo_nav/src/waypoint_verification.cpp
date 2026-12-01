#include "unitree_topo_nav/waypoint_verification.hpp"

#include <cmath>
#include <sstream>

namespace unitree_topo_nav
{

namespace
{

bool finitePose(const unitree_nav_safety::PlanarPose & pose)
{
  return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
}

double translationDelta(
  const unitree_nav_safety::PlanarPose & lhs,
  const unitree_nav_safety::PlanarPose & rhs)
{
  return std::hypot(lhs.x - rhs.x, lhs.y - rhs.y);
}

}  // namespace

const char * waypointVerificationReasonCode(WaypointVerificationReason reason)
{
  switch (reason) {
    case WaypointVerificationReason::kNone:
      return "WAYPOINT_VERIFICATION_PASSED";
    case WaypointVerificationReason::kLocalizationQualityUnhealthy:
      return "WAYPOINT_LOCALIZATION_QUALITY_UNHEALTHY";
    case WaypointVerificationReason::kLocalizationQualityStale:
      return "WAYPOINT_LOCALIZATION_QUALITY_STALE";
    case WaypointVerificationReason::kPoseUnavailable:
      return "WAYPOINT_POSE_UNAVAILABLE";
    case WaypointVerificationReason::kPoseInconsistent:
      return "WAYPOINT_POSE_INCONSISTENT";
  }
  return "WAYPOINT_VERIFICATION_UNKNOWN";
}

WaypointVerification::WaypointVerification(WaypointVerificationConfig config)
: config_(config)
{
}

WaypointVerificationDecision WaypointVerification::evaluate(
  const WaypointEvidence & evidence,
  double steady_now_sec) const
{
  WaypointVerificationDecision decision;
  static_cast<void>(steady_now_sec);

  if (config_.require_healthy_quality && !evidence.quality_healthy) {
    decision.reason = WaypointVerificationReason::kLocalizationQualityUnhealthy;
    decision.message = "localization quality is not healthy";
    return decision;
  }
  if (config_.require_healthy_quality && !evidence.quality_fresh) {
    decision.reason = WaypointVerificationReason::kLocalizationQualityStale;
    decision.message = "localization quality is stale";
    return decision;
  }
  if (!evidence.pose_ready || !finitePose(evidence.map_body) ||
    !finitePose(evidence.odom_body))
  {
    decision.reason = WaypointVerificationReason::kPoseUnavailable;
    decision.message = "coherent map/odom pose is unavailable";
    return decision;
  }

  const double translation_mismatch =
    translationDelta(evidence.map_body, evidence.odom_body);
  const double yaw_mismatch = std::fabs(
    evidence.map_body.yaw - evidence.odom_body.yaw);
  if (translation_mismatch > config_.max_map_odom_translation_mismatch_m ||
    yaw_mismatch > config_.max_map_odom_yaw_mismatch_rad)
  {
    decision.reason = WaypointVerificationReason::kPoseInconsistent;
    std::ostringstream stream;
    stream << "map/odom pose mismatch: translation=" << translation_mismatch
           << "m yaw=" << yaw_mismatch << "rad";
    decision.message = stream.str();
    return decision;
  }

  decision.allowed = true;
  decision.reason = WaypointVerificationReason::kNone;
  decision.message.clear();
  return decision;
}

}  // namespace unitree_topo_nav
