#ifndef UNITREE_NAV_SAFETY__TYPES_HPP_
#define UNITREE_NAV_SAFETY__TYPES_HPP_

namespace unitree_nav_safety
{

enum class EvidenceState
{
  kUnknown,
  kHealthy,
  kWarning,
  kSuspect,
  kHardFault,
  kStale,
};

enum class SafetyState
{
  kNormal,
  kProtectiveStop,
  kFaultLocked,
  kRecovering,
};

enum class StopObservationPhase
{
  kInactive,
  kObserve,
  kRecoveryCheck,
};

enum class EvidenceCategory
{
  kQ,
  kC,
  kG,
  kP,
  kO,
  kH,
};

struct PlanarPose
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct VelocityCommand
{
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

double normalizeAngle(double angle);

}  // namespace unitree_nav_safety

#endif  // UNITREE_NAV_SAFETY__TYPES_HPP_
