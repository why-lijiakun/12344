#ifndef UNITREE_TOPO_NAV__NAVIGATION_SESSION_HPP_
#define UNITREE_TOPO_NAV__NAVIGATION_SESSION_HPP_

#include <cstdint>

#include "unitree_nav_safety/stopped_tf_drift_guard.hpp"
#include "unitree_nav_safety/types.hpp"
#include "unitree_topo_nav/tf_jump_guard.hpp"

namespace unitree_topo_nav
{

struct NavigationSessionConfig
{
  TfJumpGuardConfig normal_tf;
  unitree_nav_safety::StoppedTfDriftConfig stopped_tf;
};

struct NavigationSessionContext
{
  std::uint64_t session_id{0U};
  std::uint32_t segment_index{0U};
  unitree_nav_safety::PlanarPose segment_start;
  unitree_nav_safety::PlanarPose segment_target;
  double target_tolerance_m{0.20};
  double route_recovery_tolerance_m{1.00};
};

struct SessionPoseSample
{
  unitree_nav_safety::PlanarPose map_body;
  unitree_nav_safety::PlanarPose odom_body;
  double source_stamp_sec{0.0};
  double steady_stamp_sec{0.0};
  bool unique_source_sample{false};
};

struct QualitySafetyView
{
  unitree_nav_safety::EvidenceState evidence_state{
    unitree_nav_safety::EvidenceState::kUnknown};
  unitree_nav_safety::SafetyState safety_state{
    unitree_nav_safety::SafetyState::kFaultLocked};
  bool command_allowed{false};
  bool recovery_check_required{false};
  bool hard_fault_latched{false};
  bool level1_recovery_eligible{false};
  std::uint64_t sequence{0U};
};

struct NavigationSessionTickInput
{
  bool cancel_requested{false};
  std::uint32_t active_segment_index{0U};
  double steady_now_sec{0.0};
  bool pose_ready{false};
  SessionPoseSample pose;
  QualitySafetyView quality;
  bool obstacle_evidence_valid{false};
  bool obstacle_clear{false};
  bool required_inputs_fresh{false};
  unitree_nav_safety::VelocityCommand candidate_command;
};

enum class SessionActionDirective
{
  kKeepActive,
  kSucceeded,
  kCanceled,
  kAborted,
};

enum class NavigationSessionReason
{
  kNone,
  kCanceled,
  kInvalidConfiguration,
  kInvalidCommand,
  kPoseUnavailable,
  kRequiredInputUnavailable,
  kObstacleEvidenceInvalid,
  kQualityHardFault,
  kNormalTfHardFault,
  kIndependentSafetyVotes,
  kProtectiveStop,
  kStoppedTfFault,
  kWaitingForQuality,
  kWaitingForGeometry,
  kWaitingForObstacle,
  kQualityRecoveryCommitRequired,
  kRecoveryTransition,
  kSegmentChanged,
};

const char * navigationSessionReasonCode(NavigationSessionReason reason);

struct NavigationSessionTickOutput
{
  unitree_nav_safety::SafetyState safety_state{
    unitree_nav_safety::SafetyState::kFaultLocked};
  unitree_nav_safety::StopObservationPhase phase{
    unitree_nav_safety::StopObservationPhase::kInactive};
  unitree_nav_safety::VelocityCommand command;
  SessionActionDirective directive{SessionActionDirective::kKeepActive};
  NavigationSessionReason reason{NavigationSessionReason::kNone};
  unitree_nav_safety::StoppedTfDecision stopped_tf;
  bool reset_motion_state{false};
  bool reset_normal_tf_guard{false};
  bool commit_quality_recovery{false};
  std::uint64_t quality_recovery_sequence{0U};
};

class NavigationSession
{
public:
  NavigationSession(
    NavigationSessionContext context,
    NavigationSessionConfig config);

  NavigationSessionTickOutput tick(const NavigationSessionTickInput & input);

private:
  NavigationSessionTickOutput abort(
    NavigationSessionReason reason,
    const unitree_nav_safety::StoppedTfDecision & stopped_tf = {});
  NavigationSessionTickOutput stopOutput(
    NavigationSessionReason reason,
    unitree_nav_safety::StopObservationPhase phase,
    const unitree_nav_safety::StoppedTfDecision & stopped_tf = {}) const;
  void beginProtectiveStop(
    const NavigationSessionTickInput & input,
    bool quality_trigger,
    bool tf_trigger);
  bool geometryAllowsRecovery(const unitree_nav_safety::PlanarPose & map_body) const;

  NavigationSessionContext context_;
  NavigationSessionConfig config_;
  bool configuration_valid_{false};
  TfJumpGuard normal_tf_guard_;
  unitree_nav_safety::StoppedTfDriftGuard stopped_tf_guard_;
  bool normal_tf_initialized_{false};
  bool stopped_{false};
  bool terminal_fault_{false};
  NavigationSessionReason terminal_reason_{NavigationSessionReason::kNone};
  bool quality_stop_source_{false};
  bool tf_stop_source_{false};
  bool trusted_pose_initialized_{false};
  SessionPoseSample last_trusted_pose_;
};

}  // namespace unitree_topo_nav

#endif  // UNITREE_TOPO_NAV__NAVIGATION_SESSION_HPP_
