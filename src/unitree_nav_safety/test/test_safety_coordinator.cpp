#include <gtest/gtest.h>

#include "unitree_nav_safety/safety_coordinator.hpp"

namespace unitree_nav_safety
{
namespace
{

SafetyEvidence evidence(
  EvidenceCategory category,
  EvidenceState state,
  const char * code = "",
  bool freezes_progress = false)
{
  SafetyEvidence sample;
  sample.category = category;
  sample.state = state;
  sample.code = code;
  sample.reason = code;
  sample.freezes_progress = freezes_progress;
  return sample;
}

SafetyCoordinatorInput allHealthyInput()
{
  SafetyCoordinatorInput input;
  input.route_id = 7U;
  input.segment_index = 2U;
  input.quality_sequence = 42U;
  input.evidence = {
    evidence(EvidenceCategory::kQ, EvidenceState::kHealthy),
    evidence(EvidenceCategory::kC, EvidenceState::kHealthy),
    evidence(EvidenceCategory::kG, EvidenceState::kHealthy),
    evidence(EvidenceCategory::kP, EvidenceState::kHealthy),
    evidence(EvidenceCategory::kO, EvidenceState::kHealthy),
    evidence(EvidenceCategory::kH, EvidenceState::kHealthy),
  };
  return input;
}

TEST(SafetyCoordinatorTest, singleSuspectStopsAndEmitsStructuredEvent)
{
  SafetyCoordinator coordinator;
  auto input = allHealthyInput();
  input.evidence.push_back(
    evidence(EvidenceCategory::kQ, EvidenceState::kSuspect,
    "SAFETY_LOCALIZATION_QUALITY_SUSPECT"));

  const auto decision = coordinator.evaluate(input);

  EXPECT_EQ(SafetyState::kProtectiveStop, decision.status.global_state);
  EXPECT_EQ(StopObservationPhase::kObserve, decision.status.internal_phase);
  EXPECT_EQ(EvidenceState::kSuspect, decision.status.q_state);
  EXPECT_FALSE(decision.command_allowed);
  ASSERT_TRUE(decision.event.has_value());
  EXPECT_EQ(1U, decision.event->event_id);
  EXPECT_EQ(EvidenceCategory::kQ, decision.event->trigger_category);
  EXPECT_EQ(EvidenceState::kSuspect, decision.event->trigger_level);
  EXPECT_EQ("SAFETY_LOCALIZATION_QUALITY_SUSPECT", decision.status.fault_code);
  EXPECT_EQ(42U, decision.event->quality_sequence);
}

TEST(SafetyCoordinatorTest, twoIndependentSuspectsLockFault)
{
  SafetyCoordinator coordinator;
  auto input = allHealthyInput();
  input.evidence.push_back(
    evidence(EvidenceCategory::kQ, EvidenceState::kSuspect,
    "SAFETY_LOCALIZATION_QUALITY_SUSPECT"));
  input.evidence.push_back(
    evidence(EvidenceCategory::kC, EvidenceState::kSuspect,
    "SAFETY_LOCALIZATION_DISCONTINUITY"));

  const auto decision = coordinator.evaluate(input);

  EXPECT_EQ(SafetyState::kFaultLocked, decision.status.global_state);
  EXPECT_TRUE(decision.fault_latched);
  ASSERT_TRUE(decision.event.has_value());
  EXPECT_EQ(EvidenceCategory::kQ, decision.event->trigger_category);
  EXPECT_EQ(EvidenceState::kSuspect, decision.event->trigger_level);
  EXPECT_EQ("SAFETY_LOCALIZATION_QUALITY_SUSPECT", decision.status.fault_code);
}

TEST(SafetyCoordinatorTest, sameCategorySubEvidenceCountsAsOneVote)
{
  SafetyCoordinator coordinator;
  auto input = allHealthyInput();
  input.evidence.push_back(
    evidence(EvidenceCategory::kC, EvidenceState::kSuspect,
    "SAFETY_LOCALIZATION_DISCONTINUITY"));
  input.evidence.push_back(
    evidence(EvidenceCategory::kC, EvidenceState::kSuspect,
    "SAFETY_POSE_INCONSISTENT"));

  const auto decision = coordinator.evaluate(input);

  EXPECT_EQ(SafetyState::kProtectiveStop, decision.status.global_state);
  EXPECT_FALSE(decision.fault_latched);
  EXPECT_EQ(EvidenceState::kSuspect, decision.status.c_state);
  EXPECT_EQ("SAFETY_LOCALIZATION_DISCONTINUITY", decision.status.fault_code);
}

TEST(SafetyCoordinatorTest, hardFaultLocksImmediately)
{
  SafetyCoordinator coordinator;
  auto input = allHealthyInput();
  input.evidence.push_back(
    evidence(EvidenceCategory::kH, EvidenceState::kHardFault, "SAFETY_TF_STALE"));

  const auto decision = coordinator.evaluate(input);

  EXPECT_EQ(SafetyState::kFaultLocked, decision.status.global_state);
  EXPECT_TRUE(decision.fault_latched);
  ASSERT_TRUE(decision.event.has_value());
  EXPECT_EQ(EvidenceCategory::kH, decision.event->trigger_category);
  EXPECT_EQ(EvidenceState::kHardFault, decision.event->trigger_level);
  EXPECT_EQ("SAFETY_TF_STALE", decision.status.fault_code);
}

TEST(SafetyCoordinatorTest, obstacleStopFreezesProgressVote)
{
  SafetyCoordinator coordinator;
  auto input = allHealthyInput();
  input.evidence.push_back(
    evidence(EvidenceCategory::kO, EvidenceState::kSuspect, "SAFETY_OBSTACLE_BLOCKED", true));
  input.evidence.push_back(
    evidence(EvidenceCategory::kP, EvidenceState::kSuspect, "SAFETY_ROBOT_STUCK"));

  const auto decision = coordinator.evaluate(input);

  EXPECT_EQ(SafetyState::kProtectiveStop, decision.status.global_state);
  EXPECT_TRUE(decision.progress_frozen);
  EXPECT_FALSE(decision.fault_latched);
  EXPECT_EQ(EvidenceState::kHealthy, decision.status.p_state);
  EXPECT_EQ(EvidenceState::kSuspect, decision.status.o_state);
  EXPECT_EQ("SAFETY_OBSTACLE_BLOCKED", decision.status.fault_code);
}

TEST(SafetyCoordinatorTest, faultLatchIsNotClearedBySingleHealthyFrame)
{
  SafetyCoordinator coordinator;
  auto input = allHealthyInput();
  input.evidence.push_back(
    evidence(EvidenceCategory::kH, EvidenceState::kHardFault, "SAFETY_COMMAND_TIMEOUT"));

  const auto locked = coordinator.evaluate(input);
  ASSERT_EQ(SafetyState::kFaultLocked, locked.status.global_state);

  const auto still_locked = coordinator.evaluate(allHealthyInput());

  EXPECT_EQ(SafetyState::kFaultLocked, still_locked.status.global_state);
  EXPECT_TRUE(still_locked.fault_latched);
  EXPECT_EQ("SAFETY_COMMAND_TIMEOUT", still_locked.status.fault_code);
  EXPECT_FALSE(still_locked.command_allowed);
}

TEST(SafetyCoordinatorTest, recoveryRequiresAllRequiredEvidenceHealthy)
{
  SafetyCoordinator coordinator;
  auto input = allHealthyInput();
  input.evidence.push_back(
    evidence(EvidenceCategory::kQ, EvidenceState::kSuspect,
    "SAFETY_LOCALIZATION_QUALITY_SUSPECT"));
  ASSERT_EQ(SafetyState::kProtectiveStop, coordinator.evaluate(input).status.global_state);

  auto missing_obstacle = allHealthyInput();
  missing_obstacle.evidence.push_back(evidence(EvidenceCategory::kO, EvidenceState::kUnknown));

  const auto waiting = coordinator.evaluate(missing_obstacle);
  EXPECT_EQ(SafetyState::kProtectiveStop, waiting.status.global_state);
  EXPECT_EQ("SAFETY_RECOVERY_WAITING_EVIDENCE", waiting.status.fault_code);

  const auto recovered = coordinator.evaluate(allHealthyInput());
  EXPECT_EQ(SafetyState::kNormal, recovered.status.global_state);
  EXPECT_TRUE(recovered.command_allowed);
  ASSERT_TRUE(recovered.event.has_value());
  EXPECT_EQ("RECOVERY_LEVEL_1_READY", recovered.event->recovery_result);
}

TEST(SafetyCoordinatorTest, recoveryCheckPhaseDoesNotReportNormalTooEarly)
{
  SafetyCoordinator coordinator;
  auto input = allHealthyInput();
  input.evidence.push_back(
    evidence(EvidenceCategory::kQ, EvidenceState::kSuspect,
    "SAFETY_LOCALIZATION_QUALITY_SUSPECT"));
  ASSERT_EQ(SafetyState::kProtectiveStop, coordinator.evaluate(input).status.global_state);

  auto recovery_check = allHealthyInput();
  recovery_check.requested_state = SafetyState::kRecovering;
  recovery_check.requested_phase = StopObservationPhase::kRecoveryCheck;

  const auto decision = coordinator.evaluate(recovery_check);

  EXPECT_EQ(SafetyState::kRecovering, decision.status.global_state);
  EXPECT_EQ(StopObservationPhase::kRecoveryCheck, decision.status.internal_phase);
  EXPECT_FALSE(decision.command_allowed);
  EXPECT_FALSE(decision.event.has_value());
}

}  // namespace
}  // namespace unitree_nav_safety
