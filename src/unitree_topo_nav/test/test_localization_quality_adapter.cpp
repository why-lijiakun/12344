#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <string>
#include <thread>

#include "rmw/types.h"

#include "unitree_navigation_msgs/msg/localization_quality.hpp"
#include "unitree_topo_nav/localization_quality_adapter.hpp"

namespace unitree_topo_nav
{
namespace
{

using Quality = unitree_navigation_msgs::msg::LocalizationQuality;

LocalizationQualityGateConfig makeConfig()
{
  LocalizationQualityGateConfig config;
  config.stale_suspect_timeout_sec = 1.5;
  config.stale_hard_timeout_sec = 2.5;
  config.suspect_consecutive_failures = 1;
  config.hard_consecutive_failures = 2;
  config.recovery_consecutive_successes = 2;
  return config;
}

Quality makeQuality(
  std::uint64_t sequence,
  std::uint8_t state = Quality::STATE_HEALTHY,
  bool accepted = true,
  std::uint32_t consecutive_failures = 0U,
  std::uint32_t consecutive_successes = 1U)
{
  Quality quality;
  quality.header.stamp.sec = 100;
  quality.header.stamp.nanosec = 100000000U;
  quality.header.frame_id = "map";
  quality.report_stamp.sec = 100;
  quality.report_stamp.nanosec = 200000000U;
  quality.sequence = sequence;
  quality.mode = Quality::MODE_TRACKING;
  quality.state = state;
  quality.accepted = accepted;
  quality.rough_converged = accepted;
  quality.refine_converged = accepted;
  quality.rough_score = accepted ? 0.2 : std::numeric_limits<double>::infinity();
  quality.refine_score = accepted ? 0.1 : std::numeric_limits<double>::infinity();
  quality.input_points = accepted ? 1000U : 0U;
  quality.correction_xy = 0.01;
  quality.correction_yaw = 0.02;
  quality.consecutive_failures = consecutive_failures;
  quality.consecutive_successes = consecutive_successes;
  quality.reason = accepted ? "ALIGNMENT_ACCEPTED" : "ALIGNMENT_REJECTED";
  return quality;
}

TEST(LocalizationQualityAdapter, StartsHardStoppedWithoutTrackingEvidence)
{
  LocalizationQualityAdapter adapter(makeConfig());

  const auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.0);

  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kFaultLocked);
  EXPECT_EQ(decision.evidence_state, unitree_nav_safety::EvidenceState::kUnknown);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kNoTrackingEvidence);
  EXPECT_FALSE(decision.command_allowed);
}

TEST(LocalizationQualityAdapter, RelocalizeBeforeTrackingRequiresTwoAcceptedForRecoveryCheck)
{
  LocalizationQualityAdapter adapter(makeConfig());
  auto relocalize = makeQuality(1U);
  relocalize.mode = Quality::MODE_RELOCALIZE;
  adapter.updateWithInjectedSteadyTimeForTest(relocalize, 10.0);
  EXPECT_FALSE(adapter.snapshot().tracking_received);

  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(2U), 10.2);
  auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.2);

  EXPECT_FALSE(decision.command_allowed);
  EXPECT_FALSE(decision.recovery_check_required);

  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      3U, Quality::STATE_HEALTHY, true, 0U,
      2U), 10.3);
  decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.3);

  EXPECT_FALSE(decision.command_allowed);
  EXPECT_TRUE(decision.recovery_check_required);
  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kRecovering);
  EXPECT_EQ(decision.evidence_state, unitree_nav_safety::EvidenceState::kHealthy);
  EXPECT_EQ(decision.sequence, 3U);
}

TEST(LocalizationQualityAdapter, MissingEvidenceHardStopRequiresRecoveryCheck)
{
  LocalizationQualityAdapter adapter(makeConfig());
  EXPECT_FALSE(adapter.evaluateWithInjectedSteadyTimeForTest(10.0).command_allowed);

  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(1U), 10.1);
  auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.1);
  EXPECT_FALSE(decision.command_allowed);
  EXPECT_FALSE(decision.recovery_check_required);

  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      2U, Quality::STATE_HEALTHY, true, 0U,
      2U), 10.2);
  decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.2);
  EXPECT_FALSE(decision.command_allowed);
  EXPECT_TRUE(decision.recovery_check_required);
  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kRecovering);
}

TEST(LocalizationQualityAdapter, RejectOrSuspectStopsAndLostOrFailureThresholdHardStops)
{
  LocalizationQualityAdapter rejected_adapter(makeConfig());
  rejected_adapter.updateWithInjectedSteadyTimeForTest(makeQuality(1U), 10.0);
  rejected_adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(2U, Quality::STATE_SUSPECT, false, 1U, 0U), 10.1);
  auto decision = rejected_adapter.evaluateWithInjectedSteadyTimeForTest(10.1);
  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kProtectiveStop);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kRejected);
  EXPECT_FALSE(decision.command_allowed);

  rejected_adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      3U, Quality::STATE_LOST, false,
      2U, 0U), 10.2);
  decision = rejected_adapter.evaluateWithInjectedSteadyTimeForTest(10.2);
  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kFaultLocked);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kLostState);

  auto threshold_config = makeConfig();
  threshold_config.hard_consecutive_failures = 1;
  LocalizationQualityAdapter conservative_counter(threshold_config);
  conservative_counter.updateWithInjectedSteadyTimeForTest(makeQuality(1U), 20.0);
  conservative_counter.updateWithInjectedSteadyTimeForTest(
    makeQuality(2U, Quality::STATE_SUSPECT, false, 1U, 0U), 20.1);
  decision = conservative_counter.evaluateWithInjectedSteadyTimeForTest(20.1);
  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kFaultLocked);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kFailureThreshold);
}

TEST(LocalizationQualityAdapter, RejectionBelowSuspectThresholdDoesNotStop)
{
  auto config = makeConfig();
  config.suspect_consecutive_failures = 2;
  config.hard_consecutive_failures = 3;
  LocalizationQualityAdapter adapter(config);
  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(1U), 10.0);
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(2U, Quality::STATE_SUSPECT, false, 1U, 0U), 10.1);

  auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.1);

  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kNormal);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kNone);
  EXPECT_TRUE(decision.command_allowed);
  EXPECT_FALSE(adapter.snapshot().stop_latched);

  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(3U, Quality::STATE_SUSPECT, true, 0U, 1U), 10.2);
  decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.2);

  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kNormal);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kNone);
  EXPECT_TRUE(decision.command_allowed);
  EXPECT_FALSE(adapter.snapshot().stop_latched);
}

TEST(LocalizationQualityAdapter, AcceptsConfiguredProducerSuspectRunBeforeLostThreshold)
{
  auto config = makeConfig();
  config.suspect_consecutive_failures = 20;
  config.hard_consecutive_failures = 30;
  config.producer_lost_after_failures = 30;
  config.producer_recover_after_successes = 1;
  LocalizationQualityAdapter adapter(config);

  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(10U, Quality::STATE_SUSPECT, false, 8U, 0U), 10.0);

  const auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.0);
  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kNormal);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kNone);
  EXPECT_TRUE(decision.command_allowed);
}

TEST(LocalizationQualityAdapter, LocalFailureCountHardStopsWhenProducerCounterStalls)
{
  LocalizationQualityAdapter adapter(makeConfig());
  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(1U), 10.0);
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      2U, Quality::STATE_SUSPECT, false, 1U,
      0U), 10.1);
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      3U, Quality::STATE_SUSPECT, false, 1U,
      0U), 10.2);

  const auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.2);

  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kFaultLocked);
  EXPECT_EQ(decision.evidence_state, unitree_nav_safety::EvidenceState::kHardFault);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kInvalidEvidence);
  EXPECT_FALSE(decision.command_allowed);
}

TEST(LocalizationQualityAdapter, ProducerSuccessCounterStallCannotReachRecoveryCheck)
{
  LocalizationQualityAdapter adapter(makeConfig());
  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(1U), 10.0);
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      2U, Quality::STATE_SUSPECT, false, 1U,
      0U), 10.1);
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      3U, Quality::STATE_SUSPECT, true, 0U,
      1U), 10.2);
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      4U, Quality::STATE_SUSPECT, true, 0U,
      1U), 10.3);

  const auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.3);

  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kFaultLocked);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kInvalidEvidence);
  EXPECT_FALSE(decision.recovery_check_required);
  EXPECT_FALSE(decision.command_allowed);
}

TEST(LocalizationQualityAdapter, ProducerSuccessCounterRollbackFailsClosed)
{
  LocalizationQualityAdapter adapter(makeConfig());
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      1U, Quality::STATE_HEALTHY, true, 0U,
      3U), 10.0);
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      2U, Quality::STATE_HEALTHY, true, 0U,
      2U), 10.1);

  const auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.1);

  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kFaultLocked);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kInvalidEvidence);
  EXPECT_FALSE(decision.command_allowed);
}

TEST(LocalizationQualityAdapter, ProducerRecoveryStateMustMatchAcceptedCounter)
{
  LocalizationQualityAdapter adapter(makeConfig());
  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(1U), 10.0);
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      2U, Quality::STATE_SUSPECT, false, 1U,
      0U), 10.1);
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      3U, Quality::STATE_HEALTHY, true, 0U,
      1U), 10.2);

  const auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.2);

  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kFaultLocked);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kInvalidEvidence);
  EXPECT_FALSE(decision.command_allowed);
}

TEST(LocalizationQualityAdapter, RelocalizeBoundaryResetsProducerRunAndRequiresRecovery)
{
  LocalizationQualityAdapter adapter(makeConfig());
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      10U, Quality::STATE_HEALTHY, true, 0U,
      7U), 10.0);
  EXPECT_TRUE(adapter.evaluateWithInjectedSteadyTimeForTest(10.0).command_allowed);

  auto relocalize = makeQuality(11U);
  relocalize.mode = Quality::MODE_RELOCALIZE;
  adapter.updateWithInjectedSteadyTimeForTest(relocalize, 10.1);
  auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.1);
  EXPECT_FALSE(decision.command_allowed);
  EXPECT_FALSE(decision.recovery_check_required);
  EXPECT_DOUBLE_EQ(adapter.snapshot().callback_steady_stamp_sec, 10.0);

  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      12U, Quality::STATE_HEALTHY, true, 0U,
      1U), 10.2);
  decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.2);
  EXPECT_FALSE(decision.command_allowed);
  EXPECT_FALSE(decision.recovery_check_required);
  EXPECT_NE(decision.safety_state, unitree_nav_safety::SafetyState::kFaultLocked);

  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      13U, Quality::STATE_HEALTHY, true, 0U,
      2U), 10.3);
  decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.3);
  EXPECT_TRUE(decision.recovery_check_required);
  EXPECT_FALSE(decision.command_allowed);
}

TEST(LocalizationQualityAdapter, SequenceGapMakesContinuityUnknownWithoutFalseHardFault)
{
  LocalizationQualityAdapter adapter(makeConfig());
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      10U, Quality::STATE_HEALTHY, true, 0U,
      5U), 10.0);

  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      13U, Quality::STATE_HEALTHY, true, 0U,
      1U), 10.1);
  auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.1);
  EXPECT_FALSE(decision.command_allowed);
  EXPECT_FALSE(decision.recovery_check_required);
  EXPECT_NE(decision.safety_state, unitree_nav_safety::SafetyState::kFaultLocked);

  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      14U, Quality::STATE_HEALTHY, true, 0U,
      2U), 10.2);
  decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.2);
  EXPECT_TRUE(decision.recovery_check_required);
  EXPECT_FALSE(decision.command_allowed);
}

TEST(LocalizationQualityAdapter, RelocalizeDuplicateAndRollbackNeverRefreshTrackingFreshness)
{
  LocalizationQualityAdapter adapter(makeConfig());
  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(10U), 10.0);

  auto relocalize = makeQuality(11U);
  relocalize.mode = Quality::MODE_RELOCALIZE;
  adapter.updateWithInjectedSteadyTimeForTest(relocalize, 10.5);
  adapter.updateWithInjectedSteadyTimeForTest(relocalize, 11.0);

  auto rolled_back_relocalize = relocalize;
  rolled_back_relocalize.sequence = 9U;
  adapter.updateWithInjectedSteadyTimeForTest(rolled_back_relocalize, 11.2);

  const auto snapshot = adapter.snapshot();
  EXPECT_DOUBLE_EQ(snapshot.callback_steady_stamp_sec, 10.0);
  EXPECT_EQ(snapshot.sequence, 10U);
  EXPECT_TRUE(snapshot.sequence_rollback_latched);
  EXPECT_FALSE(adapter.evaluateWithInjectedSteadyTimeForTest(11.2).command_allowed);
}

TEST(LocalizationQualityAdapter, StrictlyIncreasingHealthySequenceRemainsAllowedBeforeAnyStop)
{
  LocalizationQualityAdapter adapter(makeConfig());
  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(10U), 10.0);
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      11U, Quality::STATE_HEALTHY, true, 0U,
      2U), 10.5);

  const auto snapshot = adapter.snapshot();
  const auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.6);

  EXPECT_EQ(snapshot.sequence, 11U);
  EXPECT_DOUBLE_EQ(snapshot.callback_steady_stamp_sec, 10.5);
  EXPECT_TRUE(decision.command_allowed);
}

TEST(LocalizationQualityAdapter, DuplicateSequenceIsFullyIgnoredAndDoesNotRefreshFreshness)
{
  LocalizationQualityAdapter adapter(makeConfig());
  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(10U), 10.0);
  auto conflicting_duplicate = makeQuality(10U, Quality::STATE_LOST, false, 99U, 0U);
  conflicting_duplicate.header.stamp.nanosec = 1000000000U;
  adapter.updateWithInjectedSteadyTimeForTest(conflicting_duplicate, 11.0);

  const auto snapshot = adapter.snapshot();
  const auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(11.5001);

  EXPECT_EQ(snapshot.sequence, 10U);
  EXPECT_DOUBLE_EQ(snapshot.callback_steady_stamp_sec, 10.0);
  EXPECT_EQ(snapshot.consecutive_failures, 0U);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kStaleSuspect);
  EXPECT_FALSE(decision.command_allowed);
}

TEST(LocalizationQualityAdapter, SequenceRollbackHardLatchesAndCannotOverwriteNewestSnapshot)
{
  LocalizationQualityAdapter adapter(makeConfig());
  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(10U), 10.0);
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      12U, Quality::STATE_HEALTHY, true, 0U,
      2U), 10.2);
  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(11U), 10.3);

  auto snapshot = adapter.snapshot();
  auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.3);
  EXPECT_EQ(snapshot.sequence, 12U);
  EXPECT_DOUBLE_EQ(snapshot.callback_steady_stamp_sec, 10.2);
  EXPECT_TRUE(snapshot.sequence_rollback_latched);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kSequenceRollback);
  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kFaultLocked);

  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      13U, Quality::STATE_HEALTHY, true, 0U,
      3U), 10.4);
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      14U, Quality::STATE_HEALTHY, true, 0U,
      4U), 10.5);
  decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.5);
  EXPECT_FALSE(decision.command_allowed);
  EXPECT_TRUE(decision.recovery_check_required);
  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kRecovering);
}

TEST(LocalizationQualityAdapter, UsesStrictSteadyFreshnessBoundaries)
{
  LocalizationQualityAdapter adapter(makeConfig());
  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(1U), 10.0);

  EXPECT_TRUE(adapter.evaluateWithInjectedSteadyTimeForTest(11.5).command_allowed);
  auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(11.5001);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kStaleSuspect);
  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kProtectiveStop);

  LocalizationQualityAdapter hard_adapter(makeConfig());
  hard_adapter.updateWithInjectedSteadyTimeForTest(makeQuality(1U), 20.0);
  EXPECT_EQ(
    hard_adapter.evaluateWithInjectedSteadyTimeForTest(
      22.5).reason, LocalizationQualityReason::kStaleSuspect);
  decision = hard_adapter.evaluateWithInjectedSteadyTimeForTest(22.5001);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kStaleHard);
  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kFaultLocked);
}

TEST(LocalizationQualityAdapter, SteadyNowRollbackFailsClosed)
{
  LocalizationQualityAdapter adapter(makeConfig());
  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(1U), 10.0);

  const auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(9.9);

  EXPECT_EQ(decision.reason, LocalizationQualityReason::kSteadyTimeRollback);
  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kFaultLocked);
  EXPECT_FALSE(decision.command_allowed);
}

TEST(LocalizationQualityAdapter, RosTimeForwardAndRollbackDoNotChangeSteadyFreshness)
{
  LocalizationQualityAdapter adapter(makeConfig());
  auto first = makeQuality(1U);
  first.header.stamp.sec = 1000000;
  first.report_stamp.sec = 1000001;
  adapter.updateWithInjectedSteadyTimeForTest(first, 10.0);
  EXPECT_TRUE(adapter.evaluateWithInjectedSteadyTimeForTest(10.1).command_allowed);

  auto second = makeQuality(2U, Quality::STATE_HEALTHY, true, 0U, 2U);
  second.header.stamp.sec = 1;
  second.report_stamp.sec = 2;
  adapter.updateWithInjectedSteadyTimeForTest(second, 10.2);

  EXPECT_TRUE(adapter.evaluateWithInjectedSteadyTimeForTest(11.7).command_allowed);
  EXPECT_EQ(
    adapter.evaluateWithInjectedSteadyTimeForTest(
      11.7001).reason, LocalizationQualityReason::kStaleSuspect);
}

TEST(LocalizationQualityAdapter, TwoAcceptedAfterStopOnlyBecomeRecoveryEligible)
{
  LocalizationQualityAdapter adapter(makeConfig());
  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(1U), 10.0);
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      2U, Quality::STATE_SUSPECT, false, 1U,
      0U), 10.1);
  EXPECT_FALSE(adapter.evaluateWithInjectedSteadyTimeForTest(10.1).command_allowed);

  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      3U, Quality::STATE_SUSPECT, true, 0U,
      1U), 10.2);
  auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.2);
  EXPECT_FALSE(decision.command_allowed);
  EXPECT_FALSE(decision.recovery_check_required);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kRecoveryPending);

  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      4U, Quality::STATE_HEALTHY, true, 0U,
      2U), 10.3);
  decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.3);
  EXPECT_FALSE(decision.command_allowed);
  EXPECT_TRUE(decision.recovery_check_required);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kRecoveryCheckRequired);
  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kRecovering);
}

TEST(LocalizationQualityCommandGate, SoftStopRecoveryCommitReturnsLaterEvaluationsToNormal)
{
  LocalizationQualityCommandGate gate(makeConfig());
  gate.updateEvidence(makeQuality(1U));
  gate.updateEvidence(
    makeQuality(
      2U, Quality::STATE_SUSPECT, false, 1U,
      0U));
  gate.updateEvidence(
    makeQuality(
      3U, Quality::STATE_SUSPECT, true, 0U,
      1U));
  gate.updateEvidence(
    makeQuality(
      4U, Quality::STATE_HEALTHY, true, 0U,
      2U));

  auto runtime = gate.evaluate(LocalizationQualityCommandCheckpoint::kMainControlLoop);
  ASSERT_TRUE(runtime.gate_decision.recovery_check_required);
  EXPECT_FALSE(runtime.gate_decision.hard_fault_latched);
  EXPECT_TRUE(runtime.gate_decision.level1_recovery_eligible);
  EXPECT_EQ(runtime.gate_decision.sequence, 4U);

  ASSERT_TRUE(gate.completeProtectiveRecovery(runtime.gate_decision.sequence));

  const auto snapshot = gate.snapshot();
  EXPECT_FALSE(snapshot.stop_latched);
  EXPECT_FALSE(snapshot.hard_fault_latched);
  EXPECT_EQ(snapshot.recovery_accepted_count, 0U);
  EXPECT_EQ(snapshot.sequence, 4U);
  EXPECT_EQ(snapshot.consecutive_successes, 2U);

  runtime = gate.evaluate(LocalizationQualityCommandCheckpoint::kMainControlLoop);
  EXPECT_EQ(runtime.action, LocalizationQualityGateAction::kAllowCommand);
  EXPECT_EQ(runtime.gate_decision.safety_state, unitree_nav_safety::SafetyState::kNormal);
  EXPECT_TRUE(runtime.gate_decision.command_allowed);
  EXPECT_FALSE(runtime.gate_decision.level1_recovery_eligible);
}

TEST(LocalizationQualityAdapter, HardLatchCanNeverCompleteLevelOneRecovery)
{
  double now = 10.0;
  auto adapter = LocalizationQualityAdapter::createWithSteadyClockForTest(
    makeConfig(), [&now]() {return now;});
  adapter->updateWithInjectedSteadyTimeForTest(makeQuality(1U), 10.0);
  adapter->updateWithInjectedSteadyTimeForTest(
    makeQuality(
      2U, Quality::STATE_LOST, false, 2U,
      0U), 10.1);
  adapter->updateWithInjectedSteadyTimeForTest(
    makeQuality(
      3U, Quality::STATE_SUSPECT, true, 0U,
      1U), 10.2);
  adapter->updateWithInjectedSteadyTimeForTest(
    makeQuality(
      4U, Quality::STATE_HEALTHY, true, 0U,
      2U), 10.3);
  now = 10.3;

  const auto decision = adapter->evaluate();
  ASSERT_TRUE(decision.recovery_check_required);
  EXPECT_TRUE(decision.hard_fault_latched);
  EXPECT_FALSE(decision.level1_recovery_eligible);
  const auto before = adapter->snapshot();

  EXPECT_FALSE(adapter->completeProtectiveRecovery(decision.sequence));

  const auto after = adapter->snapshot();
  EXPECT_EQ(after.sequence, before.sequence);
  EXPECT_EQ(after.stop_latched, before.stop_latched);
  EXPECT_EQ(after.hard_fault_latched, before.hard_fault_latched);
  EXPECT_EQ(after.recovery_accepted_count, before.recovery_accepted_count);
}

TEST(LocalizationQualityAdapter, ExpectedSequenceMismatchDoesNotChangeRecoveryState)
{
  double now = 10.3;
  auto adapter = LocalizationQualityAdapter::createWithSteadyClockForTest(
    makeConfig(), [&now]() {return now;});
  adapter->updateWithInjectedSteadyTimeForTest(makeQuality(1U), 10.0);
  adapter->updateWithInjectedSteadyTimeForTest(
    makeQuality(
      2U, Quality::STATE_SUSPECT, false, 1U,
      0U), 10.1);
  adapter->updateWithInjectedSteadyTimeForTest(
    makeQuality(
      3U, Quality::STATE_SUSPECT, true, 0U,
      1U), 10.2);
  adapter->updateWithInjectedSteadyTimeForTest(
    makeQuality(
      4U, Quality::STATE_HEALTHY, true, 0U,
      2U), 10.3);
  const auto decision = adapter->evaluate();
  ASSERT_TRUE(decision.level1_recovery_eligible);
  const auto before = adapter->snapshot();

  EXPECT_FALSE(adapter->completeProtectiveRecovery(decision.sequence - 1U));

  const auto after = adapter->snapshot();
  EXPECT_EQ(after.sequence, before.sequence);
  EXPECT_EQ(after.stop_latched, before.stop_latched);
  EXPECT_EQ(after.hard_fault_latched, before.hard_fault_latched);
  EXPECT_EQ(after.recovery_accepted_count, before.recovery_accepted_count);
  EXPECT_TRUE(adapter->evaluate().level1_recovery_eligible);
}

TEST(LocalizationQualityAdapter, NewerSuspectReportWinsRaceWithRecoveryCommit)
{
  double now = 10.3;
  auto adapter = LocalizationQualityAdapter::createWithSteadyClockForTest(
    makeConfig(), [&now]() {return now;});
  adapter->updateWithInjectedSteadyTimeForTest(makeQuality(1U), 10.0);
  adapter->updateWithInjectedSteadyTimeForTest(
    makeQuality(
      2U, Quality::STATE_SUSPECT, false, 1U,
      0U), 10.1);
  adapter->updateWithInjectedSteadyTimeForTest(
    makeQuality(
      3U, Quality::STATE_SUSPECT, true, 0U,
      1U), 10.2);
  adapter->updateWithInjectedSteadyTimeForTest(
    makeQuality(
      4U, Quality::STATE_HEALTHY, true, 0U,
      2U), 10.3);
  const auto stale_decision = adapter->evaluate();
  ASSERT_TRUE(stale_decision.level1_recovery_eligible);

  adapter->updateWithInjectedSteadyTimeForTest(
    makeQuality(
      5U, Quality::STATE_SUSPECT, false, 1U,
      0U), 10.4);
  now = 10.4;
  const auto before_commit = adapter->snapshot();

  EXPECT_FALSE(adapter->completeProtectiveRecovery(stale_decision.sequence));

  const auto after_commit = adapter->snapshot();
  EXPECT_EQ(after_commit.sequence, before_commit.sequence);
  EXPECT_EQ(after_commit.stop_latched, before_commit.stop_latched);
  EXPECT_EQ(after_commit.hard_fault_latched, before_commit.hard_fault_latched);
  EXPECT_EQ(after_commit.recovery_accepted_count, before_commit.recovery_accepted_count);
  const auto current_decision = adapter->evaluate();
  EXPECT_EQ(current_decision.sequence, 5U);
  EXPECT_EQ(
    current_decision.safety_state,
    unitree_nav_safety::SafetyState::kProtectiveStop);
  EXPECT_FALSE(current_decision.level1_recovery_eligible);
}

TEST(LocalizationQualityAdapter, RecoveryCommitRefusesEvidenceThatBecameStale)
{
  double now = 10.3;
  auto adapter = LocalizationQualityAdapter::createWithSteadyClockForTest(
    makeConfig(), [&now]() {return now;});
  adapter->updateWithInjectedSteadyTimeForTest(makeQuality(1U), 10.0);
  adapter->updateWithInjectedSteadyTimeForTest(
    makeQuality(
      2U, Quality::STATE_SUSPECT, false, 1U,
      0U), 10.1);
  adapter->updateWithInjectedSteadyTimeForTest(
    makeQuality(
      3U, Quality::STATE_SUSPECT, true, 0U,
      1U), 10.2);
  adapter->updateWithInjectedSteadyTimeForTest(
    makeQuality(
      4U, Quality::STATE_HEALTHY, true, 0U,
      2U), 10.3);
  const auto eligible = adapter->evaluate();
  ASSERT_TRUE(eligible.level1_recovery_eligible);

  now = 11.81;
  EXPECT_FALSE(adapter->completeProtectiveRecovery(eligible.sequence));

  const auto decision = adapter->evaluate();
  EXPECT_EQ(decision.sequence, eligible.sequence);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kStaleSuspect);
  EXPECT_EQ(
    decision.safety_state,
    unitree_nav_safety::SafetyState::kProtectiveStop);
  EXPECT_FALSE(decision.command_allowed);
  EXPECT_FALSE(decision.level1_recovery_eligible);
  EXPECT_TRUE(adapter->snapshot().stop_latched);
}

TEST(LocalizationQualityAdapter, InvalidModesStatesStampsAndCrossFieldsFailClosed)
{
  auto expect_invalid = [](Quality quality) {
      LocalizationQualityAdapter adapter(makeConfig());
      adapter.updateWithInjectedSteadyTimeForTest(quality, 10.0);
      const auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.0);
      EXPECT_FALSE(decision.command_allowed);
      EXPECT_EQ(decision.reason, LocalizationQualityReason::kInvalidEvidence);
      EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kFaultLocked);
    };

  auto invalid_mode = makeQuality(1U);
  invalid_mode.mode = 99U;
  expect_invalid(invalid_mode);

  auto unknown_state = makeQuality(1U);
  unknown_state.state = Quality::STATE_UNKNOWN;
  expect_invalid(unknown_state);

  auto rejected_healthy = makeQuality(1U);
  rejected_healthy.accepted = false;
  rejected_healthy.consecutive_failures = 1U;
  rejected_healthy.consecutive_successes = 0U;
  expect_invalid(rejected_healthy);

  auto accepted_lost = makeQuality(1U, Quality::STATE_LOST, true, 0U, 1U);
  expect_invalid(accepted_lost);

  auto contradictory_counts = makeQuality(1U);
  contradictory_counts.consecutive_failures = 1U;
  expect_invalid(contradictory_counts);

  auto malformed_input_stamp = makeQuality(1U);
  malformed_input_stamp.header.stamp.nanosec = 1000000000U;
  expect_invalid(malformed_input_stamp);

  auto malformed_report_stamp = makeQuality(1U);
  malformed_report_stamp.report_stamp.nanosec = 1000000000U;
  expect_invalid(malformed_report_stamp);

  auto nonfinite_correction = makeQuality(1U);
  nonfinite_correction.correction_xy = std::numeric_limits<double>::quiet_NaN();
  expect_invalid(nonfinite_correction);
}

TEST(LocalizationQualityAdapter, LateInvalidModeCannotOverwriteNewestTrackingSnapshot)
{
  LocalizationQualityAdapter adapter(makeConfig());
  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(10U), 10.0);
  auto late_invalid_mode = makeQuality(9U);
  late_invalid_mode.mode = 99U;

  adapter.updateWithInjectedSteadyTimeForTest(late_invalid_mode, 10.1);
  const auto snapshot = adapter.snapshot();
  const auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.1);

  EXPECT_EQ(snapshot.sequence, 10U);
  EXPECT_DOUBLE_EQ(snapshot.callback_steady_stamp_sec, 10.0);
  EXPECT_TRUE(snapshot.sequence_rollback_latched);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kSequenceRollback);
  EXPECT_FALSE(decision.command_allowed);
}

TEST(LocalizationQualityAdapter, InvalidFirstTrackingKeepsSnapshotEmptyButBoundsLaterSequence)
{
  LocalizationQualityAdapter adapter(makeConfig());
  auto invalid = makeQuality(100U);
  invalid.header.stamp.nanosec = 1000000000U;
  adapter.updateWithInjectedSteadyTimeForTest(invalid, 10.0);
  EXPECT_FALSE(adapter.snapshot().sequence_initialized);
  EXPECT_FALSE(adapter.evaluateWithInjectedSteadyTimeForTest(10.0).command_allowed);

  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(1U), 10.1);
  auto snapshot = adapter.snapshot();
  EXPECT_FALSE(snapshot.sequence_initialized);
  EXPECT_TRUE(snapshot.sequence_rollback_latched);
  EXPECT_FALSE(adapter.evaluateWithInjectedSteadyTimeForTest(10.1).command_allowed);

  adapter.updateWithInjectedSteadyTimeForTest(makeQuality(101U), 10.2);
  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      102U, Quality::STATE_HEALTHY, true, 0U,
      2U), 10.3);
  const auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.3);
  EXPECT_TRUE(decision.recovery_check_required);
  EXPECT_FALSE(decision.command_allowed);
}

TEST(LocalizationQualityAdapter, InvalidTrackingBreaksContinuityBeforeRecovery)
{
  LocalizationQualityAdapter adapter(makeConfig());

  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      10U, Quality::STATE_HEALTHY, true, 0U,
      7U), 10.0);

  auto malformed = makeQuality(11U, Quality::STATE_SUSPECT, false, 1U, 0U);
  malformed.header.stamp.nanosec = 1000000000U;
  adapter.updateWithInjectedSteadyTimeForTest(malformed, 10.1);

  const auto snapshot = adapter.snapshot();
  EXPECT_EQ(snapshot.sequence, 10U);
  EXPECT_DOUBLE_EQ(snapshot.callback_steady_stamp_sec, 10.0);

  auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.1);
  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kFaultLocked);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kInvalidEvidence);
  EXPECT_FALSE(decision.command_allowed);
  EXPECT_FALSE(decision.recovery_check_required);

  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      12U, Quality::STATE_SUSPECT, true, 0U,
      1U), 10.2);
  decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.2);
  EXPECT_FALSE(decision.command_allowed);
  EXPECT_FALSE(decision.recovery_check_required);

  adapter.updateWithInjectedSteadyTimeForTest(
    makeQuality(
      13U, Quality::STATE_HEALTHY, true, 0U,
      2U), 10.3);
  decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.3);
  EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kRecovering);
  EXPECT_FALSE(decision.command_allowed);
  EXPECT_TRUE(decision.recovery_check_required);
}

TEST(LocalizationQualityAdapter, InvalidConfigurationAlwaysFailsClosed)
{
  auto expect_invalid = [](LocalizationQualityGateConfig config) {
      LocalizationQualityAdapter adapter(config);
      adapter.updateWithInjectedSteadyTimeForTest(makeQuality(1U), 10.0);
      const auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.0);
      EXPECT_FALSE(adapter.snapshot().configuration_valid);
      EXPECT_FALSE(decision.command_allowed);
      EXPECT_EQ(decision.reason, LocalizationQualityReason::kConfigurationInvalid);
      EXPECT_EQ(decision.safety_state, unitree_nav_safety::SafetyState::kFaultLocked);
    };

  auto config = makeConfig();
  config.stale_hard_timeout_sec = config.stale_suspect_timeout_sec;
  expect_invalid(config);
  config = makeConfig();
  config.stale_suspect_timeout_sec = 0.0;
  expect_invalid(config);
  config = makeConfig();
  config.suspect_consecutive_failures = 0;
  expect_invalid(config);
  config = makeConfig();
  config.hard_consecutive_failures = -1;
  expect_invalid(config);
  config = makeConfig();
  config.recovery_consecutive_successes = 0;
  expect_invalid(config);
}

TEST(LocalizationQualityAdapter, CallbackUpdateAndControlEvaluationAreSeparate)
{
  LocalizationQualityAdapter adapter(makeConfig());
  const auto rejected = makeQuality(1U, Quality::STATE_SUSPECT, false, 1U, 0U);

  adapter.updateWithInjectedSteadyTimeForTest(rejected, 10.0);
  const auto immutable_snapshot = adapter.snapshot();

  EXPECT_TRUE(immutable_snapshot.tracking_received);
  EXPECT_EQ(immutable_snapshot.sequence, 1U);
  const auto decision = adapter.evaluateWithInjectedSteadyTimeForTest(10.0);
  EXPECT_FALSE(decision.command_allowed);
  EXPECT_EQ(decision.reason, LocalizationQualityReason::kRejected);
}

TEST(LocalizationQualityAdapter, RuntimeClassificationUsesExplicitSafetyCodes)
{
  LocalizationQualityDecision decision;
  decision.safety_state = unitree_nav_safety::SafetyState::kNormal;
  decision.command_allowed = true;
  auto runtime = classifyLocalizationQualityDecision(decision);
  EXPECT_EQ(runtime.action, LocalizationQualityGateAction::kAllowCommand);
  EXPECT_TRUE(runtime.failure_code.empty());

  decision.command_allowed = false;
  decision.safety_state = unitree_nav_safety::SafetyState::kProtectiveStop;
  decision.reason = LocalizationQualityReason::kRejected;
  runtime = classifyLocalizationQualityDecision(decision);
  EXPECT_EQ(runtime.action, LocalizationQualityGateAction::kFailSuspect);
  EXPECT_EQ(runtime.failure_code, "SAFETY_LOCALIZATION_QUALITY_SUSPECT");
  EXPECT_EQ(runtime.feedback_state, "localization_quality_suspect");

  decision.safety_state = unitree_nav_safety::SafetyState::kFaultLocked;
  decision.reason = LocalizationQualityReason::kLostState;
  runtime = classifyLocalizationQualityDecision(decision);
  EXPECT_EQ(runtime.action, LocalizationQualityGateAction::kFailHard);
  EXPECT_EQ(runtime.failure_code, "SAFETY_LOCALIZATION_QUALITY_LOST");
  EXPECT_EQ(runtime.feedback_state, "localization_quality_lost");

  decision.safety_state = unitree_nav_safety::SafetyState::kRecovering;
  decision.reason = LocalizationQualityReason::kRecoveryCheckRequired;
  decision.recovery_check_required = true;
  runtime = classifyLocalizationQualityDecision(decision);
  EXPECT_EQ(runtime.action, LocalizationQualityGateAction::kFailRecoveryCheckRequired);
  EXPECT_EQ(runtime.failure_code, "SAFETY_LOCALIZATION_QUALITY_RECOVERY_REQUIRED");
  EXPECT_EQ(runtime.feedback_state, "localization_quality_recovery_required");
}

TEST(LocalizationQualityCommandGate, UsesReliableKeepLastTenSubscriptionQos)
{
  const auto profile = localizationQualitySubscriptionQos().get_rmw_qos_profile();

  EXPECT_EQ(profile.history, RMW_QOS_POLICY_HISTORY_KEEP_LAST);
  EXPECT_EQ(profile.depth, 10U);
  EXPECT_EQ(profile.reliability, RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  EXPECT_EQ(profile.durability, RMW_QOS_POLICY_DURABILITY_VOLATILE);
}

TEST(LocalizationQualityCommandGate, NoEvidenceDeniesEveryCommandCheckpoint)
{
  constexpr std::array<LocalizationQualityCommandCheckpoint, 4> checkpoints{
    LocalizationQualityCommandCheckpoint::kActionInitialization,
    LocalizationQualityCommandCheckpoint::kMainControlLoop,
    LocalizationQualityCommandCheckpoint::kObstacleWaitLoop,
    LocalizationQualityCommandCheckpoint::kFinalCommandPublish};

  for (const auto checkpoint : checkpoints) {
    LocalizationQualityCommandGate gate(makeConfig());
    const auto runtime = gate.evaluateWithInjectedSteadyTimeForTest(checkpoint, 10.0);

    EXPECT_EQ(runtime.checkpoint, checkpoint);
    EXPECT_EQ(runtime.action, LocalizationQualityGateAction::kFailHard);
    EXPECT_FALSE(runtime.gate_decision.command_allowed);
  }
}

TEST(LocalizationQualityCommandGate, EvidenceCallbackAndControlEvaluationStaySeparate)
{
  LocalizationQualityCommandGate gate(makeConfig());

  gate.updateEvidenceWithInjectedSteadyTimeForTest(makeQuality(1U), 10.0);
  const auto snapshot = gate.snapshot();

  EXPECT_TRUE(snapshot.tracking_received);
  EXPECT_EQ(snapshot.sequence, 1U);
  const auto runtime = gate.evaluateWithInjectedSteadyTimeForTest(
    LocalizationQualityCommandCheckpoint::kMainControlLoop, 10.0);
  EXPECT_EQ(runtime.action, LocalizationQualityGateAction::kAllowCommand);
  EXPECT_TRUE(runtime.gate_decision.command_allowed);
}

TEST(LocalizationQualityAdapter, ProductionClockSamplingIsSerializedByStateMutex)
{
  std::mutex clock_mutex;
  std::condition_variable clock_cv;
  int clock_calls = 0;
  bool release_blocked_sample = false;
  bool control_started = false;
  auto test_clock = [&]() {
      std::unique_lock<std::mutex> lock(clock_mutex);
      ++clock_calls;
      const int this_call = clock_calls;
      clock_cv.notify_all();
      if (this_call == 2) {
        clock_cv.wait(lock, [&]() {return release_blocked_sample;});
      }
      return 10.0 + static_cast<double>(this_call);
    };

  auto adapter = LocalizationQualityAdapter::createWithSteadyClockForTest(
    makeConfig(), test_clock);
  adapter->update(makeQuality(1U));

  std::thread callback_thread([&]() {
      adapter->update(makeQuality(2U, Quality::STATE_HEALTHY, true, 0U, 2U));
    });

  {
    std::unique_lock<std::mutex> lock(clock_mutex);
    EXPECT_TRUE(
      clock_cv.wait_for(
        lock, std::chrono::seconds(1), [&]() {return clock_calls >= 2;}));
  }

  LocalizationQualityDecision control_decision;
  std::thread control_thread([&]() {
      {
        const std::lock_guard<std::mutex> lock(clock_mutex);
        control_started = true;
        clock_cv.notify_all();
      }
      control_decision = adapter->evaluate();
    });

  bool sampled_before_callback_released = false;
  {
    std::unique_lock<std::mutex> lock(clock_mutex);
    EXPECT_TRUE(
      clock_cv.wait_for(
        lock, std::chrono::seconds(1), [&]() {return control_started;}));
    sampled_before_callback_released = clock_cv.wait_for(
      lock, std::chrono::milliseconds(200), [&]() {return clock_calls >= 3;});
    release_blocked_sample = true;
    clock_cv.notify_all();
  }

  callback_thread.join();
  control_thread.join();

  EXPECT_FALSE(sampled_before_callback_released);
  EXPECT_NE(control_decision.reason, LocalizationQualityReason::kSteadyTimeRollback);
  EXPECT_TRUE(control_decision.command_allowed);
}

}  // namespace
}  // namespace unitree_topo_nav
