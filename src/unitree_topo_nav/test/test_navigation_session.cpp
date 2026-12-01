#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "unitree_topo_nav/navigation_session.hpp"

namespace unitree_topo_nav
{
namespace
{

NavigationSessionConfig testConfig()
{
  NavigationSessionConfig config;
  config.normal_tf.odom_translation_jump_m = 0.35;
  config.normal_tf.odom_yaw_jump_rad = 0.60;
  config.normal_tf.map_translation_jump_m = 0.30;
  config.normal_tf.map_yaw_jump_rad = 0.30;
  config.normal_tf.window_sec = 0.25;
  config.normal_tf.odom_window_translation_m = 0.80;
  config.normal_tf.odom_window_yaw_rad = 0.80;
  config.normal_tf.map_window_translation_m = 0.80;
  config.normal_tf.map_window_yaw_rad = 0.80;
  config.normal_tf.map_odom_window_translation_mismatch = 0.25;
  config.normal_tf.map_odom_window_yaw_mismatch_rad = 0.25;

  config.stopped_tf.observe_window_sec = 0.15;
  config.stopped_tf.observe_timeout_sec = 2.00;
  config.stopped_tf.sample_stale_timeout_sec = 0.50;
  config.stopped_tf.healthy_hold_sec = 0.20;
  config.stopped_tf.minimum_fresh_samples = 3U;
  config.stopped_tf.max_stopped_window_odom_translation_m = 0.05;
  config.stopped_tf.max_stopped_window_odom_yaw_rad = 0.10;
  config.stopped_tf.max_stopped_window_map_translation_m = 0.05;
  config.stopped_tf.max_stopped_window_map_yaw_rad = 0.10;
  config.stopped_tf.hard_odom_single_translation_m = 0.35;
  config.stopped_tf.hard_odom_single_yaw_rad = 0.60;
  config.stopped_tf.hard_map_single_translation_m = 1.00;
  config.stopped_tf.hard_map_single_yaw_rad = 0.60;
  config.stopped_tf.hard_odom_window_translation_m = 1.00;
  config.stopped_tf.hard_odom_window_yaw_rad = 1.00;
  config.stopped_tf.hard_map_window_translation_m = 1.00;
  config.stopped_tf.hard_map_window_yaw_rad = 1.00;
  config.stopped_tf.max_stopped_net_translation_m = 0.15;
  config.stopped_tf.max_stopped_net_yaw_rad = 0.30;
  config.stopped_tf.max_stopped_cumulative_path_m = 0.30;
  config.stopped_tf.max_stopped_cumulative_yaw_rad = 0.60;
  config.stopped_tf.max_recovery_along_innovation_m = 0.20;
  config.stopped_tf.max_recovery_cross_innovation_m = 0.15;
  config.stopped_tf.max_recovery_yaw_innovation_rad = 0.30;
  config.stopped_tf.hard_along_innovation_m = 1.00;
  config.stopped_tf.hard_cross_innovation_m = 1.00;
  config.stopped_tf.hard_yaw_innovation_rad = 0.60;
  return config;
}

NavigationSessionContext testContext()
{
  NavigationSessionContext context;
  context.session_id = 7U;
  context.segment_index = 3U;
  context.segment_start = {0.0, 0.0, 0.0};
  context.segment_target = {2.0, 0.0, 0.0};
  context.target_tolerance_m = 0.30;
  context.route_recovery_tolerance_m = 0.20;
  return context;
}

QualitySafetyView normalQuality(std::uint64_t sequence = 1U)
{
  QualitySafetyView quality;
  quality.evidence_state = unitree_nav_safety::EvidenceState::kHealthy;
  quality.safety_state = unitree_nav_safety::SafetyState::kNormal;
  quality.command_allowed = true;
  quality.sequence = sequence;
  return quality;
}

QualitySafetyView suspectQuality(std::uint64_t sequence = 2U)
{
  auto quality = normalQuality(sequence);
  quality.evidence_state = unitree_nav_safety::EvidenceState::kSuspect;
  quality.safety_state = unitree_nav_safety::SafetyState::kProtectiveStop;
  quality.command_allowed = false;
  return quality;
}

QualitySafetyView recoveryQuality(std::uint64_t sequence = 4U)
{
  auto quality = normalQuality(sequence);
  quality.safety_state = unitree_nav_safety::SafetyState::kRecovering;
  quality.command_allowed = false;
  quality.recovery_check_required = true;
  quality.level1_recovery_eligible = true;
  return quality;
}

QualitySafetyView hardQuality(std::uint64_t sequence = 2U)
{
  auto quality = suspectQuality(sequence);
  quality.evidence_state = unitree_nav_safety::EvidenceState::kHardFault;
  quality.safety_state = unitree_nav_safety::SafetyState::kFaultLocked;
  quality.hard_fault_latched = true;
  return quality;
}

NavigationSessionTickInput inputAt(
  double steady_stamp,
  double source_stamp,
  unitree_nav_safety::PlanarPose map_body = {},
  unitree_nav_safety::PlanarPose odom_body = {})
{
  NavigationSessionTickInput input;
  input.active_segment_index = 3U;
  input.steady_now_sec = steady_stamp;
  input.pose_ready = true;
  input.pose.map_body = map_body;
  input.pose.odom_body = odom_body;
  input.pose.source_stamp_sec = source_stamp;
  input.pose.steady_stamp_sec = steady_stamp;
  input.pose.unique_source_sample = true;
  input.quality = normalQuality();
  input.obstacle_evidence_valid = true;
  input.obstacle_clear = true;
  input.required_inputs_fresh = true;
  input.candidate_command = {0.20, 0.0, 0.0};
  return input;
}

void expectZeroActive(const NavigationSessionTickOutput & output)
{
  EXPECT_DOUBLE_EQ(output.command.vx, 0.0);
  EXPECT_DOUBLE_EQ(output.command.vy, 0.0);
  EXPECT_DOUBLE_EQ(output.command.wz, 0.0);
  EXPECT_EQ(output.directive, SessionActionDirective::kKeepActive);
}

NavigationSessionTickOutput advanceQRecovery(
  NavigationSession & session,
  const NavigationSessionContext & context,
  bool obstacle_clear = true)
{
  auto stop = inputAt(0.10, 10.10);
  stop.active_segment_index = context.segment_index;
  stop.quality = suspectQuality(2U);
  expectZeroActive(session.tick(stop));

  auto first = inputAt(0.20, 10.20);
  first.active_segment_index = context.segment_index;
  first.quality = recoveryQuality(4U);
  first.obstacle_clear = obstacle_clear;
  expectZeroActive(session.tick(first));

  auto ready = inputAt(0.31, 10.31);
  ready.active_segment_index = context.segment_index;
  ready.quality = recoveryQuality(4U);
  ready.obstacle_clear = obstacle_clear;
  return session.tick(ready);
}

TEST(NavigationSession, NormalTickPublishesCandidateAndSeedsTrustedPose)
{
  NavigationSession session(testContext(), testConfig());
  const auto output = session.tick(inputAt(0.0, 10.0));

  EXPECT_EQ(output.safety_state, unitree_nav_safety::SafetyState::kNormal);
  EXPECT_EQ(output.phase, unitree_nav_safety::StopObservationPhase::kInactive);
  EXPECT_EQ(output.directive, SessionActionDirective::kKeepActive);
  EXPECT_DOUBLE_EQ(output.command.vx, 0.20);
}

TEST(NavigationSession, QSuspectStopsButKeepsActionActiveAndCancelAlwaysWins)
{
  NavigationSession session(testContext(), testConfig());
  ASSERT_DOUBLE_EQ(session.tick(inputAt(0.0, 10.0)).command.vx, 0.20);
  auto suspect = inputAt(0.10, 10.10);
  suspect.quality = suspectQuality();

  const auto stopped = session.tick(suspect);

  expectZeroActive(stopped);
  EXPECT_EQ(stopped.safety_state, unitree_nav_safety::SafetyState::kProtectiveStop);
  EXPECT_EQ(stopped.phase, unitree_nav_safety::StopObservationPhase::kObserve);
  EXPECT_TRUE(stopped.reset_motion_state);
  EXPECT_TRUE(stopped.reset_normal_tf_guard);

  auto cancel = inputAt(0.20, 10.20);
  cancel.cancel_requested = true;
  cancel.pose_ready = false;
  cancel.quality = hardQuality();
  const auto canceled = session.tick(cancel);
  EXPECT_EQ(canceled.directive, SessionActionDirective::kCanceled);
  EXPECT_DOUBLE_EQ(canceled.command.vx, 0.0);
}

TEST(NavigationSession, HardQOrMissingRequiredEvidenceAbortsImmediately)
{
  NavigationSession q_session(testContext(), testConfig());
  auto q_hard = inputAt(0.0, 10.0);
  q_hard.quality = hardQuality();
  EXPECT_EQ(q_session.tick(q_hard).directive, SessionActionDirective::kAborted);

  NavigationSession tf_session(testContext(), testConfig());
  auto missing_tf = inputAt(0.0, 10.0);
  missing_tf.pose_ready = false;
  EXPECT_EQ(tf_session.tick(missing_tf).directive, SessionActionDirective::kAborted);

  NavigationSession health_session(testContext(), testConfig());
  auto stale_health = inputAt(0.0, 10.0);
  stale_health.required_inputs_fresh = false;
  EXPECT_EQ(health_session.tick(stale_health).directive, SessionActionDirective::kAborted);

  NavigationSession obstacle_session(testContext(), testConfig());
  auto invalid_obstacle = inputAt(0.0, 10.0);
  invalid_obstacle.obstacle_evidence_valid = false;
  EXPECT_EQ(obstacle_session.tick(invalid_obstacle).directive, SessionActionDirective::kAborted);
}

TEST(NavigationSession, InconsistentQualityViewFailsClosed)
{
  NavigationSession session(testContext(), testConfig());
  auto inconsistent = inputAt(0.0, 10.0);
  inconsistent.quality.evidence_state = unitree_nav_safety::EvidenceState::kHardFault;

  const auto output = session.tick(inconsistent);

  EXPECT_EQ(output.directive, SessionActionDirective::kAborted);
  EXPECT_EQ(output.reason, NavigationSessionReason::kQualityHardFault);

  NavigationSession zero_sequence_session(testContext(), testConfig());
  auto zero_sequence = inputAt(0.0, 10.0);
  zero_sequence.quality = normalQuality(0U);
  const auto zero_sequence_output = zero_sequence_session.tick(zero_sequence);
  EXPECT_EQ(zero_sequence_output.directive, SessionActionDirective::kAborted);
  EXPECT_EQ(zero_sequence_output.reason, NavigationSessionReason::kQualityHardFault);
}

TEST(NavigationSession, RecoverableCUsesTriggerPrecedingTrustedBaseline)
{
  NavigationSession session(testContext(), testConfig());
  ASSERT_DOUBLE_EQ(session.tick(inputAt(0.0, 10.0)).command.vx, 0.20);
  auto jump = inputAt(0.10, 10.10, {0.40, 0.0, 0.0}, {});

  const auto stopped = session.tick(jump);

  expectZeroActive(stopped);
  EXPECT_EQ(stopped.phase, unitree_nav_safety::StopObservationPhase::kObserve);
  EXPECT_NEAR(stopped.stopped_tf.metrics.innovation_along_m, 0.40, 1e-12);
  EXPECT_TRUE(stopped.reset_motion_state);
}

TEST(NavigationSession, QAndCSoftVotesEscalateToHard)
{
  NavigationSession session(testContext(), testConfig());
  ASSERT_DOUBLE_EQ(session.tick(inputAt(0.0, 10.0)).command.vx, 0.20);
  auto two_votes = inputAt(0.10, 10.10, {0.40, 0.0, 0.0}, {});
  two_votes.quality = suspectQuality();

  const auto output = session.tick(two_votes);

  EXPECT_EQ(output.directive, SessionActionDirective::kAborted);
  EXPECT_EQ(output.safety_state, unitree_nav_safety::SafetyState::kFaultLocked);
  EXPECT_EQ(output.reason, NavigationSessionReason::kIndependentSafetyVotes);
}

TEST(NavigationSession, OdomFaultAndHardStoppedDriftAbort)
{
  NavigationSession running_session(testContext(), testConfig());
  ASSERT_DOUBLE_EQ(running_session.tick(inputAt(0.0, 10.0)).command.vx, 0.20);
  auto odom_jump = inputAt(0.10, 10.10, {}, {0.40, 0.0, 0.0});
  EXPECT_EQ(
    running_session.tick(odom_jump).directive,
    SessionActionDirective::kAborted);

  NavigationSession stopped_session(testContext(), testConfig());
  ASSERT_DOUBLE_EQ(stopped_session.tick(inputAt(0.0, 10.0)).command.vx, 0.20);
  auto q_stop = inputAt(0.10, 10.10);
  q_stop.quality = suspectQuality();
  expectZeroActive(stopped_session.tick(q_stop));
  auto hard_map_jump = inputAt(0.20, 10.20, {1.00, 0.0, 0.0}, {});
  hard_map_jump.quality = suspectQuality();
  EXPECT_EQ(
    stopped_session.tick(hard_map_jump).directive,
    SessionActionDirective::kAborted);
}

TEST(NavigationSession, QRecoveryRequiresCommitAndTransitionTickStaysZero)
{
  const auto context = testContext();
  NavigationSession session(context, testConfig());
  ASSERT_DOUBLE_EQ(session.tick(inputAt(0.0, 10.0)).command.vx, 0.20);

  const auto recovery = advanceQRecovery(session, context);
  expectZeroActive(recovery);
  EXPECT_EQ(recovery.phase, unitree_nav_safety::StopObservationPhase::kRecoveryCheck);
  EXPECT_TRUE(recovery.commit_quality_recovery);
  EXPECT_EQ(recovery.quality_recovery_sequence, 4U);

  auto committed = inputAt(0.40, 10.40);
  committed.quality = normalQuality(4U);
  const auto transition = session.tick(committed);
  expectZeroActive(transition);
  EXPECT_TRUE(transition.reset_motion_state);
  EXPECT_TRUE(transition.reset_normal_tf_guard);

  auto resumed = inputAt(0.50, 10.50);
  resumed.quality = normalQuality(5U);
  EXPECT_DOUBLE_EQ(session.tick(resumed).command.vx, 0.20);
}

TEST(NavigationSession, RecoveryWaitsForObstacleAndOriginalGeometry)
{
  const auto context = testContext();
  NavigationSession obstacle_session(context, testConfig());
  ASSERT_DOUBLE_EQ(obstacle_session.tick(inputAt(0.0, 10.0)).command.vx, 0.20);
  const auto obstacle_blocked = advanceQRecovery(obstacle_session, context, false);
  expectZeroActive(obstacle_blocked);
  EXPECT_EQ(
    obstacle_blocked.phase,
    unitree_nav_safety::StopObservationPhase::kRecoveryCheck);
  EXPECT_FALSE(obstacle_blocked.commit_quality_recovery);

  auto off_route_context = context;
  off_route_context.segment_start = {0.0, 0.0, 0.0};
  off_route_context.segment_target = {2.0, 0.0, 0.0};
  NavigationSession geometry_session(off_route_context, testConfig());
  auto off_route = inputAt(0.0, 10.0, {0.0, 0.50, 0.0}, {0.0, 0.50, 0.0});
  ASSERT_DOUBLE_EQ(geometry_session.tick(off_route).command.vx, 0.20);
  auto q_stop = inputAt(0.10, 10.10, {0.0, 0.50, 0.0}, {0.0, 0.50, 0.0});
  q_stop.quality = suspectQuality();
  expectZeroActive(geometry_session.tick(q_stop));
  for (const auto & sample : {std::pair<double, double>{0.20, 10.20}, {0.31, 10.31}}) {
    auto recovering = inputAt(
      sample.first, sample.second,
      {0.0, 0.50, 0.0}, {0.0, 0.50, 0.0});
    recovering.quality = recoveryQuality();
    const auto output = geometry_session.tick(recovering);
    expectZeroActive(output);
    EXPECT_FALSE(output.commit_quality_recovery);
  }
}

TEST(NavigationSession, StableNewMapOffsetCannotBecomeRecoveryBaseline)
{
  NavigationSession session(testContext(), testConfig());
  ASSERT_DOUBLE_EQ(session.tick(inputAt(0.0, 10.0)).command.vx, 0.20);
  expectZeroActive(session.tick(inputAt(0.10, 10.10, {0.40, 0.0, 0.0}, {})));

  NavigationSessionTickOutput output;
  for (const double steady : {0.40, 0.80, 1.20, 1.60, 2.00, 2.10}) {
    output = session.tick(inputAt(steady, 10.0 + steady, {0.40, 0.0, 0.0}, {}));
  }

  EXPECT_EQ(output.directive, SessionActionDirective::kAborted);
  EXPECT_EQ(output.reason, NavigationSessionReason::kStoppedTfFault);
  EXPECT_EQ(
    output.stopped_tf.reason,
    unitree_nav_safety::StoppedTfReason::kObservationTimeout);
}

TEST(NavigationSession, COnlyCanRecoverOnTheSameSegment)
{
  NavigationSession session(testContext(), testConfig());
  ASSERT_DOUBLE_EQ(session.tick(inputAt(0.0, 10.0)).command.vx, 0.20);
  expectZeroActive(session.tick(inputAt(0.10, 10.10, {0.40, 0.0, 0.0}, {})));

  NavigationSessionTickOutput transition;
  for (const double steady : {0.20, 0.40, 0.50, 0.61}) {
    transition = session.tick(inputAt(steady, 10.0 + steady));
    if (transition.reset_motion_state) {
      break;
    }
  }
  expectZeroActive(transition);
  EXPECT_TRUE(transition.reset_motion_state);
  EXPECT_FALSE(transition.commit_quality_recovery);

  EXPECT_DOUBLE_EQ(session.tick(inputAt(0.70, 10.70)).command.vx, 0.20);
}

TEST(NavigationSession, DegenerateSegmentUsesTargetYawOnlyForInnovationAxis)
{
  auto context = testContext();
  context.segment_start = {1.0, 1.0, 1.5707963267948966};
  context.segment_target = context.segment_start;
  context.target_tolerance_m = 0.20;
  NavigationSession session(context, testConfig());
  auto baseline = inputAt(0.0, 10.0, {1.0, 1.0, 0.0}, {1.0, 1.0, 0.0});
  baseline.active_segment_index = context.segment_index;
  ASSERT_DOUBLE_EQ(session.tick(baseline).command.vx, 0.20);

  auto stop = inputAt(0.10, 10.10, {1.0, 1.0, 0.0}, {1.0, 1.0, 0.0});
  stop.active_segment_index = context.segment_index;
  stop.quality = suspectQuality(2U);
  expectZeroActive(session.tick(stop));
  auto first = inputAt(0.20, 10.20, {1.0, 1.0, 0.0}, {1.0, 1.0, 0.0});
  first.active_segment_index = context.segment_index;
  first.quality = recoveryQuality(4U);
  expectZeroActive(session.tick(first));
  auto ready = inputAt(0.31, 10.31, {1.0, 1.0, 0.0}, {1.0, 1.0, 0.0});
  ready.active_segment_index = context.segment_index;
  ready.quality = recoveryQuality(4U);
  const auto recovery = session.tick(ready);
  expectZeroActive(recovery);
  EXPECT_TRUE(recovery.commit_quality_recovery);
}

TEST(NavigationSession, SegmentChangeDuringObservationAborts)
{
  NavigationSession session(testContext(), testConfig());
  ASSERT_DOUBLE_EQ(session.tick(inputAt(0.0, 10.0)).command.vx, 0.20);
  auto stop = inputAt(0.10, 10.10);
  stop.quality = suspectQuality();
  expectZeroActive(session.tick(stop));

  auto changed = inputAt(0.20, 10.20);
  changed.active_segment_index = 4U;
  changed.quality = recoveryQuality();
  const auto output = session.tick(changed);
  EXPECT_EQ(output.directive, SessionActionDirective::kAborted);
  EXPECT_EQ(output.reason, NavigationSessionReason::kSegmentChanged);
}

}  // namespace
}  // namespace unitree_topo_nav
