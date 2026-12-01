#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "unitree_nav_safety/stopped_tf_drift_guard.hpp"

namespace
{

using unitree_nav_safety::PlanarPose;
using unitree_nav_safety::StopObservationBaseline;
using unitree_nav_safety::StoppedTfDecision;
using unitree_nav_safety::StoppedTfDriftConfig;
using unitree_nav_safety::StoppedTfDriftGuard;
using unitree_nav_safety::StoppedTfReason;
using unitree_nav_safety::StoppedTfState;

StoppedTfDriftConfig testConfig()
{
  StoppedTfDriftConfig config;
  config.observe_window_sec = 0.50;
  config.observe_timeout_sec = 2.00;
  config.sample_stale_timeout_sec = 0.75;
  config.healthy_hold_sec = 0.40;
  config.minimum_fresh_samples = 3;
  config.max_stopped_window_odom_translation_m = 0.15;
  config.max_stopped_window_odom_yaw_rad = 0.20;
  config.max_stopped_window_map_translation_m = 0.15;
  config.max_stopped_window_map_yaw_rad = 0.20;
  config.hard_odom_single_translation_m = 2.0;
  config.hard_odom_single_yaw_rad = 2.0;
  config.hard_map_single_translation_m = 2.0;
  config.hard_map_single_yaw_rad = 2.0;
  config.hard_odom_window_translation_m = 2.0;
  config.hard_odom_window_yaw_rad = 2.0;
  config.hard_map_window_translation_m = 2.0;
  config.hard_map_window_yaw_rad = 2.0;
  config.max_stopped_net_translation_m = 0.50;
  config.max_stopped_net_yaw_rad = 0.50;
  config.max_stopped_cumulative_path_m = 0.80;
  config.max_stopped_cumulative_yaw_rad = 1.00;
  config.max_recovery_along_innovation_m = 0.10;
  config.max_recovery_cross_innovation_m = 0.10;
  config.max_recovery_yaw_innovation_rad = 0.10;
  config.hard_along_innovation_m = 0.80;
  config.hard_cross_innovation_m = 0.80;
  config.hard_yaw_innovation_rad = 0.80;
  return config;
}

StopObservationBaseline identityBaseline()
{
  StopObservationBaseline baseline;
  baseline.segment_target.x = 2.0;
  return baseline;
}

void observeConsistent(
  StoppedTfDriftGuard & guard,
  double x,
  double y,
  double yaw,
  double stamp_sec)
{
  const PlanarPose pose{x, y, yaw};
  guard.observeSample(pose, pose, stamp_sec, stamp_sec);
}

void expectFault(const StoppedTfDecision & decision, StoppedTfReason reason)
{
  EXPECT_EQ(decision.state, StoppedTfState::kFaultLocked);
  EXPECT_EQ(decision.reason, reason);
}

}  // namespace

TEST(StoppedTfDriftGuard, StartsInactiveAndResetReturnsInactive)
{
  StoppedTfDriftGuard guard(testConfig());
  EXPECT_EQ(guard.evaluate(0.0).state, StoppedTfState::kInactive);

  guard.begin(identityBaseline(), 0.0);
  guard.reset();

  EXPECT_EQ(guard.evaluate(1.0).state, StoppedTfState::kInactive);
}

TEST(StoppedTfDriftGuard, DuplicateStampIsIgnoredCompletely)
{
  StoppedTfDriftGuard guard(testConfig());
  guard.begin(identityBaseline(), 0.0);
  guard.observeSample(
    PlanarPose{0.10, 0.0, 0.0}, PlanarPose{0.10, 0.0, 0.0}, 0.10, 0.10);
  guard.observeSample(
    PlanarPose{10.0, 0.0, 0.0}, PlanarPose{10.0, 0.0, 0.0}, 0.10, 0.20);

  const auto decision = guard.evaluate(0.20);

  EXPECT_EQ(decision.state, StoppedTfState::kObserving);
  EXPECT_EQ(decision.metrics.fresh_sample_count, 1U);
  EXPECT_NEAR(decision.metrics.odom_cumulative_path_m, 0.10, 1e-12);
  EXPECT_NEAR(decision.metrics.odom_net_translation_m, 0.10, 1e-12);
}

TEST(StoppedTfDriftGuard, DuplicateSourceStampCannotRefreshFreshness)
{
  StoppedTfDriftGuard guard(testConfig());
  guard.begin(identityBaseline(), 0.0);
  guard.observeSample(PlanarPose{}, PlanarPose{}, 0.10, 0.10);
  guard.observeSample(PlanarPose{}, PlanarPose{}, 0.10, 0.70);

  expectFault(guard.evaluate(0.86), StoppedTfReason::kSampleStale);
}

TEST(StoppedTfDriftGuard, NonMonotonicStampFailsClosed)
{
  StoppedTfDriftGuard guard(testConfig());
  guard.begin(identityBaseline(), 0.0);
  observeConsistent(guard, 0.0, 0.0, 0.0, 0.20);
  observeConsistent(guard, 0.0, 0.0, 0.0, 0.10);

  expectFault(guard.evaluate(0.20), StoppedTfReason::kNonMonotonicStamp);
}

TEST(StoppedTfDriftGuard, TransientMapJumpCanReturnToBaselineInnovation)
{
  StoppedTfDriftGuard guard(testConfig());
  guard.begin(identityBaseline(), 0.0);
  guard.observeSample(
    PlanarPose{}, PlanarPose{0.30, 0.0, 0.0}, 0.10, 0.10);
  observeConsistent(guard, 0.0, 0.0, 0.0, 0.20);
  observeConsistent(guard, 0.0, 0.0, 0.0, 0.40);
  observeConsistent(guard, 0.0, 0.0, 0.0, 0.61);
  observeConsistent(guard, 0.0, 0.0, 0.0, 0.80);
  observeConsistent(guard, 0.0, 0.0, 0.0, 1.01);
  observeConsistent(guard, 0.0, 0.0, 0.0, 1.21);

  const auto decision = guard.evaluate(1.21);

  EXPECT_EQ(decision.state, StoppedTfState::kRecoveryReady);
  EXPECT_EQ(decision.reason, StoppedTfReason::kRecoveryCriteriaMet);
  EXPECT_NEAR(decision.metrics.innovation_along_m, 0.0, 1e-12);
}

TEST(StoppedTfDriftGuard, StableNewOffsetStaysStoppedUntilTimeout)
{
  StoppedTfDriftGuard guard(testConfig());
  guard.begin(identityBaseline(), 0.0);
  for (double stamp : {0.20, 0.60, 1.00, 1.40, 1.80}) {
    guard.observeSample(
      PlanarPose{}, PlanarPose{0.30, 0.0, 0.0}, stamp, stamp);
  }

  EXPECT_EQ(guard.evaluate(1.90).state, StoppedTfState::kObserving);
  expectFault(guard.evaluate(2.00), StoppedTfReason::kObservationTimeout);
}

TEST(StoppedTfDriftGuard, OdomOnlyModeIgnoresMapBodyMotion)
{
  auto config = testConfig();
  config.use_map_body_evidence = false;
  config.hard_map_single_translation_m = 0.05;
  config.hard_map_single_yaw_rad = 0.05;
  config.hard_map_window_translation_m = 0.05;
  config.hard_map_window_yaw_rad = 0.05;
  config.max_stopped_window_map_translation_m = 0.01;
  config.max_stopped_window_map_yaw_rad = 0.01;
  config.hard_along_innovation_m = 0.05;
  config.hard_cross_innovation_m = 0.05;
  config.hard_yaw_innovation_rad = 0.05;
  config.max_recovery_along_innovation_m = 0.01;
  config.max_recovery_cross_innovation_m = 0.01;
  config.max_recovery_yaw_innovation_rad = 0.01;
  StoppedTfDriftGuard guard(config);
  guard.begin(identityBaseline(), 0.0);
  guard.observeSample(
    PlanarPose{}, PlanarPose{0.60, 0.0, 0.0}, 0.10, 0.10);

  const auto decision = guard.evaluate(0.10);

  EXPECT_EQ(decision.state, StoppedTfState::kObserving);
  EXPECT_NEAR(decision.metrics.innovation_along_m, 0.60, 1e-12);
}

TEST(StoppedTfDriftGuard, OdomOnlyModeStillLocksOnOdomNetMotion)
{
  auto config = testConfig();
  config.use_map_body_evidence = false;
  config.max_stopped_net_translation_m = 0.10;
  StoppedTfDriftGuard guard(config);
  guard.begin(identityBaseline(), 0.0);
  guard.observeSample(
    PlanarPose{0.20, 0.0, 0.0}, PlanarPose{0.20, 0.0, 0.0}, 0.10, 0.10);

  const auto decision = guard.evaluate(0.10);

  expectFault(decision, StoppedTfReason::kStoppedNetTranslationExceeded);
}

TEST(StoppedTfDriftGuard, CumulativePathLocksEvenWhenEachWindowIsSmall)
{
  auto config = testConfig();
  config.max_stopped_net_translation_m = 1.0;
  config.max_stopped_cumulative_path_m = 0.20;
  StoppedTfDriftGuard guard(config);
  guard.begin(identityBaseline(), 0.0);
  observeConsistent(guard, 0.07, 0.0, 0.0, 0.30);
  observeConsistent(guard, 0.14, 0.0, 0.0, 0.60);
  observeConsistent(guard, 0.21, 0.0, 0.0, 0.90);

  const auto decision = guard.evaluate(0.90);

  EXPECT_LE(decision.metrics.odom_window_translation_m, 0.15);
  EXPECT_NEAR(decision.metrics.odom_cumulative_path_m, 0.21, 1e-12);
  expectFault(decision, StoppedTfReason::kStoppedCumulativePathExceeded);
}

TEST(StoppedTfDriftGuard, MoveAndReturnStillLocksOnCumulativePath)
{
  auto config = testConfig();
  config.max_stopped_net_translation_m = 1.0;
  config.max_stopped_cumulative_path_m = 0.70;
  config.max_stopped_window_odom_translation_m = 1.0;
  config.max_stopped_window_map_translation_m = 1.0;
  StoppedTfDriftGuard guard(config);
  guard.begin(identityBaseline(), 0.0);
  observeConsistent(guard, 0.20, 0.0, 0.0, 0.10);
  observeConsistent(guard, 0.00, 0.0, 0.0, 0.20);
  observeConsistent(guard, 0.20, 0.0, 0.0, 0.30);
  observeConsistent(guard, 0.00, 0.0, 0.0, 0.40);

  const auto decision = guard.evaluate(0.40);

  EXPECT_NEAR(decision.metrics.odom_net_translation_m, 0.0, 1e-12);
  EXPECT_NEAR(decision.metrics.odom_cumulative_path_m, 0.80, 1e-12);
  expectFault(decision, StoppedTfReason::kStoppedCumulativePathExceeded);
}

TEST(StoppedTfDriftGuard, NetYawAndCumulativeYawHaveIndependentLimits)
{
  auto net_config = testConfig();
  net_config.max_stopped_net_yaw_rad = 0.30;
  net_config.max_stopped_cumulative_yaw_rad = 2.0;
  StoppedTfDriftGuard net_guard(net_config);
  net_guard.begin(identityBaseline(), 0.0);
  observeConsistent(net_guard, 0.0, 0.0, 0.40, 0.10);
  expectFault(net_guard.evaluate(0.10), StoppedTfReason::kStoppedNetYawExceeded);

  auto cumulative_config = testConfig();
  cumulative_config.max_stopped_net_yaw_rad = 1.0;
  cumulative_config.max_stopped_cumulative_yaw_rad = 0.60;
  cumulative_config.max_stopped_window_odom_yaw_rad = 1.0;
  cumulative_config.max_stopped_window_map_yaw_rad = 1.0;
  StoppedTfDriftGuard cumulative_guard(cumulative_config);
  cumulative_guard.begin(identityBaseline(), 0.0);
  observeConsistent(cumulative_guard, 0.0, 0.0, 0.20, 0.10);
  observeConsistent(cumulative_guard, 0.0, 0.0, -0.20, 0.20);
  observeConsistent(cumulative_guard, 0.0, 0.0, 0.20, 0.30);

  const auto cumulative_decision = cumulative_guard.evaluate(0.30);
  EXPECT_NEAR(cumulative_decision.metrics.odom_net_yaw_rad, 0.20, 1e-12);
  EXPECT_GT(cumulative_decision.metrics.odom_cumulative_yaw_rad, 0.60);
  expectFault(cumulative_decision, StoppedTfReason::kStoppedCumulativeYawExceeded);
}

TEST(StoppedTfDriftGuard, ProjectsInnovationAlongAndAcrossOriginalSegment)
{
  constexpr double kInvSqrt2 = 0.70710678118654752440;
  auto baseline = identityBaseline();
  baseline.segment_target = {1.0, 1.0, 0.0};
  StoppedTfDriftGuard guard(testConfig());
  guard.begin(baseline, 0.0);
  const double residual_x = 0.30 * kInvSqrt2 - 0.40 * kInvSqrt2;
  const double residual_y = 0.30 * kInvSqrt2 + 0.40 * kInvSqrt2;
  guard.observeSample(
    PlanarPose{}, PlanarPose{residual_x, residual_y, 0.0}, 0.10, 0.10);

  const auto decision = guard.evaluate(0.10);

  EXPECT_NEAR(decision.metrics.innovation_along_m, 0.30, 1e-12);
  EXPECT_NEAR(decision.metrics.innovation_cross_m, 0.40, 1e-12);
}

TEST(StoppedTfDriftGuard, HardInnovationLocksImmediately)
{
  auto config = testConfig();
  config.hard_along_innovation_m = 0.50;
  StoppedTfDriftGuard guard(config);
  guard.begin(identityBaseline(), 0.0);
  guard.observeSample(
    PlanarPose{}, PlanarPose{0.60, 0.0, 0.0}, 0.10, 0.10);

  expectFault(guard.evaluate(0.10), StoppedTfReason::kHardInnovationAlongExceeded);
}

TEST(StoppedTfDriftGuard, MissingFreshSamplesIsHardFailure)
{
  StoppedTfDriftGuard guard(testConfig());
  guard.begin(identityBaseline(), 0.0);

  EXPECT_EQ(guard.evaluate(0.70).state, StoppedTfState::kObserving);
  expectFault(guard.evaluate(0.76), StoppedTfReason::kSampleStale);

  guard.observeSample(PlanarPose{}, PlanarPose{}, 0.80, 0.80);
  expectFault(guard.evaluate(0.80), StoppedTfReason::kSampleStale);
}

TEST(StoppedTfDriftGuard, NonFiniteInputFailsClosed)
{
  StoppedTfDriftGuard guard(testConfig());
  guard.begin(identityBaseline(), 0.0);
  guard.observeSample(
    PlanarPose{std::numeric_limits<double>::infinity(), 0.0, 0.0},
    PlanarPose{},
    0.10,
    0.10);

  expectFault(guard.evaluate(0.10), StoppedTfReason::kInvalidSample);
}

TEST(StoppedTfDriftGuard, InvalidBaselineAndConfigFailClosed)
{
  auto invalid_baseline = identityBaseline();
  invalid_baseline.segment_target = invalid_baseline.segment_start;
  StoppedTfDriftGuard baseline_guard(testConfig());
  baseline_guard.begin(invalid_baseline, 0.0);
  expectFault(baseline_guard.evaluate(0.0), StoppedTfReason::kInvalidBaseline);

  auto inconsistent_baseline = identityBaseline();
  inconsistent_baseline.map_odom.x = 1.0;
  StoppedTfDriftGuard consistency_guard(testConfig());
  consistency_guard.begin(inconsistent_baseline, 0.0);
  expectFault(consistency_guard.evaluate(0.0), StoppedTfReason::kInvalidBaseline);

  auto invalid_config = testConfig();
  invalid_config.observe_timeout_sec =
    std::numeric_limits<double>::quiet_NaN();
  StoppedTfDriftGuard config_guard(invalid_config);
  config_guard.begin(identityBaseline(), 0.0);
  expectFault(config_guard.evaluate(0.0), StoppedTfReason::kInvalidConfig);
}

TEST(StoppedTfDriftGuard, BeginCannotClearLatchedFaultWithoutReset)
{
  auto config = testConfig();
  config.hard_along_innovation_m = 0.50;
  StoppedTfDriftGuard guard(config);
  guard.begin(identityBaseline(), 0.0);
  guard.observeSample(
    PlanarPose{}, PlanarPose{0.60, 0.0, 0.0}, 0.10, 0.10);
  expectFault(guard.evaluate(0.10), StoppedTfReason::kHardInnovationAlongExceeded);

  guard.begin(identityBaseline(), 1.0);
  expectFault(guard.evaluate(1.0), StoppedTfReason::kHardInnovationAlongExceeded);

  guard.reset();
  guard.begin(identityBaseline(), 2.0);
  EXPECT_EQ(guard.evaluate(2.0).state, StoppedTfState::kObserving);
}

TEST(StoppedTfDriftGuard, ReachingHardThresholdLocksButMaximumMotionAllowsEquality)
{
  auto single_config = testConfig();
  single_config.hard_odom_single_translation_m = 0.25;
  StoppedTfDriftGuard single_guard(single_config);
  single_guard.begin(identityBaseline(), 0.0);
  single_guard.observeSample(
    PlanarPose{0.25, 0.0, 0.0}, PlanarPose{0.25, 0.0, 0.0}, 0.10, 0.10);
  expectFault(
    single_guard.evaluate(0.10),
    StoppedTfReason::kOdomSingleTranslationHard);

  auto window_config = testConfig();
  window_config.hard_odom_window_translation_m = 0.25;
  StoppedTfDriftGuard window_guard(window_config);
  window_guard.begin(identityBaseline(), 0.0);
  window_guard.observeSample(
    PlanarPose{0.125, 0.0, 0.0}, PlanarPose{0.125, 0.0, 0.0}, 0.10, 0.10);
  window_guard.observeSample(
    PlanarPose{0.25, 0.0, 0.0}, PlanarPose{0.25, 0.0, 0.0}, 0.20, 0.20);
  expectFault(
    window_guard.evaluate(0.20),
    StoppedTfReason::kOdomWindowTranslationHard);

  auto innovation_config = testConfig();
  innovation_config.hard_cross_innovation_m = 0.50;
  StoppedTfDriftGuard innovation_guard(innovation_config);
  innovation_guard.begin(identityBaseline(), 0.0);
  innovation_guard.observeSample(
    PlanarPose{}, PlanarPose{0.0, 0.50, 0.0}, 0.10, 0.10);
  expectFault(
    innovation_guard.evaluate(0.10),
    StoppedTfReason::kHardInnovationCrossExceeded);

  auto maximum_config = testConfig();
  maximum_config.max_stopped_net_translation_m = 0.25;
  maximum_config.max_stopped_cumulative_path_m = 0.25;
  StoppedTfDriftGuard maximum_guard(maximum_config);
  maximum_guard.begin(identityBaseline(), 0.0);
  maximum_guard.observeSample(
    PlanarPose{0.25, 0.0, 0.0}, PlanarPose{0.25, 0.0, 0.0}, 0.10, 0.10);
  EXPECT_EQ(maximum_guard.evaluate(0.10).state, StoppedTfState::kObserving);
}

TEST(StoppedTfDriftGuard, LateUniqueSampleCannotHideStaleGapOrTimeout)
{
  auto stale_config = testConfig();
  stale_config.sample_stale_timeout_sec = 0.50;
  StoppedTfDriftGuard stale_guard(stale_config);
  stale_guard.begin(identityBaseline(), 0.0);
  stale_guard.observeSample(PlanarPose{}, PlanarPose{}, 0.60, 0.60);
  const auto stale_decision = stale_guard.evaluate(0.60);
  expectFault(stale_decision, StoppedTfReason::kSampleStale);
  EXPECT_EQ(stale_decision.metrics.fresh_sample_count, 0U);

  auto timeout_config = testConfig();
  timeout_config.sample_stale_timeout_sec = 3.00;
  StoppedTfDriftGuard timeout_guard(timeout_config);
  timeout_guard.begin(identityBaseline(), 0.0);
  timeout_guard.observeSample(PlanarPose{}, PlanarPose{}, 2.00, 2.00);
  const auto timeout_decision = timeout_guard.evaluate(2.00);
  expectFault(timeout_decision, StoppedTfReason::kObservationTimeout);
  EXPECT_EQ(timeout_decision.metrics.fresh_sample_count, 0U);
}

TEST(StoppedTfDriftGuard, SparseSamplesKeepTheLastPreWindowAnchor)
{
  auto config = testConfig();
  config.sample_stale_timeout_sec = 1.50;
  config.hard_odom_window_translation_m = 0.30;
  StoppedTfDriftGuard guard(config);
  guard.begin(identityBaseline(), 0.0);
  guard.observeSample(
    PlanarPose{0.40, 0.0, 0.0}, PlanarPose{0.40, 0.0, 0.0}, 1.00, 1.00);

  const auto decision = guard.evaluate(1.00);

  EXPECT_NEAR(decision.metrics.odom_window_translation_m, 0.40, 1e-12);
  expectFault(decision, StoppedTfReason::kOdomWindowTranslationHard);
}

TEST(StoppedTfDriftGuard, RecoveryAndHardThresholdsMustNotOverlap)
{
  auto innovation_config = testConfig();
  innovation_config.max_recovery_along_innovation_m =
    innovation_config.hard_along_innovation_m;
  StoppedTfDriftGuard innovation_guard(innovation_config);
  innovation_guard.begin(identityBaseline(), 0.0);
  expectFault(innovation_guard.evaluate(0.0), StoppedTfReason::kInvalidConfig);

  auto window_config = testConfig();
  window_config.max_stopped_window_map_yaw_rad =
    window_config.hard_map_window_yaw_rad;
  StoppedTfDriftGuard window_guard(window_config);
  window_guard.begin(identityBaseline(), 0.0);
  expectFault(window_guard.evaluate(0.0), StoppedTfReason::kInvalidConfig);

  auto timeout_config = testConfig();
  timeout_config.observe_timeout_sec = timeout_config.healthy_hold_sec;
  StoppedTfDriftGuard timeout_guard(timeout_config);
  timeout_guard.begin(identityBaseline(), 0.0);
  expectFault(timeout_guard.evaluate(0.0), StoppedTfReason::kInvalidConfig);
}

TEST(StoppedTfDriftGuard, ObservationTimeoutWinsOverRecoveryAtExactDeadline)
{
  auto config = testConfig();
  config.sample_stale_timeout_sec = 1.0;
  StoppedTfDriftGuard guard(config);
  guard.begin(identityBaseline(), 0.0);
  observeConsistent(guard, 0.0, 0.0, 0.0, 0.20);
  observeConsistent(guard, 0.0, 0.0, 0.0, 0.60);
  observeConsistent(guard, 0.0, 0.0, 0.0, 1.00);
  observeConsistent(guard, 0.0, 0.0, 0.0, 1.80);
  ASSERT_EQ(guard.evaluate(1.80).state, StoppedTfState::kRecoveryReady);

  expectFault(guard.evaluate(2.00), StoppedTfReason::kObservationTimeout);
}

TEST(StoppedTfDriftGuard, ObservationTimeoutStartsAtProtectiveStopNotBaselineSample)
{
  auto config = testConfig();
  config.sample_stale_timeout_sec = 5.0;
  StoppedTfDriftGuard guard(config);
  const auto baseline = identityBaseline();

  guard.begin(baseline, 1.0, 1.5);
  observeConsistent(guard, 0.0, 0.0, 0.0, 1.5);

  EXPECT_EQ(guard.evaluate(3.49).state, StoppedTfState::kObserving);
  expectFault(guard.evaluate(3.50), StoppedTfReason::kObservationTimeout);
}
