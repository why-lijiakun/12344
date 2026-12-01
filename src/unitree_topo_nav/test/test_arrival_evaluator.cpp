#include <gtest/gtest.h>

#include "unitree_topo_nav/arrival_evaluator.hpp"

TEST(ArrivalEvaluator, ProjectionJoinSucceedsAtLineEntryDistanceRegardlessOfYaw)
{
  unitree_topo_nav::ArrivalConfig config;
  config.line_follow_position_tolerance = 0.10;
  config.precise_xy_tolerance = 0.01;
  config.precise_yaw_tolerance = 0.01;
  config.coarse_xy_tolerance = 0.02;
  config.coarse_yaw_tolerance = 0.02;

  const auto status = unitree_topo_nav::evaluateArrival(
    config,
    unitree_topo_nav::ArrivalMode::kProjectionJoin,
    0.08,
    3.0,
    true,
    100.0);

  EXPECT_EQ(status.decision, unitree_topo_nav::ArrivalDecision::kSucceeded);
  EXPECT_EQ(status.state, "start_edge_joined");
}

TEST(ArrivalEvaluator, ProjectionJoinKeepsFollowingLineOutsideEntryDistance)
{
  unitree_topo_nav::ArrivalConfig config;
  config.line_follow_position_tolerance = 0.10;
  config.final_adjust_timeout_sec = 1.0;

  const auto status = unitree_topo_nav::evaluateArrival(
    config,
    unitree_topo_nav::ArrivalMode::kProjectionJoin,
    0.11,
    0.0,
    true,
    100.0);

  EXPECT_EQ(status.decision, unitree_topo_nav::ArrivalDecision::kFollowLine);
  EXPECT_EQ(status.state, "joining_nearest_edge");
}

TEST(ArrivalEvaluator, IntermediateNodeSucceedsAtCoarsePoseAndYaw)
{
  unitree_topo_nav::ArrivalConfig config;
  config.coarse_xy_tolerance = 0.05;
  config.coarse_yaw_tolerance = 0.10;

  const auto status = unitree_topo_nav::evaluateArrival(
    config,
    unitree_topo_nav::ArrivalMode::kCoarse,
    0.04,
    0.08,
    false,
    0.0);

  EXPECT_EQ(status.decision, unitree_topo_nav::ArrivalDecision::kSucceeded);
}

TEST(ArrivalEvaluator, FinalNodeSucceedsImmediatelyAtPrecisePoseAndYaw)
{
  unitree_topo_nav::ArrivalConfig config;
  config.precise_xy_tolerance = 0.02;
  config.precise_yaw_tolerance = 0.05;

  const auto status = unitree_topo_nav::evaluateArrival(
    config,
    unitree_topo_nav::ArrivalMode::kPreciseWithFallback,
    0.015,
    0.04,
    true,
    3.0);

  EXPECT_EQ(status.decision, unitree_topo_nav::ArrivalDecision::kSucceeded);
}

TEST(ArrivalEvaluator, FinalNodeKeepsAdjustingWhenOutsidePreciseToleranceInStage1)
{
  unitree_topo_nav::ArrivalConfig config;
  config.precise_xy_tolerance = 0.02;
  config.precise_yaw_tolerance = 0.05;
  config.fine_adjust_timeout_sec = 10.0;
  config.final_adjust_timeout_sec = 20.0;

  const auto status = unitree_topo_nav::evaluateArrival(
    config,
    unitree_topo_nav::ArrivalMode::kPreciseWithFallback,
    0.06,   // outside precise_xy (0.02)
    0.04,   // inside  precise_yaw (0.05)
    true,   // final_adjustment_active
    5.0);   // still in stage 1 (5.0 < fine_adjust=10.0)

  EXPECT_EQ(status.decision, unitree_topo_nav::ArrivalDecision::kAdjustPosition);
}

TEST(ArrivalEvaluator, FinalNodeDoesNotUseRelaxedToleranceBeforeFineTimeout)
{
  unitree_topo_nav::ArrivalConfig config;
  config.precise_xy_tolerance = 0.05;
  config.precise_yaw_tolerance = 0.40;
  config.coarse_xy_tolerance = 0.10;
  config.coarse_yaw_tolerance = 0.60;
  config.final_relaxed_xy_tolerance = 0.20;
  config.final_relaxed_yaw_tolerance = 0.75;
  config.fine_adjust_timeout_sec = 10.0;
  config.final_adjust_timeout_sec = 20.0;

  const auto status = unitree_topo_nav::evaluateArrival(
    config,
    unitree_topo_nav::ArrivalMode::kPreciseWithFallback,
    0.18,
    0.70,
    true,
    9.0);

  EXPECT_EQ(status.decision, unitree_topo_nav::ArrivalDecision::kAdjustPosition);
}

TEST(ArrivalEvaluator, FinalNodeKeepsAdjustingOutsidePreciseButInsideCoarse)
{
  // coarse_* tolerances are NOT used as success criteria for final nodes.
  // In kPreciseWithFallback mode, only precise_* (stage 1) and
  // final_relaxed_* (stage 2 fallback) determine arrival.
  unitree_topo_nav::ArrivalConfig config;
  config.precise_xy_tolerance = 0.05;
  config.precise_yaw_tolerance = 0.40;
  config.coarse_xy_tolerance = 0.10;
  config.coarse_yaw_tolerance = 0.60;
  config.final_relaxed_xy_tolerance = 0.20;
  config.final_relaxed_yaw_tolerance = 0.75;
  config.fine_adjust_timeout_sec = 10.0;
  config.final_adjust_timeout_sec = 20.0;

  const auto status = unitree_topo_nav::evaluateArrival(
    config,
    unitree_topo_nav::ArrivalMode::kPreciseWithFallback,
    0.08,   // outside precise_xy (0.05) but inside coarse_xy (0.10)
    0.50,   // outside precise_yaw (0.40) but inside coarse_yaw (0.60)
    true,   // final_adjustment_active
    5.0);   // still in stage 1 (5.0 < fine_adjust=10.0)

  // coarse tolerances are irrelevant for final nodes — must keep adjusting
  EXPECT_EQ(status.decision, unitree_topo_nav::ArrivalDecision::kAdjustPosition);
}

TEST(ArrivalEvaluator, FinalNodeFallsBackToRelaxedSuccessAfterFineTimeout)
{
  unitree_topo_nav::ArrivalConfig config;
  config.precise_xy_tolerance = 0.05;
  config.precise_yaw_tolerance = 0.40;
  config.coarse_xy_tolerance = 0.10;
  config.coarse_yaw_tolerance = 0.60;
  config.final_relaxed_xy_tolerance = 0.20;
  config.final_relaxed_yaw_tolerance = 0.75;
  config.fine_adjust_timeout_sec = 10.0;
  config.final_adjust_timeout_sec = 20.0;

  const auto status = unitree_topo_nav::evaluateArrival(
    config,
    unitree_topo_nav::ArrivalMode::kPreciseWithFallback,
    0.18,
    0.70,
    true,
    12.0);

  EXPECT_EQ(status.decision, unitree_topo_nav::ArrivalDecision::kSucceeded);
  EXPECT_EQ(status.state, "node_reached_final_relaxed");
}

TEST(ArrivalEvaluator, FinalNodeFailsAtTotalTimeoutWhenOutsideRelaxedTolerance)
{
  // Total timeout = fine_adjust_timeout + final_adjust_timeout.
  // At total timeout with error outside final_relaxed_* → failure.
  unitree_topo_nav::ArrivalConfig config;
  config.precise_xy_tolerance = 0.05;
  config.precise_yaw_tolerance = 0.40;
  config.final_relaxed_xy_tolerance = 0.20;
  config.final_relaxed_yaw_tolerance = 0.75;
  config.fine_adjust_timeout_sec = 10.0;
  config.final_adjust_timeout_sec = 20.0;

  const auto status = unitree_topo_nav::evaluateArrival(
    config,
    unitree_topo_nav::ArrivalMode::kPreciseWithFallback,
    0.25,   // outside final_relaxed_xy (0.20)
    0.80,   // outside final_relaxed_yaw (0.75)
    true,   // final_adjustment_active
    30.0);  // total timeout reached (fine=10 + final=20)

  EXPECT_EQ(status.decision, unitree_topo_nav::ArrivalDecision::kFailed);
}

TEST(ArrivalEvaluator, FinalNodeFailsAtTotalTimeoutWithLargeResidual)
{
  // Large residual error outside relaxed tolerance at total timeout.
  unitree_topo_nav::ArrivalConfig config;
  config.precise_xy_tolerance = 0.05;
  config.precise_yaw_tolerance = 0.40;
  config.final_relaxed_xy_tolerance = 0.20;
  config.final_relaxed_yaw_tolerance = 0.75;
  config.fine_adjust_timeout_sec = 10.0;
  config.final_adjust_timeout_sec = 20.0;

  const auto status = unitree_topo_nav::evaluateArrival(
    config,
    unitree_topo_nav::ArrivalMode::kPreciseWithFallback,
    0.40,   // well outside final_relaxed_xy (0.20)
    0.08,   // inside precise_yaw, but xy alone is disqualifying
    true,   // final_adjustment_active
    30.0);  // total timeout reached

  EXPECT_EQ(status.decision, unitree_topo_nav::ArrivalDecision::kFailed);
}

TEST(ArrivalEvaluator, FinalNodeFailsOutsideRelaxedToleranceAtTimeout)
{
  unitree_topo_nav::ArrivalConfig config;
  config.precise_xy_tolerance = 0.05;
  config.precise_yaw_tolerance = 0.40;
  config.coarse_xy_tolerance = 0.10;
  config.coarse_yaw_tolerance = 0.60;
  config.final_relaxed_xy_tolerance = 0.20;
  config.final_relaxed_yaw_tolerance = 0.75;
  config.fine_adjust_timeout_sec = 10.0;
  config.final_adjust_timeout_sec = 20.0;

  const auto status = unitree_topo_nav::evaluateArrival(
    config,
    unitree_topo_nav::ArrivalMode::kPreciseWithFallback,
    0.24,   // outside final_relaxed_xy (0.20)
    0.70,   // inside  final_relaxed_yaw (0.75)
    true,   // final_adjustment_active
    30.0);  // total timeout reached (fine=10 + final=20)

  EXPECT_EQ(status.decision, unitree_topo_nav::ArrivalDecision::kFailed);
}
