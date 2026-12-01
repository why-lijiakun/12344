#include <gtest/gtest.h>

#include <string>

#include "unitree_topo_nav/tf_jump_guard.hpp"

namespace unitree_topo_nav
{
namespace
{

TfJumpGuard makeGuard()
{
  TfJumpGuardConfig config;
  config.odom_translation_jump_m = 0.35;
  config.odom_yaw_jump_rad = 0.60;
  config.map_translation_jump_m = 0.35;
  config.map_yaw_jump_rad = 0.60;
  config.window_sec = 0.5;
  config.odom_window_translation_m = 1.0;
  config.odom_window_yaw_rad = 1.0;
  config.map_window_translation_m = 1.0;
  config.map_window_yaw_rad = 1.0;
  config.map_odom_window_translation_mismatch = 0.5;
  config.map_odom_window_yaw_mismatch_rad = 0.5;
  config.max_sample_gap_sec = 1.0;
  config.max_odom_translation_rate_mps = 2.0;
  config.max_odom_yaw_rate_radps = 2.0;
  config.max_map_translation_rate_mps = 2.0;
  config.max_map_yaw_rate_radps = 2.0;
  return TfJumpGuard(config);
}

TfJumpGuard makeWindowGuard()
{
  TfJumpGuardConfig config;
  config.odom_translation_jump_m = 0.35;
  config.odom_yaw_jump_rad = 0.60;
  config.map_translation_jump_m = 0.35;
  config.map_yaw_jump_rad = 0.60;
  config.window_sec = 0.5;
  config.odom_window_translation_m = 0.5;
  config.odom_window_yaw_rad = 1.0;
  config.map_window_translation_m = 0.5;
  config.map_window_yaw_rad = 1.0;
  config.map_odom_window_translation_mismatch = 0.5;
  config.map_odom_window_yaw_mismatch_rad = 0.5;
  config.max_sample_gap_sec = 1.0;
  config.max_odom_translation_rate_mps = 2.0;
  config.max_odom_yaw_rate_radps = 2.0;
  config.max_map_translation_rate_mps = 2.0;
  config.max_map_yaw_rate_radps = 2.0;
  return TfJumpGuard(config);
}

TEST(TfJumpGuard, FirstCombinedSampleEstablishesBaseline)
{
  auto guard = makeGuard();

  const auto assessment = guard.observe(
    {0.0, 0.0, 0.0},
    {0.0, 0.0, 0.0},
    10.0);

  EXPECT_EQ(assessment.decision, TfSafetyDecision::kSafe);
  EXPECT_EQ(assessment.odom_window_translation_m, 0.0);
  EXPECT_EQ(assessment.map_window_translation_m, 0.0);
}

TEST(TfJumpGuard, NormalMotionInsideSingleAndWindowThresholdsIsSafe)
{
  auto guard = makeGuard();
  guard.observe({0.0, 0.0, 3.13}, {0.0, 0.0, 3.13}, 10.0);

  const auto assessment = guard.observe(
    {0.20, 0.0, -3.13},
    {0.22, 0.0, -3.12},
    10.5);

  EXPECT_EQ(assessment.decision, TfSafetyDecision::kSafe);
  EXPECT_LT(assessment.odom_window_translation_m, 1.0);
  EXPECT_LT(assessment.map_window_translation_m, 1.0);
}

TEST(TfJumpGuard, OdomSingleSampleJumpReportsOdomFault)
{
  auto guard = makeGuard();
  guard.observe({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 10.0);

  const auto assessment = guard.observe(
    {0.60, 0.0, 0.0},
    {0.03, 0.0, 0.02},
    10.05);

  EXPECT_EQ(assessment.decision, TfSafetyDecision::kOdomFault);
  EXPECT_NE(assessment.message.find("odom->body"), std::string::npos);
}

TEST(TfJumpGuard, MapSingleSampleJumpWithStableOdomReportsLocalizationJump)
{
  auto guard = makeGuard();
  guard.observe({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 10.0);

  const auto assessment = guard.observe(
    {0.03, 0.0, 0.02},
    {0.60, 0.0, 0.0},
    10.05);

  EXPECT_EQ(assessment.decision, TfSafetyDecision::kLocalizationJump);
  EXPECT_NE(assessment.message.find("map->body"), std::string::npos);
}

TEST(TfJumpGuard, OdomWindowMotionTooLargeReportsOdomFault)
{
  auto guard = makeWindowGuard();
  guard.observe({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 10.0);
  guard.observe({0.15, 0.0, 0.0}, {0.15, 0.0, 0.0}, 10.1);
  guard.observe({0.30, 0.0, 0.0}, {0.30, 0.0, 0.0}, 10.2);
  guard.observe({0.45, 0.0, 0.0}, {0.45, 0.0, 0.0}, 10.3);
  guard.observe({0.60, 0.0, 0.0}, {0.60, 0.0, 0.0}, 10.4);

  const auto assessment = guard.observe(
    {0.75, 0.0, 0.0},
    {0.75, 0.0, 0.0},
    10.5);

  EXPECT_EQ(assessment.decision, TfSafetyDecision::kOdomFault);
  EXPECT_NE(assessment.message.find("odom->body window motion"), std::string::npos);
}

TEST(TfJumpGuard, MapWindowMotionTooLargeWithStableOdomReportsLocalizationJump)
{
  auto guard = makeWindowGuard();
  guard.observe({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 10.0);
  guard.observe({0.02, 0.0, 0.0}, {0.15, 0.0, 0.0}, 10.1);
  guard.observe({0.04, 0.0, 0.0}, {0.30, 0.0, 0.0}, 10.2);
  guard.observe({0.06, 0.0, 0.0}, {0.45, 0.0, 0.0}, 10.3);
  guard.observe({0.08, 0.0, 0.0}, {0.60, 0.0, 0.0}, 10.4);

  const auto assessment = guard.observe(
    {0.10, 0.0, 0.0},
    {0.75, 0.0, 0.0},
    10.5);

  EXPECT_EQ(assessment.decision, TfSafetyDecision::kLocalizationJump);
  EXPECT_NE(assessment.message.find("map->body window motion"), std::string::npos);
}

TEST(TfJumpGuard, MapOdomWindowMismatchReportsPoseInconsistent)
{
  auto guard = makeGuard();
  guard.observe({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 10.0);
  guard.observe({0.12, 0.0, 0.0}, {0.30, 0.0, 0.0}, 10.15);
  guard.observe({0.24, 0.0, 0.0}, {0.60, 0.0, 0.0}, 10.30);

  const auto assessment = guard.observe(
    {0.36, 0.0, 0.0},
    {0.90, 0.0, 0.0},
    10.5);

  EXPECT_EQ(assessment.decision, TfSafetyDecision::kPoseInconsistent);
  EXPECT_NE(assessment.message.find("map/odom window mismatch"), std::string::npos);
}

TEST(TfJumpGuard, LongSampleGapDoesNotConvertAccumulatedMotionIntoSingleJump)
{
  auto guard = makeGuard();
  guard.observe({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 10.0);

  const auto gap = guard.observe(
    {1.0, 0.0, 1.0},
    {1.0, 0.0, 1.0},
    12.0);

  EXPECT_EQ(gap.decision, TfSafetyDecision::kSampleGap);
  EXPECT_NE(gap.message.find("sample gap"), std::string::npos);
  EXPECT_DOUBLE_EQ(gap.sample_dt_sec, 2.0);

  const auto next = guard.observe(
    {1.05, 0.0, 1.05},
    {1.05, 0.0, 1.05},
    12.1);
  EXPECT_EQ(next.decision, TfSafetyDecision::kSafe);
}

TEST(TfJumpGuard, ShortIntervalExcessivePhysicalRateStillFaults)
{
  auto guard = makeGuard();
  guard.observe({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 10.0);

  const auto assessment = guard.observe(
    {0.30, 0.0, 0.0},
    {0.01, 0.0, 0.0},
    10.1);

  EXPECT_EQ(assessment.decision, TfSafetyDecision::kOdomFault);
  EXPECT_GT(assessment.odom_translation_rate_mps, 2.0);
  EXPECT_NE(assessment.message.find("rate"), std::string::npos);
}

}  // namespace
}  // namespace unitree_topo_nav
