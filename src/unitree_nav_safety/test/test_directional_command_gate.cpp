#include <gtest/gtest.h>

#include <limits>

#include "unitree_nav_safety/directional_command_gate.hpp"
#include "unitree_nav_safety/rotation_swept_roi.hpp"

namespace unitree_nav_safety
{
namespace
{

DirectionalObstacleRoiConfig makeRoiConfig(bool verified = true)
{
  DirectionalObstacleRoiConfig config;
  config.front = {0.25, 0.50, -0.50, 0.50, -1.30, 0.30, verified};
  config.rear = {-0.50, -0.25, -0.50, 0.50, -1.30, 0.30, verified};
  config.left = {-0.50, 0.50, 0.25, 0.50, -1.30, 0.30, verified};
  config.right = {-0.50, 0.50, -0.50, -0.25, -1.30, 0.30, verified};
  return config;
}

ObstacleCloudHealth makeHealthyCloud()
{
  ObstacleCloudHealth health;
  health.received = true;
  health.frame_valid = true;
  health.parse_valid = true;
  health.time_valid = true;
  health.source_stamp_sec = 10.0;
  health.steady_stamp_sec = 20.0;
  return health;
}

DirectionalCommandGate makeGate(
  bool verified = true,
  bool require_verified = false)
{
  DirectionalCommandGateConfig config;
  config.cloud_stale_timeout_sec = 0.5;
  config.obstacle_min_points = 5U;
  config.require_verified_coverage = require_verified;
  return DirectionalCommandGate(makeRoiConfig(verified), config);
}

RotationSweptRoiConfig makeRotationConfig(bool verified = true)
{
  RotationSweptRoiConfig config;
  config.robot_body_length = 1.0;
  config.robot_body_width = 0.4;
  config.rotation_center_x = 0.0;
  config.rotation_center_y = 0.0;
  config.clearance_margin = 0.10;
  config.min_z = -1.30;
  config.max_z = 0.30;
  config.verified = verified;
  return config;
}

DirectionalCommandGate makeGateWithRotation(
  bool translation_verified = true,
  bool rotation_verified = true,
  bool require_verified = false)
{
  DirectionalCommandGateConfig config;
  config.cloud_stale_timeout_sec = 0.5;
  config.obstacle_min_points = 5U;
  config.require_verified_coverage = require_verified;
  return DirectionalCommandGate(
    makeRoiConfig(translation_verified), makeRotationConfig(rotation_verified), config);
}

TEST(DirectionalCommandGate, MissingWrongFrameAndParseFailureBlockTranslation)
{
  auto health = makeHealthyCloud();
  const VelocityCommand forward{0.2, 0.0, 0.0};
  const auto gate = makeGate();

  health.received = false;
  EXPECT_EQ(
    gate.evaluate(forward, health, 10.1, 20.1).reason,
    DirectionalGateReason::kCloudMissing);
  health.received = true;
  health.frame_valid = false;
  EXPECT_EQ(
    gate.evaluate(forward, health, 10.1, 20.1).reason,
    DirectionalGateReason::kFrameInvalid);
  health.frame_valid = true;
  health.parse_valid = false;
  const auto decision = gate.evaluate(forward, health, 10.1, 20.1);
  EXPECT_EQ(decision.reason, DirectionalGateReason::kParseInvalid);
  EXPECT_FALSE(decision.allowed);
  EXPECT_DOUBLE_EQ(decision.safe_command.vx, 0.0);
}

TEST(DirectionalCommandGate, SourceOrReceiptStalenessAndFutureStampBlockTranslation)
{
  auto health = makeHealthyCloud();
  const VelocityCommand forward{0.2, 0.0, 0.0};

  EXPECT_EQ(
    makeGate().evaluate(forward, health, 10.6, 20.1).reason,
    DirectionalGateReason::kCloudStale);
  EXPECT_EQ(
    makeGate().evaluate(forward, health, 10.1, 20.6).reason,
    DirectionalGateReason::kCloudStale);
  EXPECT_EQ(
    makeGate().evaluate(forward, health, 9.9, 20.1).reason,
    DirectionalGateReason::kCloudStale);
  EXPECT_EQ(
    makeGate().evaluate(forward, health, 10.1, 19.9).reason,
    DirectionalGateReason::kCloudStale);
}

TEST(DirectionalCommandGate, InvalidCloudTimeAndNowClockRollbackBlockTranslation)
{
  auto health = makeHealthyCloud();
  const VelocityCommand forward{0.2, 0.0, 0.0};

  health.time_valid = false;
  EXPECT_EQ(
    makeGate().evaluate(forward, health, 10.1, 20.1).reason,
    DirectionalGateReason::kCloudTimeInvalid);

  health.time_valid = true;
  auto source_clock_gate = makeGate();
  ASSERT_TRUE(source_clock_gate.evaluate(forward, health, 10.2, 20.2).allowed);
  EXPECT_EQ(
    source_clock_gate.evaluate(forward, health, 10.1, 20.3).reason,
    DirectionalGateReason::kCloudTimeInvalid);

  auto steady_clock_gate = makeGate();
  ASSERT_TRUE(steady_clock_gate.evaluate(forward, health, 10.2, 20.2).allowed);
  EXPECT_EQ(
    steady_clock_gate.evaluate(forward, health, 10.3, 20.1).reason,
    DirectionalGateReason::kCloudTimeInvalid);
}

TEST(DirectionalCommandGate, ClockRollbackKeepsRotationEvidenceFlags)
{
  auto health = makeHealthyCloud();
  auto gate = makeGateWithRotation();
  ASSERT_TRUE(gate.evaluate({0.0, 0.0, 0.3}, health, 10.2, 20.2).allowed);

  const auto decision = gate.evaluate({0.0, 0.0, 0.3}, health, 10.1, 20.3);

  EXPECT_FALSE(decision.allowed);
  EXPECT_EQ(decision.reason, DirectionalGateReason::kCloudTimeInvalid);
  EXPECT_TRUE(decision.rotation_required);
  EXPECT_FALSE(decision.rotation_unchecked);
}

TEST(DirectionalCommandGate, ClockRollbackAcrossEarlyReturnRemainsLatchedForTranslation)
{
  auto health = makeHealthyCloud();
  const VelocityCommand forward{0.2, 0.0, 0.0};

  auto missing_cycle_gate = makeGate();
  health.received = false;
  EXPECT_EQ(
    missing_cycle_gate.evaluate(forward, health, 12.0, 22.0).reason,
    DirectionalGateReason::kCloudMissing);
  health.received = true;
  health.source_stamp_sec = 11.0;
  health.steady_stamp_sec = 21.0;
  EXPECT_EQ(
    missing_cycle_gate.evaluate(forward, health, 11.1, 21.1).reason,
    DirectionalGateReason::kCloudTimeInvalid);

  auto rotation_cycle_gate = makeGate();
  const auto rotation = rotation_cycle_gate.evaluate({0.0, 0.0, 0.2}, health, 14.0, 24.0);
  ASSERT_TRUE(rotation.allowed);
  EXPECT_EQ(
    rotation_cycle_gate.evaluate(forward, health, 13.0, 23.0).reason,
    DirectionalGateReason::kCloudTimeInvalid);
}

TEST(DirectionalCommandGate, ChecksFrontRearLeftAndRightFromCommandSigns)
{
  const auto gate = makeGate();
  auto health = makeHealthyCloud();
  health.front_count = 5U;
  health.rear_count = 5U;
  health.left_count = 5U;
  health.right_count = 5U;

  EXPECT_TRUE(
    hasDirection(
      gate.evaluate({0.2, 0.0, 0.0}, health, 10.1, 20.1).obstacle_directions,
      kDirectionFront));
  EXPECT_TRUE(
    hasDirection(
      gate.evaluate({-0.2, 0.0, 0.0}, health, 10.1, 20.1).obstacle_directions,
      kDirectionRear));
  EXPECT_TRUE(
    hasDirection(
      gate.evaluate({0.0, 0.2, 0.0}, health, 10.1, 20.1).obstacle_directions,
      kDirectionLeft));
  EXPECT_TRUE(
    hasDirection(
      gate.evaluate({0.0, -0.2, 0.0}, health, 10.1, 20.1).obstacle_directions,
      kDirectionRight));
}

TEST(DirectionalCommandGate, AnyNonZeroTranslationRequiresDirectionalEvidence)
{
  const auto gate = makeGate();
  auto health = makeHealthyCloud();
  health.front_count = 5U;

  const auto decision = gate.evaluate({1e-12, 0.0, 0.0}, health, 10.1, 20.1);

  EXPECT_FALSE(decision.allowed);
  EXPECT_EQ(decision.reason, DirectionalGateReason::kObstacleDetected);
  EXPECT_EQ(decision.required_directions, kDirectionFront);
}

TEST(DirectionalCommandGate, DiagonalChecksBothDirectionsButIgnoresUnrequestedObstacle)
{
  const auto gate = makeGateWithRotation();
  auto health = makeHealthyCloud();
  health.left_count = 5U;
  health.rear_count = 100U;
  health.rotation_count = 0U;

  const auto blocked = gate.evaluate({0.2, 0.2, 0.1}, health, 10.1, 20.1);
  EXPECT_FALSE(blocked.allowed);
  EXPECT_TRUE(hasDirection(blocked.required_directions, kDirectionFront));
  EXPECT_TRUE(hasDirection(blocked.required_directions, kDirectionLeft));
  EXPECT_EQ(blocked.obstacle_directions, kDirectionLeft);
  EXPECT_FALSE(blocked.rotation_unchecked);
  EXPECT_DOUBLE_EQ(blocked.safe_command.wz, 0.0);

  health.left_count = 0U;
  const auto allowed = gate.evaluate({0.2, 0.2, 0.1}, health, 10.1, 20.1);
  EXPECT_TRUE(allowed.allowed);
  EXPECT_DOUBLE_EQ(allowed.safe_command.vx, 0.2);
  EXPECT_DOUBLE_EQ(allowed.safe_command.vy, 0.2);
  EXPECT_DOUBLE_EQ(allowed.safe_command.wz, 0.1);
}

TEST(DirectionalCommandGate, StrictCoverageBlocksWhileTestModeReportsUnverifiedDirections)
{
  const auto health = makeHealthyCloud();
  const VelocityCommand diagonal{0.2, -0.2, 0.0};

  const auto test_decision = makeGate(false, false).evaluate(diagonal, health, 10.1, 20.1);
  EXPECT_TRUE(test_decision.allowed);
  EXPECT_EQ(test_decision.unverified_directions, kDirectionFront | kDirectionRight);

  const auto strict_decision = makeGate(false, true).evaluate(diagonal, health, 10.1, 20.1);
  EXPECT_FALSE(strict_decision.allowed);
  EXPECT_EQ(strict_decision.reason, DirectionalGateReason::kCoverageUnverified);
  EXPECT_DOUBLE_EQ(strict_decision.safe_command.vx, 0.0);
  EXPECT_DOUBLE_EQ(strict_decision.safe_command.vy, 0.0);
}

TEST(DirectionalCommandGate, ZeroAndPureRotationDoNotRequireCloud)
{
  const ObstacleCloudHealth missing;
  const auto gate = makeGate(false, true);

  const auto zero = gate.evaluate({}, missing, 0.0, 0.0);
  EXPECT_TRUE(zero.allowed);
  EXPECT_FALSE(zero.rotation_unchecked);

  const auto rotation = gate.evaluate({0.0, 0.0, 0.3}, missing, 0.0, 0.0);
  EXPECT_TRUE(rotation.allowed);
  EXPECT_TRUE(rotation.rotation_unchecked);
  EXPECT_DOUBLE_EQ(rotation.safe_command.wz, 0.3);
}

TEST(DirectionalCommandGate, PureRotationRequiresFreshCloudAndSweptClearance)
{
  auto health = makeHealthyCloud();
  const auto gate = makeGateWithRotation();

  health.rotation_count = 4U;
  auto allowed = gate.evaluate({0.0, 0.0, 0.3}, health, 10.1, 20.1);
  EXPECT_TRUE(allowed.allowed);
  EXPECT_TRUE(allowed.rotation_required);
  EXPECT_FALSE(allowed.rotation_unchecked);
  EXPECT_DOUBLE_EQ(allowed.safe_command.wz, 0.3);

  health.rotation_count = 5U;
  const auto blocked = gate.evaluate({0.0, 0.0, 0.3}, health, 10.1, 20.1);
  EXPECT_FALSE(blocked.allowed);
  EXPECT_EQ(blocked.reason, DirectionalGateReason::kObstacleDetected);
  EXPECT_TRUE(blocked.rotation_obstacle);
  EXPECT_DOUBLE_EQ(blocked.safe_command.wz, 0.0);

  health.rotation_count = 0U;
  health.received = false;
  EXPECT_EQ(
    gate.evaluate({0.0, 0.0, -0.3}, health, 10.1, 20.1).reason,
    DirectionalGateReason::kCloudMissing);
}

TEST(DirectionalCommandGate, CombinedTranslationAndRotationCheckBothEvidenceSources)
{
  const auto gate = makeGateWithRotation();
  auto health = makeHealthyCloud();
  health.front_count = 0U;
  health.left_count = 0U;
  health.rotation_count = 5U;

  const auto rotation_blocked = gate.evaluate({0.2, 0.2, 0.3}, health, 10.1, 20.1);
  EXPECT_FALSE(rotation_blocked.allowed);
  EXPECT_EQ(rotation_blocked.obstacle_directions, kDirectionNone);
  EXPECT_TRUE(rotation_blocked.rotation_obstacle);

  health.rotation_count = 0U;
  health.left_count = 5U;
  const auto translation_blocked = gate.evaluate({0.2, 0.2, 0.3}, health, 10.1, 20.1);
  EXPECT_FALSE(translation_blocked.allowed);
  EXPECT_EQ(translation_blocked.obstacle_directions, kDirectionLeft);
  EXPECT_FALSE(translation_blocked.rotation_obstacle);
}

TEST(DirectionalCommandGate, StrictCoverageIncludesRotationVerification)
{
  const auto health = makeHealthyCloud();
  const auto test_decision = makeGateWithRotation(true, false, false).evaluate(
    {0.0, 0.0, 0.3}, health, 10.1, 20.1);
  EXPECT_TRUE(test_decision.allowed);
  EXPECT_TRUE(test_decision.rotation_required);
  EXPECT_TRUE(test_decision.rotation_unverified);

  const auto strict_decision = makeGateWithRotation(true, false, true).evaluate(
    {0.0, 0.0, 0.3}, health, 10.1, 20.1);
  EXPECT_FALSE(strict_decision.allowed);
  EXPECT_EQ(strict_decision.reason, DirectionalGateReason::kCoverageUnverified);
  EXPECT_TRUE(strict_decision.rotation_unverified);
}

TEST(DirectionalCommandGate, InvalidRotationFootprintFailsClosedForRotation)
{
  const auto health = makeHealthyCloud();
  auto rotation_config = makeRotationConfig();
  rotation_config.robot_body_length = 0.0;
  DirectionalCommandGateConfig gate_config;
  gate_config.obstacle_min_points = 5U;
  gate_config.cloud_stale_timeout_sec = 0.5;
  DirectionalCommandGate gate(makeRoiConfig(), rotation_config, gate_config);

  EXPECT_EQ(
    gate.evaluate({0.0, 0.0, 0.3}, health, 10.1, 20.1).reason,
    DirectionalGateReason::kInvalidConfig);
}

TEST(DirectionalCommandGate, InvalidCommandOrConfigurationFailsClosedForTranslation)
{
  const auto health = makeHealthyCloud();
  auto invalid_command = VelocityCommand{0.2, 0.0, 0.0};
  invalid_command.vx = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(
    makeGate().evaluate(invalid_command, health, 10.1, 20.1).reason,
    DirectionalGateReason::kInvalidCommand);

  DirectionalCommandGateConfig invalid_gate_config;
  invalid_gate_config.obstacle_min_points = 0U;
  DirectionalCommandGate invalid_threshold(makeRoiConfig(), invalid_gate_config);
  EXPECT_EQ(
    invalid_threshold.evaluate({0.2, 0.0, 0.0}, health, 10.1, 20.1).reason,
    DirectionalGateReason::kInvalidConfig);

  DirectionalCommandGateConfig invalid_timeout_config;
  invalid_timeout_config.cloud_stale_timeout_sec = 0.0;
  DirectionalCommandGate invalid_timeout(makeRoiConfig(), invalid_timeout_config);
  EXPECT_EQ(
    invalid_timeout.evaluate({0.2, 0.0, 0.0}, health, 10.1, 20.1).reason,
    DirectionalGateReason::kInvalidConfig);

  invalid_timeout_config.cloud_stale_timeout_sec =
    std::numeric_limits<double>::quiet_NaN();
  DirectionalCommandGate invalid_nan_timeout(makeRoiConfig(), invalid_timeout_config);
  EXPECT_EQ(
    invalid_nan_timeout.evaluate({0.2, 0.0, 0.0}, health, 10.1, 20.1).reason,
    DirectionalGateReason::kInvalidConfig);

  DirectionalCommandGateConfig invalid_external_config;
  invalid_external_config.configuration_valid = false;
  DirectionalCommandGate invalid_external(makeRoiConfig(), invalid_external_config);
  EXPECT_EQ(
    invalid_external.evaluate({0.2, 0.0, 0.0}, health, 10.1, 20.1).reason,
    DirectionalGateReason::kInvalidConfig);

  auto invalid_roi = makeRoiConfig();
  invalid_roi.front.max_x = invalid_roi.front.min_x - 0.1;
  DirectionalCommandGate invalid_roi_gate(invalid_roi, {});
  EXPECT_EQ(
    invalid_roi_gate.evaluate({0.2, 0.0, 0.0}, health, 10.1, 20.1).reason,
    DirectionalGateReason::kInvalidConfig);
}

TEST(DirectionalCommandGate, ReasonCodesAreStableForRuntimeErrors)
{
  EXPECT_STREQ(
    directionalGateReasonCode(DirectionalGateReason::kObstacleDetected),
    "OBSTACLE_DETECTED");
  EXPECT_STREQ(
    directionalGateReasonCode(DirectionalGateReason::kCloudStale),
    "CLOUD_STALE");
}

}  // namespace
}  // namespace unitree_nav_safety
