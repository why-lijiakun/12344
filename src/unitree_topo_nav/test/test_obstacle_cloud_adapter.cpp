#include <gtest/gtest.h>

#include <array>
#include <cstring>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "unitree_topo_nav/obstacle_cloud_adapter.hpp"

namespace unitree_topo_nav
{
namespace
{

using Point = std::array<float, 3>;

unitree_nav_safety::DirectionalObstacleRoiConfig makeRoiConfig()
{
  unitree_nav_safety::DirectionalObstacleRoiConfig config;
  config.front = {0.25, 0.50, -0.50, 0.50, -1.30, 0.30, false};
  config.rear = {-0.50, -0.25, -0.50, 0.50, -1.30, 0.30, false};
  config.left = {-0.50, 0.50, 0.25, 0.50, -1.30, 0.30, false};
  config.right = {-0.50, 0.50, -0.50, -0.25, -1.30, 0.30, false};
  return config;
}

unitree_nav_safety::RotationSweptRoiConfig makeRotationConfig()
{
  unitree_nav_safety::RotationSweptRoiConfig config;
  config.robot_body_length = 1.0;
  config.robot_body_width = 0.4;
  config.rotation_center_x = 0.0;
  config.rotation_center_y = 0.0;
  config.clearance_margin = 0.10;
  config.min_z = -1.30;
  config.max_z = 0.30;
  config.verified = true;
  return config;
}

sensor_msgs::msg::PointCloud2 makeCloud(
  const std::string & frame,
  const std::vector<Point> & points)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = frame;
  cloud.header.stamp.sec = 10;
  cloud.header.stamp.nanosec = 250000000U;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(points.size());

  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
  for (const auto & point : points) {
    *x = point[0];
    *y = point[1];
    *z = point[2];
    ++x;
    ++y;
    ++z;
  }
  return cloud;
}

sensor_msgs::msg::PointCloud2 makeCloudWithoutZ()
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "body";
  cloud.header.stamp.sec = 11;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2Fields(
    2,
    "x", 1, sensor_msgs::msg::PointField::FLOAT32,
    "y", 1, sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(1U);
  return cloud;
}

sensor_msgs::msg::PointCloud2 makeFloat64Cloud()
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "body";
  cloud.header.stamp.sec = 12;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2Fields(
    3,
    "x", 1, sensor_msgs::msg::PointField::FLOAT64,
    "y", 1, sensor_msgs::msg::PointField::FLOAT64,
    "z", 1, sensor_msgs::msg::PointField::FLOAT64);
  modifier.resize(1U);
  return cloud;
}

sensor_msgs::msg::PointCloud2 makePaddedOrganizedCloud()
{
  auto cloud = makeCloud("body", {{0.30F, 0.0F, 0.0F}});
  cloud.width = 1U;
  cloud.height = 2U;
  cloud.row_step = cloud.point_step + 4U;
  cloud.data.assign(static_cast<std::size_t>(cloud.height) * cloud.row_step, 0U);
  const float front_x = 0.30F;
  std::memcpy(cloud.data.data(), &front_x, sizeof(float));
  std::memcpy(cloud.data.data() + cloud.row_step, &front_x, sizeof(float));
  return cloud;
}

TEST(ObstacleCloudAdapter, StartsWithoutAReceivedCloud)
{
  const ObstacleCloudAdapter adapter("body", makeRoiConfig());

  const auto health = adapter.snapshot();

  EXPECT_FALSE(health.received);
  EXPECT_FALSE(health.frame_valid);
  EXPECT_FALSE(health.parse_valid);
}

TEST(ObstacleCloudAdapter, ParsesXyzAndCountsAllDirectionalRois)
{
  ObstacleCloudAdapter adapter("body", makeRoiConfig());
  const auto cloud = makeCloud(
    "body",
    {{0.30F, 0.0F, 0.0F}, {-0.30F, 0.0F, 0.0F},
      {0.0F, 0.30F, 0.0F}, {0.0F, -0.30F, 0.0F}});

  adapter.update(cloud, 20.5);
  const auto health = adapter.snapshot();

  EXPECT_TRUE(health.received);
  EXPECT_TRUE(health.frame_valid);
  EXPECT_TRUE(health.parse_valid);
  EXPECT_TRUE(health.time_valid);
  EXPECT_DOUBLE_EQ(health.source_stamp_sec, 10.25);
  EXPECT_DOUBLE_EQ(health.steady_stamp_sec, 20.5);
  EXPECT_EQ(health.front_count, 1U);
  EXPECT_EQ(health.rear_count, 1U);
  EXPECT_EQ(health.left_count, 1U);
  EXPECT_EQ(health.right_count, 1U);
}

TEST(ObstacleCloudAdapter, CountsRotationSweptRoiFromPointCloud)
{
  ObstacleCloudAdapter adapter("body", makeRoiConfig(), makeRotationConfig());
  const auto cloud = makeCloud(
    "body",
    {{0.10F, 0.0F, 0.0F}, {0.30F, 0.0F, 0.0F}, {0.70F, 0.0F, 0.0F}});

  adapter.update(cloud, 20.5);
  const auto health = adapter.snapshot();

  EXPECT_TRUE(health.parse_valid);
  EXPECT_EQ(health.rotation_count, 1U);
}

TEST(ObstacleCloudAdapter, WrongFrameOverwritesPreviousHealthySnapshot)
{
  ObstacleCloudAdapter adapter("body", makeRoiConfig());
  adapter.update(makeCloud("body", {{0.30F, 0.0F, 0.0F}}), 20.0);

  auto wrong_frame = makeCloud("lidar", {{0.30F, 0.0F, 0.0F}});
  wrong_frame.header.stamp.sec = 11;
  adapter.update(wrong_frame, 20.1);
  const auto health = adapter.snapshot();

  EXPECT_TRUE(health.received);
  EXPECT_FALSE(health.frame_valid);
  EXPECT_FALSE(health.parse_valid);
  EXPECT_EQ(health.front_count, 0U);
  EXPECT_DOUBLE_EQ(health.steady_stamp_sec, 20.1);
}

TEST(ObstacleCloudAdapter, MissingFieldOverwritesPreviousHealthySnapshot)
{
  ObstacleCloudAdapter adapter("body", makeRoiConfig());
  adapter.update(makeCloud("body", {{0.30F, 0.0F, 0.0F}}), 20.0);

  adapter.update(makeCloudWithoutZ(), 20.2);
  const auto health = adapter.snapshot();

  EXPECT_TRUE(health.received);
  EXPECT_TRUE(health.frame_valid);
  EXPECT_FALSE(health.parse_valid);
  EXPECT_EQ(health.front_count, 0U);
  EXPECT_DOUBLE_EQ(health.source_stamp_sec, 11.0);
}

TEST(ObstacleCloudAdapter, RejectsNonFloat32AndBigEndianLayouts)
{
  ObstacleCloudAdapter adapter("body", makeRoiConfig());

  adapter.update(makeFloat64Cloud(), 20.3);
  EXPECT_FALSE(adapter.snapshot().parse_valid);

  auto big_endian = makeCloud("body", {{0.30F, 0.0F, 0.0F}});
  big_endian.is_bigendian = true;
  adapter.update(big_endian, 20.4);
  EXPECT_FALSE(adapter.snapshot().parse_valid);
}

TEST(ObstacleCloudAdapter, RejectsZeroStepShortDataBadRowsAndEmptyCloud)
{
  ObstacleCloudAdapter adapter("body", makeRoiConfig());
  adapter.update(makeCloud("body", {{0.30F, 0.0F, 0.0F}}), 20.0);
  ASSERT_TRUE(adapter.snapshot().parse_valid);

  auto zero_step = makeCloud("body", {{0.30F, 0.0F, 0.0F}});
  zero_step.point_step = 0U;
  adapter.update(zero_step, 20.1);
  EXPECT_FALSE(adapter.snapshot().parse_valid);

  auto short_data = makeCloud("body", {{0.30F, 0.0F, 0.0F}});
  short_data.data.pop_back();
  adapter.update(short_data, 20.2);
  EXPECT_FALSE(adapter.snapshot().parse_valid);

  auto bad_row = makeCloud("body", {{0.30F, 0.0F, 0.0F}});
  bad_row.row_step = bad_row.point_step - 1U;
  adapter.update(bad_row, 20.3);
  EXPECT_FALSE(adapter.snapshot().parse_valid);

  auto empty = makeCloud("body", {});
  adapter.update(empty, 20.4);
  EXPECT_FALSE(adapter.snapshot().parse_valid);
}

TEST(ObstacleCloudAdapter, SupportsValidatedOrganizedRowsWithPadding)
{
  ObstacleCloudAdapter adapter("body", makeRoiConfig());

  adapter.update(makePaddedOrganizedCloud(), 20.5);
  const auto health = adapter.snapshot();

  EXPECT_TRUE(health.parse_valid);
  EXPECT_EQ(health.front_count, 2U);
}

TEST(ObstacleCloudAdapter, SourceRollbackInvalidatesWithoutReplacingNewestSnapshot)
{
  ObstacleCloudAdapter adapter("body", makeRoiConfig());
  adapter.update(makeCloud("body", {{0.30F, 0.0F, 0.0F}}), 20.0);

  auto late = makeCloud("body", {{-0.30F, 0.0F, 0.0F}});
  late.header.stamp.sec = 9;
  adapter.update(late, 20.1);
  const auto invalid = adapter.snapshot();

  EXPECT_FALSE(invalid.time_valid);
  EXPECT_DOUBLE_EQ(invalid.source_stamp_sec, 10.25);
  EXPECT_EQ(invalid.front_count, 1U);
  EXPECT_EQ(invalid.rear_count, 0U);

  auto recovered = makeCloud("body", {{-0.30F, 0.0F, 0.0F}});
  recovered.header.stamp.sec = 11;
  adapter.update(recovered, 20.2);
  EXPECT_TRUE(adapter.snapshot().time_valid);
  EXPECT_EQ(adapter.snapshot().rear_count, 1U);
}

TEST(ObstacleCloudAdapter, RejectsOutOfRangeSourceNanoseconds)
{
  ObstacleCloudAdapter adapter("body", makeRoiConfig());
  auto malformed_stamp = makeCloud("body", {{0.30F, 0.0F, 0.0F}});
  malformed_stamp.header.stamp.nanosec = 1000000000U;

  adapter.update(malformed_stamp, 20.0);
  const auto health = adapter.snapshot();

  EXPECT_TRUE(health.received);
  EXPECT_TRUE(health.frame_valid);
  EXPECT_TRUE(health.parse_valid);
  EXPECT_FALSE(health.time_valid);
}

TEST(ObstacleCloudAdapter, DuplicateSourceStampDoesNotRefreshSteadyFreshness)
{
  ObstacleCloudAdapter adapter("body", makeRoiConfig());
  const auto cloud = makeCloud("body", {{0.30F, 0.0F, 0.0F}});
  adapter.update(cloud, 20.0);

  adapter.update(cloud, 20.4);
  const auto duplicate = adapter.snapshot();

  EXPECT_TRUE(duplicate.time_valid);
  EXPECT_DOUBLE_EQ(duplicate.steady_stamp_sec, 20.0);
}

TEST(ObstacleCloudAdapter, DuplicateSourceStampCannotReduceObstacleEvidence)
{
  ObstacleCloudAdapter adapter("body", makeRoiConfig());
  const auto front = makeCloud("body", {{0.30F, 0.0F, 0.0F}});
  adapter.update(front, 20.0);

  const auto conflicting_duplicate = makeCloud("body", {{-0.30F, 0.0F, 0.0F}});
  adapter.update(conflicting_duplicate, 19.9);
  const auto duplicate = adapter.snapshot();

  EXPECT_TRUE(duplicate.time_valid);
  EXPECT_DOUBLE_EQ(duplicate.steady_stamp_sec, 20.0);
  EXPECT_EQ(duplicate.front_count, 1U);
  EXPECT_EQ(duplicate.rear_count, 1U);
}

TEST(ObstacleCloudAdapter, ClassifiesGateOutcomeWithoutTreatingInvalidCloudAsAnObstacle)
{
  unitree_nav_safety::DirectionalGateDecision decision;
  decision.allowed = true;
  decision.reason = unitree_nav_safety::DirectionalGateReason::kAllowed;
  EXPECT_EQ(classifyObstacleGateDecision(decision), ObstacleGateAction::kPublishCommand);

  decision.allowed = false;
  decision.reason = unitree_nav_safety::DirectionalGateReason::kObstacleDetected;
  EXPECT_EQ(classifyObstacleGateDecision(decision), ObstacleGateAction::kWaitForObstacle);

  decision.reason = unitree_nav_safety::DirectionalGateReason::kFrameInvalid;
  EXPECT_EQ(classifyObstacleGateDecision(decision), ObstacleGateAction::kFailSensor);

  decision.reason = unitree_nav_safety::DirectionalGateReason::kInvalidCommand;
  EXPECT_EQ(classifyObstacleGateDecision(decision), ObstacleGateAction::kFailCommand);
}

TEST(ObstacleCloudAdapter, RuntimeUsesFinalCandidateAndSeparatesWaitSensorAndCommandFailures)
{
  unitree_nav_safety::DirectionalCommandGateConfig gate_config;
  gate_config.obstacle_min_points = 1U;
  gate_config.cloud_stale_timeout_sec = 0.5;
  ObstacleSafetyRuntime runtime(makeRoiConfig(), gate_config);

  unitree_nav_safety::ObstacleCloudHealth health;
  health.received = true;
  health.frame_valid = true;
  health.parse_valid = true;
  health.time_valid = true;
  health.source_stamp_sec = 10.0;
  health.steady_stamp_sec = 20.0;
  health.left_count = 1U;

  const unitree_nav_safety::VelocityCommand boosted_diagonal{0.4, 0.2, 0.1};
  const auto obstacle = runtime.evaluate(boosted_diagonal, health, 10.1, 20.1);
  EXPECT_EQ(obstacle.action, ObstacleGateAction::kWaitForObstacle);
  EXPECT_DOUBLE_EQ(obstacle.safe_command.vx, 0.0);
  EXPECT_DOUBLE_EQ(obstacle.safe_command.vy, 0.0);
  EXPECT_DOUBLE_EQ(obstacle.safe_command.wz, 0.0);

  health.parse_valid = false;
  health.source_stamp_sec = 10.2;
  health.steady_stamp_sec = 20.2;
  const auto sensor_invalid = runtime.evaluate(boosted_diagonal, health, 10.2, 20.2);
  EXPECT_EQ(sensor_invalid.action, ObstacleGateAction::kFailSensor);
  EXPECT_EQ(sensor_invalid.failure_code, "SAFETY_OBSTACLE_SENSOR_INVALID");

  health.parse_valid = true;
  health.left_count = 0U;
  health.source_stamp_sec = 10.3;
  health.steady_stamp_sec = 20.3;
  const auto cleared = runtime.evaluate(boosted_diagonal, health, 10.3, 20.3);
  EXPECT_EQ(cleared.action, ObstacleGateAction::kPublishCommand);
  EXPECT_DOUBLE_EQ(cleared.safe_command.vx, boosted_diagonal.vx);
  EXPECT_DOUBLE_EQ(cleared.safe_command.vy, boosted_diagonal.vy);

  auto invalid_command = boosted_diagonal;
  invalid_command.vx = std::numeric_limits<double>::quiet_NaN();
  const auto command_invalid = runtime.evaluate(invalid_command, health, 10.4, 20.4);
  EXPECT_EQ(command_invalid.action, ObstacleGateAction::kFailCommand);
  EXPECT_EQ(command_invalid.failure_code, "SAFETY_COMMAND_INVALID");
}

TEST(ObstacleCloudAdapter, RuntimeUsesRotationSweptRoiForPureAndCombinedRotation)
{
  unitree_nav_safety::DirectionalCommandGateConfig gate_config;
  gate_config.obstacle_min_points = 1U;
  gate_config.cloud_stale_timeout_sec = 0.5;
  ObstacleSafetyRuntime runtime(makeRoiConfig(), makeRotationConfig(), gate_config);

  unitree_nav_safety::ObstacleCloudHealth health;
  health.received = true;
  health.frame_valid = true;
  health.parse_valid = true;
  health.time_valid = true;
  health.source_stamp_sec = 10.0;
  health.steady_stamp_sec = 20.0;
  health.rotation_count = 1U;

  const auto pure_rotation = runtime.evaluate({0.0, 0.0, 0.3}, health, 10.1, 20.1);
  EXPECT_EQ(pure_rotation.action, ObstacleGateAction::kWaitForObstacle);
  EXPECT_TRUE(pure_rotation.gate_decision.rotation_obstacle);
  EXPECT_FALSE(pure_rotation.gate_decision.rotation_unchecked);
  EXPECT_DOUBLE_EQ(pure_rotation.safe_command.wz, 0.0);

  health.rotation_count = 0U;
  health.front_count = 1U;
  const auto combined_translation = runtime.evaluate({0.2, 0.0, 0.3}, health, 10.2, 20.2);
  EXPECT_EQ(combined_translation.action, ObstacleGateAction::kWaitForObstacle);
  EXPECT_TRUE(
    unitree_nav_safety::hasDirection(
      combined_translation.gate_decision.obstacle_directions,
      unitree_nav_safety::kDirectionFront));
  EXPECT_FALSE(combined_translation.gate_decision.rotation_obstacle);

  health.front_count = 0U;
  const auto clear = runtime.evaluate({0.2, 0.0, 0.3}, health, 10.3, 20.3);
  EXPECT_EQ(clear.action, ObstacleGateAction::kPublishCommand);
  EXPECT_DOUBLE_EQ(clear.safe_command.wz, 0.3);
}

TEST(ObstacleCloudAdapter, ObstacleEvidenceProbePreservesPureRotation)
{
  const unitree_nav_safety::VelocityCommand zero{};
  const auto zero_probe = obstacleEvidenceProbeCommand(zero, 0.35);
  EXPECT_GT(zero_probe.vx, 0.0);
  EXPECT_DOUBLE_EQ(zero_probe.vy, 0.0);
  EXPECT_DOUBLE_EQ(zero_probe.wz, 0.0);

  const unitree_nav_safety::VelocityCommand pure_rotation{0.0, 0.0, 0.3};
  const auto rotation_probe = obstacleEvidenceProbeCommand(pure_rotation, 0.35);
  EXPECT_DOUBLE_EQ(rotation_probe.vx, 0.0);
  EXPECT_DOUBLE_EQ(rotation_probe.vy, 0.0);
  EXPECT_DOUBLE_EQ(rotation_probe.wz, 0.3);

  const unitree_nav_safety::VelocityCommand translation{0.2, -0.1, 0.3};
  const auto translation_probe = obstacleEvidenceProbeCommand(translation, 0.35);
  EXPECT_DOUBLE_EQ(translation_probe.vx, 0.2);
  EXPECT_DOUBLE_EQ(translation_probe.vy, -0.1);
  EXPECT_DOUBLE_EQ(translation_probe.wz, 0.3);
}

TEST(ObstacleCloudAdapter, RuntimeFailsClosedWhenRotationFootprintIsInvalid)
{
  unitree_nav_safety::DirectionalCommandGateConfig gate_config;
  gate_config.obstacle_min_points = 1U;
  gate_config.cloud_stale_timeout_sec = 0.5;
  auto rotation_config = makeRotationConfig();
  rotation_config.robot_body_length = 0.0;
  ObstacleSafetyRuntime runtime(makeRoiConfig(), rotation_config, gate_config);

  unitree_nav_safety::ObstacleCloudHealth health;
  health.received = true;
  health.frame_valid = true;
  health.parse_valid = true;
  health.time_valid = true;
  health.source_stamp_sec = 10.0;
  health.steady_stamp_sec = 20.0;

  const auto decision = runtime.evaluate({0.0, 0.0, 0.3}, health, 10.1, 20.1);

  EXPECT_EQ(decision.action, ObstacleGateAction::kFailSensor);
  EXPECT_EQ(decision.failure_code, "SAFETY_OBSTACLE_SENSOR_INVALID");
}

TEST(ObstacleCloudAdapter, ExpandsFrontAndRearToBodyWidthPlusMargin)
{
  const auto expanded = expandTranslationSafetyWidth(makeRoiConfig(), 0.8, 0.2);

  ASSERT_TRUE(expanded.has_value());
  EXPECT_DOUBLE_EQ(expanded->front.min_y, -0.6);
  EXPECT_DOUBLE_EQ(expanded->front.max_y, 0.6);
  EXPECT_DOUBLE_EQ(expanded->rear.min_y, -0.6);
  EXPECT_DOUBLE_EQ(expanded->rear.max_y, 0.6);
}

TEST(ObstacleCloudAdapter, RejectsInvalidBodyWidthOrMarginInsteadOfClamping)
{
  EXPECT_FALSE(expandTranslationSafetyWidth(makeRoiConfig(), -0.1, 0.2).has_value());
  EXPECT_FALSE(expandTranslationSafetyWidth(makeRoiConfig(), 0.6, -0.1).has_value());
  EXPECT_FALSE(
    expandTranslationSafetyWidth(
      makeRoiConfig(), std::numeric_limits<double>::quiet_NaN(), 0.2).has_value());
}

}  // namespace
}  // namespace unitree_topo_nav
