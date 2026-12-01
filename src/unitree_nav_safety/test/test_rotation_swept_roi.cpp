#include <gtest/gtest.h>

#include <limits>

#include "unitree_nav_safety/rotation_swept_roi.hpp"

namespace unitree_nav_safety
{
namespace
{

RotationSweptRoiConfig makeConfig()
{
  RotationSweptRoiConfig config;
  config.robot_body_length = 1.0;
  config.robot_body_width = 0.4;
  config.rotation_center_x = 0.0;
  config.rotation_center_y = 0.0;
  config.clearance_margin = 0.10;
  config.min_z = -0.5;
  config.max_z = 0.5;
  config.verified = true;
  return config;
}

TEST(RotationSweptRoi, ValidatesFinitePositiveFootprintAndZBounds)
{
  auto config = makeConfig();
  EXPECT_TRUE(isValid(config));

  config.robot_body_length = 0.0;
  EXPECT_FALSE(isValid(config));

  config = makeConfig();
  config.robot_body_width = -0.1;
  EXPECT_FALSE(isValid(config));

  config = makeConfig();
  config.clearance_margin = -0.01;
  EXPECT_FALSE(isValid(config));

  config = makeConfig();
  config.rotation_center_x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(isValid(config));

  config = makeConfig();
  config.max_z = config.min_z - 0.01;
  EXPECT_FALSE(isValid(config));
}

TEST(RotationSweptRoi, CountsPointsInsideRectangleCornerSweepIncludingBoundary)
{
  const auto config = makeConfig();
  ObstacleCloudHealth health;
  const double corner_radius = rotationSweptOuterRadius(config);

  countRotationSweptObstaclePoint(config, corner_radius, 0.0, 0.0, health);
  countRotationSweptObstaclePoint(config, 0.0, corner_radius + 0.01, 0.0, health);

  EXPECT_EQ(health.rotation_count, 1U);
}

TEST(RotationSweptRoi, DoesNotCountAlwaysOccupiedInscribedFootprintCircle)
{
  const auto config = makeConfig();
  ObstacleCloudHealth health;

  countRotationSweptObstaclePoint(config, 0.10, 0.0, 0.0, health);
  countRotationSweptObstaclePoint(config, 0.0, 0.19, 0.0, health);
  countRotationSweptObstaclePoint(config, 0.0, 0.20, 0.0, health);

  EXPECT_EQ(health.rotation_count, 1U);
}

TEST(RotationSweptRoi, AppliesRotationCenterOffsetConservatively)
{
  auto config = makeConfig();
  config.rotation_center_x = 0.25;
  ObstacleCloudHealth health;
  const double radius = rotationSweptOuterRadius(config);

  countRotationSweptObstaclePoint(
    config, config.rotation_center_x - radius + 1e-6, config.rotation_center_y, 0.0,
    health);
  countRotationSweptObstaclePoint(
    config, config.rotation_center_x - radius - 1e-3, config.rotation_center_y, 0.0,
    health);

  EXPECT_EQ(health.rotation_count, 1U);
}

TEST(RotationSweptRoi, IgnoresNonFiniteAndOutOfHeightPoints)
{
  const auto config = makeConfig();
  ObstacleCloudHealth health;

  countRotationSweptObstaclePoint(
    config, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, health);
  countRotationSweptObstaclePoint(config, 0.1, 0.1, config.max_z + 0.01, health);
  countRotationSweptObstaclePoint(config, 0.1, 0.1, config.min_z - 0.01, health);

  EXPECT_EQ(health.rotation_count, 0U);
}

TEST(RotationSweptRoi, SaturatesRotationCountInsteadOfWrapping)
{
  const auto config = makeConfig();
  ObstacleCloudHealth health;
  health.rotation_count = std::numeric_limits<std::uint32_t>::max();

  countRotationSweptObstaclePoint(config, 0.3, 0.0, 0.0, health);

  EXPECT_EQ(health.rotation_count, std::numeric_limits<std::uint32_t>::max());
}

}  // namespace
}  // namespace unitree_nav_safety
