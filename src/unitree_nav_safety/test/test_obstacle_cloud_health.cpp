#include <gtest/gtest.h>

#include <limits>

#include "unitree_nav_safety/obstacle_cloud_health.hpp"

namespace unitree_nav_safety
{
namespace
{

DirectionalObstacleRoiConfig makeConfig()
{
  DirectionalObstacleRoiConfig config;
  config.front = {0.25, 0.50, -0.50, 0.50, -1.30, 0.30, false};
  config.rear = {-0.50, -0.25, -0.50, 0.50, -1.30, 0.30, false};
  config.left = {-0.50, 0.50, 0.25, 0.50, -1.30, 0.30, false};
  config.right = {-0.50, 0.50, -0.50, -0.25, -1.30, 0.30, false};
  return config;
}

TEST(ObstacleCloudHealth, CountsEveryMatchingDirectionIncludingBoundaries)
{
  const auto config = makeConfig();
  ObstacleCloudHealth health;

  countObstaclePoint(config, 0.25, 0.25, -1.30, health);
  countObstaclePoint(config, -0.25, -0.25, 0.30, health);

  EXPECT_EQ(health.front_count, 1U);
  EXPECT_EQ(health.rear_count, 1U);
  EXPECT_EQ(health.left_count, 1U);
  EXPECT_EQ(health.right_count, 1U);
}

TEST(ObstacleCloudHealth, IgnoresNonFinitePoints)
{
  const auto config = makeConfig();
  ObstacleCloudHealth health;

  countObstaclePoint(
    config, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, health);
  countObstaclePoint(
    config, 0.3, std::numeric_limits<double>::infinity(), 0.0, health);
  countObstaclePoint(
    config, 0.3, 0.0, -std::numeric_limits<double>::infinity(), health);

  EXPECT_EQ(health.front_count, 0U);
  EXPECT_EQ(health.rear_count, 0U);
  EXPECT_EQ(health.left_count, 0U);
  EXPECT_EQ(health.right_count, 0U);
}

TEST(ObstacleCloudHealth, RejectsNonFiniteOrReversedRoiBounds)
{
  auto config = makeConfig();
  EXPECT_TRUE(isValid(config));

  config.rear.min_x = config.rear.max_x + 0.01;
  EXPECT_FALSE(isValid(config));

  config = makeConfig();
  config.left.max_z = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(isValid(config));
}

TEST(ObstacleCloudHealth, SaturatesCountsInsteadOfWrapping)
{
  const auto config = makeConfig();
  ObstacleCloudHealth health;
  health.front_count = std::numeric_limits<std::uint32_t>::max();

  countObstaclePoint(config, 0.3, 0.0, 0.0, health);

  EXPECT_EQ(health.front_count, std::numeric_limits<std::uint32_t>::max());
}

TEST(ObstacleCloudHealth, DirectionMasksAreStableAndComposable)
{
  const DirectionMask diagonal = kDirectionFront | kDirectionLeft;

  EXPECT_TRUE(hasDirection(diagonal, kDirectionFront));
  EXPECT_TRUE(hasDirection(diagonal, kDirectionLeft));
  EXPECT_FALSE(hasDirection(diagonal, kDirectionRear));
  EXPECT_EQ(kDirectionAll, 0x0FU);
}

}  // namespace
}  // namespace unitree_nav_safety
