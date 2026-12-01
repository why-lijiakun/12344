#include "unitree_nav_safety/obstacle_cloud_health.hpp"

#include <cmath>
#include <limits>

namespace unitree_nav_safety
{

namespace
{

bool pointInside(const AxisAlignedRoi & roi, double x, double y, double z)
{
  return x >= roi.min_x && x <= roi.max_x &&
         y >= roi.min_y && y <= roi.max_y &&
         z >= roi.min_z && z <= roi.max_z;
}

void incrementSaturated(std::uint32_t & count)
{
  if (count < std::numeric_limits<std::uint32_t>::max()) {
    ++count;
  }
}

}  // namespace

bool isValid(const AxisAlignedRoi & roi)
{
  return std::isfinite(roi.min_x) && std::isfinite(roi.max_x) &&
         std::isfinite(roi.min_y) && std::isfinite(roi.max_y) &&
         std::isfinite(roi.min_z) && std::isfinite(roi.max_z) &&
         roi.min_x <= roi.max_x && roi.min_y <= roi.max_y && roi.min_z <= roi.max_z;
}

bool isValid(const DirectionalObstacleRoiConfig & config)
{
  return isValid(config.front) && isValid(config.rear) &&
         isValid(config.left) && isValid(config.right);
}

bool hasDirection(DirectionMask mask, DirectionMask direction)
{
  return (mask & direction) == direction;
}

void countObstaclePoint(
  const DirectionalObstacleRoiConfig & config,
  double x,
  double y,
  double z,
  ObstacleCloudHealth & health)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    return;
  }
  if (pointInside(config.front, x, y, z)) {
    incrementSaturated(health.front_count);
  }
  if (pointInside(config.rear, x, y, z)) {
    incrementSaturated(health.rear_count);
  }
  if (pointInside(config.left, x, y, z)) {
    incrementSaturated(health.left_count);
  }
  if (pointInside(config.right, x, y, z)) {
    incrementSaturated(health.right_count);
  }
}

}  // namespace unitree_nav_safety
