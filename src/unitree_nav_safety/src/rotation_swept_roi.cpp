#include "unitree_nav_safety/rotation_swept_roi.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace unitree_nav_safety
{

namespace
{

void incrementSaturated(std::uint32_t & count)
{
  if (count < std::numeric_limits<std::uint32_t>::max()) {
    ++count;
  }
}

double rotationSweptInnerRadius(const RotationSweptRoiConfig & config)
{
  const double half_length = config.robot_body_length * 0.5;
  const double half_width = config.robot_body_width * 0.5;
  if (config.rotation_center_x < -half_length || config.rotation_center_x > half_length ||
    config.rotation_center_y < -half_width || config.rotation_center_y > half_width)
  {
    return 0.0;
  }
  return std::min(
    {half_length - config.rotation_center_x, half_length + config.rotation_center_x,
      half_width - config.rotation_center_y, half_width + config.rotation_center_y});
}

}  // namespace

bool isValid(const RotationSweptRoiConfig & config)
{
  return std::isfinite(config.robot_body_length) &&
         std::isfinite(config.robot_body_width) &&
         std::isfinite(config.rotation_center_x) &&
         std::isfinite(config.rotation_center_y) &&
         std::isfinite(config.clearance_margin) &&
         std::isfinite(config.min_z) && std::isfinite(config.max_z) &&
         config.robot_body_length > 0.0 && config.robot_body_width > 0.0 &&
         config.clearance_margin >= 0.0 && config.min_z <= config.max_z;
}

double rotationSweptOuterRadius(const RotationSweptRoiConfig & config)
{
  if (!isValid(config)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double half_length = config.robot_body_length * 0.5;
  const double half_width = config.robot_body_width * 0.5;
  const double corners[4][2] = {
    {half_length, half_width},
    {half_length, -half_width},
    {-half_length, half_width},
    {-half_length, -half_width},
  };
  double max_radius = 0.0;
  for (const auto & corner : corners) {
    const double dx = corner[0] - config.rotation_center_x;
    const double dy = corner[1] - config.rotation_center_y;
    max_radius = std::max(max_radius, std::hypot(dx, dy));
  }
  return max_radius + config.clearance_margin;
}

void countRotationSweptObstaclePoint(
  const RotationSweptRoiConfig & config,
  double x,
  double y,
  double z,
  ObstacleCloudHealth & health)
{
  if (!isValid(config) || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    return;
  }
  if (z < config.min_z || z > config.max_z) {
    return;
  }
  const double radius = rotationSweptOuterRadius(config);
  const double inner_radius = rotationSweptInnerRadius(config);
  const double dx = x - config.rotation_center_x;
  const double dy = y - config.rotation_center_y;
  const double distance_sq = dx * dx + dy * dy;
  if (distance_sq >= inner_radius * inner_radius && distance_sq <= radius * radius) {
    incrementSaturated(health.rotation_count);
  }
}

}  // namespace unitree_nav_safety
