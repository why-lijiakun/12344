#ifndef UNITREE_NAV_SAFETY__ROTATION_SWEPT_ROI_HPP_
#define UNITREE_NAV_SAFETY__ROTATION_SWEPT_ROI_HPP_

#include "unitree_nav_safety/obstacle_cloud_health.hpp"

namespace unitree_nav_safety
{

struct RotationSweptRoiConfig
{
  double robot_body_length{0.0};
  double robot_body_width{0.0};
  double rotation_center_x{0.0};
  double rotation_center_y{0.0};
  double clearance_margin{0.0};
  double min_z{0.0};
  double max_z{0.0};
  bool verified{false};
};

bool isValid(const RotationSweptRoiConfig & config);

double rotationSweptOuterRadius(const RotationSweptRoiConfig & config);

void countRotationSweptObstaclePoint(
  const RotationSweptRoiConfig & config,
  double x,
  double y,
  double z,
  ObstacleCloudHealth & health);

}  // namespace unitree_nav_safety

#endif  // UNITREE_NAV_SAFETY__ROTATION_SWEPT_ROI_HPP_
