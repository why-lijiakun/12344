#ifndef UNITREE_NAV_SAFETY__OBSTACLE_CLOUD_HEALTH_HPP_
#define UNITREE_NAV_SAFETY__OBSTACLE_CLOUD_HEALTH_HPP_

#include <cstdint>

namespace unitree_nav_safety
{

using DirectionMask = std::uint8_t;

constexpr DirectionMask kDirectionNone = 0U;
constexpr DirectionMask kDirectionFront = 1U << 0U;
constexpr DirectionMask kDirectionRear = 1U << 1U;
constexpr DirectionMask kDirectionLeft = 1U << 2U;
constexpr DirectionMask kDirectionRight = 1U << 3U;
constexpr DirectionMask kDirectionAll =
  kDirectionFront | kDirectionRear | kDirectionLeft | kDirectionRight;

struct AxisAlignedRoi
{
  double min_x{0.0};
  double max_x{0.0};
  double min_y{0.0};
  double max_y{0.0};
  double min_z{0.0};
  double max_z{0.0};
  bool verified{false};
};

struct DirectionalObstacleRoiConfig
{
  AxisAlignedRoi front;
  AxisAlignedRoi rear;
  AxisAlignedRoi left;
  AxisAlignedRoi right;
};

struct ObstacleCloudHealth
{
  bool received{false};
  bool frame_valid{false};
  bool parse_valid{false};
  bool time_valid{false};
  double source_stamp_sec{0.0};
  double steady_stamp_sec{0.0};
  std::uint32_t front_count{0U};
  std::uint32_t rear_count{0U};
  std::uint32_t left_count{0U};
  std::uint32_t right_count{0U};
  std::uint32_t rotation_count{0U};
};

bool isValid(const AxisAlignedRoi & roi);

bool isValid(const DirectionalObstacleRoiConfig & config);

bool hasDirection(DirectionMask mask, DirectionMask direction);

void countObstaclePoint(
  const DirectionalObstacleRoiConfig & config,
  double x,
  double y,
  double z,
  ObstacleCloudHealth & health);

}  // namespace unitree_nav_safety

#endif  // UNITREE_NAV_SAFETY__OBSTACLE_CLOUD_HEALTH_HPP_
