#include "unitree_topo_nav/obstacle_cloud_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>

#include "sensor_msgs/msg/point_field.hpp"

namespace unitree_topo_nav
{

namespace
{

bool checkedMultiply(std::size_t left, std::size_t right, std::size_t & result)
{
  if (left != 0U && right > std::numeric_limits<std::size_t>::max() / left) {
    return false;
  }
  result = left * right;
  return true;
}

const sensor_msgs::msg::PointField * findUniqueFloat32Field(
  const sensor_msgs::msg::PointCloud2 & cloud,
  const std::string & name)
{
  const sensor_msgs::msg::PointField * match = nullptr;
  for (const auto & field : cloud.fields) {
    if (field.name != name) {
      continue;
    }
    if (match != nullptr || field.datatype != sensor_msgs::msg::PointField::FLOAT32 ||
      field.count != 1U)
    {
      return nullptr;
    }
    match = &field;
  }
  return match;
}

bool fieldFitsPoint(const sensor_msgs::msg::PointField & field, std::uint32_t point_step)
{
  constexpr std::uint32_t kFloatBytes = sizeof(float);
  return point_step >= kFloatBytes && field.offset <= point_step - kFloatBytes;
}

bool fieldsOverlap(
  const sensor_msgs::msg::PointField & first,
  const sensor_msgs::msg::PointField & second)
{
  constexpr std::uint32_t kFloatBytes = sizeof(float);
  return first.offset < second.offset + kFloatBytes &&
         second.offset < first.offset + kFloatBytes;
}

bool parseCloud(
  const sensor_msgs::msg::PointCloud2 & cloud,
  const unitree_nav_safety::DirectionalObstacleRoiConfig & roi_config,
  const std::optional<unitree_nav_safety::RotationSweptRoiConfig> & rotation_roi_config,
  unitree_nav_safety::ObstacleCloudHealth & health)
{
  if (cloud.is_bigendian || cloud.width == 0U || cloud.height == 0U ||
    cloud.point_step == 0U || cloud.row_step == 0U)
  {
    return false;
  }

  const auto * x_field = findUniqueFloat32Field(cloud, "x");
  const auto * y_field = findUniqueFloat32Field(cloud, "y");
  const auto * z_field = findUniqueFloat32Field(cloud, "z");
  if (x_field == nullptr || y_field == nullptr || z_field == nullptr ||
    !fieldFitsPoint(*x_field, cloud.point_step) ||
    !fieldFitsPoint(*y_field, cloud.point_step) ||
    !fieldFitsPoint(*z_field, cloud.point_step) ||
    fieldsOverlap(*x_field, *y_field) || fieldsOverlap(*x_field, *z_field) ||
    fieldsOverlap(*y_field, *z_field))
  {
    return false;
  }

  std::size_t minimum_row_bytes = 0U;
  if (!checkedMultiply(cloud.width, cloud.point_step, minimum_row_bytes) ||
    cloud.row_step < minimum_row_bytes)
  {
    return false;
  }
  std::size_t required_data_bytes = 0U;
  if (!checkedMultiply(cloud.height, cloud.row_step, required_data_bytes) ||
    cloud.data.size() != required_data_bytes)
  {
    return false;
  }

  for (std::size_t row = 0U; row < cloud.height; ++row) {
    const std::size_t row_offset = row * cloud.row_step;
    for (std::size_t column = 0U; column < cloud.width; ++column) {
      const std::size_t point_offset = row_offset + column * cloud.point_step;
      float x = 0.0F;
      float y = 0.0F;
      float z = 0.0F;
      std::memcpy(&x, cloud.data.data() + point_offset + x_field->offset, sizeof(float));
      std::memcpy(&y, cloud.data.data() + point_offset + y_field->offset, sizeof(float));
      std::memcpy(&z, cloud.data.data() + point_offset + z_field->offset, sizeof(float));
      unitree_nav_safety::countObstaclePoint(roi_config, x, y, z, health);
      if (rotation_roi_config.has_value()) {
        unitree_nav_safety::countRotationSweptObstaclePoint(
          *rotation_roi_config, x, y, z, health);
      }
    }
  }
  return true;
}

}  // namespace

ObstacleCloudAdapter::ObstacleCloudAdapter(
  std::string expected_frame,
  unitree_nav_safety::DirectionalObstacleRoiConfig roi_config)
: expected_frame_(std::move(expected_frame)), roi_config_(std::move(roi_config))
{
}

ObstacleCloudAdapter::ObstacleCloudAdapter(
  std::string expected_frame,
  unitree_nav_safety::DirectionalObstacleRoiConfig roi_config,
  unitree_nav_safety::RotationSweptRoiConfig rotation_roi_config)
: expected_frame_(std::move(expected_frame)),
  roi_config_(std::move(roi_config)),
  rotation_roi_config_(std::move(rotation_roi_config))
{
}

void ObstacleCloudAdapter::update(
  const sensor_msgs::msg::PointCloud2 & cloud,
  double steady_stamp_sec)
{
  unitree_nav_safety::ObstacleCloudHealth next;
  next.received = true;
  next.frame_valid = cloud.header.frame_id == expected_frame_;
  if (cloud.header.stamp.nanosec < 1000000000U) {
    next.source_stamp_sec = static_cast<double>(cloud.header.stamp.sec) +
      static_cast<double>(cloud.header.stamp.nanosec) * 1e-9;
  } else {
    next.source_stamp_sec = std::numeric_limits<double>::quiet_NaN();
  }
  next.steady_stamp_sec = steady_stamp_sec;

  if (next.frame_valid) {
    next.parse_valid = parseCloud(cloud, roi_config_, rotation_roi_config_, next);
  }

  const std::lock_guard<std::mutex> lock(mutex_);
  if (!std::isfinite(next.source_stamp_sec) || !std::isfinite(next.steady_stamp_sec)) {
    next.time_valid = false;
    health_ = next;
    return;
  }
  if (!time_initialized_) {
    next.time_valid = true;
    time_initialized_ = true;
    last_source_stamp_sec_ = next.source_stamp_sec;
    last_steady_stamp_sec_ = next.steady_stamp_sec;
    health_ = next;
    return;
  }
  if (next.source_stamp_sec < last_source_stamp_sec_ ||
    (next.source_stamp_sec > last_source_stamp_sec_ &&
    next.steady_stamp_sec <= last_steady_stamp_sec_))
  {
    health_.received = true;
    health_.frame_valid = health_.frame_valid && next.frame_valid;
    health_.parse_valid = health_.parse_valid && next.parse_valid;
    health_.time_valid = false;
    return;
  }
  if (next.source_stamp_sec == last_source_stamp_sec_) {
    health_.received = true;
    health_.frame_valid = health_.frame_valid && next.frame_valid;
    health_.parse_valid = health_.parse_valid && next.parse_valid;
    health_.front_count = std::max(health_.front_count, next.front_count);
    health_.rear_count = std::max(health_.rear_count, next.rear_count);
    health_.left_count = std::max(health_.left_count, next.left_count);
    health_.right_count = std::max(health_.right_count, next.right_count);
    health_.rotation_count = std::max(health_.rotation_count, next.rotation_count);
    return;
  }

  next.time_valid = true;
  last_source_stamp_sec_ = next.source_stamp_sec;
  last_steady_stamp_sec_ = next.steady_stamp_sec;
  health_ = next;
}

unitree_nav_safety::ObstacleCloudHealth ObstacleCloudAdapter::snapshot() const
{
  const std::lock_guard<std::mutex> lock(mutex_);
  return health_;
}

std::optional<unitree_nav_safety::DirectionalObstacleRoiConfig> expandTranslationSafetyWidth(
  unitree_nav_safety::DirectionalObstacleRoiConfig config,
  double robot_body_width,
  double obstacle_side_margin)
{
  if (!std::isfinite(robot_body_width) || !std::isfinite(obstacle_side_margin) ||
    robot_body_width < 0.0 || obstacle_side_margin < 0.0 ||
    !unitree_nav_safety::isValid(config))
  {
    return std::nullopt;
  }
  const double half_width_with_margin = robot_body_width * 0.5 + obstacle_side_margin;
  if (!std::isfinite(half_width_with_margin)) {
    return std::nullopt;
  }
  config.front.min_y = std::min(config.front.min_y, -half_width_with_margin);
  config.front.max_y = std::max(config.front.max_y, half_width_with_margin);
  config.rear.min_y = std::min(config.rear.min_y, -half_width_with_margin);
  config.rear.max_y = std::max(config.rear.max_y, half_width_with_margin);
  return config;
}

ObstacleGateAction classifyObstacleGateDecision(
  const unitree_nav_safety::DirectionalGateDecision & decision)
{
  if (decision.allowed) {
    return ObstacleGateAction::kPublishCommand;
  }
  if (decision.reason == unitree_nav_safety::DirectionalGateReason::kObstacleDetected) {
    return ObstacleGateAction::kWaitForObstacle;
  }
  if (decision.reason == unitree_nav_safety::DirectionalGateReason::kInvalidCommand) {
    return ObstacleGateAction::kFailCommand;
  }
  return ObstacleGateAction::kFailSensor;
}

unitree_nav_safety::VelocityCommand obstacleEvidenceProbeCommand(
  const unitree_nav_safety::VelocityCommand & candidate,
  double max_vx)
{
  constexpr double kTranslationEpsilon = 1e-6;
  if (std::fabs(candidate.vx) > kTranslationEpsilon ||
    std::fabs(candidate.vy) > kTranslationEpsilon || candidate.wz != 0.0)
  {
    return candidate;
  }

  unitree_nav_safety::VelocityCommand probe = candidate;
  probe.vx = std::min(0.05, std::max(0.01, std::fabs(max_vx)));
  return probe;
}

ObstacleSafetyRuntime::ObstacleSafetyRuntime(
  unitree_nav_safety::DirectionalObstacleRoiConfig roi_config,
  unitree_nav_safety::DirectionalCommandGateConfig gate_config)
: gate_(std::move(roi_config), gate_config)
{
}

ObstacleSafetyRuntime::ObstacleSafetyRuntime(
  unitree_nav_safety::DirectionalObstacleRoiConfig roi_config,
  unitree_nav_safety::RotationSweptRoiConfig rotation_roi_config,
  unitree_nav_safety::DirectionalCommandGateConfig gate_config)
: gate_(std::move(roi_config), std::move(rotation_roi_config), gate_config)
{
}

ObstacleRuntimeDecision ObstacleSafetyRuntime::evaluate(
  const unitree_nav_safety::VelocityCommand & final_candidate,
  const unitree_nav_safety::ObstacleCloudHealth & health,
  double now_source_stamp_sec,
  double now_steady_stamp_sec) const
{
  ObstacleRuntimeDecision result;
  result.gate_decision = gate_.evaluate(
    final_candidate, health, now_source_stamp_sec, now_steady_stamp_sec);
  result.action = classifyObstacleGateDecision(result.gate_decision);
  result.safe_command = result.gate_decision.safe_command;
  if (result.action == ObstacleGateAction::kFailCommand) {
    result.failure_code = "SAFETY_COMMAND_INVALID";
  } else if (result.action == ObstacleGateAction::kFailSensor) {
    result.failure_code = "SAFETY_OBSTACLE_SENSOR_INVALID";
  }
  return result;
}

}  // namespace unitree_topo_nav
