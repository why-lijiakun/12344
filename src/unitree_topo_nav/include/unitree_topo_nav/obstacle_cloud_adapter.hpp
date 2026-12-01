#ifndef UNITREE_TOPO_NAV__OBSTACLE_CLOUD_ADAPTER_HPP_
#define UNITREE_TOPO_NAV__OBSTACLE_CLOUD_ADAPTER_HPP_

#include <mutex>
#include <optional>
#include <string>

#include "sensor_msgs/msg/point_cloud2.hpp"
#include "unitree_nav_safety/directional_command_gate.hpp"
#include "unitree_nav_safety/obstacle_cloud_health.hpp"

namespace unitree_topo_nav
{

class ObstacleCloudAdapter
{
public:
  ObstacleCloudAdapter(
    std::string expected_frame,
    unitree_nav_safety::DirectionalObstacleRoiConfig roi_config);

  ObstacleCloudAdapter(
    std::string expected_frame,
    unitree_nav_safety::DirectionalObstacleRoiConfig roi_config,
    unitree_nav_safety::RotationSweptRoiConfig rotation_roi_config);

  void update(const sensor_msgs::msg::PointCloud2 & cloud, double steady_stamp_sec);

  unitree_nav_safety::ObstacleCloudHealth snapshot() const;

private:
  std::string expected_frame_;
  unitree_nav_safety::DirectionalObstacleRoiConfig roi_config_;
  std::optional<unitree_nav_safety::RotationSweptRoiConfig> rotation_roi_config_;
  mutable std::mutex mutex_;
  unitree_nav_safety::ObstacleCloudHealth health_;
  bool time_initialized_{false};
  double last_source_stamp_sec_{0.0};
  double last_steady_stamp_sec_{0.0};
};

std::optional<unitree_nav_safety::DirectionalObstacleRoiConfig> expandTranslationSafetyWidth(
  unitree_nav_safety::DirectionalObstacleRoiConfig config,
  double robot_body_width,
  double obstacle_side_margin);

enum class ObstacleGateAction
{
  kPublishCommand,
  kWaitForObstacle,
  kFailCommand,
  kFailSensor,
};

ObstacleGateAction classifyObstacleGateDecision(
  const unitree_nav_safety::DirectionalGateDecision & decision);

unitree_nav_safety::VelocityCommand obstacleEvidenceProbeCommand(
  const unitree_nav_safety::VelocityCommand & candidate,
  double max_vx);

struct ObstacleRuntimeDecision
{
  ObstacleGateAction action{ObstacleGateAction::kFailSensor};
  unitree_nav_safety::VelocityCommand safe_command;
  unitree_nav_safety::DirectionalGateDecision gate_decision;
  std::string failure_code;
};

class ObstacleSafetyRuntime
{
public:
  ObstacleSafetyRuntime(
    unitree_nav_safety::DirectionalObstacleRoiConfig roi_config,
    unitree_nav_safety::DirectionalCommandGateConfig gate_config);

  ObstacleSafetyRuntime(
    unitree_nav_safety::DirectionalObstacleRoiConfig roi_config,
    unitree_nav_safety::RotationSweptRoiConfig rotation_roi_config,
    unitree_nav_safety::DirectionalCommandGateConfig gate_config);

  ObstacleRuntimeDecision evaluate(
    const unitree_nav_safety::VelocityCommand & final_candidate,
    const unitree_nav_safety::ObstacleCloudHealth & health,
    double now_source_stamp_sec,
    double now_steady_stamp_sec) const;

private:
  unitree_nav_safety::DirectionalCommandGate gate_;
};

}  // namespace unitree_topo_nav

#endif  // UNITREE_TOPO_NAV__OBSTACLE_CLOUD_ADAPTER_HPP_
