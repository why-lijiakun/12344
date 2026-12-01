#pragma once

#include <optional>

#include "unitree_topo_nav/topology_types.hpp"

namespace unitree_topo_nav
{

struct StartBoostConfig
{
  double timeout_sec{1.0};
  double confirm_distance_m{0.05};
};

struct StartYawBoostConfig
{
  double timeout_sec{1.0};
  double confirm_rad{1.047};  // 60 度
};

enum class StartBoostDecision
{
  kInactive,
  kBoosting,
  kMotionConfirmed,
  kTimedOut,
};

enum class StartYawBoostDecision
{
  kInactive,
  kBoosting,
  kYawConfirmed,
  kTimedOut,
};

class StartBoostController
{
 public:
  explicit StartBoostController(
    StartBoostConfig linear_config = {},
    StartYawBoostConfig yaw_config = {});

  void begin(const Pose2D & start_odom_pose);
  void reset();
  bool active() const;
  StartBoostDecision update(const Pose2D & current_odom_pose, double elapsed_sec);

  void beginYawBoost(double start_odom_yaw);
  void resetYawBoost();
  bool yawActive() const;
  StartYawBoostDecision updateYawBoost(double current_odom_yaw, double elapsed_sec);

 private:
  StartBoostConfig config_;
  std::optional<Pose2D> start_odom_pose_;

  StartYawBoostConfig yaw_config_;
  std::optional<double> start_odom_yaw_;
};

}  // namespace unitree_topo_nav
