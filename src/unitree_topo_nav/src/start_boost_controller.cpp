#include "unitree_topo_nav/start_boost_controller.hpp"

#include <algorithm>
#include <cmath>

namespace unitree_topo_nav
{

StartBoostController::StartBoostController(
  StartBoostConfig linear_config,
  StartYawBoostConfig yaw_config)
: config_(linear_config), yaw_config_(yaw_config)
{
  config_.timeout_sec = std::max(0.0, config_.timeout_sec);
  config_.confirm_distance_m = std::max(0.0, config_.confirm_distance_m);
  yaw_config_.timeout_sec = std::max(0.0, yaw_config_.timeout_sec);
  yaw_config_.confirm_rad = std::max(0.0, yaw_config_.confirm_rad);
}

void StartBoostController::begin(const Pose2D & start_odom_pose)
{
  start_odom_pose_ = start_odom_pose;
}

void StartBoostController::reset()
{
  start_odom_pose_.reset();
}

bool StartBoostController::active() const
{
  return start_odom_pose_.has_value();
}

StartBoostDecision StartBoostController::update(
  const Pose2D & current_odom_pose,
  double elapsed_sec)
{
  if (!start_odom_pose_) {
    return StartBoostDecision::kInactive;
  }

  const double moved_distance = std::hypot(
    current_odom_pose.x - start_odom_pose_->x,
    current_odom_pose.y - start_odom_pose_->y);
  if (moved_distance >= config_.confirm_distance_m) {
    reset();
    return StartBoostDecision::kMotionConfirmed;
  }
  if (std::max(0.0, elapsed_sec) >= config_.timeout_sec) {
    reset();
    return StartBoostDecision::kTimedOut;
  }
  return StartBoostDecision::kBoosting;
}

void StartBoostController::beginYawBoost(double start_odom_yaw)
{
  start_odom_yaw_ = start_odom_yaw;
}

void StartBoostController::resetYawBoost()
{
  start_odom_yaw_.reset();
}

bool StartBoostController::yawActive() const
{
  return start_odom_yaw_.has_value();
}

StartYawBoostDecision StartBoostController::updateYawBoost(
  double current_odom_yaw,
  double elapsed_sec)
{
  if (!start_odom_yaw_) {
    return StartYawBoostDecision::kInactive;
  }

  const double yaw_diff = std::fabs(current_odom_yaw - *start_odom_yaw_);
  if (yaw_diff >= yaw_config_.confirm_rad) {
    resetYawBoost();
    return StartYawBoostDecision::kYawConfirmed;
  }
  if (std::max(0.0, elapsed_sec) >= yaw_config_.timeout_sec) {
    resetYawBoost();
    return StartYawBoostDecision::kTimedOut;
  }
  return StartYawBoostDecision::kBoosting;
}

}  // namespace unitree_topo_nav
