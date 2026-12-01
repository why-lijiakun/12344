#pragma once

#include <deque>
#include <string>

namespace unitree_topo_nav
{

struct TfPlanarPose
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct TfJumpGuardConfig
{
  double odom_translation_jump_m{0.35};
  double odom_yaw_jump_rad{0.60};
  double map_translation_jump_m{0.35};
  double map_yaw_jump_rad{0.60};
  double window_sec{0.5};
  double odom_window_translation_m{1.0};
  double odom_window_yaw_rad{1.0};
  double map_window_translation_m{1.0};
  double map_window_yaw_rad{1.0};
  double map_odom_window_translation_mismatch{0.5};
  double map_odom_window_yaw_mismatch_rad{0.5};
  double max_sample_gap_sec{1.0};
  double max_odom_translation_rate_mps{2.0};
  double max_odom_yaw_rate_radps{2.0};
  double max_map_translation_rate_mps{2.0};
  double max_map_yaw_rate_radps{2.0};
};

enum class TfSafetyDecision
{
  kSafe,
  kSampleGap,
  kOdomFault,
  kLocalizationJump,
  kPoseInconsistent,
};

struct TfSafetyAssessment
{
  TfSafetyDecision decision{TfSafetyDecision::kSafe};
  std::string message;
  double odom_single_translation_m{0.0};
  double odom_single_yaw_rad{0.0};
  double map_single_translation_m{0.0};
  double map_single_yaw_rad{0.0};
  double sample_dt_sec{0.0};
  double odom_translation_rate_mps{0.0};
  double odom_yaw_rate_radps{0.0};
  double map_translation_rate_mps{0.0};
  double map_yaw_rate_radps{0.0};
  double odom_window_translation_m{0.0};
  double odom_window_yaw_rad{0.0};
  double map_window_translation_m{0.0};
  double map_window_yaw_rad{0.0};
  double window_translation_mismatch{0.0};
  double window_yaw_mismatch_rad{0.0};
};

struct TfTimedPose
{
  double stamp_sec{0.0};
  TfPlanarPose pose;
};

class TfJumpGuard
{
public:
  explicit TfJumpGuard(TfJumpGuardConfig config = {});

  void reset();

  TfSafetyAssessment observe(
    const TfPlanarPose & odom_body,
    const TfPlanarPose & map_body,
    double now_sec);

private:
  TfJumpGuardConfig config_;
  std::deque<TfTimedPose> odom_samples_;
  std::deque<TfTimedPose> map_samples_;
};

}  // namespace unitree_topo_nav
