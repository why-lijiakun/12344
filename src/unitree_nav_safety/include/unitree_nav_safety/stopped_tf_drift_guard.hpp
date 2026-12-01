#ifndef UNITREE_NAV_SAFETY__STOPPED_TF_DRIFT_GUARD_HPP_
#define UNITREE_NAV_SAFETY__STOPPED_TF_DRIFT_GUARD_HPP_

#include <cstdint>
#include <deque>
#include <optional>

#include "unitree_nav_safety/types.hpp"

namespace unitree_nav_safety
{

struct StoppedTfDriftConfig
{
  double observe_window_sec{0.50};
  double observe_timeout_sec{5.00};
  double sample_stale_timeout_sec{0.50};
  double healthy_hold_sec{1.50};
  std::uint32_t minimum_fresh_samples{6};

  double max_stopped_window_odom_translation_m{0.05};
  double max_stopped_window_odom_yaw_rad{0.10};
  double max_stopped_window_map_translation_m{0.05};
  double max_stopped_window_map_yaw_rad{0.10};

  double hard_odom_single_translation_m{0.35};
  double hard_odom_single_yaw_rad{0.60};
  double hard_map_single_translation_m{1.00};
  double hard_map_single_yaw_rad{0.60};
  double hard_odom_window_translation_m{1.00};
  double hard_odom_window_yaw_rad{1.00};
  double hard_map_window_translation_m{1.00};
  double hard_map_window_yaw_rad{1.00};

  double max_stopped_net_translation_m{0.15};
  double max_stopped_net_yaw_rad{0.30};
  double max_stopped_cumulative_path_m{0.30};
  double max_stopped_cumulative_yaw_rad{0.60};

  double max_recovery_along_innovation_m{0.20};
  double max_recovery_cross_innovation_m{0.15};
  double max_recovery_yaw_innovation_rad{0.30};
  double hard_along_innovation_m{1.00};
  double hard_cross_innovation_m{1.00};
  double hard_yaw_innovation_rad{0.60};
  bool use_map_body_evidence{true};
};

bool stoppedTfDriftConfigValid(const StoppedTfDriftConfig & config);

struct StopObservationBaseline
{
  PlanarPose segment_start;
  PlanarPose segment_target;
  PlanarPose map_body;
  PlanarPose odom_body;
  PlanarPose map_odom;
  double trigger_stamp_sec{0.0};
};

enum class StoppedTfState
{
  kInactive,
  kObserving,
  kRecoveryReady,
  kFaultLocked,
};

enum class StoppedTfReason
{
  kNone,
  kWaitingForFreshSamples,
  kWaitingForHealthyHold,
  kInvalidConfig,
  kInvalidBaseline,
  kInvalidSample,
  kNonMonotonicStamp,
  kInvalidEvaluationTime,
  kSampleStale,
  kOdomSingleTranslationHard,
  kOdomSingleYawHard,
  kMapSingleTranslationHard,
  kMapSingleYawHard,
  kOdomWindowTranslationHard,
  kOdomWindowYawHard,
  kMapWindowTranslationHard,
  kMapWindowYawHard,
  kStoppedNetTranslationExceeded,
  kStoppedNetYawExceeded,
  kStoppedCumulativePathExceeded,
  kStoppedCumulativeYawExceeded,
  kHardInnovationAlongExceeded,
  kHardInnovationCrossExceeded,
  kHardInnovationYawExceeded,
  kObservationTimeout,
  kRecoveryCriteriaMet,
};

struct StoppedTfMetrics
{
  std::uint32_t fresh_sample_count{0};
  std::uint32_t healthy_sample_count{0};
  double last_source_stamp_sec{0.0};
  double last_steady_stamp_sec{0.0};
  double healthy_hold_sec{0.0};

  double odom_single_translation_m{0.0};
  double odom_single_yaw_rad{0.0};
  double map_single_translation_m{0.0};
  double map_single_yaw_rad{0.0};
  double odom_window_translation_m{0.0};
  double odom_window_yaw_rad{0.0};
  double map_window_translation_m{0.0};
  double map_window_yaw_rad{0.0};

  double odom_net_translation_m{0.0};
  double odom_net_yaw_rad{0.0};
  double odom_cumulative_path_m{0.0};
  double odom_cumulative_yaw_rad{0.0};

  double innovation_along_m{0.0};
  double innovation_cross_m{0.0};
  double innovation_yaw_rad{0.0};
};

struct StoppedTfDecision
{
  StoppedTfState state{StoppedTfState::kInactive};
  StoppedTfReason reason{StoppedTfReason::kNone};
  StoppedTfMetrics metrics;
};

class StoppedTfDriftGuard
{
public:
  explicit StoppedTfDriftGuard(StoppedTfDriftConfig config = {});

  void begin(const StopObservationBaseline & baseline, double steady_stamp_sec);
  void begin(
    const StopObservationBaseline & baseline,
    double baseline_steady_stamp_sec,
    double observation_begin_steady_stamp_sec);
  void begin(
    const PlanarPose & segment_start,
    const PlanarPose & segment_target,
    const PlanarPose & map_body,
    const PlanarPose & odom_body,
    double source_stamp_sec,
    double steady_stamp_sec);
  void begin(
    const PlanarPose & segment_start,
    const PlanarPose & segment_target,
    const PlanarPose & map_body,
    const PlanarPose & odom_body,
    double source_stamp_sec,
    double baseline_steady_stamp_sec,
    double observation_begin_steady_stamp_sec);
  void observeSample(
    const PlanarPose & odom_body,
    const PlanarPose & map_body,
    double source_stamp_sec,
    double steady_stamp_sec);
  StoppedTfDecision evaluate(double now_sec) const;
  void reset();

private:
  struct TimedPose
  {
    double stamp_sec{0.0};
    PlanarPose pose;
  };

  void latchFault(StoppedTfReason reason) const;

  StoppedTfDriftConfig config_;
  bool config_valid_{false};
  bool active_{false};
  mutable bool fault_latched_{false};
  mutable StoppedTfReason latched_reason_{StoppedTfReason::kNone};
  StopObservationBaseline baseline_;
  double begin_stamp_sec_{0.0};
  double segment_unit_x_{1.0};
  double segment_unit_y_{0.0};
  PlanarPose previous_odom_;
  PlanarPose previous_map_;
  double previous_source_stamp_sec_{0.0};
  double previous_steady_stamp_sec_{0.0};
  std::optional<double> healthy_since_stamp_sec_;
  std::deque<TimedPose> odom_window_;
  std::deque<TimedPose> map_window_;
  StoppedTfMetrics metrics_;
};

}  // namespace unitree_nav_safety

#endif  // UNITREE_NAV_SAFETY__STOPPED_TF_DRIFT_GUARD_HPP_
