#include "unitree_nav_safety/stopped_tf_drift_guard.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace unitree_nav_safety
{
namespace
{

constexpr double kMinimumSegmentLengthM = 1e-9;
constexpr double kBaselineConsistencyTolerance = 1e-6;

bool isFinitePose(const PlanarPose & pose)
{
  return std::isfinite(pose.x) && std::isfinite(pose.y) &&
         std::isfinite(pose.yaw);
}

double translationDistance(const PlanarPose & first, const PlanarPose & second)
{
  return std::hypot(second.x - first.x, second.y - first.y);
}

double yawDistance(const PlanarPose & first, const PlanarPose & second)
{
  return std::abs(normalizeAngle(second.yaw - first.yaw));
}

PlanarPose compose(const PlanarPose & first, const PlanarPose & second)
{
  const double cosine = std::cos(first.yaw);
  const double sine = std::sin(first.yaw);
  return {
    first.x + cosine * second.x - sine * second.y,
    first.y + sine * second.x + cosine * second.y,
    normalizeAngle(first.yaw + second.yaw),
  };
}

PlanarPose inverse(const PlanarPose & pose)
{
  const double cosine = std::cos(pose.yaw);
  const double sine = std::sin(pose.yaw);
  return {
    -cosine * pose.x - sine * pose.y,
    sine * pose.x - cosine * pose.y,
    normalizeAngle(-pose.yaw),
  };
}

bool isNonnegativeFinite(double value)
{
  return std::isfinite(value) && value >= 0.0;
}

bool isValidConfig(const StoppedTfDriftConfig & config)
{
  const double values[] = {
    config.observe_window_sec,
    config.observe_timeout_sec,
    config.sample_stale_timeout_sec,
    config.healthy_hold_sec,
    config.max_stopped_window_odom_translation_m,
    config.max_stopped_window_odom_yaw_rad,
    config.max_stopped_window_map_translation_m,
    config.max_stopped_window_map_yaw_rad,
    config.hard_odom_single_translation_m,
    config.hard_odom_single_yaw_rad,
    config.hard_map_single_translation_m,
    config.hard_map_single_yaw_rad,
    config.hard_odom_window_translation_m,
    config.hard_odom_window_yaw_rad,
    config.hard_map_window_translation_m,
    config.hard_map_window_yaw_rad,
    config.max_stopped_net_translation_m,
    config.max_stopped_net_yaw_rad,
    config.max_stopped_cumulative_path_m,
    config.max_stopped_cumulative_yaw_rad,
    config.max_recovery_along_innovation_m,
    config.max_recovery_cross_innovation_m,
    config.max_recovery_yaw_innovation_rad,
    config.hard_along_innovation_m,
    config.hard_cross_innovation_m,
    config.hard_yaw_innovation_rad,
  };

  if (!std::all_of(
      std::begin(values), std::end(values), isNonnegativeFinite))
  {
    return false;
  }

  if (config.observe_window_sec <= 0.0 ||
    config.observe_timeout_sec <= 0.0 ||
    config.sample_stale_timeout_sec <= 0.0 ||
    config.minimum_fresh_samples == 0U ||
    config.observe_timeout_sec <= config.healthy_hold_sec)
  {
    return false;
  }

  return
    config.hard_odom_single_translation_m > 0.0 &&
    config.hard_odom_single_yaw_rad > 0.0 &&
    config.hard_map_single_translation_m > 0.0 &&
    config.hard_map_single_yaw_rad > 0.0 &&
    config.max_stopped_window_odom_translation_m <
    config.hard_odom_window_translation_m &&
    config.max_stopped_window_odom_yaw_rad < config.hard_odom_window_yaw_rad &&
    config.max_stopped_window_map_translation_m <
    config.hard_map_window_translation_m &&
    config.max_stopped_window_map_yaw_rad < config.hard_map_window_yaw_rad &&
    config.max_recovery_along_innovation_m < config.hard_along_innovation_m &&
    config.max_recovery_cross_innovation_m < config.hard_cross_innovation_m &&
    config.max_recovery_yaw_innovation_rad < config.hard_yaw_innovation_rad;
}

void incrementSaturated(std::uint32_t & value)
{
  if (value < std::numeric_limits<std::uint32_t>::max()) {
    ++value;
  }
}

bool areFiniteMetrics(const StoppedTfMetrics & metrics)
{
  const double values[] = {
    metrics.last_source_stamp_sec,
    metrics.last_steady_stamp_sec,
    metrics.healthy_hold_sec,
    metrics.odom_single_translation_m,
    metrics.odom_single_yaw_rad,
    metrics.map_single_translation_m,
    metrics.map_single_yaw_rad,
    metrics.odom_window_translation_m,
    metrics.odom_window_yaw_rad,
    metrics.map_window_translation_m,
    metrics.map_window_yaw_rad,
    metrics.odom_net_translation_m,
    metrics.odom_net_yaw_rad,
    metrics.odom_cumulative_path_m,
    metrics.odom_cumulative_yaw_rad,
    metrics.innovation_along_m,
    metrics.innovation_cross_m,
    metrics.innovation_yaw_rad,
  };
  return std::all_of(
    std::begin(values), std::end(values),
    [](double value) {return std::isfinite(value);});
}

}  // namespace

bool stoppedTfDriftConfigValid(const StoppedTfDriftConfig & config)
{
  return isValidConfig(config);
}

StoppedTfDriftGuard::StoppedTfDriftGuard(StoppedTfDriftConfig config)
: config_(config), config_valid_(stoppedTfDriftConfigValid(config))
{
}

void StoppedTfDriftGuard::begin(
  const StopObservationBaseline & baseline,
  double steady_stamp_sec)
{
  begin(baseline, steady_stamp_sec, steady_stamp_sec);
}

void StoppedTfDriftGuard::begin(
  const StopObservationBaseline & baseline,
  double baseline_steady_stamp_sec,
  double observation_begin_steady_stamp_sec)
{
  if (fault_latched_) {
    return;
  }

  reset();
  active_ = true;
  begin_stamp_sec_ = observation_begin_steady_stamp_sec;

  if (!config_valid_) {
    latchFault(StoppedTfReason::kInvalidConfig);
    return;
  }

  if (!std::isfinite(baseline_steady_stamp_sec) ||
    !std::isfinite(observation_begin_steady_stamp_sec) ||
    observation_begin_steady_stamp_sec < baseline_steady_stamp_sec ||
    !std::isfinite(baseline.trigger_stamp_sec) ||
    !isFinitePose(baseline.segment_start) ||
    !isFinitePose(baseline.segment_target) ||
    !isFinitePose(baseline.map_body) ||
    !isFinitePose(baseline.odom_body) ||
    !isFinitePose(baseline.map_odom))
  {
    latchFault(StoppedTfReason::kInvalidBaseline);
    return;
  }

  baseline_ = baseline;
  baseline_.segment_start.yaw = normalizeAngle(baseline_.segment_start.yaw);
  baseline_.segment_target.yaw = normalizeAngle(baseline_.segment_target.yaw);
  baseline_.map_body.yaw = normalizeAngle(baseline_.map_body.yaw);
  baseline_.odom_body.yaw = normalizeAngle(baseline_.odom_body.yaw);
  baseline_.map_odom.yaw = normalizeAngle(baseline_.map_odom.yaw);

  const double segment_x = baseline_.segment_target.x - baseline_.segment_start.x;
  const double segment_y = baseline_.segment_target.y - baseline_.segment_start.y;
  const double segment_length = std::hypot(segment_x, segment_y);
  if (!std::isfinite(segment_length) || segment_length <= kMinimumSegmentLengthM) {
    latchFault(StoppedTfReason::kInvalidBaseline);
    return;
  }

  const PlanarPose derived_map_odom =
    compose(baseline_.map_body, inverse(baseline_.odom_body));
  if (translationDistance(derived_map_odom, baseline_.map_odom) >
    kBaselineConsistencyTolerance ||
    yawDistance(derived_map_odom, baseline_.map_odom) >
    kBaselineConsistencyTolerance)
  {
    latchFault(StoppedTfReason::kInvalidBaseline);
    return;
  }

  segment_unit_x_ = segment_x / segment_length;
  segment_unit_y_ = segment_y / segment_length;
  previous_odom_ = baseline_.odom_body;
  previous_map_ = baseline_.map_body;
  previous_source_stamp_sec_ = baseline_.trigger_stamp_sec;
  previous_steady_stamp_sec_ = baseline_steady_stamp_sec;
  metrics_.last_source_stamp_sec = baseline_.trigger_stamp_sec;
  metrics_.last_steady_stamp_sec = baseline_steady_stamp_sec;
  odom_window_.push_back({baseline_steady_stamp_sec, baseline_.odom_body});
  map_window_.push_back({baseline_steady_stamp_sec, baseline_.map_body});
}

void StoppedTfDriftGuard::begin(
  const PlanarPose & segment_start,
  const PlanarPose & segment_target,
  const PlanarPose & map_body,
  const PlanarPose & odom_body,
  double source_stamp_sec,
  double steady_stamp_sec)
{
  begin(
    segment_start, segment_target, map_body, odom_body, source_stamp_sec,
    steady_stamp_sec, steady_stamp_sec);
}

void StoppedTfDriftGuard::begin(
  const PlanarPose & segment_start,
  const PlanarPose & segment_target,
  const PlanarPose & map_body,
  const PlanarPose & odom_body,
  double source_stamp_sec,
  double baseline_steady_stamp_sec,
  double observation_begin_steady_stamp_sec)
{
  StopObservationBaseline baseline;
  baseline.segment_start = segment_start;
  baseline.segment_target = segment_target;
  baseline.map_body = map_body;
  baseline.odom_body = odom_body;
  baseline.map_odom = compose(map_body, inverse(odom_body));
  baseline.trigger_stamp_sec = source_stamp_sec;
  begin(
    baseline, baseline_steady_stamp_sec,
    observation_begin_steady_stamp_sec);
}

void StoppedTfDriftGuard::observeSample(
  const PlanarPose & odom_body,
  const PlanarPose & map_body,
  double source_stamp_sec,
  double steady_stamp_sec)
{
  if (!active_ || fault_latched_) {
    return;
  }

  if (!isFinitePose(odom_body) || !isFinitePose(map_body) ||
    !std::isfinite(source_stamp_sec) || !std::isfinite(steady_stamp_sec))
  {
    latchFault(StoppedTfReason::kInvalidSample);
    return;
  }

  if (source_stamp_sec == previous_source_stamp_sec_) {
    return;
  }
  if (source_stamp_sec < previous_source_stamp_sec_ ||
    steady_stamp_sec <= previous_steady_stamp_sec_)
  {
    latchFault(StoppedTfReason::kNonMonotonicStamp);
    return;
  }
  if (steady_stamp_sec - previous_steady_stamp_sec_ >
    config_.sample_stale_timeout_sec)
  {
    latchFault(StoppedTfReason::kSampleStale);
    return;
  }
  if (steady_stamp_sec - begin_stamp_sec_ >= config_.observe_timeout_sec) {
    latchFault(StoppedTfReason::kObservationTimeout);
    return;
  }

  metrics_.odom_single_translation_m =
    translationDistance(previous_odom_, odom_body);
  metrics_.odom_single_yaw_rad = yawDistance(previous_odom_, odom_body);
  metrics_.map_single_translation_m = translationDistance(previous_map_, map_body);
  metrics_.map_single_yaw_rad = yawDistance(previous_map_, map_body);
  metrics_.odom_cumulative_path_m += metrics_.odom_single_translation_m;
  metrics_.odom_cumulative_yaw_rad += metrics_.odom_single_yaw_rad;
  metrics_.odom_net_translation_m =
    translationDistance(baseline_.odom_body, odom_body);
  metrics_.odom_net_yaw_rad = yawDistance(baseline_.odom_body, odom_body);

  odom_window_.push_back({steady_stamp_sec, odom_body});
  map_window_.push_back({steady_stamp_sec, map_body});
  const double window_start_stamp = steady_stamp_sec - config_.observe_window_sec;
  while (odom_window_.size() > 1U &&
    odom_window_[1].stamp_sec <= window_start_stamp)
  {
    odom_window_.pop_front();
  }
  while (map_window_.size() > 1U &&
    map_window_[1].stamp_sec <= window_start_stamp)
  {
    map_window_.pop_front();
  }
  metrics_.odom_window_translation_m =
    translationDistance(odom_window_.front().pose, odom_body);
  metrics_.odom_window_yaw_rad = yawDistance(odom_window_.front().pose, odom_body);
  metrics_.map_window_translation_m =
    translationDistance(map_window_.front().pose, map_body);
  metrics_.map_window_yaw_rad = yawDistance(map_window_.front().pose, map_body);

  const PlanarPose predicted_map_body = compose(baseline_.map_odom, odom_body);
  const double residual_x = map_body.x - predicted_map_body.x;
  const double residual_y = map_body.y - predicted_map_body.y;
  metrics_.innovation_along_m =
    std::abs(residual_x * segment_unit_x_ + residual_y * segment_unit_y_);
  metrics_.innovation_cross_m =
    std::abs(-residual_x * segment_unit_y_ + residual_y * segment_unit_x_);
  metrics_.innovation_yaw_rad = yawDistance(predicted_map_body, map_body);

  incrementSaturated(metrics_.fresh_sample_count);
  metrics_.last_source_stamp_sec = source_stamp_sec;
  metrics_.last_steady_stamp_sec = steady_stamp_sec;
  previous_odom_ = odom_body;
  previous_map_ = map_body;
  previous_source_stamp_sec_ = source_stamp_sec;
  previous_steady_stamp_sec_ = steady_stamp_sec;

  if (!areFiniteMetrics(metrics_)) {
    latchFault(StoppedTfReason::kInvalidSample);
    return;
  }

  const struct
  {
    double value;
    double limit;
    StoppedTfReason reason;
  } odom_motion_hard_checks[] = {
    {metrics_.odom_single_translation_m, config_.hard_odom_single_translation_m,
      StoppedTfReason::kOdomSingleTranslationHard},
    {metrics_.odom_single_yaw_rad, config_.hard_odom_single_yaw_rad,
      StoppedTfReason::kOdomSingleYawHard},
    {metrics_.odom_window_translation_m, config_.hard_odom_window_translation_m,
      StoppedTfReason::kOdomWindowTranslationHard},
    {metrics_.odom_window_yaw_rad, config_.hard_odom_window_yaw_rad,
      StoppedTfReason::kOdomWindowYawHard},
  };
  for (const auto & check : odom_motion_hard_checks) {
    if (check.value >= check.limit) {
      latchFault(check.reason);
      return;
    }
  }

  if (config_.use_map_body_evidence) {
    const struct
    {
      double value;
      double limit;
      StoppedTfReason reason;
    } map_motion_hard_checks[] = {
      {metrics_.map_single_translation_m, config_.hard_map_single_translation_m,
        StoppedTfReason::kMapSingleTranslationHard},
      {metrics_.map_single_yaw_rad, config_.hard_map_single_yaw_rad,
        StoppedTfReason::kMapSingleYawHard},
      {metrics_.map_window_translation_m, config_.hard_map_window_translation_m,
        StoppedTfReason::kMapWindowTranslationHard},
      {metrics_.map_window_yaw_rad, config_.hard_map_window_yaw_rad,
        StoppedTfReason::kMapWindowYawHard},
    };
    for (const auto & check : map_motion_hard_checks) {
      if (check.value >= check.limit) {
        latchFault(check.reason);
        return;
      }
    }
  }

  const struct
  {
    double value;
    double limit;
    StoppedTfReason reason;
  } stopped_limit_checks[] = {
    {metrics_.odom_net_translation_m, config_.max_stopped_net_translation_m,
      StoppedTfReason::kStoppedNetTranslationExceeded},
    {metrics_.odom_net_yaw_rad, config_.max_stopped_net_yaw_rad,
      StoppedTfReason::kStoppedNetYawExceeded},
    {metrics_.odom_cumulative_path_m, config_.max_stopped_cumulative_path_m,
      StoppedTfReason::kStoppedCumulativePathExceeded},
    {metrics_.odom_cumulative_yaw_rad, config_.max_stopped_cumulative_yaw_rad,
      StoppedTfReason::kStoppedCumulativeYawExceeded},
  };
  for (const auto & check : stopped_limit_checks) {
    if (check.value > check.limit) {
      latchFault(check.reason);
      return;
    }
  }

  if (config_.use_map_body_evidence) {
    const struct
    {
      double value;
      double limit;
      StoppedTfReason reason;
    } innovation_hard_checks[] = {
      {metrics_.innovation_along_m, config_.hard_along_innovation_m,
        StoppedTfReason::kHardInnovationAlongExceeded},
      {metrics_.innovation_cross_m, config_.hard_cross_innovation_m,
        StoppedTfReason::kHardInnovationCrossExceeded},
      {metrics_.innovation_yaw_rad, config_.hard_yaw_innovation_rad,
        StoppedTfReason::kHardInnovationYawExceeded},
    };
    for (const auto & check : innovation_hard_checks) {
      if (check.value >= check.limit) {
        latchFault(check.reason);
        return;
      }
    }
  }

  const bool healthy =
    metrics_.odom_window_translation_m <=
    config_.max_stopped_window_odom_translation_m &&
    metrics_.odom_window_yaw_rad <= config_.max_stopped_window_odom_yaw_rad &&
    (!config_.use_map_body_evidence ||
     (metrics_.map_window_translation_m <=
        config_.max_stopped_window_map_translation_m &&
      metrics_.map_window_yaw_rad <= config_.max_stopped_window_map_yaw_rad &&
      metrics_.innovation_along_m <= config_.max_recovery_along_innovation_m &&
      metrics_.innovation_cross_m <= config_.max_recovery_cross_innovation_m &&
      metrics_.innovation_yaw_rad <= config_.max_recovery_yaw_innovation_rad));

  if (healthy) {
    if (!healthy_since_stamp_sec_) {
      healthy_since_stamp_sec_ = steady_stamp_sec;
      metrics_.healthy_sample_count = 1U;
    } else {
      incrementSaturated(metrics_.healthy_sample_count);
    }
    metrics_.healthy_hold_sec = steady_stamp_sec - *healthy_since_stamp_sec_;
  } else {
    healthy_since_stamp_sec_.reset();
    metrics_.healthy_sample_count = 0U;
    metrics_.healthy_hold_sec = 0.0;
  }
}

StoppedTfDecision StoppedTfDriftGuard::evaluate(double now_sec) const
{
  if (!active_ && !fault_latched_) {
    return {};
  }

  if (fault_latched_) {
    return {StoppedTfState::kFaultLocked, latched_reason_, metrics_};
  }

  if (!std::isfinite(now_sec) || now_sec < begin_stamp_sec_ ||
    now_sec < previous_steady_stamp_sec_)
  {
    latchFault(StoppedTfReason::kInvalidEvaluationTime);
    return {StoppedTfState::kFaultLocked, latched_reason_, metrics_};
  }

  if (now_sec - previous_steady_stamp_sec_ > config_.sample_stale_timeout_sec) {
    latchFault(StoppedTfReason::kSampleStale);
    return {StoppedTfState::kFaultLocked, latched_reason_, metrics_};
  }

  if (now_sec - begin_stamp_sec_ >= config_.observe_timeout_sec) {
    latchFault(StoppedTfReason::kObservationTimeout);
    return {StoppedTfState::kFaultLocked, latched_reason_, metrics_};
  }

  if (metrics_.healthy_sample_count >= config_.minimum_fresh_samples &&
    metrics_.healthy_hold_sec >= config_.healthy_hold_sec)
  {
    return {
      StoppedTfState::kRecoveryReady,
      StoppedTfReason::kRecoveryCriteriaMet,
      metrics_,
    };
  }

  const StoppedTfReason reason =
    metrics_.healthy_sample_count < config_.minimum_fresh_samples ?
    StoppedTfReason::kWaitingForFreshSamples :
    StoppedTfReason::kWaitingForHealthyHold;
  return {StoppedTfState::kObserving, reason, metrics_};
}

void StoppedTfDriftGuard::reset()
{
  active_ = false;
  fault_latched_ = false;
  latched_reason_ = StoppedTfReason::kNone;
  baseline_ = {};
  begin_stamp_sec_ = 0.0;
  segment_unit_x_ = 1.0;
  segment_unit_y_ = 0.0;
  previous_odom_ = {};
  previous_map_ = {};
  previous_source_stamp_sec_ = 0.0;
  previous_steady_stamp_sec_ = 0.0;
  healthy_since_stamp_sec_.reset();
  odom_window_.clear();
  map_window_.clear();
  metrics_ = {};
}

void StoppedTfDriftGuard::latchFault(StoppedTfReason reason) const
{
  if (!fault_latched_) {
    fault_latched_ = true;
    latched_reason_ = reason;
  }
}

}  // namespace unitree_nav_safety
