#include "unitree_topo_nav/tf_jump_guard.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace unitree_topo_nav
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

double normalizeAngle(double angle)
{
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

double translationDelta(const TfPlanarPose & previous, const TfPlanarPose & current)
{
  return std::hypot(current.x - previous.x, current.y - previous.y);
}

double yawDelta(const TfPlanarPose & previous, const TfPlanarPose & current)
{
  return std::fabs(normalizeAngle(current.yaw - previous.yaw));
}

void appendAndPrune(
  std::deque<TfTimedPose> & samples,
  const TfPlanarPose & pose,
  double now_sec,
  double window_sec)
{
  samples.push_back({now_sec, pose});
  const double oldest_allowed = now_sec - std::max(0.0, window_sec);
  while (samples.size() > 1U && samples.front().stamp_sec < oldest_allowed) {
    samples.pop_front();
  }
}

void fillWindowDeltas(
  const std::deque<TfTimedPose> & odom_samples,
  const std::deque<TfTimedPose> & map_samples,
  TfSafetyAssessment & assessment)
{
  if (odom_samples.size() >= 2U) {
    assessment.odom_window_translation_m =
      translationDelta(odom_samples.front().pose, odom_samples.back().pose);
    assessment.odom_window_yaw_rad =
      yawDelta(odom_samples.front().pose, odom_samples.back().pose);
  }
  if (map_samples.size() >= 2U) {
    assessment.map_window_translation_m =
      translationDelta(map_samples.front().pose, map_samples.back().pose);
    assessment.map_window_yaw_rad =
      yawDelta(map_samples.front().pose, map_samples.back().pose);
  }
  assessment.window_translation_mismatch = std::fabs(
    assessment.map_window_translation_m - assessment.odom_window_translation_m);
  assessment.window_yaw_mismatch_rad = std::fabs(
    assessment.map_window_yaw_rad - assessment.odom_window_yaw_rad);
}

std::string makeMotionMessage(
  const char * reason,
  double translation_m,
  double translation_threshold_m,
  double yaw_rad,
  double yaw_threshold_rad)
{
  std::ostringstream stream;
  stream << reason << ": translation=" << translation_m
         << "m threshold=" << translation_threshold_m
         << "m, yaw=" << yaw_rad
         << "rad threshold=" << yaw_threshold_rad << "rad";
  return stream.str();
}

std::string makeMismatchMessage(
  double translation_m,
  double translation_threshold_m,
  double yaw_rad,
  double yaw_threshold_rad)
{
  std::ostringstream stream;
  stream << "map/odom window mismatch: translation_mismatch=" << translation_m
         << "m threshold=" << translation_threshold_m
         << "m, yaw_mismatch=" << yaw_rad
         << "rad threshold=" << yaw_threshold_rad << "rad";
  return stream.str();
}

bool exceeds(double value, double threshold)
{
  return value > std::max(0.0, threshold);
}

double finiteRate(double delta, double dt)
{
  return std::isfinite(dt) && dt > 1e-12 ? delta / dt :
    std::numeric_limits<double>::infinity();
}

}  // namespace

TfJumpGuard::TfJumpGuard(TfJumpGuardConfig config)
: config_(config)
{
  config_.odom_translation_jump_m = std::max(0.0, config_.odom_translation_jump_m);
  config_.odom_yaw_jump_rad = std::max(0.0, config_.odom_yaw_jump_rad);
  config_.map_translation_jump_m = std::max(0.0, config_.map_translation_jump_m);
  config_.map_yaw_jump_rad = std::max(0.0, config_.map_yaw_jump_rad);
  config_.window_sec = std::max(0.0, config_.window_sec);
  config_.odom_window_translation_m = std::max(0.0, config_.odom_window_translation_m);
  config_.odom_window_yaw_rad = std::max(0.0, config_.odom_window_yaw_rad);
  config_.map_window_translation_m = std::max(0.0, config_.map_window_translation_m);
  config_.map_window_yaw_rad = std::max(0.0, config_.map_window_yaw_rad);
  config_.map_odom_window_translation_mismatch =
    std::max(0.0, config_.map_odom_window_translation_mismatch);
  config_.map_odom_window_yaw_mismatch_rad =
    std::max(0.0, config_.map_odom_window_yaw_mismatch_rad);
  config_.max_sample_gap_sec = std::max(0.0, config_.max_sample_gap_sec);
  config_.max_odom_translation_rate_mps =
    std::max(0.0, config_.max_odom_translation_rate_mps);
  config_.max_odom_yaw_rate_radps = std::max(0.0, config_.max_odom_yaw_rate_radps);
  config_.max_map_translation_rate_mps =
    std::max(0.0, config_.max_map_translation_rate_mps);
  config_.max_map_yaw_rate_radps = std::max(0.0, config_.max_map_yaw_rate_radps);
}

void TfJumpGuard::reset()
{
  odom_samples_.clear();
  map_samples_.clear();
}

TfSafetyAssessment TfJumpGuard::observe(
  const TfPlanarPose & odom_body,
  const TfPlanarPose & map_body,
  double now_sec)
{
  TfSafetyAssessment assessment;

  if (!odom_samples_.empty()) {
    assessment.odom_single_translation_m =
      translationDelta(odom_samples_.back().pose, odom_body);
    assessment.odom_single_yaw_rad = yawDelta(odom_samples_.back().pose, odom_body);
  }
  if (!map_samples_.empty()) {
    assessment.map_single_translation_m =
      translationDelta(map_samples_.back().pose, map_body);
    assessment.map_single_yaw_rad = yawDelta(map_samples_.back().pose, map_body);
  }

  if (!odom_samples_.empty() && now_sec >= odom_samples_.back().stamp_sec) {
    const double dt = now_sec - odom_samples_.back().stamp_sec;
    assessment.sample_dt_sec = dt;
    if (dt > config_.max_sample_gap_sec) {
      assessment.decision = TfSafetyDecision::kSampleGap;
      assessment.message = makeMotionMessage(
        "odom->body sample gap",
        dt,
        config_.max_sample_gap_sec,
        dt,
        config_.max_sample_gap_sec);
      odom_samples_.clear();
      map_samples_.clear();
      odom_samples_.push_back({now_sec, odom_body});
      map_samples_.push_back({now_sec, map_body});
      return assessment;
    }
    assessment.odom_translation_rate_mps =
      finiteRate(assessment.odom_single_translation_m, dt);
    assessment.odom_yaw_rate_radps = finiteRate(assessment.odom_single_yaw_rad, dt);
    assessment.map_translation_rate_mps =
      finiteRate(assessment.map_single_translation_m, dt);
    assessment.map_yaw_rate_radps = finiteRate(assessment.map_single_yaw_rad, dt);
  }

  if (odom_samples_.empty()) {
    appendAndPrune(odom_samples_, odom_body, now_sec, config_.window_sec);
    appendAndPrune(map_samples_, map_body, now_sec, config_.window_sec);
    assessment.decision = TfSafetyDecision::kSafe;
    return assessment;
  }

  appendAndPrune(odom_samples_, odom_body, now_sec, config_.window_sec);
  appendAndPrune(map_samples_, map_body, now_sec, config_.window_sec);
  fillWindowDeltas(odom_samples_, map_samples_, assessment);

  if (
    exceeds(assessment.odom_translation_rate_mps,
      config_.max_odom_translation_rate_mps) ||
    exceeds(assessment.odom_yaw_rate_radps, config_.max_odom_yaw_rate_radps) ||
    exceeds(assessment.odom_single_translation_m, config_.odom_translation_jump_m) ||
    exceeds(assessment.odom_single_yaw_rad, config_.odom_yaw_jump_rad))
  {
    assessment.decision = TfSafetyDecision::kOdomFault;
    assessment.message = makeMotionMessage(
      "odom->body physical rate/jump",
      assessment.odom_single_translation_m,
      config_.odom_translation_jump_m,
      assessment.odom_single_yaw_rad,
      config_.odom_yaw_jump_rad);
    return assessment;
  }

  if (
    exceeds(assessment.map_translation_rate_mps,
      config_.max_map_translation_rate_mps) ||
    exceeds(assessment.map_yaw_rate_radps, config_.max_map_yaw_rate_radps) ||
    exceeds(assessment.map_single_translation_m, config_.map_translation_jump_m) ||
    exceeds(assessment.map_single_yaw_rad, config_.map_yaw_jump_rad))
  {
    assessment.decision = TfSafetyDecision::kLocalizationJump;
    assessment.message = makeMotionMessage(
      "map->body physical rate/jump",
      assessment.map_single_translation_m,
      config_.map_translation_jump_m,
      assessment.map_single_yaw_rad,
      config_.map_yaw_jump_rad);
    return assessment;
  }

  if (
    exceeds(assessment.odom_window_translation_m, config_.odom_window_translation_m) ||
    exceeds(assessment.odom_window_yaw_rad, config_.odom_window_yaw_rad))
  {
    assessment.decision = TfSafetyDecision::kOdomFault;
    assessment.message = makeMotionMessage(
      "odom->body window motion",
      assessment.odom_window_translation_m,
      config_.odom_window_translation_m,
      assessment.odom_window_yaw_rad,
      config_.odom_window_yaw_rad);
    return assessment;
  }

  if (
    exceeds(assessment.map_window_translation_m, config_.map_window_translation_m) ||
    exceeds(assessment.map_window_yaw_rad, config_.map_window_yaw_rad))
  {
    assessment.decision = TfSafetyDecision::kLocalizationJump;
    assessment.message = makeMotionMessage(
      "map->body window motion",
      assessment.map_window_translation_m,
      config_.map_window_translation_m,
      assessment.map_window_yaw_rad,
      config_.map_window_yaw_rad);
    return assessment;
  }

  if (
    exceeds(
      assessment.window_translation_mismatch,
      config_.map_odom_window_translation_mismatch) ||
    exceeds(assessment.window_yaw_mismatch_rad, config_.map_odom_window_yaw_mismatch_rad))
  {
    assessment.decision = TfSafetyDecision::kPoseInconsistent;
    assessment.message = makeMismatchMessage(
      assessment.window_translation_mismatch,
      config_.map_odom_window_translation_mismatch,
      assessment.window_yaw_mismatch_rad,
      config_.map_odom_window_yaw_mismatch_rad);
    return assessment;
  }

  assessment.decision = TfSafetyDecision::kSafe;
  return assessment;
}

}  // namespace unitree_topo_nav
